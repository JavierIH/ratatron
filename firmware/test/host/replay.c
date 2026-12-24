// The races' position rules (path.c, control.c, as motion.c runs them) on a real race's recording, 1 ms at a time: what they
// would have changed at each curve, next to what the side walls showed after it. Fed and read by software/ratatron/calib/rules.py.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "control.h"
#include "infrared.h"
#include "path.h"
#include "robot_config.h"

#define TRAIL 32

// What a sensor read, counts, as distance: its cubic, the light taken off (infrared.c: ir_mm()).
static float mm_of(const float c[4], float raw, float light){
    const float x = ir_as_home(raw, light);
    return fminf(fmaxf(((c[0] * x + c[1]) * x + c[2]) * x + c[3], 0.0f), 300.0f);
}

int main(void){
    char route[PATH_MAX_CELLS + 1];
    float v_curve, chain, angle, slip, later, kp, kd, front_long, light, lit;     // later: its curves started this much later
    float cubic[4][4], ref, deg, at, raw[4];     // FL, FR, SL, SR
    int carry, front, drift, room;                                          // each rule on or off
    if(scanf("%64s %f %f %f %f %f %f %f %d %d %d %d %f %f %f", route, &v_curve, &chain, &angle, &slip, &later, &kp, &kd,
             &carry, &front, &drift, &room, &front_long, &light, &lit) != 15) return 1;
    for(int i = 0; i < 16; i++) if(scanf("%f", &cubic[i / 4][i % 4]) != 1) return 1;
    int8_t turn[PATH_MAX_CELLS];
    const run_path_t path = {turn, (uint8_t)strlen(route)};
    for(uint8_t i = 0; i < path.cells; i++) turn[i] = route[i] == 'R' ? 1 : route[i] == 'L' ? -1 : 0;
    curve_t c;
    const float vref2 = CURVE_SLIP_VREF_MM_S * CURVE_SLIP_VREF_MM_S;
    if(!curve_setup(&c, CURVE_RADIUS_MM, CURVE_RAMP_MM, angle, CELL_MM)) return 1;
    c.slip_k = slip / vref2;
    c.pre += later;
    c.chain_min = chain > 0.0f ? CURVE_CHAIN_MIN : 0;
    c.chain_v = chain;
    path_run_t r;
    if(!path_start(&r, &path, &c, CELL_MM, PARAM_FAST_SPEED, v_curve, PARAM_ACCEL, PARAM_ACCEL)) return 1;
    steer_config_t k = {
        .kd = kd, .track_mm = SIDE_WALL_TRACK_MM, .center_l_mm = SIDE_CENTER_L_MM, .center_r_mm = SIDE_CENTER_R_MM,
        .error_max_mm = STEER_ERROR_MAX_MM, .jump_mm = STEER_JUMP_MM, .hold_mm = STEER_HOLD_MM,
        .average_steps = STEER_AVERAGE_MS, .drift_deg = STEER_DRIFT_DEG,
        .noise_mm = STEER_NOISE_MM, .exit_mm = STEER_EXIT_MM, .exit_lever_mm = 0.5f * CELL_MM + SIDE_LEVER_MM,
        .light_mm = LIGHT_MEAN_MM, .light_per_mm = LIGHT_PER_MM,
    };
    steer_t s = {.light = light, .lit = lit};
    steer_reset(&s);
    profile_t fwd, rot;
    float trail[TRAIL] = {0}, s0 = 0.0f, started = r.curve_start;     // where the recorded race started the next curve
    float shift = 0.0f, before = 0.0f, asked = 0.0f, kept = 0.0f, held = 0.0f;
    int held_n = 0, dir = 0, curve = 0;
    uint8_t blind = 0, turning = 0, waiting = 0;      // turning: in the curve as recorded, its start settled
    for(int t = 0; scanf("%f %f %f %f %f %f %f", &ref, &deg, &at, &raw[0], &raw[1], &raw[2], &raw[3]) == 7; t++){
        // The path along the recorded reference, its curves where they were.
        if(!turning) shift = r.curve_start - started;                 // what the rules ask so far
        const float carried = r.carry;
        const uint8_t curves = r.curves;
        r.curve_start = started;
        r.carry = 0.0f;
        r.s = s0;
        r.v = (ref - s0) / CONTROL_DT_S;
        path_step(&r, &fwd, &rot, CONTROL_DT_S);
        r.s = ref;
        const float ir_at = trail[(t + TRAIL - 1 - IR_DELAY_MS) % TRAIL], heading = deg - r.heading;
        const path_steer_t how = path_steer(&r, at, ir_at);
        if(r.curves != curves){
            started = r.curve_start;
            path_shift(&r, carried);
            turning = 0;
        }
        else{
            r.carry = carried;
            if(!turning) r.curve_start = started + shift;
        }
        if(how.hold){
            if(!blind){
                before = s.error;
                asked = shift;
                dir = r.dir;
                if(carry) path_carry(&r, s.error);
                steer_keep(&s, &k, -(float)r.dir * shift);            // it started where recorded, not where the rules say
                if(!drift) s.kept = fminf(fmaxf(s.heading, -2.0f), 2.0f);    // as the recorded ones did
                kept = s.kept;
                held = 0.0f;
                held_n = 0;
                r.curve_start = started;
                turning = 1;
            }
            blind = 1;
            held += heading;
            held_n++;
        }
        else{
            if(blind){
                steer_restart(&s);
                blind = 0;
                s.kept = held / (float)held_n;                        // what the robot went on with
                waiting = 1;
                curve++;
            }
            k.kp = how.align ? 0.0f : kp;
            steer_step(&s, &k, mm_of(cubic[2], raw[2], s.light), mm_of(cubic[3], raw[3], s.light), CONTROL_DT_S, ref - s0, how.gain);
            if(!room) s.light = 0.0f;
            if(waiting && s.seen){
                printf("%d %d %.1f %.2f %.2f %.2f %.1f %.1f\n", curve, dir, (double)before, (double)asked, (double)kept,
                       (double)s.kept, (double)s.first, (double)s.first_at);
                // Where the robot these rules drive would have ended teaches the next ones.
                const float off = s.first + (float)dir * (asked - later) - (kept - s.kept) * (k.exit_lever_mm + s.first_at) / 57.29578f;
                if(fabsf(s.first) < k.error_max_mm) front_long += FRONT_LEARN * (float)r.by_front * off;
                waiting = 0;
            }
        }
        s.heading = heading;                                          // the robot followed the recorded one
        const float fl = mm_of(cubic[0], raw[0], s.light), fr = mm_of(cubic[1], raw[1], s.light);
        if(front && !turning && fabsf(fl - fr - (float)FRONT_SQUARE_OFFSET_MM) <= FRONT_IR_MAX_DIFF_MM){
            path_front(&r, ir_at, 0.5f * (fl + fr), FRONT_WALL_REF_MM + front_long);
        }
        trail[t % TRAIL] = at;
        s0 = ref;
    }
    printf("learnt %.2f %.2f %.1f\n", (double)front_long, (double)s.light, (double)s.lit);     // for the next race: kept until a reset
    return 0;
}
