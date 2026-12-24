#include "control_sim.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "control.h"
#include "robot_config.h"

#define DEAD_MAX 32
#define SIDE_IR_DELAY_MS 8          // side IR delay: 4-8 ms on in-place turns (docs/faults/centring.md)
#define POST_MM 12.0f               // posts at every cell corner, flush with the walls
#define SPOT_MM 8.0f                // half the side beams' spot along a wall: an edge lasts ~10-20 mm (10-08)
#define POST_SEEN_MM 7.0f           // half of the way a post alone reads whole, STEER_POST_NEAR_MM nearer than a wall (19 passes, 09-25 to 10-08)
#define EDGE_SHORT 0.3f             // share of the readings with the spot mostly off a face that come out short
#define FAR_MM 250.0f               // a side beam with nothing in range
#define FRONT_DELAY_MS 14           // front IR: this late, then held 16 ms (IR_DELAY_MS on average)
#define FRONT_NOISE_MM 2.0f         // their mean at 170-220 mm, sd over the 131 recordings
#define DEG 0.0174532925f

typedef struct {
    float gain, tau, friction, stiction;
    float v;                    // mm/s
    int16_t queue[DEAD_MAX];
    int dead, head;
} motor_t;

static uint32_t rng;

static float uniform(void){
    rng = rng * 1664525u + 1013904223u;
    return (float)(rng >> 8) / 16777216.0f;
}

static float gauss(float sd){
    float s = 0.0f;
    for(int i = 0; i < 12; i++) s += uniform();
    return (s - 6.0f) * sd;
}

// Share of a side beam's spot, centred x mm from the centre of cell 0 of a straight corridor, on a face: the walls
// of `walls` (bit i: cell i; cells outside 0-31 have one) and the posts at every corner.
static float spot_on_face(float x, uint32_t walls){
    int on = 0;
    for(int i = 0; i < 16; i++){
        const float u = x + SPOT_MM * ((float)(2 * i + 1) / 16.0f - 1.0f);
        const int cell = (int)floorf(u / CELL_MM + 0.5f);
        const float to_corner = 0.5f * CELL_MM - fabsf(u - (float)cell * CELL_MM);
        if(to_corner < 0.5f * POST_MM || cell < 0 || cell > 31 || (walls >> cell & 1u)) on++;
    }
    return (float)on / 16.0f;
}

// One side beam (side 1: right, -1: left) from a pose in that corridor: x mm along it, y mm left of its centre line,
// yaw deg to the right; off[cell] mm farther walls (or NULL). Geometry: the beam leaves the nose 15 deg forward and
// reads 1:1 with the lateral position; at a big yaw it reads long, then nothing. With its spot partly on a face (a
// wall's end, a post) the IR mix both returns in 1/d, jittered from one reading to the next, and with the spot
// mostly off it some read short: at the wall ends of 10-08 the SR (centred 76) read 102-146, and 64-72 between those.
static float side_beam(const plant_t *p, int side, float x, float y, float yaw, uint32_t walls, const float *off){
    const float beam = 15.0f * DEG, a = yaw * DEG, angle = beam - (float)side * a;
    const float d0 = LANE_WIDTH_MM / 2.0f * cosf(beam);       // sensor to wall, centred and square
    const float ahead = p->side_lever_mm - d0 * tanf(beam);   // sensors ahead of the axle
    const float yn = y - ahead * sinf(a);
    if(cosf(angle) <= 0.1f) return FAR_MM;
    const float gap = d0 + (float)side * yn, hit = x + ahead * cosf(a) + gap * tanf(angle);
    const int cell = (int)floorf(hit / CELL_MM + 0.5f);
    const float wall = gap + (off ? off[cell & 63] : 0.0f);
    const float face = LANE_WIDTH_MM / 2.0f + wall * cosf(beam) / cosf(angle) - d0 + gauss(p->ir_noise);
    // A post with no wall on either side of it: whole, or nothing.
    const int corner = (int)floorf(hit / CELL_MM) + 1;
    const float from_post = fabsf(hit - ((float)corner - 0.5f) * CELL_MM);
    if(corner > 0 && corner < 32 && !(walls >> (corner - 1) & 3u)){
        return from_post < POST_SEEN_MM ? face - STEER_POST_NEAR_MM : FAR_MM;
    }
    const float on = spot_on_face(hit, walls);
    if(on >= 1.0f) return face;
    if(on <= 0.0f) return FAR_MM;
    if(on < 0.5f && uniform() < EDGE_SHORT) return face - 12.0f * uniform();
    const float share = fminf(fmaxf(on + 0.5f * (uniform() - 0.5f), 0.0f), 1.0f);
    return 1.0f / (share / fmaxf(face, 1.0f) + (1.0f - share) / FAR_MM);
}

static float quantize(float mm, float step){
    return step * roundf(mm / step);
}

static void motor_init(motor_t *m, float gain, const plant_t *p){
    memset(m, 0, sizeof(*m));
    m->gain = gain;
    m->tau = p->tau;
    m->friction = p->friction;
    m->stiction = p->stiction;
    m->dead = p->dead_ms < DEAD_MAX ? p->dead_ms : DEAD_MAX - 1;
}

// PWM left to accelerate the wheel after its friction; 0 while it cannot beat the static friction.
static float motor_drive(motor_t *m, int16_t pwm){
    m->queue[m->head] = pwm;
    m->head = (m->head + 1) % (m->dead + 1);
    const float u = (float)m->queue[m->head];
    if(fabsf(m->v) < 1.0f){
        if(fabsf(u) <= m->stiction) return 0.0f;
        return u - copysignf(m->friction, u);
    }
    return u - copysignf(m->friction, m->v);
}

// Both wheels, first order each, coupled through the chassis' stick-slip in yaw.
static void wheels_step(motor_t *l, motor_t *r, int16_t pwm_l, int16_t pwm_r, float yaw_friction,
                        float yaw_stiction, float dt){
    const float ul = motor_drive(l, pwm_l), ur = motor_drive(r, pwm_r);
    float al = (l->gain * ul - l->v) / l->tau, ar = (r->gain * ur - r->v) / r->tau;
    if(fabsf(l->v) < 1.0f && ul == 0.0f){ l->v = 0.0f; al = 0.0f; }
    if(fabsf(r->v) < 1.0f && ur == 0.0f){ r->v = 0.0f; ar = 0.0f; }
    const float vd = 0.5f * (l->v - r->v);
    const float ac = 0.5f * (al + ar);
    float ad = 0.5f * (al - ar);
    if(yaw_stiction > 0.0f || yaw_friction > 0.0f){
        const float gain = 0.5f * (l->gain + r->gain), tau = 0.5f * (l->tau + r->tau);
        if(fabsf(vd) < 1.0f && fabsf(0.5f * (ul - ur)) <= yaw_stiction){
            ad = -vd / dt;      // held: the wheels run together
        }
        else{
            const float sign = fabsf(vd) >= 1.0f ? copysignf(1.0f, vd) : copysignf(1.0f, ul - ur);
            ad -= gain * yaw_friction * sign / tau;
        }
    }
    l->v += (ac + ad) * dt;
    r->v += (ac - ad) * dt;
}

plant_t plant_nominal(void){
    plant_t p = {
        .gain_l = 1.0f, .gain_r = 1.0f, .tau = MOTOR_TAU_S, .friction = MOTOR_KS_PWM, .stiction = 85.0f,
        .yaw_friction = 15.0f, .yaw_stiction = 50.0f,
        .dead_ms = 0, .ir_noise = 1.0f, .ir_delay_ms = SIDE_IR_DELAY_MS,
        .ir_period_ms = 16, .ir_step_mm = 2.0f, .y0 = 0.0f, .yaw0 = 0.0f, .seed = 1,
        // Sensors ~40 mm ahead of the axle, beams 15 deg forward (fitted on the ring).
        .side_lever_mm = 55.0f,
        .walls_l = 0xFFFFFFFFu, .walls_r = 0xFFFFFFFFu,
    };
    return p;
}

// The firmware's gains (robot_config.h), as motion.c sets them up.
static control_config_t firmware_control(void){
    const control_config_t k = {
        .ticks_per_mm = WHEEL_TICKS_PER_MM, .mm_per_deg = TICKS_PER_TURN / 90.0f / WHEEL_TICKS_PER_MM,
        .kv_l = MOTOR_KV_L, .kv_r = MOTOR_KV_R, .tau = MOTOR_TAU_S, .ks = MOTOR_KS_PWM,
        .fwd_kp = FWD_KP, .fwd_kd = FWD_KD, .rot_kp = ROT_KP, .rot_kd = ROT_KD,
        .rot_ki = ROT_KI, .rot_i_max = ROT_I_MAX, .pwm_limit = CONTROL_PWM_LIMIT,
        .settle_ki_fwd = SETTLE_KI_FWD, .settle_ki_rot = SETTLE_KI_ROT, .settle_i_max = SETTLE_I_MAX,
    };
    return k;
}

static sim_result_t run(const plant_t *p, float mm, float speed, float accel, float deg, float turn_speed,
                        float turn_accel, float kp, float kd){
    const float dt = CONTROL_DT_S;
    const control_config_t k = firmware_control();
    const float mm_per_deg = k.mm_per_deg;
    const steer_config_t sk = {
        .kp = kp, .kd = kd, .track_mm = SIDE_WALL_TRACK_MM, .center_l_mm = LANE_WIDTH_MM / 2.0f,
        .center_r_mm = LANE_WIDTH_MM / 2.0f,
        .error_max_mm = STEER_ERROR_MAX_MM, .jump_mm = STEER_JUMP_MM, .hold_mm = STEER_HOLD_MM,
        .average_steps = STEER_AVERAGE_MS, .keep_deg = STEER_CURVE_KEEP_DEG, .drift_deg = STEER_DRIFT_DEG,
        .noise_mm = STEER_NOISE_MM, .exit_mm = STEER_EXIT_MM, .exit_lever_mm = 0.5f * CELL_MM + SIDE_LEVER_MM,
        .light_mm = LIGHT_MEAN_MM, .light_per_mm = LIGHT_PER_MM,
        .post_mm = STEER_POST_MM, .post_near_mm = STEER_POST_NEAR_MM,
    };
    profile_t fwd, rot;
    control_t c;
    steer_t s = {0};
    motor_t ml, mr;
    profile_reset(&fwd);
    profile_reset(&rot);
    control_reset(&c);
    steer_reset(&s);
    // The model gives PWM = KV * v, so the true gain is 1 / KV (scaled).
    motor_init(&ml, p->gain_l / MOTOR_KV_L, p);
    motor_init(&mr, p->gain_r / MOTOR_KV_R, p);
    rng = p->seed;
    static float off_r[64], off_l[64];      // each wall's error, mm
    for(int i = 0; i < 64; i++){
        off_r[i] = off_l[i] = 0.0f;
        if(p->wall_error_mm <= 0.0f) continue;
        off_r[i] = p->wall_error_mm * (2.0f * uniform() - 1.0f);
        off_l[i] = p->wall_error_mm * (2.0f * uniform() - 1.0f);
    }
    const uint8_t steering = mm != 0.0f;
    if(steering) profile_start(&fwd, mm, speed, 0.0f, accel);
    else profile_start(&rot, deg, turn_speed, 0.0f, turn_accel);

    sim_result_t r;
    memset(&r, 0, sizeof(r));
    float xl = 0.0f, xr = 0.0f;             // true wheel travel
    int32_t cl = 0, cr = 0;                 // encoder counts
    float y = p->y0, yaw = p->yaw0;         // mm left of centre, deg right of the corridor
    float turned = 0.0f;
    uint32_t done_at = 0, settled = 0;
    float held_l = LANE_WIDTH_MM / 2.0f, held_r = LANE_WIDTH_MM / 2.0f;
    float along = 0.0f;                     // mm along the corridor
    static float y_hist[8000], yaw_hist[8000], x_hist[8000];
    uint32_t n = 0;
    for(uint32_t t = 1; t < 8000 && !settled; t++){
        profile_step(&fwd, dt);
        profile_step(&rot, dt);
        const int32_t nl = (int32_t)floorf(xl * WHEEL_TICKS_PER_MM), nr = (int32_t)floorf(xr * WHEEL_TICKS_PER_MM);
        const int32_t dl = nl - cl, dr = nr - cr;
        cl = nl;
        cr = nr;
        float heading = 0.0f;
        if(steering){
            // What the side sensors saw ir_delay_ms ago.
            const uint32_t back = n > (uint32_t)p->ir_delay_ms ? n - (uint32_t)p->ir_delay_ms : 0;
            const float ys = n ? y_hist[back] : y, yaws = n ? yaw_hist[back] : yaw, xs = n ? x_hist[back] : along;
            // Sample and hold every ir_period_ms, quantized, as the real sensors.
            if(!p->ir_period_ms || t % (uint32_t)p->ir_period_ms == 1u || t == 1u){
                const float step = p->ir_step_mm > 0.0f ? p->ir_step_mm : 0.001f;
                held_r = quantize(side_beam(p, 1, xs, ys, yaws, p->walls_r, off_r), step);
                held_l = quantize(side_beam(p, -1, xs, ys, yaws, p->walls_l, off_l), step);
            }
            const float sr = held_r, sl = held_l;
            const float remaining = fwd.target - (fwd.pos - c.fwd_error);
            const float gain = remaining < STEER_FADE_MM ? fmaxf(remaining, 0.0f) / STEER_FADE_MM : 1.0f;  // as path_steer()
            const float lit = 0.5f * s.light / LIGHT_PER_MM;    // what each side reads farther with the light learnt taken off
            heading = steer_step(&s, &sk, sl + lit, sr + lit, dt, fwd.delta, gain);
        }
        control_step(&c, &k, &fwd, &rot, heading, dl, dr, dt);
        if(abs(c.pwm_l) > r.pwm_max) r.pwm_max = abs(c.pwm_l);
        if(abs(c.pwm_r) > r.pwm_max) r.pwm_max = abs(c.pwm_r);
        wheels_step(&ml, &mr, c.pwm_l, c.pwm_r, p->yaw_friction, p->yaw_stiction, dt);
        const float vl = ml.v, vr = mr.v;
        xl += vl * dt;
        xr += vr * dt;
        const float v = 0.5f * (vl + vr), w = 0.5f * (vl - vr) / mm_per_deg;
        yaw += w * dt;
        turned += w * dt;
        y -= v * sinf(yaw * DEG) * dt;
        along += v * cosf(yaw * DEG) * dt;
        r.travelled += v * dt;
        if(fabsf(c.fwd_error) > r.fwd_err_max) r.fwd_err_max = fabsf(c.fwd_error);
        if(fabsf(c.rot_error) > r.rot_err_max) r.rot_err_max = fabsf(c.rot_error);
        yaw_hist[n] = yaw;
        x_hist[n] = along;
        y_hist[n++] = y;
        if(fabsf(y) > r.y_max) r.y_max = fabsf(y);
        if(fabsf(yaw) > r.yaw_max) r.yaw_max = fabsf(yaw);
        for(int i = 0; i < SIM_SAMPLES; i++){
            const float at = 90.0f * (float)(i + 1);
            if(r.travelled >= at && r.travelled - v * dt < at){
                r.y_at[i] = y;
                r.yaw_at[i] = yaw;
            }
        }
        // As guard_settled() in motion.c.
        if(!fwd.active && !rot.active){
            if(!done_at) done_at = t;
            const uint8_t still = fabsf(vl) < 1.0f && fabsf(vr) < 1.0f;
            if((fabsf(c.fwd_error) < SETTLE_MM && fabsf(c.rot_error) < SETTLE_DEG && still)
               || t - done_at >= SETTLE_MAX_MS){
                settled = 1;
                r.ms = t;
            }
        }
    }
    r.turned = turned;
    r.rot_error_end = c.rot_error;
    r.y_end = y;
    r.yaw_end = yaw;
    for(uint32_t i = 1; i < n; i++){
        if((y_hist[i] < 0.0f) != (y_hist[i - 1] < 0.0f)) r.crossings++;
        if(i >= n / 2 && fabsf(y_hist[i]) > r.y_late) r.y_late = fabsf(y_hist[i]);
    }
    return r;
}

sim_result_t sim_straight(const plant_t *p, float mm, float speed, float accel, float kp, float kd){
    return run(p, mm, speed, accel, 0.0f, 0.0f, 1.0f, kp, kd);
}

sim_result_t sim_turn(const plant_t *p, float deg, float speed, float accel){
    return run(p, 0.0f, 0.0f, 1.0f, deg, speed, accel, 0.0f, 0.0f);
}

// The path's cells (start cell centre at the origin, +y north): their centres and, as entered [0] and as left [1],
// the heading (0-3 = NESW) and the walls to its left and right: the plant's, but a curve's inner side is open on the
// way in (its exit) and on the way out (its entry), its outer side there a wall.
typedef struct { int x, y; uint8_t heading[2], left[2], right[2]; } path_cell_t;

static uint8_t path_cells(const plant_t *p, const run_path_t *path, path_cell_t *out){
    static const int DX[4] = {0, 1, 0, -1}, DY[4] = {1, 0, -1, 0};
    int x = 0, y = 0, h = 0;
    const uint8_t l0 = p->walls_l & 1u, r0 = p->walls_r & 1u;
    out[0] = (path_cell_t){0, 0, {0, 0}, {l0, l0}, {r0, r0}};
    for(uint8_t i = 0; i < path->cells; i++){
        x += DX[h];
        y += DY[h];
        const int8_t turn = path->turn ? path->turn[i] : 0;
        const unsigned c = i + 1u;
        const uint8_t left = c > 31 || (p->walls_l >> c & 1u), right = c > 31 || (p->walls_r >> c & 1u);
        const uint8_t in = (uint8_t)h;
        h = (h + turn + 4) % 4;
        out[c] = (path_cell_t){x, y, {in, (uint8_t)h}, {(uint8_t)(left && turn >= 0), (uint8_t)(turn ? turn > 0 : left)},
                               {(uint8_t)(right && turn <= 0), (uint8_t)(turn ? turn < 0 : right)}};
    }
    return (uint8_t)(path->cells + 1);
}

// The front pair's mean reading `along` mm past the centre of cell at_cell / 2 (& 1: past the half of its curve): the wall
// ahead where the path next curves, if it has one. Past 150 mm they read short, then saturate (131 recordings).
static float front_pair(const plant_t *p, const path_cell_t *cells, uint8_t n_cells, int at_cell, float along){
    int j = at_cell / 2;
    float mm = (float)FRONT_WALL_REF_MM - along;
    if(at_cell & 1 || cells[j].heading[0] == cells[j].heading[1]){
        do{
            j++;
            mm += CELL_MM;
        } while(j < n_cells && cells[j].heading[0] == cells[j].heading[1]);
    }
    if(j >= n_cells || j > 31 || !(p->walls_ahead >> j & 1u)) return 262.0f;
    if(mm > 150.0f) mm = fminf(150.0f + (mm - 150.0f) / 1.35f, 262.0f);
    return mm + gauss(FRONT_NOISE_MM);
}

static path_result_t path_run(const plant_t *p, const run_path_t *path, const curve_t *curve, float v_straight,
                              float v_curve, float accel, float brake, const steer_config_t *sk){
    const float dt = CONTROL_DT_S;
    const control_config_t k = firmware_control();
    const double rad = 3.14159265358979 / 180.0;
    path_run_t pr;
    profile_t fwd, rot;
    control_t c;
    motor_t ml, mr;
    path_result_t r;
    memset(&r, 0, sizeof(r));
    profile_reset(&fwd);
    profile_reset(&rot);
    control_reset(&c);
    motor_init(&ml, p->gain_l / MOTOR_KV_L, p);
    motor_init(&mr, p->gain_r / MOTOR_KV_R, p);
    if(!path_start(&pr, path, curve, CELL_MM, v_straight, v_curve, accel, brake)) return r;
    float xl = 0.0f, xr = 0.0f;
    int32_t cl = 0, cr = 0;
    double x = -(double)p->y0, y = p->ahead0, yaw = p->yaw0;    // true pose: mm, deg (> 0 right of the start heading)
    // Walls along the straights and the centring, as motion.c runs it (sk != NULL).
    static path_cell_t cells[PATH_MAX_CELLS + 1];
    const uint8_t n_cells = sk ? path_cells(p, path, cells) : 0;
    enum { HIST = 64 };
    static float lat_hist[HIST], yaw_hist[HIST], along_hist[HIST], trail[HIST];
    static int16_t cell_hist[HIST];                 // cell * 2 + 1 past the half of its curve, -1 off the path
    steer_t st = {0};
    steer_reset(&st);
    uint8_t blind = 0;
    float held_l = FAR_MM, held_r = FAR_MM, held_front = FAR_MM, front_long = 0.0f;
    rng = p->seed;
    // The path as planned, one point per step (<= 1 mm apart), with its distance: the reference's own moves (path_carry()).
    enum { STEPS = 30000 };
    static double path_x[STEPS], path_y[STEPS];
    static float path_s[STEPS];
    uint32_t points = 0;
    double rx = 0.0, ry = 0.0, ref_yaw = 0.0;       // its point and real heading
    for(path_run_t plan = pr; !plan.done && points < STEPS;){
        const float ref_before = rot.pos, ref_angle = plan.curve.angle;     // each curve asks for its own encoder angle
        path_step(&plan, &fwd, &rot, dt);
        const double ref_turn = (rot.pos - ref_before) * 90.0 / ref_angle, ref_mid = (ref_yaw + 0.5 * ref_turn) * rad;
        ref_yaw += ref_turn;
        rx += fwd.delta * sin(ref_mid);
        ry += fwd.delta * cos(ref_mid);
        path_x[points] = rx;
        path_y[points] = ry;
        path_s[points++] = plan.s;
    }
    profile_reset(&fwd);
    profile_reset(&rot);
    double travelled = 0.0;
    uint32_t done_at = 0, from = 0;
    for(uint32_t t = 1; t < STEPS; t++){
        pr.lag = c.fwd_error;
        path_step(&pr, &fwd, &rot, dt);
        const int32_t nl = (int32_t)floorf(xl * WHEEL_TICKS_PER_MM), nr = (int32_t)floorf(xr * WHEEL_TICKS_PER_MM);
        const int32_t dl = nl - cl, dr = nr - cr;
        cl = nl;
        cr = nr;
        float heading = 0.0f;
        if(sk){
            // Where the robot is: its cell on the path, offset (left), yaw and position against that cell's corridor.
            const int cx = (int)lround(x / CELL_MM), cy = (int)lround(y / CELL_MM);
            int cell = -1;
            for(uint8_t i = 0; i < n_cells; i++) if(cells[i].x == cx && cells[i].y == cy) cell = i;
            // The corridor it is in: the cell's entry one, or past half its curve the exit one.
            const int curving = cell >= 0 && cells[cell].heading[0] != cells[cell].heading[1];
            const int out = curving && fabs(remainder(yaw - 90.0 * cells[cell].heading[1], 360.0)) < 45.0;
            const int h = cell < 0 ? -1 : cells[cell].heading[out];
            const double ox = x - cx * CELL_MM, oy = y - cy * CELL_MM;
            const double lat = h == 0 ? -ox : h == 1 ? oy : h == 2 ? ox : -oy;
            const double along = h == 0 ? oy : h == 1 ? ox : h == 2 ? -oy : -ox;
            const uint32_t now = t % HIST, then = (t + HIST - (uint32_t)p->ir_delay_ms) % HIST;
            lat_hist[now] = (float)lat;
            yaw_hist[now] = (float)remainder(yaw - 90.0 * (h < 0 ? 0 : h), 360.0);
            along_hist[now] = (float)along;
            cell_hist[now] = (int16_t)(h < 0 ? -1 : 2 * cell + out);
            trail[now] = fwd.pos - c.fwd_error;
            if(t % (uint32_t)p->ir_period_ms == 1u){
                const int at_cell = t > (uint32_t)p->ir_delay_ms ? cell_hist[then] : -1;
                if(at_cell >= 0){
                    // The beams reach the cells behind and ahead on this corridor: bits 0-2. Behind a curve's exit and
                    // ahead of its entry the corridor ends: walls.
                    const int j = at_cell / 2, past = at_cell & 1;
                    const int curve_cell = cells[j].heading[0] != cells[j].heading[1];
                    const int behind = !past && j > 0, ahead = (past || !curve_cell) && j + 1 < n_cells;
                    const uint32_t wl = ~7u | (uint32_t)(!behind || cells[j - 1].left[1]) | (uint32_t)cells[j].left[past] << 1
                                      | (uint32_t)(!ahead || cells[j + 1].left[0]) << 2;
                    const uint32_t wr = ~7u | (uint32_t)(!behind || cells[j - 1].right[1]) | (uint32_t)cells[j].right[past] << 1
                                      | (uint32_t)(!ahead || cells[j + 1].right[0]) << 2;
                    const float xs = along_hist[then] + CELL_MM;
                    held_r = quantize(side_beam(p, 1, xs, lat_hist[then], yaw_hist[then], wr, NULL), p->ir_step_mm);
                    held_l = quantize(side_beam(p, -1, xs, lat_hist[then], yaw_hist[then], wl, NULL), p->ir_step_mm);
                }
                else held_l = held_r = FAR_MM;
            }
            if(p->walls_ahead && t % 16u == 9u){
                const uint32_t back = (t + HIST - FRONT_DELAY_MS) % HIST;
                const int at_cell = t > FRONT_DELAY_MS ? cell_hist[back] : -1;
                held_front = at_cell < 0 ? 262.0f : front_pair(p, cells, n_cells, at_cell, along_hist[back]);
            }
            const float at = trail[now];
            const float fwd_at_ir = t > IR_DELAY_MS ? trail[(t + HIST - IR_DELAY_MS) % HIST] : 0.0f;
            const path_steer_t how = path_steer(&pr, at, fwd_at_ir);
            if(how.hold){
                if(!blind){
                    path_carry(&pr, st.error);
                    steer_keep(&st, sk, (float)pr.dir * pr.late);
                }
                blind = 1;
                heading = steer_hold(&st, sk, dt);
            }
            else{
                if(blind){
                    steer_restart(&st);
                    blind = 0;
                }
                steer_config_t now_k = *sk;
                if(how.align) now_k.kp = 0.0f;
                const float lit = 0.5f * st.light / LIGHT_PER_MM;   // what each side reads farther with the light learnt taken off
                heading = steer_step(&st, &now_k, held_l + lit, held_r + lit, dt, fwd.delta, how.gain);
                if(pr.by_front && st.seen){
                    if(fabsf(st.first) < sk->error_max_mm)
                        front_long += FRONT_LEARN * (float)pr.by_front * (st.first - st.expected);
                    pr.by_front = 0;
                }
            }
            if(p->walls_ahead) path_front(&pr, fwd_at_ir, held_front + p->front_long, FRONT_WALL_REF_MM + front_long, CURVE_FRONT_MAX_MM);
        }
        control_step(&c, &k, &fwd, &rot, heading, dl, dr, dt);
        if(abs(c.pwm_l) > r.pwm_max) r.pwm_max = abs(c.pwm_l);
        if(abs(c.pwm_r) > r.pwm_max) r.pwm_max = abs(c.pwm_r);
        wheels_step(&ml, &mr, c.pwm_l, c.pwm_r, p->yaw_friction, p->yaw_stiction, dt);
        xl += ml.v * dt;
        xr += mr.v * dt;
        const double v = 0.5 * (ml.v + mr.v);
        // Turning while moving the wheels slip sideways: it turns less than the encoders say (~ v^2).
        const double vr = v / (double)CURVE_SLIP_VREF_MM_S;
        const double w = 0.5 * (ml.v - mr.v) / k.mm_per_deg * 90.0 / (90.0 + (double)p->curve_slip * vr * vr);
        const double mid = (yaw + 0.5 * w * dt) * rad;
        x += v * sin(mid) * dt;
        y += v * cos(mid) * dt;
        yaw += w * dt;
        travelled += v * dt;
        if(pr.curves && pr.next >= pr.path.cells && r.x_exit == 0.0f && r.y_exit == 0.0f){
            r.x_exit = (float)x;
            r.y_exit = (float)y;
        }
        // Distance to the path near the robot (behind on it is not off it).
        double nearest = 1e9;
        while(from + 1u < points && path_s[from] < travelled - 60.0) from++;
        for(uint32_t i = from; i < points && path_s[i] < travelled + 60.0; i++){
            nearest = fmin(nearest, hypot(x - path_x[i], y - path_y[i]));
        }
        if(nearest < 1e9 && nearest > r.cross_err_max) r.cross_err_max = (float)nearest;
        if(!r.stall_ms && c.fwd_error > FWD_ERROR_MAX_MM) r.stall_ms = t;
        if(fabsf(c.fwd_error) > r.fwd_err_max) r.fwd_err_max = fabsf(c.fwd_error);
        if(fabsf(c.rot_error) > r.rot_err_max) r.rot_err_max = fabsf(c.rot_error);
        if(!fwd.active){        // as guard_settled() in motion.c
            if(!done_at) done_at = t;
            const uint8_t still = fabsf(ml.v) < 1.0f && fabsf(mr.v) < 1.0f;
            if((fabsf(c.fwd_error) < SETTLE_MM && fabsf(c.rot_error) < SETTLE_DEG && still)
               || t - done_at >= SETTLE_MAX_MS){
                r.ms = t;
                break;
            }
        }
    }
    r.scale_min = pr.scale_min;
    r.end_err = (float)hypot(x - rx, y - ry);
    r.x_end = (float)x;
    r.y_end = (float)y;
    r.heading_err = (float)(yaw - ref_yaw);
    return r;
}

path_result_t sim_path(const plant_t *p, const run_path_t *path, const curve_t *curve, float v_straight,
                       float v_curve, float accel){
    return path_run(p, path, curve, v_straight, v_curve, fminf(accel, RACE_ACCEL_MM_S2), accel, NULL);
}

path_result_t sim_path_walls(const plant_t *p, const run_path_t *path, const curve_t *curve, float v_straight,
                             float v_curve, float accel, float kp, float kd){
    const steer_config_t sk = {
        .kp = kp, .kd = kd, .track_mm = SIDE_WALL_TRACK_MM, .center_l_mm = LANE_WIDTH_MM / 2.0f,
        .center_r_mm = LANE_WIDTH_MM / 2.0f, .error_max_mm = STEER_ERROR_MAX_MM, .jump_mm = STEER_JUMP_MM,
        .hold_mm = STEER_HOLD_MM, .average_steps = STEER_AVERAGE_MS,
        .keep_deg = STEER_CURVE_KEEP_DEG, .drift_deg = STEER_DRIFT_DEG, .noise_mm = STEER_NOISE_MM,
        .exit_mm = STEER_EXIT_MM, .exit_lever_mm = 0.5f * CELL_MM + SIDE_LEVER_MM,
        .light_mm = LIGHT_MEAN_MM, .light_per_mm = LIGHT_PER_MM,
        .post_mm = STEER_POST_MM, .post_near_mm = STEER_POST_NEAR_MM,
    };
    return path_run(p, path, curve, v_straight, v_curve, fminf(accel, RACE_ACCEL_MM_S2), accel, &sk);
}
