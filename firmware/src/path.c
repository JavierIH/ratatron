#include "path.h"
#include <math.h>
#include "robot_config.h"

#define HALF_PI         1.57079633f
#define PATH_NONE       1.0e9f      // curve_start when no curve is left
#define PATH_DONE_EPS   0.01f       // closer than this to the end = arrived
#define FOOTPRINT_STEPS 64          // Simpson intervals for the footprint (even)

// ---- Curve shape ------------------------------------------------------------------------

// sin and cos on [0, pi/2] by their series (error < 1e-6): libm's would add 4 KB.
static void sin_cos(float x, float *s, float *c){
    const float x2 = x * x;
    *s = x * (1.0f - x2 * (1.0f / 6.0f) * (1.0f - x2 * (1.0f / 20.0f) * (1.0f - x2 * (1.0f / 42.0f)
         * (1.0f - x2 * (1.0f / 72.0f) * (1.0f - x2 * (1.0f / 110.0f))))));
    *c = 1.0f - x2 * 0.5f * (1.0f - x2 * (1.0f / 12.0f) * (1.0f - x2 * (1.0f / 30.0f)
         * (1.0f - x2 * (1.0f / 56.0f) * (1.0f - x2 * (1.0f / 90.0f)))));
}

float curve_progress(const curve_t *c, float u){
    if(u <= 0.0f) return 0.0f;
    if(u >= c->length) return 1.0f;
    float heading;      // rad
    if(u < c->ramp){
        heading = 0.5f * c->k_ramp * u * u;
    }
    else if(u < c->length - c->ramp){
        heading = c->k * (u - 0.5f * c->ramp);
    }
    else{
        const float left = c->length - u;
        heading = HALF_PI - 0.5f * c->k_ramp * left * left;
    }
    return heading * (1.0f / HALF_PI);
}

// d(progress)/du, 1/mm: the curvature, over the quarter turn.
static float curve_rate(const curve_t *c, float u){
    if(u <= 0.0f || u >= c->length) return 0.0f;
    float curvature;
    if(u < c->ramp) curvature = c->k_ramp * u;
    else if(u < c->length - c->ramp) curvature = c->k;
    else curvature = c->k_ramp * (c->length - u);
    return curvature * (1.0f / HALF_PI);
}

uint8_t curve_setup(curve_t *c, float radius, float ramp, float angle, float cell_mm){
    if(radius < 10.0f || ramp < 1.0f || ramp > radius * HALF_PI || angle < 45.0f || angle > 135.0f) return 0;
    c->radius = radius;
    c->ramp = ramp;
    c->angle = angle;
    c->slip_k = c->pre_k = c->pre_v0 = c->chain_v = 0.0f;
    c->chain_min = 0;
    c->k = 1.0f / radius;
    c->k_ramp = c->k / ramp;
    // Each clothoid turns ramp / (2 radius): the arc makes up the rest.
    c->length = radius * HALF_PI + ramp;
    // How far the curve goes along the entry direction and sideways (equal: symmetric), integrating the heading.
    const float h = c->length / FOOTPRINT_STEPS;
    float along = 0.0f, across = 0.0f;
    for(uint8_t i = 0; i <= FOOTPRINT_STEPS; i++){
        float sin_h, cos_h;
        sin_cos(curve_progress(c, (float)i * h) * HALF_PI, &sin_h, &cos_h);
        const float w = (i == 0 || i == FOOTPRINT_STEPS) ? 1.0f : (i & 1u) ? 4.0f : 2.0f;
        along += w * cos_h;
        across += w * sin_h;
    }
    along *= h / 3.0f;
    across *= h / 3.0f;
    c->footprint = 0.5f * (along + across);
    c->pre = 0.5f * cell_mm - along;
    c->post = 0.5f * cell_mm - across;
    // Curves in consecutive cells must not overlap, with room to settle on the centre line around one.
    return c->pre + c->post >= 0.0f && c->pre >= -0.25f * cell_mm && c->post >= -0.25f * cell_mm;
}

// ---- Path following ------------------------------------------------------------------------

static int8_t turn_at(const run_path_t *p, uint8_t i){
    return p->turn ? p->turn[i] : 0;
}

// The speed of the curve in cell i: the route's, or chain_v in a chain of chain_min curves or more in consecutive
// cells (no straight between them to centre on: each curve's sideways slip adds up).
static float curve_speed(const path_run_t *r, uint8_t i){
    const run_path_t *p = &r->path;
    if(!r->shape.chain_min || r->shape.chain_v <= 0.0f) return r->v_route_curve;
    uint8_t a = i, b = i;
    while(a > 0 && turn_at(p, (uint8_t)(a - 1u))) a--;
    while(b + 1u < p->cells && turn_at(p, (uint8_t)(b + 1u))) b++;
    const uint8_t chain = (uint8_t)(b - a + 1u);
    return chain >= r->shape.chain_min ? fminf(r->v_route_curve, r->shape.chain_v) : r->v_route_curve;
}

// The curve as taken at speed v: faster curves turn less for the same encoder angle and slip outwards (a later
// start makes up for it).
static void set_curve(path_run_t *r, float v){
    const curve_t *c = &r->shape;
    r->v_curve = v;
    r->curve.angle = c->angle + c->slip_k * v * v;
    r->curve.pre = fmaxf(c->pre + c->pre_k * fmaxf(v * v - c->pre_v0 * c->pre_v0, 0.0f),
                         fmaxf(-c->post, -0.25f * r->cell_mm));
}

// Scans from the straight's first cell for the next curve.
static void find_next(path_run_t *r){
    const run_path_t *p = &r->path;
    float edge = r->first_edge;
    uint8_t i = r->first;
    while(i < p->cells && turn_at(p, i) == 0){
        edge += r->cell_mm;
        i++;
    }
    r->next = i;
    r->dir = i < p->cells ? turn_at(p, i) : 0;
    if(i < p->cells) set_curve(r, curve_speed(r, i));
    r->curve_start = i < p->cells ? edge + r->curve.pre : PATH_NONE;
}

// `next` limited to still reach `rem` at `final` (checked without the square root while far: ~10 us in soft float).
static float brake_cap(float next, float v0, float rem, float final, float rate, float dt){
    const float a_dt = rate * dt;
    if(next * (next + a_dt) <= final * final + 2.0f * rate * (rem - 0.5f * v0 * dt)) return next;
    return fminf(next, profile_brake_speed(v0, rem, final, rate, dt));
}

uint8_t path_start(path_run_t *r, const run_path_t *path, const curve_t *curve, float cell_mm,
                   float v_straight, float v_curve, float accel, float brake){
    if(!path->cells || turn_at(path, (uint8_t)(path->cells - 1u)) != 0) return 0;
    // After the last curve the path ends at the next cell centre: the curve speed must leave room to brake.
    const float room = curve->post + 0.5f * cell_mm;
    const float vc = fminf(fminf(v_curve, v_straight), control_sqrt(2.0f * brake * room));
    r->path = *path;
    r->shape = *curve;
    r->curve = *curve;
    r->cell_mm = cell_mm;
    r->v_route_curve = vc;
    float length = cell_mm;     // half of the start cell and half of the last one
    for(uint8_t i = 0; i + 1u < path->cells; i++){
        const int8_t turn = turn_at(path, i);
        if(turn < -1 || turn > 1) return 0;
        if(turn) set_curve(r, curve_speed(r, i));
        length += turn ? r->curve.pre + curve->length + curve->post : cell_mm;
    }
    r->accel = accel;
    r->brake = brake;
    r->v_straight = v_straight;
    set_curve(r, vc);
    r->length = r->stop_at = length;
    r->s = r->v = 0.0f;
    r->heading = r->base = 0.0f;
    r->first = 0;
    r->first_edge = 0.5f * cell_mm;
    r->last_curve_end = 0.0f;
    r->carry = r->late = 0.0f;
    r->front_n = 0;
    r->curves = 0;
    r->hold = 0;
    r->done = 0;
    r->lag = r->w = 0.0f;
    r->scale = r->scale_min = 1.0f;
    find_next(r);
    return 1;
}

// 1 while the robot keeps up, down to PATH_SCALE_MIN as it lags (never 0: a blocked robot must fall behind).
static float time_scale(float lag){
    const float x = (lag - PATH_LAG_FREE_MM) * (1.0f / PATH_LAG_SPAN_MM);
    return x <= 0.0f ? 1.0f : fmaxf(1.0f - x, PATH_SCALE_MIN);
}

void path_step(path_run_t *r, profile_t *fwd, profile_t *rot, float dt_real){
    const float s0 = r->s, v0 = r->v, h0 = r->heading;
    // The reference's own time runs slower while the robot lags.
    const float scale = time_scale(r->lag);
    const float dt = scale * dt_real;
    r->scale = scale;
    if(scale < r->scale_min) r->scale_min = scale;
    if(!r->done){
        const float b_dt = r->brake * dt;
        // Speed limit here, braking in time for the next curve and the end.
        const float cap = r->hold ? 0.0f : r->s >= r->curve_start ? r->v_curve : r->v_straight;
        float next = v0 < cap ? fminf(v0 + r->accel * dt, cap) : fmaxf(v0 - b_dt, cap);
        if(r->s < r->curve_start) next = brake_cap(next, v0, r->curve_start - r->s, r->v_curve, r->brake, dt);
        const float rem = r->stop_at - r->s;
        next = brake_cap(next, v0, rem, 0.0f, r->brake, dt);
        // The end moved closer (a wall): brake up to twice as hard; never reverse.
        next = fmaxf(next, fmaxf(v0 - 2.0f * b_dt, 0.0f));
        const float step = 0.5f * (v0 + next) * dt;
        if(rem <= PATH_DONE_EPS || step >= rem){
            r->s = r->stop_at;
            r->v = 0.0f;
            r->done = 1;
        }
        else{
            r->s += step;
            r->v = next;
        }
        // Past the end of a curve: the next straight starts at its cell's exit edge.
        while(r->next < r->path.cells && r->s >= r->curve_start + r->curve.length){
            r->base += (float)r->dir * r->curve.angle;
            r->last_curve_end = r->curve_start + r->curve.length;
            r->first_edge = r->last_curve_end + r->curve.post;
            r->first = (uint8_t)(r->next + 1u);
            r->curves++;
            find_next(r);
            path_shift(r, r->carry);
            r->carry = 0.0f;
            r->front_n = 0;
        }
        r->heading = r->base;
        if(r->s > r->curve_start){
            r->heading += (float)r->dir * r->curve.angle * curve_progress(&r->curve, r->s - r->curve_start);
        }
    }
    // What the loops see, in real time (the time scale's own change is not fed forward).
    fwd->pos = r->s;
    fwd->delta = r->s - s0;
    fwd->speed = scale * r->v;
    fwd->accel = scale * (r->v - v0) / dt_real;
    fwd->target = r->stop_at;
    fwd->top = r->v_straight;
    fwd->final = 0.0f;
    fwd->rate = r->brake;
    fwd->dir = 1;
    fwd->active = !r->done;
    // Angular speed = curvature times forward speed.
    const float rate = r->s > r->curve_start
                     ? (float)r->dir * r->curve.angle * curve_rate(&r->curve, r->s - r->curve_start) : 0.0f;
    const float w = rate * r->v;
    rot->pos = rot->target = r->heading;
    rot->delta = r->heading - h0;
    rot->speed = scale * w;
    rot->accel = scale * (w - r->w) / dt_real;
    r->w = w;
    rot->top = rot->final = 0.0f;
    rot->rate = 1.0f;
    rot->dir = 1;
    rot->active = 0;
}

uint8_t path_grow(path_run_t *r){
    run_path_t *p = &r->path;
    if(r->done || p->cells >= PATH_MAX_CELLS || r->stop_at != r->length) return 0;
    const uint8_t last = (uint8_t)(p->cells - 1u);
    const int8_t turn = turn_at(p, last);
    if(turn < -1 || turn > 1) return 0;
    const uint8_t curve_ahead = r->next < p->cells;
    if(turn && !curve_ahead){
        // The new curve starts `pre` into the last cell: too late once past it.
        const float entry = r->length - 0.5f * r->cell_mm;
        if(r->s > entry + r->curve.pre) return 0;
    }
    r->length += turn ? r->curve.pre + r->curve.length + r->curve.post : r->cell_mm;
    r->stop_at = r->length;
    p->cells++;
    if(!curve_ahead) find_next(r);
    return 1;
}

void path_shift(path_run_t *r, float mm){
    const float asked = mm;
    mm = fmaxf(mm, fmaxf(r->s, r->last_curve_end) - r->curve_start);
    r->late = mm - asked;
    r->first_edge += mm;
    r->curve_start += mm;
    r->length += mm;
    r->stop_at += mm;
}

void path_carry(path_run_t *r, float left){
    r->carry = (float)r->dir * left;
}

void path_front(path_run_t *r, float ir_at, float mm, float ref, float max_off){
    if(r->next >= r->path.cells || r->s >= r->curve_start || ir_at < r->last_curve_end - CURVE_FRONT_EDGE_MM
       || mm > FRONT_FAR_MAX_MM) return;
    const float ahead = mm + fmaxf(mm - FRONT_FAR_MM, 0.0f) * FRONT_FAR_GAIN - ref;     // to the centre of its cell
    const float off = ir_at + ahead - path_straight_end(r);
    if(fabsf(off) >= max_off) return;
    if(r->front_n < UINT16_MAX) r->front_n++;       // a PAUSE here reads on for minutes
    path_shift(r, off / (float)r->front_n);
}

path_steer_t path_steer(const path_run_t *r, float at, float ir_at){
    path_steer_t p;
    // A curve's first and last STEER_CURVE_EDGE_MM are a straight to the side IR.
    p.hold = !(r->s < r->curve_start + STEER_CURVE_EDGE_MM && ir_at >= r->last_curve_end - STEER_CURVE_EDGE_MM);
    // No fade before a curve in the next cell (a chain): the few mm between the two are all the centring gets.
    const uint8_t chained = r->curve_start < r->stop_at && r->curve_start - r->last_curve_end < 0.5f * r->cell_mm;
    const float remaining = chained ? STEER_FADE_MM : fminf(r->curve_start, r->stop_at) - at;
    p.gain = remaining < STEER_FADE_MM ? fmaxf(remaining, 0.0f) * (1.0f / STEER_FADE_MM) : 1.0f;
    // After the last curve, a straight shorter than a cell cannot finish a correction: the stop would leave it turned.
    p.align = r->curves > 0 && r->next >= r->path.cells && r->stop_at - r->last_curve_end < r->cell_mm;
    return p;
}

uint8_t path_on_straight(const path_run_t *r, float s){
    return s >= r->last_curve_end && s < r->curve_start;
}

float path_straight_end(const path_run_t *r){
    return r->next < r->path.cells ? r->curve_start - r->curve.pre + 0.5f * r->cell_mm : r->length;
}

uint8_t path_straight_centre(const path_run_t *r, float s, uint8_t nearest, uint8_t *entered, float *centre){
    // Cell centres on this straight: `first` up to the next curve (or the last cell), plus the start cell (-1).
    const int16_t last = r->next < r->path.cells ? (int16_t)r->next - 1 : (int16_t)r->path.cells - 1;
    const int16_t lo = r->first == 0 ? -1 : (int16_t)r->first;
    if(last < lo) return 0;
    const float x = (s - r->first_edge - 0.5f * r->cell_mm) / r->cell_mm + (nearest ? 0.5f : 0.0f);
    int16_t i = (int16_t)x;
    if((float)i > x) i--;       // floor
    i = (int16_t)(i + (int16_t)r->first);
    if(i > last) i = last;
    if(i < lo){
        if(!nearest) return 0;
        i = lo;
    }
    *entered = (uint8_t)(i + 1);
    *centre = r->first_edge + 0.5f * r->cell_mm + (float)(i - (int16_t)r->first) * r->cell_mm;
    return 1;
}
