#ifndef CONTROL_SIM_H
#define CONTROL_SIM_H

#include <stdint.h>
#include "path.h"

// The firmware's speed control driving a simulated robot in a corridor (motors, encoders, angled side IR).

typedef struct {
    float gain_l, gain_r;       // real mm/s per PWM relative to the model (1 = as MOTOR_KV_*)
    float tau;                  // real motor time constant, s
    float friction, stiction;   // PWM lost to friction moving / needed to start (each wheel)
    float yaw_friction;         // PWM the chassis (skids) takes from a change of heading...
    float yaw_stiction;         // ...and needs to start turning at all (measured: heading stuck up to ~50-80)
    int dead_ms;                // delay between the PWM and the motor
    float ir_noise;             // side IR noise, mm (standard deviation)
    int ir_delay_ms;            // side IR delay (the robot's Sharp-type sensors: ~50 ms)...
    int ir_period_ms;           // ...a new value this often...
    float ir_step_mm;           // ...in steps of about this much
    float y0;                   // start: mm left of the centre line
    float yaw0;                 // start: deg to the right of the corridor
    float ahead0;               // start: mm ahead of the cell's centre (paths)
    float wall_error_mm;        // each wall of each cell off by up to this much (a real maze: ~3, up to 7)
    float curve_slip;           // deg a 90 deg curve at CURVE_SLIP_VREF_MM_S turns less than the encoders say (~v^2)
    float side_lever_mm;        // side readings' shift per radian of yaw (sensors at the nose, angled beams)
    uint32_t walls_l, walls_r;  // bit i: a wall on that side of the i-th cell (0: the start); a curve's inner side is open
    uint32_t walls_ahead;       // bit i: a wall ahead in the i-th cell, if the path curves there (0: none)
    float front_long;           // mm the front pair reads long (light on it: short, < 0)
    uint32_t seed;
} plant_t;

#define SIM_SAMPLES 7

typedef struct {
    float travelled;            // true distance, mm
    float turned;               // true rotation, deg
    float y_end;                // mm left of the centre at the end
    float y_late;               // largest |y| over the second half of the move
    float y_max;                // largest |y| over the whole move (48: touching a wall)
    float yaw_max;              // largest |yaw| over the whole move, deg
    float yaw_end;              // deg to the right of the corridor at the end
    float fwd_err_max, rot_err_max;
    float rot_error_end;        // deg the rotation loop stopped short of its reference
    int crossings;              // sign changes of y (weaving)
    float y_at[SIM_SAMPLES];    // y (mm) and yaw (deg) after 90, 180, 270... mm (from a cell
    float yaw_at[SIM_SAMPLES];  // centre: the posts and the next cells' centres)
    int pwm_max;                // largest |PWM| asked
    uint32_t ms;                // until the move settled
} sim_result_t;

// A whole path without walls (no centring): how closely the wheels follow the curves; start cell centre at the origin.
typedef struct {
    float end_err;              // mm from where the robot stops to the end of the path as planned
    float heading_err;          // deg, true heading at the end minus the path's
    float x_end, y_end;         // mm, where the robot stops (+y the start heading, +x to its right)
    float x_exit, y_exit;       // mm, where it was when the reference left the last curve
    float cross_err_max;        // mm, largest distance from the robot to the path as planned (not to where the reference is)
    float fwd_err_max, rot_err_max;
    int pwm_max;
    uint32_t ms;                // until it settled
    float scale_min;            // lowest time scale of the reference (1: it never waited for the robot)
    uint32_t stall_ms;          // when the robot fell FWD_ERROR_MAX_MM behind (MOVE_STALLED), 0 if never
} path_result_t;


plant_t plant_nominal(void);
sim_result_t sim_straight(const plant_t *p, float mm, float speed, float accel, float kp, float kd);
sim_result_t sim_turn(const plant_t *p, float deg, float speed, float accel);
// `accel` as the robot's ACCEL: a race brakes at it and speeds up at RACE_ACCEL_MM_S2 at most.
path_result_t sim_path(const plant_t *p, const run_path_t *path, const curve_t *curve, float v_straight,
                       float v_curve, float accel);
// The same between walls, the centring and the curves' start by the wall ahead as motion.c runs them.
path_result_t sim_path_walls(const plant_t *p, const run_path_t *path, const curve_t *curve, float v_straight,
                             float v_curve, float accel, float kp, float kd);

#endif // CONTROL_SIM_H
