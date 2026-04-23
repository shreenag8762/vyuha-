#include "pid.h"
#include "vyuha_config.h"
#include <string.h>

static inline float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

void pid_init(flight_vpid_t *f)
{
    memset(f, 0, sizeof(flight_vpid_t));

    // Roll outer (angle → rate setpoint)
    f->roll.outer.kp             = PID_ANGLE_ROLL_KP;
    f->roll.outer.ki             = PID_ANGLE_ROLL_KI;
    f->roll.outer.kd             = PID_ANGLE_ROLL_KD;
    f->roll.outer.integral_limit = PID_INTEGRAL_LIMIT;
    f->roll.outer.output_limit   = PID_RATE_SP_LIMIT;

    // Roll inner (rate → duty delta)
    f->roll.inner.kp             = PID_RATE_ROLL_KP;
    f->roll.inner.ki             = PID_RATE_ROLL_KI;
    f->roll.inner.kd             = PID_RATE_ROLL_KD;
    f->roll.inner.integral_limit = PID_INTEGRAL_LIMIT;
    f->roll.inner.output_limit   = PID_OUTPUT_LIMIT;

    // Pitch outer
    f->pitch.outer.kp             = PID_ANGLE_PITCH_KP;
    f->pitch.outer.ki             = PID_ANGLE_PITCH_KI;
    f->pitch.outer.kd             = PID_ANGLE_PITCH_KD;
    f->pitch.outer.integral_limit = PID_INTEGRAL_LIMIT;
    f->pitch.outer.output_limit   = PID_RATE_SP_LIMIT;

    // Pitch inner
    f->pitch.inner.kp             = PID_RATE_PITCH_KP;
    f->pitch.inner.ki             = PID_RATE_PITCH_KI;
    f->pitch.inner.kd             = PID_RATE_PITCH_KD;
    f->pitch.inner.integral_limit = PID_INTEGRAL_LIMIT;
    f->pitch.inner.output_limit   = PID_OUTPUT_LIMIT;

    // Yaw (rate only)
    f->yaw.kp             = PID_RATE_YAW_KP;
    f->yaw.ki             = PID_RATE_YAW_KI;
    f->yaw.kd             = PID_RATE_YAW_KD;
    f->yaw.integral_limit = PID_INTEGRAL_LIMIT;
    f->yaw.output_limit   = PID_OUTPUT_LIMIT;
}

static float compute(vpid_t *p, float sp, float meas, float dt)
{
    float err    = sp - meas;
    float p_term = p->kp * err;

    // Anti-windup clamped integral
    p->integral = clampf(p->integral + err * dt,
                          -p->integral_limit, p->integral_limit);
    float i_term = p->ki * p->integral;

    // Derivative on measurement — avoids D-kick on setpoint change
    float d_term = 0.0f;
    if (dt > 0.0f)
        d_term = -p->kd * (meas - p->prev_measurement) / dt;
    p->prev_measurement = meas;

    return clampf(p_term + i_term + d_term, -p->output_limit, p->output_limit);
}

float pid_update_outer(vpid_t *p, float sp, float meas, float dt)
{
    return compute(p, sp, meas, dt);
}

float pid_update_inner(vpid_t *p, float sp, float meas, float dt)
{
    return compute(p, sp, meas, dt);
}

void pid_reset(vpid_t *p)
{
    p->integral         = 0.0f;
    p->prev_measurement = 0.0f;
}

void pid_reset_all(flight_vpid_t *f)
{
    pid_reset(&f->roll.outer);
    pid_reset(&f->roll.inner);
    pid_reset(&f->pitch.outer);
    pid_reset(&f->pitch.inner);
    pid_reset(&f->yaw);
}
