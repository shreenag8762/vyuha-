#pragma once

#include <stdint.h>

typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_measurement;
    float integral_limit;
    float output_limit;
} vpid_t;

typedef struct {
    vpid_t outer;   // angle loop
    vpid_t inner;   // rate loop
} nested_vpid_t;

typedef struct {
    nested_vpid_t roll;
    nested_vpid_t pitch;
    vpid_t        yaw;   // rate only
} flight_vpid_t;

void  pid_init(flight_vpid_t *f);
float pid_update_outer(vpid_t *p, float setpoint, float measurement, float dt);
float pid_update_inner(vpid_t *p, float setpoint, float measurement, float dt);
void  pid_reset(vpid_t *p);
void  pid_reset_all(flight_vpid_t *f);
