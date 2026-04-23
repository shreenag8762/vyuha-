#pragma once

#include <stdint.h>

typedef enum {
    STATE_IDLE = 0,
    STATE_ARMED,
    STATE_TAKEOFF,
    STATE_HOVER,
    STATE_LAND,
    STATE_ESTOP,
} flight_state_t;

typedef enum {
    CMD_NONE = 0,
    CMD_ARM,
    CMD_TAKEOFF,
    CMD_HOVER,
    CMD_LAND,
    CMD_ESTOP,
    CMD_SET_SETPOINT,
} fsm_cmd_t;

typedef struct {
    float    roll_deg;
    float    pitch_deg;
    float    yaw_rate_dps;
    uint16_t throttle;
    uint32_t duration_ms;
} flight_setpoint_t;

void              fsm_init(void);
void              fsm_send_cmd(fsm_cmd_t cmd, const flight_setpoint_t *sp);
flight_state_t    fsm_get_state(void);
flight_setpoint_t fsm_get_setpoint(void);
void              fsm_tick(void);
const char       *fsm_state_name(flight_state_t s);
