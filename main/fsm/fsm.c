#include "fsm.h"
#include "motors/motors.h"
#include "imu/imu.h"
#include "vyuha_config.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static const char *TAG = "FSM";

static volatile flight_state_t s_state    = STATE_IDLE;
static flight_setpoint_t       s_sp       = {0};
static QueueHandle_t           s_q;

typedef struct { fsm_cmd_t cmd; flight_setpoint_t sp; } msg_t;

void fsm_init(void)
{
    s_q     = xQueueCreate(8, sizeof(msg_t));
    s_state = STATE_IDLE;
    ESP_LOGI(TAG, "FSM init — IDLE");
}

void fsm_send_cmd(fsm_cmd_t cmd, const flight_setpoint_t *sp)
{
    // ESTOP is immediate — bypass queue
    if (cmd == CMD_ESTOP) {
        s_state = STATE_ESTOP;
        motors_disarm();
        ESP_LOGW(TAG, "ESTOP — motors killed");
        return;
    }
    msg_t m = { .cmd = cmd, .sp = {0} };
    if (sp) m.sp = *sp;
    xQueueSend(s_q, &m, 0);
}

void fsm_tick(void)
{
    msg_t m;
    while (xQueueReceive(s_q, &m, 0) == pdTRUE) {
        switch (s_state) {

        case STATE_IDLE:
            if (m.cmd == CMD_ARM) {
                imu_reset_angles();
                motors_arm();
                s_state = STATE_ARMED;
                ESP_LOGI(TAG, "IDLE → ARMED");
            }
            break;

        case STATE_ARMED:
            if (m.cmd == CMD_SET_SETPOINT) {
                s_sp = m.sp;
            } else if (m.cmd == CMD_TAKEOFF) {
                s_sp.throttle = 400;
                s_sp.roll_deg = s_sp.pitch_deg = s_sp.yaw_rate_dps = 0;
                s_state = STATE_TAKEOFF;
                ESP_LOGI(TAG, "ARMED → TAKEOFF");
            } else if (m.cmd == CMD_LAND) {
                motors_disarm();
                s_state = STATE_IDLE;
            }
            break;

        case STATE_TAKEOFF:
            if (m.cmd == CMD_HOVER || m.cmd == CMD_SET_SETPOINT) {
                s_sp = m.sp;
                s_state = STATE_HOVER;
                ESP_LOGI(TAG, "TAKEOFF → HOVER");
            } else if (m.cmd == CMD_LAND) {
                s_state = STATE_LAND;
            }
            break;

        case STATE_HOVER:
            if (m.cmd == CMD_SET_SETPOINT) {
                s_sp = m.sp;
            } else if (m.cmd == CMD_LAND) {
                s_state = STATE_LAND;
                ESP_LOGI(TAG, "HOVER → LAND");
            }
            break;

        case STATE_LAND:
            // Ramp-down handled in pid_task
            break;

        case STATE_ESTOP:
            if (m.cmd == CMD_ARM) {
                s_state = STATE_IDLE;
                ESP_LOGI(TAG, "ESTOP → IDLE");
            }
            break;

        default: break;
        }
    }
}

flight_state_t    fsm_get_state(void)    { return s_state; }
flight_setpoint_t fsm_get_setpoint(void) { return s_sp; }

const char *fsm_state_name(flight_state_t s)
{
    switch (s) {
    case STATE_IDLE:    return "IDLE";
    case STATE_ARMED:   return "ARMED";
    case STATE_TAKEOFF: return "TAKEOFF";
    case STATE_HOVER:   return "HOVER";
    case STATE_LAND:    return "LAND";
    case STATE_ESTOP:   return "ESTOP";
    default:            return "UNKNOWN";
    }
}
