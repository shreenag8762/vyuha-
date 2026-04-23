#include "vyuha_config.h"
#include "imu/imu.h"
#include "motors/motors.h"
#include "pid/pid.h"
#include "fsm/fsm.h"
#include "comms/comms.h"
#include "webserver/webserver.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MAIN";

// Shared — webserver.c reads g_imu via extern
imu_data_t     g_imu      = {0};
static flight_vpid_t g_pid = {0};
static float   g_throttle  = 0.0f;

// Update GS_MAC before using ESP-NOW (read from GS serial output)
// 0xFF broadcast is fine for webserver-only testing
static const uint8_t GS_MAC[6] __attribute__((unused)) = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

// ── IMU task — Core 1, 1kHz ─────────────────────────────────────
static void imu_task(void *arg)
{
    while (1) {
        imu_read(&g_imu);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ── PID task — Core 1, 1kHz ─────────────────────────────────────
static void pid_task(void *arg)
{
    uint32_t tick        = 0;
    float    rsp_roll    = 0.0f;  // rate setpoint from outer loop
    float    rsp_pitch   = 0.0f;

    while (1) {
        flight_state_t    state = fsm_get_state();
        flight_setpoint_t sp    = fsm_get_setpoint();

        if (state != STATE_IDLE && state != STATE_ESTOP) {
            g_throttle = (float)sp.throttle;

            if (g_throttle < PWM_MIN_THROTTLE) {
                pid_reset_all(&g_pid);
                motors_set(0, 0, 0, 0);
            } else {
                // Outer angle loop @ 200 Hz
                if (tick % 5 == 0) {
                    rsp_roll  = pid_update_outer(&g_pid.roll.outer,
                                    sp.roll_deg,  g_imu.roll,  PID_OUTER_DT);
                    rsp_pitch = pid_update_outer(&g_pid.pitch.outer,
                                    sp.pitch_deg, g_imu.pitch, PID_OUTER_DT);
                    // Clamp rate setpoints
                    if (rsp_roll  >  PID_RATE_SP_LIMIT) rsp_roll  =  PID_RATE_SP_LIMIT;
                    if (rsp_roll  < -PID_RATE_SP_LIMIT) rsp_roll  = -PID_RATE_SP_LIMIT;
                    if (rsp_pitch >  PID_RATE_SP_LIMIT) rsp_pitch =  PID_RATE_SP_LIMIT;
                    if (rsp_pitch < -PID_RATE_SP_LIMIT) rsp_pitch = -PID_RATE_SP_LIMIT;
                }

                // Inner rate loop @ 1kHz
                float ro = pid_update_inner(&g_pid.roll.inner,
                               rsp_roll,         g_imu.roll_rate,  PID_INNER_DT);
                float po = pid_update_inner(&g_pid.pitch.inner,
                               rsp_pitch,        g_imu.pitch_rate, PID_INNER_DT);
                float yo = pid_update_inner(&g_pid.yaw,
                               sp.yaw_rate_dps,  g_imu.yaw_rate,   PID_INNER_DT);

                // IMPORTANT: pitch is negated — confirmed correct from previous testing
                motors_mix(g_throttle, ro, -po, yo);

                // Debug @ 10 Hz
                if (tick % 100 == 0) {
                    ESP_LOGI("PID",
                        "R=%5.1f P=%5.1f | rSP=%6.1f pSP=%6.1f | "
                        "ro=%6.1f po=%6.1f yo=%6.1f | THR=%.0f",
                        g_imu.roll, g_imu.pitch,
                        rsp_roll, rsp_pitch,
                        ro, po, yo, g_throttle);
                }
            }

        } else if (state == STATE_LAND) {
            // Gentle ramp-down
            if (g_throttle > PWM_MIN_THROTTLE) {
                g_throttle -= 2.0f;
                if (g_throttle < PWM_MIN_THROTTLE) g_throttle = 0;
            } else {
                motors_disarm();
                fsm_send_cmd(CMD_NONE, NULL);
            }
            motors_mix(g_throttle, 0, 0, 0);

        } else {
            pid_reset_all(&g_pid);
        }

        tick++;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ── Comms task — Core 0, 100 Hz ─────────────────────────────────
static void comms_task(void *arg)
{
    while (1) {
        drone_cmd_packet_t pkt;
        while (comms_get_packet(&pkt)) {
            flight_setpoint_t sp = {
                .throttle     = pkt.throttle,
                .roll_deg     = pkt.roll_cd     / 100.0f,
                .pitch_deg    = pkt.pitch_cd    / 100.0f,
                .yaw_rate_dps = pkt.yaw_rate_cd / 100.0f,
                .duration_ms  = pkt.duration_ms,
            };
            fsm_send_cmd((fsm_cmd_t)pkt.cmd, &sp);
            comms_send_ack(pkt.seq, (uint8_t)fsm_get_state(), 80);
        }
        // GS watchdog — auto land on timeout
        if (comms_ms_since_last_packet() > GS_HEARTBEAT_TIMEOUT_MS) {
            flight_state_t s = fsm_get_state();
            if (s == STATE_HOVER || s == STATE_TAKEOFF) {
                ESP_LOGW(TAG, "GS timeout — LAND");
                fsm_send_cmd(CMD_LAND, NULL);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ── FSM task — Core 0, 100 Hz ────────────────────────────────────
static void fsm_task(void *arg)
{
    while (1) {
        fsm_tick();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ── Debug task — Core 0, 5 Hz ────────────────────────────────────
static void debug_task(void *arg)
{
    while (1) {
        ESP_LOGI(TAG,
            "%-7s | R=%5.1f P=%5.1f | dR=%5.1f dP=%5.1f dY=%5.1f | THR=%.0f",
            fsm_state_name(fsm_get_state()),
            g_imu.roll, g_imu.pitch,
            g_imu.roll_rate, g_imu.pitch_rate, g_imu.yaw_rate,
            g_throttle);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

// ── app_main ─────────────────────────────────────────────────────
void app_main(void)
{
    ESP_LOGI(TAG, "=== VYUHA DRONE ID %d BOOTING ===", DRONE_ID);

    ESP_ERROR_CHECK(imu_init());
    ESP_ERROR_CHECK(motors_init());
    pid_init(&g_pid);
    fsm_init();
    ESP_ERROR_CHECK(webserver_start(&g_pid));

    // Uncomment after GS firmware is ready:
    // ESP_ERROR_CHECK(comms_init(GS_MAC));

    ESP_LOGI(TAG, "All modules OK — starting tasks");

    xTaskCreatePinnedToCore(imu_task,   "imu",   TASK_STACK_IMU,
        NULL, TASK_PRIO_IMU,   NULL, TASK_CORE_REALTIME);
    xTaskCreatePinnedToCore(pid_task,   "pid",   TASK_STACK_PID,
        NULL, TASK_PRIO_PID,   NULL, TASK_CORE_REALTIME);
    xTaskCreatePinnedToCore(comms_task, "comms", TASK_STACK_ESPNOW,
        NULL, TASK_PRIO_ESPNOW,NULL, TASK_CORE_COMMS);
    xTaskCreatePinnedToCore(fsm_task,   "fsm",   TASK_STACK_FSM,
        NULL, TASK_PRIO_FSM,   NULL, TASK_CORE_COMMS);
    xTaskCreatePinnedToCore(debug_task, "dbg",   TASK_STACK_DEBUG,
        NULL, TASK_PRIO_DEBUG, NULL, TASK_CORE_COMMS);
}
