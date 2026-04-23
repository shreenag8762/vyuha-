#include "motors.h"
#include "vyuha_config.h"

#include <math.h>
#include <stdbool.h>
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG     = "MOTORS";
static bool        s_armed = false;

typedef struct { int gpio; ledc_channel_t ch; } motor_t;
static const motor_t s_m[4] = {
    { MOTOR_M1_GPIO, LEDC_CH_M1 },  // front-right  CW
    { MOTOR_M2_GPIO, LEDC_CH_M2 },  // front-left   CCW
    { MOTOR_M3_GPIO, LEDC_CH_M3 },  // rear-left    CW
    { MOTOR_M4_GPIO, LEDC_CH_M4 },  // rear-right   CCW
};

static inline void set_ch(int i, float duty)
{
    uint32_t d = (duty < 0) ? 0 : (duty > PWM_MAX_DUTY) ? PWM_MAX_DUTY : (uint32_t)roundf(duty);
    ledc_set_duty(LEDC_MODE, s_m[i].ch, d);
    ledc_update_duty(LEDC_MODE, s_m[i].ch);
}

esp_err_t motors_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode      = LEDC_MODE,
        .duty_resolution = PWM_RESOLUTION_BITS,
        .timer_num       = LEDC_TIMER,
        .freq_hz         = PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    for (int i = 0; i < 4; i++) {
        ledc_channel_config_t c = {
            .gpio_num   = s_m[i].gpio,
            .speed_mode = LEDC_MODE,
            .channel    = s_m[i].ch,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = LEDC_TIMER,
            .duty       = 0,
            .hpoint     = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }

    s_armed = false;
    ESP_LOGI(TAG, "Motors init OK — 25kHz 10-bit on GPIO %d %d %d %d",
             MOTOR_M1_GPIO, MOTOR_M2_GPIO, MOTOR_M3_GPIO, MOTOR_M4_GPIO);
    return ESP_OK;
}

void motors_arm(void)
{
    s_armed = true;
    for (int i = 0; i < 4; i++) set_ch(i, PWM_MIN_THROTTLE);
    ESP_LOGI(TAG, "ARMED");
}

void motors_disarm(void)
{
    s_armed = false;
    for (int i = 0; i < 4; i++) set_ch(i, 0);
    ESP_LOGI(TAG, "DISARMED");
}

void motors_set(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
{
    if (!s_armed) return;
    set_ch(0, m1); set_ch(1, m2); set_ch(2, m3); set_ch(3, m4);
}

// ── X-quad mixer ────────────────────────────────────────────────
//
//   M2(CCW)FL ─── M1(CW)FR
//       \   FRONT   /
//        \         /
//   M3(CW)RL ─── M4(CCW)RR
//
// Tilt FORWARD (nose down) → pitch error negative → pSP negative
// → pitch term positive after negation in main.c
// → M3+M4 rear increase, M1+M2 front decrease  ✓
//
void motors_mix(float throttle, float roll, float pitch, float yaw)
{
    if (!s_armed) return;

    float m1 = throttle - pitch - roll - yaw;  // front-right
    float m2 = throttle - pitch + roll + yaw;  // front-left
    float m3 = throttle + pitch + roll - yaw;  // rear-left
    float m4 = throttle + pitch - roll + yaw;  // rear-right

    // Scale down proportionally if any motor saturates
    float mx = m1;
    if (m2 > mx) mx = m2;
    if (m3 > mx) mx = m3;
    if (m4 > mx) mx = m4;
    if (mx > PWM_MAX_DUTY) {
        float s = (float)PWM_MAX_DUTY / mx;
        m1 *= s; m2 *= s; m3 *= s; m4 *= s;
    }

    set_ch(0, m1); set_ch(1, m2); set_ch(2, m3); set_ch(3, m4);
}

bool motors_armed(void) { return s_armed; }
