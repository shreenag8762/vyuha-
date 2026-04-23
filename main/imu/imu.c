#include "imu.h"
#include "vyuha_config.h"

#include <math.h>
#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "IMU";

// State
static bool     s_ready    = false;
static int64_t  s_last_us  = 0;
static uint16_t s_throttle = 0;

// Gyro bias — removed at boot calibration
static float s_bias_roll  = 0.0f;
static float s_bias_pitch = 0.0f;
static float s_bias_yaw   = 0.0f;

// Angle offsets — computed at boot from flat reading
static float s_offset_roll  = 0.0f;
static float s_offset_pitch = 0.0f;

// Mahony quaternion state
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float s_iFBx = 0.0f, s_iFBy = 0.0f, s_iFBz = 0.0f;

// ── I2C helpers ──────────────────────────────────────────────────
static esp_err_t i2c_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_write_to_device(IMU_I2C_PORT, IMU_MPU6050_ADDR,
                                       buf, 2, pdMS_TO_TICKS(10));
}

static esp_err_t i2c_read(uint8_t reg, uint8_t *out, size_t len)
{
    return i2c_master_write_read_device(IMU_I2C_PORT, IMU_MPU6050_ADDR,
                                         &reg, 1, out, len, pdMS_TO_TICKS(10));
}

// ── Mahony AHRS core — shared by calibration and runtime ─────────
static void mahony_step(float gr_dps, float gp_dps, float gy_dps,
                         float ax, float ay, float az, float dt)
{
    float gx = gr_dps * ((float)M_PI / 180.0f);
    float gy = gp_dps * ((float)M_PI / 180.0f);
    float gz = gy_dps * ((float)M_PI / 180.0f);

    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm >= 0.001f) {
        recipNorm = 1.0f / norm;
        ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

        halfvx = q1*q3 - q0*q2;
        halfvy = q0*q1 + q2*q3;
        halfvz = q0*q0 - 0.5f + q3*q3;

        halfex = ay*halfvz - az*halfvy;
        halfey = az*halfvx - ax*halfvz;
        halfez = ax*halfvy - ay*halfvx;

        if (MAHONY_KI > 0.0f) {
            s_iFBx += MAHONY_KI * halfex * dt;
            s_iFBy += MAHONY_KI * halfey * dt;
            s_iFBz += MAHONY_KI * halfez * dt;
            gx += s_iFBx; gy += s_iFBy; gz += s_iFBz;
        }
        gx += MAHONY_KP * halfex;
        gy += MAHONY_KP * halfey;
        gz += MAHONY_KP * halfez;
    }

    gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
    qa = q0; qb = q1; qc = q2;
    q0 += (-qb*gx - qc*gy - q3*gz);
    q1 += ( qa*gx + qc*gz - q3*gy);
    q2 += ( qa*gy - qb*gz + q3*gx);
    q3 += ( qa*gz + qb*gy - qc*gx);

    recipNorm = 1.0f / sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 *= recipNorm; q1 *= recipNorm;
    q2 *= recipNorm; q3 *= recipNorm;
}

// ── Read raw IMU and run one Mahony step ─────────────────────────
static void sample_and_update(float dt)
{
    uint8_t raw[14];
    if (i2c_read(MPU_REG_ACCEL_XOUT_H, raw, 14) != ESP_OK) return;

    int16_t ax_r = (int16_t)((raw[0]  << 8) | raw[1]);
    int16_t ay_r = (int16_t)((raw[2]  << 8) | raw[3]);
    int16_t az_r = (int16_t)((raw[4]  << 8) | raw[5]);
    int16_t gx_r = (int16_t)((raw[8]  << 8) | raw[9]);
    int16_t gy_r = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz_r = (int16_t)((raw[12] << 8) | raw[13]);

    float gr = -(float)gy_r / GYRO_SCALE_FACTOR - s_bias_roll  - IMU_ROLL_RATE_OFFSET;
    float gp =  (float)gx_r / GYRO_SCALE_FACTOR - s_bias_pitch - IMU_PITCH_RATE_OFFSET;
    float gy =  (float)gz_r / GYRO_SCALE_FACTOR - s_bias_yaw   - IMU_YAW_RATE_OFFSET;
    float ax = -(float)ay_r / ACCEL_SCALE_FACTOR;
    float ay =  (float)ax_r / ACCEL_SCALE_FACTOR;
    float az =  (float)az_r / ACCEL_SCALE_FACTOR;

    mahony_step(gr, gp, gy, ax, ay, az, dt);
}

// ── Gyro calibration — 500 samples @ 2ms = ~1s ───────────────────
static void calibrate_gyro(void)
{
    ESP_LOGI(TAG, "Gyro cal — keep drone still (1s)...");
    double bx = 0, by = 0, bz = 0;
    const int N = 500;

    for (int i = 0; i < N; i++) {
        uint8_t raw[14];
        i2c_read(MPU_REG_ACCEL_XOUT_H, raw, 14);
        int16_t gx = (int16_t)((raw[8]  << 8) | raw[9]);
        int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
        int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);
        bx += -(float)gy / GYRO_SCALE_FACTOR;
        by +=  (float)gx / GYRO_SCALE_FACTOR;
        bz +=  (float)gz / GYRO_SCALE_FACTOR;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    s_bias_roll  = (float)(bx / N);
    s_bias_pitch = (float)(by / N);
    s_bias_yaw   = (float)(bz / N);

    ESP_LOGI(TAG, "Gyro bias — roll=%.3f pitch=%.3f yaw=%.3f",
             s_bias_roll, s_bias_pitch, s_bias_yaw);
}

// ── Angle calibration — 3s Mahony warmup + 1s averaging ──────────
static void calibrate_angles(void)
{
    // Reset quaternion to identity before warmup
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    s_iFBx = s_iFBy = s_iFBz = 0.0f;

    ESP_LOGI(TAG, "Angle cal — warming up (3s), keep drone flat...");

    // Warmup: 3000 steps @ 1ms = 3 seconds
    for (int i = 0; i < 6000; i++) {
        sample_and_update(PID_INNER_DT);
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    ESP_LOGI(TAG, "Angle cal — sampling (1s)...");

    // Average 200 samples @ 5ms = 1 second
    double sum_roll = 0, sum_pitch = 0;
    const int N = 200;
    for (int i = 0; i < N; i++) {
        sample_and_update(PID_INNER_DT);

        float roll  = atan2f(2.0f*(q0*q1 + q2*q3),
                              1.0f - 2.0f*(q1*q1 + q2*q2)) * (180.0f / (float)M_PI);
        float pitch = asinf(2.0f*(q0*q2 - q3*q1)) * (180.0f / (float)M_PI);

        sum_roll  += roll;
        sum_pitch += pitch;
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    s_offset_roll  = (float)(sum_roll  / N);
    s_offset_pitch = (float)(sum_pitch / N);

    ESP_LOGI(TAG, "Angle offsets set — roll=%.2f pitch=%.2f",
             s_offset_roll, s_offset_pitch);
    ESP_LOGI(TAG, "After offset: R=0.0 P=0.0 — ready to fly");
}

// ── Init ─────────────────────────────────────────────────────────
esp_err_t imu_init(void)
{
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = IMU_SDA_GPIO,
        .scl_io_num       = IMU_SCL_GPIO,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = IMU_I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(IMU_I2C_PORT, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(IMU_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0));

    uint8_t who = 0;
    esp_err_t ret = i2c_read(MPU_REG_WHO_AM_I, &who, 1);
    if (ret != ESP_OK || who != 0x68) {
        ESP_LOGE(TAG, "MPU6050 not found! WHO_AM_I=0x%02X", who);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "MPU6050 found (0x%02X)", who);

    i2c_write(MPU_REG_PWR_MGMT_1,  0x00);
    vTaskDelay(pdMS_TO_TICKS(100));
    i2c_write(MPU_REG_SMPLRT_DIV,  0x00); // 1kHz
    i2c_write(MPU_REG_CONFIG,       0x03); // DLPF 42Hz — kills motor vibration
    i2c_write(MPU_REG_GYRO_CONFIG,  0x08); // ±500 deg/s
    i2c_write(MPU_REG_ACCEL_CONFIG, 0x00); // ±2g

    // Total: ~4.5 seconds — keep drone flat and still on boot
    calibrate_gyro();    // ~1s
    calibrate_angles();  // ~3.5s

    s_last_us = esp_timer_get_time();
    s_ready   = true;
    return ESP_OK;
}

// ── Read ─────────────────────────────────────────────────────────
esp_err_t imu_read(imu_data_t *out)
{
    if (!s_ready || !out) return ESP_ERR_INVALID_STATE;

    uint8_t raw[14];
    esp_err_t ret = i2c_read(MPU_REG_ACCEL_XOUT_H, raw, 14);
    if (ret != ESP_OK) return ret;

    int16_t ax_r = (int16_t)((raw[0]  << 8) | raw[1]);
    int16_t ay_r = (int16_t)((raw[2]  << 8) | raw[3]);
    int16_t az_r = (int16_t)((raw[4]  << 8) | raw[5]);
    int16_t gx_r = (int16_t)((raw[8]  << 8) | raw[9]);
    int16_t gy_r = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz_r = (int16_t)((raw[12] << 8) | raw[13]);

    float gyro_roll  = -(float)gy_r / GYRO_SCALE_FACTOR - s_bias_roll  - IMU_ROLL_RATE_OFFSET;
    float gyro_pitch =  (float)gx_r / GYRO_SCALE_FACTOR - s_bias_pitch - IMU_PITCH_RATE_OFFSET;
    float gyro_yaw   =  (float)gz_r / GYRO_SCALE_FACTOR - s_bias_yaw   - IMU_YAW_RATE_OFFSET;

    float ax = -(float)ay_r / ACCEL_SCALE_FACTOR;
    float ay =  (float)ax_r / ACCEL_SCALE_FACTOR;
    float az =  (float)az_r / ACCEL_SCALE_FACTOR;

    int64_t now_us = esp_timer_get_time();
    float dt = (float)(now_us - s_last_us) * 1e-6f;
    if (dt <= 0.0f || dt > 0.05f) dt = PID_INNER_DT;
    s_last_us = now_us;

    mahony_step(gyro_roll, gyro_pitch, gyro_yaw, ax, ay, az, dt);

    float roll  = atan2f(2.0f*(q0*q1 + q2*q3),
                          1.0f - 2.0f*(q1*q1 + q2*q2)) * (180.0f / (float)M_PI);
    float pitch = asinf(2.0f*(q0*q2 - q3*q1)) * (180.0f / (float)M_PI);

    out->roll       = roll  - s_offset_roll;
    out->pitch      = pitch - s_offset_pitch;
    out->roll_rate  = gyro_roll;
    out->pitch_rate = gyro_pitch;
    out->yaw_rate   = gyro_yaw;
    out->accel_x    = ax;
    out->accel_y    = ay;
    out->accel_z    = az;
    out->timestamp_us = now_us;

    return ESP_OK;
}

// ── Utilities ────────────────────────────────────────────────────
void imu_reset_angles(void)
{
    // Called on ARM — recalibrate so hover always starts R=0 P=0
    calibrate_angles();
    s_last_us = esp_timer_get_time();
}

void imu_set_throttle(uint16_t thr) { s_throttle = thr; }
bool imu_is_ready(void)             { return s_ready; }
