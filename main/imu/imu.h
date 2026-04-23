#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    float    roll;
    float    pitch;
    float    roll_rate;
    float    pitch_rate;
    float    yaw_rate;
    float    accel_x;
    float    accel_y;
    float    accel_z;
    int64_t  timestamp_us;
} imu_data_t;

esp_err_t imu_init(void);
esp_err_t imu_read(imu_data_t *out);
void      imu_reset_angles(void);
bool      imu_is_ready(void);
void imu_set_throttle(uint16_t throttle);