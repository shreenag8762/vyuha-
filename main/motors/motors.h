#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

esp_err_t motors_init(void);
void      motors_arm(void);
void      motors_disarm(void);
void      motors_set(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);
void      motors_mix(float throttle, float roll, float pitch, float yaw);
bool      motors_armed(void);
