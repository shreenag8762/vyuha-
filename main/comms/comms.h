#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

typedef struct __attribute__((packed)) {
    uint8_t  seq;
    uint8_t  drone_id;
    uint8_t  cmd;
    uint8_t  _pad;
    uint16_t throttle;
    int16_t  roll_cd;
    int16_t  pitch_cd;
    int16_t  yaw_rate_cd;
    uint16_t duration_ms;
} drone_cmd_packet_t;  // 12 bytes

typedef struct __attribute__((packed)) {
    uint8_t seq;
    uint8_t drone_id;
    uint8_t state;
    uint8_t batt_pct;
} drone_ack_packet_t;  // 4 bytes

esp_err_t comms_init(const uint8_t *gs_mac);
void      comms_send_ack(uint8_t seq, uint8_t state, uint8_t batt);
uint32_t  comms_ms_since_last_packet(void);
bool      comms_get_packet(drone_cmd_packet_t *out);
