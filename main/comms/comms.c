#include "comms.h"
#include "vyuha_config.h"

#include <string.h>
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static const char *TAG         = "COMMS";
static uint8_t     s_gs_mac[6] = {0};
static volatile int64_t s_last_us = 0;
static QueueHandle_t    s_rx_q;

static void recv_cb(const esp_now_recv_info_t *info,
                    const uint8_t *data, int len)
{
    if (len != sizeof(drone_cmd_packet_t)) return;
    drone_cmd_packet_t pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (pkt.drone_id != 0xFF && pkt.drone_id != DRONE_ID) return;
    s_last_us = esp_timer_get_time();
    xQueueSendFromISR(s_rx_q, &pkt, NULL);
}

esp_err_t comms_init(const uint8_t *gs_mac)
{
    s_rx_q = xQueueCreate(8, sizeof(drone_cmd_packet_t));

    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(recv_cb));

    if (gs_mac) {
        memcpy(s_gs_mac, gs_mac, 6);
        esp_now_peer_info_t peer = {0};
        memcpy(peer.peer_addr, gs_mac, 6);
        peer.channel = ESPNOW_CHANNEL;
        peer.encrypt = false;
        esp_now_add_peer(&peer);
    }

    s_last_us = esp_timer_get_time();
    ESP_LOGI(TAG, "ESP-NOW init OK — drone %d", DRONE_ID);
    return ESP_OK;
}

void comms_send_ack(uint8_t seq, uint8_t state, uint8_t batt)
{
    drone_ack_packet_t a = { seq, DRONE_ID, state, batt };
    esp_now_send(s_gs_mac, (uint8_t *)&a, sizeof(a));
}

uint32_t comms_ms_since_last_packet(void)
{
    if (!s_last_us) return 0;
    return (uint32_t)((esp_timer_get_time() - s_last_us) / 1000);
}

bool comms_get_packet(drone_cmd_packet_t *out)
{
    if (!s_rx_q) return false;
    return xQueueReceive(s_rx_q, out, 0) == pdTRUE;
}
