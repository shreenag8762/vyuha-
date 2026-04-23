#include "webserver.h"
#include "vyuha_config.h"
#include "imu/imu.h"
#include "fsm/fsm.h"
#include "motors/motors.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_log.h"

#define TOSTR_(x) #x
#define TOSTR(x)  TOSTR_(x)
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "nvs_flash.h"

static const char *TAG    = "WEB";
static httpd_handle_t s_srv = NULL;
static flight_vpid_t *s_pid = NULL;

// Expose IMU from main.c
extern imu_data_t g_imu;

// ── HTML (single-file, dark theme) ──────────────────────────────
static const char HTML[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Vyuha Control</title><style>"
"*{box-sizing:border-box;margin:0;padding:0}"
"body{background:#111;color:#eee;font-family:sans-serif;padding:12px}"
"h2{color:#58a6ff;margin-bottom:12px;font-size:16px}"
"h3{color:#8b949e;font-size:12px;text-transform:uppercase;letter-spacing:1px;margin:14px 0 8px}"
".card{background:#1c1c1e;border-radius:10px;padding:14px;margin-bottom:12px}"
".grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}"
".val{background:#0d1117;border-radius:8px;padding:10px;text-align:center}"
".val .l{font-size:11px;color:#8b949e;margin-bottom:4px}"
".val .n{font-size:22px;font-weight:700;font-family:monospace}"
".pos{color:#3fb950}.neg{color:#f85149}.neu{color:#cdd9e5}"
".row{display:flex;gap:8px;margin-bottom:8px}"
"button{flex:1;padding:10px;border:none;border-radius:8px;font-size:13px;"
"font-weight:600;cursor:pointer}"
".arm{background:#1a4731;color:#3fb950}"
".tkf{background:#3d2b00;color:#e3b341}"
".lnd{background:#1b3a6b;color:#58a6ff}"
".hov{background:#2d2d2d;color:#cdd9e5}"
".stp{background:#7d1a1a;color:#fff;width:100%;margin-top:4px;padding:12px;font-size:15px}"
".sl-row{display:flex;align-items:center;gap:8px;margin-bottom:8px}"
".sl-lbl{font-size:12px;color:#8b949e;min-width:90px}"
".sl-val{font-size:13px;font-family:monospace;color:#58a6ff;min-width:52px;text-align:right}"
"input[type=range]{flex:1;accent-color:#58a6ff}"
".badge{display:inline-block;padding:4px 12px;border-radius:20px;font-size:13px;font-weight:600}"
".IDLE{background:#21262d;color:#8b949e}"
".ARMED{background:#1a4731;color:#3fb950}"
".TAKEOFF{background:#3d2b00;color:#e3b341}"
".HOVER{background:#1b3a6b;color:#58a6ff}"
".LAND{background:#1b3a6b;color:#58a6ff}"
".ESTOP{background:#7d1a1a;color:#f85149}"
"</style></head><body>"
"<h2>Vyuha Test Dashboard</h2>"

// Status card
"<div class='card'>"
"<div style='display:flex;align-items:center;gap:12px;margin-bottom:10px'>"
"<span class='badge IDLE' id='st'>IDLE</span>"
"<span style='font-size:13px;color:#8b949e'>Drone ID: " TOSTR(DRONE_ID) "</span>"
"</div>"

// IMU grid
"<div class='grid3'>"
"<div class='val'><div class='l'>Roll °</div><div class='n neu' id='roll'>0.0</div></div>"
"<div class='val'><div class='l'>Pitch °</div><div class='n neu' id='pitch'>0.0</div></div>"
"<div class='val'><div class='l'>Yaw °/s</div><div class='n neu' id='yaw'>0.0</div></div>"
"<div class='val'><div class='l'>Roll rate</div><div class='n neu' id='rr'>0.0</div></div>"
"<div class='val'><div class='l'>Pitch rate</div><div class='n neu' id='pr'>0.0</div></div>"
"<div class='val'><div class='l'>Throttle</div><div class='n neu' id='tv'>0</div></div>"
"</div></div>"

// Controls card
"<div class='card'>"
"<h3>Controls</h3>"
"<div class='row'>"
"<button class='arm' onclick='cmd(\"arm\")'>ARM</button>"
"<button class='tkf' onclick='cmd(\"takeoff\")'>TAKEOFF</button>"
"<button class='hov' onclick='cmd(\"hover\")'>HOVER</button>"
"<button class='lnd' onclick='cmd(\"land\")'>LAND</button>"
"</div>"
"<button class='stp' onclick='cmd(\"estop\")'>⚠ EMERGENCY STOP</button>"
"<div style='margin-top:12px'>"
"<div class='sl-row'>"
"<span class='sl-lbl'>Throttle</span>"
"<input type='range' min='0' max='900' step='10' value='0' id='thr'"
" oninput='document.getElementById(\"tv\").textContent=this.value;"
"document.getElementById(\"thr_v\").textContent=this.value;setThr(this.value)'>"
"<span class='sl-val' id='thr_v'>0</span>"
"</div></div></div>"

// Inner PID card
"<div class='card'>"
"<h3>Inner rate PID (roll / pitch)</h3>"
"<div class='sl-row'><span class='sl-lbl'>Kp</span>"
"<input type='range' min='0' max='15' step='0.1' value='8.0' id='ikp'"
" oninput='sv(\"ikp_v\",this.value,3);setPid()'>"
"<span class='sl-val' id='ikp_v'>2.000</span></div>"
"<div class='sl-row'><span class='sl-lbl'>Ki</span>"
"<input type='range' min='0' max='0.5' step='0.005' value='0' id='iki'"
" oninput='sv(\"iki_v\",this.value,3);setPid()'>"
"<span class='sl-val' id='iki_v'>0.000</span></div>"
"<div class='sl-row'><span class='sl-lbl'>Kd</span>"
"<input type='range' min='0' max='0.2' step='0.001' value='0.031' id='ikd'"
" oninput='sv(\"ikd_v\",this.value,3);setPid()'>"
"<span class='sl-val' id='ikd_v'>0.050</span></div>"
"</div>"

// Outer PID card
"<div class='card'>"
"<h3>Outer angle PID (roll / pitch)</h3>"
"<div class='sl-row'><span class='sl-lbl'>Kp</span>"
"<input type='range' min='0' max='30' step='0.5' value='24.0' id='okp'"
" oninput='sv(\"okp_v\",this.value,1);setPid()'>"
"<span class='sl-val' id='okp_v'>10.0</span></div>"
"<div class='sl-row'><span class='sl-lbl'>Ki</span>"
"<input type='range' min='0' max='0.2' step='0.002' value='0' id='oki'"
" oninput='sv(\"oki_v\",this.value,3);setPid()'>"
"<span class='sl-val' id='oki_v'>0.000</span></div>"
"<div class='sl-row'><span class='sl-lbl'>Kd</span>"
"<input type='range' min='0' max='0.5' step='0.005' value='0' id='okd'"
" oninput='sv(\"okd_v\",this.value,3);setPid()'>"
"<span class='sl-val' id='okd_v'>0.000</span></div>"
"</div>"

// Yaw PID card
"<div class='card'>"
"<h3>Yaw rate PID</h3>"
"<div class='sl-row'><span class='sl-lbl'>Kp</span>"
"<input type='range' min='0' max='10' step='0.1' value='5.0' id='ykp'"
" oninput='sv(\"ykp_v\",this.value,1);setPid()'>"
"<span class='sl-val' id='ykp_v'>3.0</span></div>"
"</div>"

// JS
"<script>"
"function sv(id,v,d){document.getElementById(id).textContent=parseFloat(v).toFixed(d)}"
"function cmd(c){fetch('/cmd?c='+c)}"
"function setThr(v){fetch('/thr?v='+v)}"
"function setPid(){"
"const p={ikp:g('ikp'),iki:g('iki'),ikd:g('ikd'),"
"okp:g('okp'),oki:g('oki'),okd:g('okd'),ykp:g('ykp')};"
"fetch('/pid?ikp='+p.ikp+'&iki='+p.iki+'&ikd='+p.ikd+"
"'&okp='+p.okp+'&oki='+p.oki+'&okd='+p.okd+'&ykp='+p.ykp)}"
"function g(id){return document.getElementById(id).value}"
"setInterval(()=>{"
"fetch('/imu').then(r=>r.json()).then(d=>{"
"upd('roll',d.roll);upd('pitch',d.pitch);upd('yaw',d.yaw);"
"upd('rr',d.rr);upd('pr',d.pr);"
"const el=document.getElementById('st');"
"el.textContent=d.state;el.className='badge '+d.state;"
"}).catch(()=>{})"
"},150);"
"function upd(id,v){"
"const el=document.getElementById(id);"
"el.textContent=v.toFixed(1);"
"el.className='n '+(v>1?'pos':v<-1?'neg':'neu')}"
"</script></body></html>";


// ── HTTP handlers ────────────────────────────────────────────────
static esp_err_t h_root(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    httpd_resp_send(r, HTML, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t h_imu(httpd_req_t *r)
{
    char buf[160];
    snprintf(buf, sizeof(buf),
        "{\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
        "\"rr\":%.2f,\"pr\":%.2f,\"state\":\"%s\"}",
        g_imu.roll, g_imu.pitch, g_imu.yaw_rate,
        g_imu.roll_rate, g_imu.pitch_rate,
        fsm_state_name(fsm_get_state()));
    httpd_resp_set_type(r, "application/json");
    httpd_resp_send(r, buf, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t h_cmd(httpd_req_t *r)
{
    char qs[32], val[16];
    if (httpd_req_get_url_query_str(r, qs, sizeof(qs)) == ESP_OK &&
        httpd_query_key_value(qs, "c", val, sizeof(val)) == ESP_OK) {
        if      (!strcmp(val,"arm"))     fsm_send_cmd(CMD_ARM,     NULL);
        else if (!strcmp(val,"takeoff")) fsm_send_cmd(CMD_TAKEOFF, NULL);
        else if (!strcmp(val,"hover"))   fsm_send_cmd(CMD_HOVER,   NULL);
        else if (!strcmp(val,"land"))    fsm_send_cmd(CMD_LAND,    NULL);
        else if (!strcmp(val,"estop"))   fsm_send_cmd(CMD_ESTOP,   NULL);
    }
    httpd_resp_sendstr(r, "OK");
    return ESP_OK;
}

static esp_err_t h_thr(httpd_req_t *r)
{
    char qs[32], val[16];
    if (httpd_req_get_url_query_str(r, qs, sizeof(qs)) == ESP_OK &&
        httpd_query_key_value(qs, "v", val, sizeof(val)) == ESP_OK) {
        flight_setpoint_t sp = fsm_get_setpoint();
        sp.throttle = (uint16_t)atoi(val);
        sp.roll_deg = sp.pitch_deg = sp.yaw_rate_dps = 0;
        fsm_send_cmd(CMD_SET_SETPOINT, &sp);
    }
    httpd_resp_sendstr(r, "OK");
    return ESP_OK;
}

static esp_err_t h_pid(httpd_req_t *r)
{
    char qs[128], val[16];
    if (httpd_req_get_url_query_str(r, qs, sizeof(qs)) != ESP_OK) {
        httpd_resp_sendstr(r, "ERR"); return ESP_OK;
    }
#define QF(key, dst) \
    if (httpd_query_key_value(qs, key, val, sizeof(val)) == ESP_OK) (dst) = atof(val)

    QF("ikp", s_pid->roll.inner.kp);
    QF("iki", s_pid->roll.inner.ki);
    QF("ikd", s_pid->roll.inner.kd);
    s_pid->pitch.inner.kp = s_pid->roll.inner.kp;
    s_pid->pitch.inner.ki = s_pid->roll.inner.ki;
    s_pid->pitch.inner.kd = s_pid->roll.inner.kd;

    QF("okp", s_pid->roll.outer.kp);
    QF("oki", s_pid->roll.outer.ki);
    QF("okd", s_pid->roll.outer.kd);
    s_pid->pitch.outer.kp = s_pid->roll.outer.kp;
    s_pid->pitch.outer.ki = s_pid->roll.outer.ki;
    s_pid->pitch.outer.kd = s_pid->roll.outer.kd;

    QF("ykp", s_pid->yaw.kp);
#undef QF

    ESP_LOGI(TAG, "PID live update — ikp=%.3f ikd=%.4f okp=%.1f ykp=%.1f",
             s_pid->roll.inner.kp, s_pid->roll.inner.kd,
             s_pid->roll.outer.kp, s_pid->yaw.kp);
    httpd_resp_sendstr(r, "OK");
    return ESP_OK;
}

// ── Start ────────────────────────────────────────────────────────
esp_err_t webserver_start(flight_vpid_t *fpid)
{
    s_pid = fpid;

    // NVS
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }

    // Event loop + netif
    esp_event_loop_create_default();
    esp_netif_init();
    esp_netif_create_default_wifi_ap();

    // WiFi AP
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t ap = {
        .ap = {
            .ssid           = "vyuha-test",
            .ssid_len       = 10,
            .password       = "vyuha1234",
            .max_connection = 3,
            .authmode       = WIFI_AUTH_WPA2_PSK,
        }
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "WiFi AP: vyuha-test / vyuha1234 → 192.168.4.1");

    // HTTP server
    httpd_config_t hcfg  = HTTPD_DEFAULT_CONFIG();
    hcfg.stack_size      = 8192;
    hcfg.max_uri_handlers = 8;
    ESP_ERROR_CHECK(httpd_start(&s_srv, &hcfg));

    const httpd_uri_t uris[] = {
        { "/",    HTTP_GET, h_root, NULL },
        { "/imu", HTTP_GET, h_imu,  NULL },
        { "/cmd", HTTP_GET, h_cmd,  NULL },
        { "/thr", HTTP_GET, h_thr,  NULL },
        { "/pid", HTTP_GET, h_pid,  NULL },
    };
    for (int i = 0; i < 5; i++)
        httpd_register_uri_handler(s_srv, &uris[i]);

    ESP_LOGI(TAG, "HTTP server ready → http://192.168.4.1");
    return ESP_OK;
}

void webserver_stop(void)
{
    if (s_srv) { httpd_stop(s_srv); s_srv = NULL; }
}
