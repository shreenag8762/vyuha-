#pragma once

#include "esp_err.h"
#include "pid/pid.h"

esp_err_t webserver_start(flight_vpid_t *fpid);
void      webserver_stop(void);
