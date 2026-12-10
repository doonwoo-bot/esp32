#pragma once

#include "esp_err.h"

// Count GPIO10 falling edges since boot and report the 3.3 V digital level.
esp_err_t hall_sensor_start(void);
