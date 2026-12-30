#pragma once

#include <stdint.h>

#include "esp_err.h"

esp_err_t demo_status_led_init();
void demo_status_led_set_prechange(bool active);
void demo_status_led_update_prechange(uint32_t phase_ms, uint32_t slot_ms, uint32_t lead_ms);
