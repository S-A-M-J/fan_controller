#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fan_driver.h"

typedef struct {
    bool enabled;
    uint8_t speed; // 1..FAN_SPEED_LEVELS
} app_control_dir_status_t;

typedef struct {
    app_control_dir_status_t dir_a;
    app_control_dir_status_t dir_b;
    bool fault;
} app_control_status_t;

// Starts the FreeRTOS task that polls the touch pads and drives the fan/LEDs.
void app_control_start(void);

// Thread-safe accessors, also usable from e.g. the MQTT command handler.
void app_control_get_status(app_control_status_t *out);
void app_control_set_enabled(fan_direction_t dir, bool enabled);
void app_control_set_speed(fan_direction_t dir, uint8_t level); // clamped to 1..FAN_SPEED_LEVELS
