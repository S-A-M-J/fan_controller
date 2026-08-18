#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
    FAN_DIR_A = 0,
    FAN_DIR_B = 1,
} fan_direction_t;

#define FAN_SPEED_LEVELS 5 // valid levels are 1..5; 0 means stopped

esp_err_t fan_driver_init(void);

// Drives the fan in `dir` at `level` (0..FAN_SPEED_LEVELS, 0 = stop).
// If the fan is currently spinning the other direction, it is stopped first
// and given a brief pause before reversing.
void fan_driver_set(fan_direction_t dir, uint8_t level);

void fan_driver_stop(void);

// True while the DRV8874 FAULT_N line is asserted (active low).
bool fan_driver_fault_active(void);
