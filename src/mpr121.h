#pragma once

#include <stdint.h>

#include "esp_err.h"

// Touch pads TOUCH1..TOUCH5 (J3..J7 on schematic), pad index 0..4.
#define MPR121_NUM_PADS 5

esp_err_t mpr121_init(void);

// pad_mask bit i (0..4) = 1 if TOUCH(i+1) is currently touched.
esp_err_t mpr121_read_pads(uint8_t *pad_mask);

// Logs each pad's filtered value, baseline, and the delta between them (the
// quantity the touch threshold is actually compared against). Use this to
// measure real signal strength through the spring contacts instead of
// guessing threshold values blind.
void mpr121_log_debug(void);

// Reads back CONFIG1/CONFIG2 and each pad's TOUCHTH/RELEASETH directly from
// the chip, so a silent I2C write failure during init doesn't go unnoticed.
void mpr121_log_config(void);
