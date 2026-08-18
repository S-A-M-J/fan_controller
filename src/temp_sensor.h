#pragma once

#include "esp_err.h"

// MCP9700A analog temperature sensor on GPIO1 (ADC1_CH1).
esp_err_t temp_sensor_init(void);

// Raw ADC counts (0..4095) and calibrated pin voltage in millivolts.
int temp_sensor_read_raw(void);
int temp_sensor_read_mv(void);

// MCP9700A transfer function: 500 mV at 0 degC, +10 mV/degC.
float temp_sensor_read_celsius(void);
