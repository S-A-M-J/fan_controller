#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t i2c_bus_init(void);
esp_err_t i2c_bus_write_reg(uint8_t dev_addr, uint8_t reg, uint8_t value);
esp_err_t i2c_bus_write_bytes(uint8_t dev_addr, uint8_t reg, const uint8_t *data, size_t len);
esp_err_t i2c_bus_read_bytes(uint8_t dev_addr, uint8_t reg, uint8_t *data, size_t len);

// Logs every address that ACKs on the bus. Useful for confirming wiring and
// actual device addresses during hardware bring-up.
void i2c_bus_scan(void);
