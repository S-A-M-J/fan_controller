#pragma once

#include <stdint.h>

#include "esp_err.h"

// Red on/off LEDs, both on GPIOB. GPB1 is unused. The blue/green LED bars'
// individual bits are listed in app_control.c (s_led_blue_bits /
// s_led_speed_bits) since they aren't simple contiguous runs on the actual
// hardware. The green bar is the shared speed indicator for both
// directions; the blue bar is currently unused outside the boot self-test.
#define MCP_BIT_LED_PWR_IN  2 // red, on/off indicator for IN
#define MCP_BIT_LED_PWR_OUT 0 // red, on/off indicator for OUT

esp_err_t mcp23017_init(void);
esp_err_t mcp23017_write_ports(uint8_t gpioa, uint8_t gpiob);


