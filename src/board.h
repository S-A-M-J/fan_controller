#pragma once

#include "driver/gpio.h"
#include "driver/i2c.h"

/*
 * Pin/address assignments taken from the schematic. Where the schematic
 * silkscreen/electrode numbering was ambiguous (touch pad -> MPR121
 * electrode order, MCP23017 port bit -> LED), the mapping is isolated to a
 * single lookup table in the relevant .c file so it can be corrected easily
 * after bring-up testing.
 */

// DRV8874 fan driver (PH/EN mode)
#define PIN_FAN_PWM     GPIO_NUM_10 // EN/IN1 - PWM speed
#define PIN_FAN_DIR     GPIO_NUM_5  // PH/IN2 - direction
#define PIN_FAN_SLEEP   GPIO_NUM_7  // SLEEP_N - active high enable
#define PIN_FAN_FAULT   GPIO_NUM_6  // FAULT_N - active low input
#define PIN_FAN_CURRENT GPIO_NUM_0  // IPROPI (ADC1_CH0) - unused for now
#define PIN_TEMP        GPIO_NUM_1  // ADC1_CH1 - unused for now

// Shared I2C bus (MPR121 touch controller + MCP23017 LED expander)
#define PIN_I2C_SDA GPIO_NUM_3
#define PIN_I2C_SCL GPIO_NUM_4
#define I2C_PORT    I2C_NUM_0
#define I2C_FREQ_HZ 400000

#define MPR121_I2C_ADDR   0x5A // ADDR pin tied to GND
#define MCP23017_I2C_ADDR 0x20 // A0/A1/A2 tied to GND
