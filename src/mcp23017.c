#include "mcp23017.h"

#include "board.h"
#include "i2c_bus.h"

// MCP23017 register map (IOCON.BANK = 0, the power-on default)
#define MCP23017_IODIRA 0x00
#define MCP23017_IODIRB 0x01
#define MCP23017_GPIOA  0x12
#define MCP23017_GPIOB  0x13

esp_err_t mcp23017_init(void) {
    esp_err_t err = i2c_bus_write_reg(MCP23017_I2C_ADDR, MCP23017_IODIRA, 0x00); // all outputs
    if (err != ESP_OK) return err;
    err = i2c_bus_write_reg(MCP23017_I2C_ADDR, MCP23017_IODIRB, 0x00);
    if (err != ESP_OK) return err;
    return mcp23017_write_ports(0x00, 0x00); // all LEDs off
}

esp_err_t mcp23017_write_ports(uint8_t gpioa, uint8_t gpiob) {
    esp_err_t err = i2c_bus_write_reg(MCP23017_I2C_ADDR, MCP23017_GPIOA, gpioa);
    if (err != ESP_OK) return err;
    return i2c_bus_write_reg(MCP23017_I2C_ADDR, MCP23017_GPIOB, gpiob);
}
