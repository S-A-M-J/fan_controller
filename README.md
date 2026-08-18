# Fan Controller

ESP32-C3 firmware (ESP-IDF via PlatformIO) for a touch-controlled dual-fan driver.

## Hardware

- **MCU:** ESP32-C3 (esp32-c3-devkitc-02)
- **Fan driver:** DRV8874 (PH/EN mode, PWM speed + direction, fault/current sense)
- **Touch input:** MPR121 capacitive touch controller (I2C)
- **Status LEDs:** MCP23017 GPIO expander (I2C)
- **Temp sensing:** onboard ADC

Pin/address assignments live in [src/board.h](src/board.h).

## Firmware

- `main.c` — boot sequence: NVS init, I2C bus, fan driver, touch/LED peripherals, control task, temp sensor loop
- `app_control.c/.h` — polls touch pads, drives fan enable/speed per direction
- `fan_driver.c/.h` — DRV8874 PWM/direction/sleep/fault handling
- `mpr121.c/.h`, `mcp23017.c/.h`, `i2c_bus.c/.h` — I2C peripheral drivers
- `temp_sensor.c/.h` — ADC temperature readout
- `wifi_conn.c/.h`, `mqtt_app.c/.h`, `ota_update.c/.h` — networking (currently gated off via `ENABLE_NETWORKING` in `main.c` during hardware bring-up)

## Building

Requires [PlatformIO](https://platformio.org/). Copy `src/secrets.h` (not tracked) with your Wi-Fi/MQTT credentials — see the template comment in the codebase for the expected fields:

```c
#define WIFI_SSID     "..."
#define WIFI_PASSWORD "..."
#define MQTT_BROKER_URI "mqtt://host:1883"
#define MQTT_USERNAME ""
#define MQTT_PASSWORD ""
```

Then:

```sh
pio run          # build
pio run -t upload  # flash
```
