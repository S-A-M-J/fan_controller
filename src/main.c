#include "app_control.h"
#include "esp_log.h"
#include "fan_driver.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "mcp23017.h"
#include "mpr121.h"
#include "mqtt_app.h"
#include "nvs_flash.h"
#include "temp_sensor.h"
#include "wifi_conn.h"

static const char *TAG = "main";

// Flip to 1 once the reset during WiFi radio calibration is diagnosed. With
// this at 0, the board runs touch/fan/LEDs only.
#define ENABLE_NETWORKING 0

void app_main(void) {
    // Quiet the noisiest unrelated logs while watching touch/control
    // behavior live. app_control's touch-mask/rising log stays on since
    // it's needed to diagnose pad crosstalk.
    esp_log_level_set("main", ESP_LOG_WARN);
    esp_log_level_set("i2c_bus", ESP_LOG_WARN);

    ESP_LOGI(TAG, "Fan controller starting");

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    ESP_ERROR_CHECK(i2c_bus_init());
    i2c_bus_scan();
    ESP_ERROR_CHECK(fan_driver_init());

    // Non-fatal: a wiring/bring-up issue on one I2C peripheral shouldn't
    // crash-loop the whole board. Log it and keep going.
    esp_err_t err = mcp23017_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mcp23017_init failed: %s (status LEDs will not work)", esp_err_to_name(err));
    }
    err = mpr121_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mpr121_init failed: %s (touch pads will not work)", esp_err_to_name(err));
    }

    app_control_start();
    ESP_ERROR_CHECK(temp_sensor_init());

#if ENABLE_NETWORKING
    ESP_ERROR_CHECK(wifi_conn_init());
    mqtt_app_start();
#else
    ESP_LOGW(TAG, "Networking disabled (ENABLE_NETWORKING=0) for hardware bring-up");
#endif

    while (1) {
        ESP_LOGI(TAG, "temp: %.1f degC (%d mV, raw %d)", temp_sensor_read_celsius(), temp_sensor_read_mv(),
                 temp_sensor_read_raw());
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
