#include "temp_sensor.h"

#include "driver/adc.h"
#include "esp_adc_cal.h"
#include "esp_log.h"

#define ADC_CHANNEL         ADC1_CHANNEL_1 // GPIO1
#define ADC_ATTEN           ADC_ATTEN_DB_11
#define ADC_WIDTH           ADC_WIDTH_BIT_12
#define ADC_DEFAULT_VREF_MV 1100 // fallback if no eFuse calibration is present

static const char *TAG = "temp_sensor";
static esp_adc_cal_characteristics_t s_adc_chars;

esp_err_t temp_sensor_init(void) {
    esp_err_t err = adc1_config_width(ADC_WIDTH);
    if (err != ESP_OK) return err;

    err = adc1_config_channel_atten(ADC_CHANNEL, ADC_ATTEN);
    if (err != ESP_OK) return err;

    esp_adc_cal_value_t cal_type =
        esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN, ADC_WIDTH, ADC_DEFAULT_VREF_MV, &s_adc_chars);
    const char *cal_source = "default Vref (uncalibrated)";
    if (cal_type == ESP_ADC_CAL_VAL_EFUSE_TP) {
        cal_source = "eFuse two-point";
    } else if (cal_type == ESP_ADC_CAL_VAL_EFUSE_VREF) {
        cal_source = "eFuse Vref";
    }
    ESP_LOGI(TAG, "ADC calibration source: %s", cal_source);

    return ESP_OK;
}

int temp_sensor_read_raw(void) {
    return adc1_get_raw(ADC_CHANNEL);
}

// A single raw ADC1 sample is noisy enough (ESP32 errata) that at 10 mV/degC
// it can jitter the computed temperature by several degrees between reads -
// enough to flap Polar Control on/off right at its threshold. Averaged here
// so every caller gets a stable reading; temp_sensor_read_raw() is left as
// a true single sample for diagnostics.
#define ADC_SAMPLE_COUNT 16

int temp_sensor_read_mv(void) {
    uint32_t sum = 0;
    for (int i = 0; i < ADC_SAMPLE_COUNT; i++) {
        sum += adc1_get_raw(ADC_CHANNEL);
    }
    uint32_t avg_raw = sum / ADC_SAMPLE_COUNT;
    return (int)esp_adc_cal_raw_to_voltage(avg_raw, &s_adc_chars);
}

float temp_sensor_read_celsius(void) {
    return ((float)temp_sensor_read_mv() - 500.0f) / 10.0f;
}
