#include "fan_driver.h"

#include "board.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LEDC_MODE     LEDC_LOW_SPEED_MODE // ESP32-C3 only has the low speed LEDC group
#define LEDC_TIMER    LEDC_TIMER_0
#define LEDC_CHANNEL  LEDC_CHANNEL_0
#define LEDC_RES_BITS LEDC_TIMER_10_BIT
#define LEDC_FREQ_HZ  20000 // above audible range
#define LEDC_DUTY_MAX ((1 << 10) - 1)

// Duty cycle (%) for speed levels 0 (stopped) .. FAN_SPEED_LEVELS. Tune to taste.
static const uint8_t s_speed_duty_percent[FAN_SPEED_LEVELS + 1] = {0, 30, 45, 60, 80, 100};

static fan_direction_t s_current_dir = FAN_DIR_A;
static bool s_awake = false;

esp_err_t fan_driver_init(void) {
    gpio_config_t dir_sleep_cfg = {
        .pin_bit_mask = (1ULL << PIN_FAN_DIR) | (1ULL << PIN_FAN_SLEEP),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&dir_sleep_cfg);
    if (err != ESP_OK) return err;

    gpio_config_t fault_cfg = {
        .pin_bit_mask = (1ULL << PIN_FAN_FAULT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, // board also has an external pull-up
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&fault_cfg);
    if (err != ESP_OK) return err;

    gpio_set_level(PIN_FAN_SLEEP, 0);
    gpio_set_level(PIN_FAN_DIR, 0);

    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_MODE,
        .duty_resolution = LEDC_RES_BITS,
        .timer_num = LEDC_TIMER,
        .freq_hz = LEDC_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) return err;

    ledc_channel_config_t channel_cfg = {
        .gpio_num = PIN_FAN_PWM,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    return ledc_channel_config(&channel_cfg);
}

void fan_driver_stop(void) {
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
    gpio_set_level(PIN_FAN_SLEEP, 0);
    s_awake = false;
}

void fan_driver_set(fan_direction_t dir, uint8_t level) {
    if (level == 0) {
        fan_driver_stop();
        return;
    }
    if (level > FAN_SPEED_LEVELS) {
        level = FAN_SPEED_LEVELS;
    }

    if (s_awake && s_current_dir != dir) {
        // Reversing direction: drop to the slowest speed and hold briefly
        // before flipping PH, to limit the induced current from reversing.
        uint32_t slow_duty = ((uint32_t)s_speed_duty_percent[1] * LEDC_DUTY_MAX) / 100;
        ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, slow_duty);
        ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    gpio_set_level(PIN_FAN_DIR, dir == FAN_DIR_B ? 1 : 0);
    s_current_dir = dir;

    if (!s_awake) {
        gpio_set_level(PIN_FAN_SLEEP, 1);
        vTaskDelay(pdMS_TO_TICKS(2)); // DRV8874 t_WAKE
        s_awake = true;
    }

    uint32_t duty = ((uint32_t)s_speed_duty_percent[level] * LEDC_DUTY_MAX) / 100;
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
}

bool fan_driver_fault_active(void) {
    return gpio_get_level(PIN_FAN_FAULT) == 0;
}
