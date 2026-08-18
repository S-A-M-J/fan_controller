#include "app_control.h"

#include "esp_log.h"
#include "fan_driver.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mcp23017.h"
#include "mpr121.h"
#include "temp_sensor.h"

static const char *TAG = "app_control";

// Touch pad function assignment (TOUCH1..TOUCH5, pad bit 0..4).
// IN = FAN_DIR_A, OUT = FAN_DIR_B. Only one direction runs at a time, so a
// single speed pad controls whichever one is currently active - there's no
// per-direction speed pad anymore.
#define PAD_POLAR   0 // TOUCH1
#define PAD_DIR_IN  1 // TOUCH2
// TOUCH3 (bit 2) is reserved / not used yet.
#define PAD_DIR_OUT 3 // TOUCH4
#define PAD_SPEED   4 // TOUCH5

#define POLL_PERIOD_MS 30

// Polar Control: automatic climate venting modeled on the Fiamma Turbo Vent
// feature of the same name. Each tap of PAD_POLAR steps the level 0->1->2..
// ->5->0->1..., where level 0 is off and levels 1-5 each add one degree C
// to the base setpoint (so level 1 activates at BASE+1, level 5 at BASE+5 -
// a lower level means it kicks in sooner/more aggressively). Level always
// resets to 0 - never resumes a previous level - whenever it's cycled back
// to 0 or overridden by manual input. Once active, the fan runs OUT
// (extract) at a speed that scales with how far above the effective
// setpoint the temperature is, and stops once it drops back down to it.
// Only vents heat out - there's no equivalent "IN" response to cold, since
// blowing outside air in doesn't warm anything.
#define POLAR_BASE_SETPOINT_C 20.0f
#define POLAR_HYSTERESIS_C    0.5f // fan stops once temp drops back to the effective setpoint (not setpoint-hysteresis) - the gap is only on the turn-on side, to avoid chatter right at the boundary
#define POLAR_CHECK_PERIOD_MS 1000
// Minimum time between polar-driven on/off transitions. Without this, the
// fan short-cycles (visible as the red PWR LED blinking) when temperature
// hovers right at the setpoint - which it will, since the fan's own airflow
// cools the sensor once it starts, pushing the reading back below setpoint
// almost immediately. This is a floor on how often it's allowed to flip,
// independent of temperature - it does not apply to manual pad presses.
#define POLAR_MIN_HOLD_MS (30 * 1000)

// Set to 1 during touch-sensitivity bring-up to periodically log each pad's
// raw filtered/baseline/delta values (see mpr121_log_debug). Flip back to 0
// once thresholds are dialed in - this is noisy at INFO level.
#define MPR121_DEBUG_LOG 1
#define DEBUG_LOG_PERIOD_MS 200

typedef struct {
    bool enabled;
    uint8_t level; // 1..FAN_SPEED_LEVELS, reset to 1 whenever this direction turns off
    int8_t step;   // +1 or -1, direction of the ping-pong speed cycle
} dir_ui_state_t;

// s_dir is only ever touched while holding s_lock, since it can now be
// mutated both from the touch-polling task and from the MQTT task.
static dir_ui_state_t s_dir[2] = {
    {.enabled = false, .level = 1, .step = 1}, // FAN_DIR_A
    {.enabled = false, .level = 1, .step = 1}, // FAN_DIR_B
};
static SemaphoreHandle_t s_lock;

// Stepped by PAD_POLAR: 0 = off, 1..FAN_SPEED_LEVELS = degrees C added to
// POLAR_BASE_SETPOINT_C. Reset to 0 by any manual pad press (manual input
// always overrides auto mode). Only ever drives FAN_DIR_B.
static uint8_t s_polar_level = 0;
// Time since the last polar-driven on/off transition - see POLAR_MIN_HOLD_MS.
// Starts "ready" so the first activation after enabling isn't delayed.
static uint32_t s_polar_hold_ms = POLAR_MIN_HOLD_MS;

// LED1_1..LED1_5 (blue bar), GPIOB bits in order. Reversed relative to the
// GPIOB bit numbers - LED1_1 (level 1, lit first) is bit 7, not bit 3 -
// confirmed on hardware (level 1 was lighting the wrong end of the bar
// before this was flipped). Used as the Polar Control level indicator, not
// a second speed bar - see update_leds.
static const uint8_t s_led_blue_bits[FAN_SPEED_LEVELS] = {7, 6, 5, 4, 3};
// LED2_1..LED2_5 (green bar), GPIOA bits in order. Reversed relative to the
// GPIOA bit numbers, same as the blue bar - level 1 (lit first) is bit 3,
// not bit 5 - confirmed on hardware (level 1 was lighting the wrong end of
// the bar before this was flipped). Shows the current speed level
// regardless of direction (IN and OUT both use this bar).
static const uint8_t s_led_speed_bits[FAN_SPEED_LEVELS] = {3, 4, 7, 6, 5};

static void update_leds(void) {
    uint8_t gpiob = 0;
    uint8_t gpioa = 0;

    if (s_dir[FAN_DIR_A].enabled) { // IN
        gpiob |= (1u << MCP_BIT_LED_PWR_IN);
        for (uint8_t i = 0; i < s_dir[FAN_DIR_A].level; i++) {
            gpioa |= (1u << s_led_speed_bits[i]);
        }
    } else if (s_dir[FAN_DIR_B].enabled) { // OUT
        gpiob |= (1u << MCP_BIT_LED_PWR_OUT);
        for (uint8_t i = 0; i < s_dir[FAN_DIR_B].level; i++) {
            gpioa |= (1u << s_led_speed_bits[i]);
        }
    }

    // Blue bar repurposed as the Polar Control level indicator (0..5 LEDs
    // lit for level 0..5), independent of whether it's currently actively
    // venting.
    for (uint8_t i = 0; i < s_polar_level; i++) {
        gpiob |= (1u << s_led_blue_bits[i]);
    }

    mcp23017_write_ports(gpioa, gpiob);
}

#define LED_TEST_STEP_MS 500

// Lights each LED on the board one at a time (previous one off), then
// leaves everything off. Runs once at boot as a visual self-test.
static void run_led_boot_test(void) {
    mcp23017_write_ports(0, (uint8_t)(1u << MCP_BIT_LED_PWR_IN));
    vTaskDelay(pdMS_TO_TICKS(LED_TEST_STEP_MS));
    mcp23017_write_ports(0, (uint8_t)(1u << MCP_BIT_LED_PWR_OUT));
    vTaskDelay(pdMS_TO_TICKS(LED_TEST_STEP_MS));

    for (uint8_t i = 0; i < FAN_SPEED_LEVELS; i++) {
        mcp23017_write_ports(0, (uint8_t)(1u << s_led_blue_bits[i]));
        vTaskDelay(pdMS_TO_TICKS(LED_TEST_STEP_MS));
    }
    for (uint8_t i = 0; i < FAN_SPEED_LEVELS; i++) {
        mcp23017_write_ports((uint8_t)(1u << s_led_speed_bits[i]), 0);
        vTaskDelay(pdMS_TO_TICKS(LED_TEST_STEP_MS));
    }
    mcp23017_write_ports(0, 0);
}

// The following *_locked() helpers assume the caller already holds s_lock.

// Clears enabled state and resets the retained speed back to minimum, so
// the next time this direction is turned on it starts at the slowest level.
static void turn_off_locked(fan_direction_t dir) {
    s_dir[dir].enabled = false;
    s_dir[dir].level = 1;
    s_dir[dir].step = 1;
}

static void set_enabled_locked(fan_direction_t dir, bool enabled) {
    fan_direction_t other = (dir == FAN_DIR_A) ? FAN_DIR_B : FAN_DIR_A;

    if (enabled) {
        turn_off_locked(other); // the two directions share one motor
        s_dir[dir].enabled = true;
        fan_driver_set(dir, s_dir[dir].level);
    } else {
        turn_off_locked(dir);
        fan_driver_stop();
    }
}

static void set_speed_locked(fan_direction_t dir, uint8_t level) {
    if (level < 1) level = 1;
    if (level > FAN_SPEED_LEVELS) level = FAN_SPEED_LEVELS;

    s_dir[dir].level = level;
    if (s_dir[dir].enabled) {
        fan_driver_set(dir, level);
    }
}

// Tap cycles the speed level up and down between 1 and FAN_SPEED_LEVELS
// (1->2->...->5->4->...->1), bouncing at each end. Acts on whichever
// direction is currently running - a no-op if neither is.
static void cycle_speed_locked(void) {
    fan_direction_t dir;
    if (s_dir[FAN_DIR_A].enabled) {
        dir = FAN_DIR_A;
    } else if (s_dir[FAN_DIR_B].enabled) {
        dir = FAN_DIR_B;
    } else {
        return;
    }

    dir_ui_state_t *s = &s_dir[dir];
    int level = (int)s->level + s->step;
    if (level >= FAN_SPEED_LEVELS) {
        level = FAN_SPEED_LEVELS;
        s->step = -1;
    } else if (level <= 1) {
        level = 1;
        s->step = 1;
    }
    set_speed_locked(dir, (uint8_t)level);
}

// Maps how far above setpoint the temperature is onto a fan speed level -
// small excess runs slow, large excess runs at full speed.
static uint8_t polar_speed_for_excess(float excess_c) {
    if (excess_c >= 4.0f) return 5;
    if (excess_c >= 3.0f) return 4;
    if (excess_c >= 2.0f) return 3;
    if (excess_c >= 1.0f) return 2;
    return 1;
}

// Called periodically while polar control is enabled (level > 0). Only ever
// drives FAN_DIR_B (OUT) - see the comment on POLAR_BASE_SETPOINT_C for why.
static void polar_control_update_locked(void) {
    if (s_polar_level == 0) return;
    s_polar_hold_ms += POLAR_CHECK_PERIOD_MS;

    float setpoint_c = POLAR_BASE_SETPOINT_C + (float)s_polar_level;
    float temp_c = temp_sensor_read_celsius();

    if (temp_c >= setpoint_c + POLAR_HYSTERESIS_C) {
        uint8_t level = polar_speed_for_excess(temp_c - setpoint_c);
        if (!s_dir[FAN_DIR_B].enabled) {
            if (s_polar_hold_ms < POLAR_MIN_HOLD_MS) return; // still in the anti-short-cycle hold
            ESP_LOGI(TAG, "polar control: %.1f degC (setpoint %.0f), venting at level %u", temp_c, setpoint_c,
                     level);
            set_enabled_locked(FAN_DIR_B, true);
            s_polar_hold_ms = 0;
        } else {
            set_speed_locked(FAN_DIR_B, level); // speed can adjust freely while already running
        }
    } else if (temp_c <= setpoint_c && s_dir[FAN_DIR_B].enabled) {
        if (s_polar_hold_ms < POLAR_MIN_HOLD_MS) return;
        ESP_LOGI(TAG, "polar control: %.1f degC, back to setpoint, stopping", temp_c);
        set_enabled_locked(FAN_DIR_B, false);
        s_polar_hold_ms = 0;
    }
}

void app_control_set_enabled(fan_direction_t dir, bool enabled) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    set_enabled_locked(dir, enabled);
    update_leds();
    xSemaphoreGive(s_lock);
}

void app_control_set_speed(fan_direction_t dir, uint8_t level) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    set_speed_locked(dir, level);
    update_leds();
    xSemaphoreGive(s_lock);
}

void app_control_get_status(app_control_status_t *out) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    out->dir_a.enabled = s_dir[FAN_DIR_A].enabled;
    out->dir_a.speed = s_dir[FAN_DIR_A].level;
    out->dir_b.enabled = s_dir[FAN_DIR_B].enabled;
    out->dir_b.speed = s_dir[FAN_DIR_B].level;
    out->fault = fan_driver_fault_active();
    xSemaphoreGive(s_lock);
}

static void handle_touch_rising(uint8_t rising) {
    xSemaphoreTake(s_lock, portMAX_DELAY);

    // Manual input always overrides auto mode.
    if (rising & ((1u << PAD_DIR_IN) | (1u << PAD_DIR_OUT) | (1u << PAD_SPEED))) {
        s_polar_level = 0;
    }

    if (rising & (1u << PAD_DIR_IN)) {
        set_enabled_locked(FAN_DIR_A, !s_dir[FAN_DIR_A].enabled);
    }
    if (rising & (1u << PAD_DIR_OUT)) {
        set_enabled_locked(FAN_DIR_B, !s_dir[FAN_DIR_B].enabled);
    }
    if (rising & (1u << PAD_SPEED)) {
        cycle_speed_locked();
    }
    if (rising & (1u << PAD_POLAR)) {
        // Wraps upward only: 0->1->2->3->4->5->0->1..., never resuming a
        // previous level once it's cycled back to (or reset to) 0.
        s_polar_level = (s_polar_level + 1) % (FAN_SPEED_LEVELS + 1);
        ESP_LOGI(TAG, "polar control level=%u", s_polar_level);
        if (s_polar_level == 0 && s_dir[FAN_DIR_B].enabled) {
            set_enabled_locked(FAN_DIR_B, false);
        }
    }

    update_leds();
    xSemaphoreGive(s_lock);
}

static void handle_fault(void) {
    if (!fan_driver_fault_active()) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_dir[FAN_DIR_A].enabled || s_dir[FAN_DIR_B].enabled) {
        ESP_LOGE(TAG, "DRV8874 FAULT_N asserted, stopping fan");
        set_enabled_locked(FAN_DIR_A, false);
        set_enabled_locked(FAN_DIR_B, false);
        update_leds();
    }
    xSemaphoreGive(s_lock);
}

static void app_control_task(void *arg) {
    (void)arg;
    uint8_t prev_mask = 0;
    uint32_t polar_elapsed_ms = 0;
#if MPR121_DEBUG_LOG
    uint32_t debug_elapsed_ms = 0;
#endif

    while (1) {
        uint8_t mask = 0;
        if (mpr121_read_pads(&mask) == ESP_OK) {
            uint8_t rising = mask & (uint8_t)~prev_mask;
            prev_mask = mask;

            if (rising) {
                ESP_LOGI(TAG, "touch mask=0x%02x rising=0x%02x", mask, rising);
                handle_touch_rising(rising);
            }
        }

        handle_fault();

        polar_elapsed_ms += POLL_PERIOD_MS;
        if (polar_elapsed_ms >= POLAR_CHECK_PERIOD_MS) {
            polar_elapsed_ms = 0;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            polar_control_update_locked();
            update_leds();
            xSemaphoreGive(s_lock);
        }

#if MPR121_DEBUG_LOG
        debug_elapsed_ms += POLL_PERIOD_MS;
        if (debug_elapsed_ms >= DEBUG_LOG_PERIOD_MS) {
            debug_elapsed_ms = 0;
            mpr121_log_debug();
        }
#endif

        vTaskDelay(pdMS_TO_TICKS(POLL_PERIOD_MS));
    }
}

void app_control_start(void) {
    s_lock = xSemaphoreCreateMutex();
    run_led_boot_test();
    update_leds(); // default: everything off, motor unpowered (see fan_driver_init)
    xTaskCreate(app_control_task, "app_control", 4096, NULL, 5, NULL);
}
