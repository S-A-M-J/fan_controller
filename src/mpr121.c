#include "mpr121.h"

#include "board.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

static const char *TAG = "mpr121";

// MPR121 register map (Freescale/NXP datasheet)
#define MPR121_TOUCHSTATUS_L 0x00
#define MPR121_FILTDATA_0L   0x04
#define MPR121_BASELINE_0    0x1E
#define MPR121_MHDR          0x2B
#define MPR121_NHDR          0x2C
#define MPR121_NCLR          0x2D
#define MPR121_FDLR          0x2E
#define MPR121_MHDF          0x2F
#define MPR121_NHDF          0x30
#define MPR121_NCLF          0x31
#define MPR121_FDLF          0x32
#define MPR121_NHDT          0x33
#define MPR121_NCLT          0x34
#define MPR121_FDLT          0x35
#define MPR121_TOUCHTH_0     0x41
#define MPR121_RELEASETH_0   0x42
#define MPR121_DEBOUNCE      0x5B
#define MPR121_CONFIG1       0x5C
#define MPR121_CONFIG2       0x5D
#define MPR121_ECR           0x5E
#define MPR121_SOFTRESET     0x80

// Only ELE7..ELE11 are physically wired to touch pads J3..J7 (confirmed on
// hardware). The chip enables electrodes sequentially starting at ELE0, so
// electrodes 0-11 (all 12) must be enabled even though 0-6 are unconnected.
#define MPR121_HIGHEST_ELECTRODE 11

// Physical pad TOUCH1..TOUCH5 wire to electrodes ELE11..ELE7 (reversed
// order, confirmed on hardware). Edit this table if that ever changes.
static const uint8_t s_pad_to_electrode[MPR121_NUM_PADS] = {11, 10, 9, 8, 7};

// Reads back what's actually stored on the chip (as opposed to what we
// intended to write) so a silent I2C write failure doesn't go unnoticed -
// none of the individual register writes below check their error status.
void mpr121_log_config(void) {
    uint8_t cfg1 = 0xFF, cfg2 = 0xFF;
    i2c_bus_read_bytes(MPR121_I2C_ADDR, MPR121_CONFIG1, &cfg1, 1);
    i2c_bus_read_bytes(MPR121_I2C_ADDR, MPR121_CONFIG2, &cfg2, 1);
    ESP_LOGI(TAG, "readback: CONFIG1=0x%02x CONFIG2=0x%02x", cfg1, cfg2);

    for (int i = 0; i < MPR121_NUM_PADS; i++) {
        uint8_t e = s_pad_to_electrode[i];
        uint8_t touchth = 0xFF, releaseth = 0xFF;
        i2c_bus_read_bytes(MPR121_I2C_ADDR, MPR121_TOUCHTH_0 + 2 * e, &touchth, 1);
        i2c_bus_read_bytes(MPR121_I2C_ADDR, MPR121_RELEASETH_0 + 2 * e, &releaseth, 1);
        ESP_LOGI(TAG, "readback: pad%d (ELE%u) touchth=%u releaseth=%u", i + 1, e, touchth, releaseth);
    }
}

esp_err_t mpr121_init(void) {
    esp_err_t err;

    err = i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_SOFTRESET, 0x63);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(5));

    // Electrode config must be in "stop" mode (electrode count = 0) while
    // writing the rest of the configuration.
    err = i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_ECR, 0x00);
    if (err != ESP_OK) return err;

    // 2/1, not the 12/6 datasheet default - confirmed working well once
    // FDLF (below) fixed the real underlying problem (baseline tracking
    // speed through the plastic overlay). Every earlier attempt to
    // out-muscle the signal with lower thresholds and higher charge
    // current/averaging made things worse before FDLF was found - this low
    // a threshold is only viable because FDLF fixed the real signal, not
    // because low thresholds themselves were ever the answer.
    for (uint8_t e = 0; e <= MPR121_HIGHEST_ELECTRODE; e++) {
        i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_TOUCHTH_0 + 2 * e, 2);
        i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_RELEASETH_0 + 2 * e, 1);
    }

    // pad2 (TOUCH2/IN, ELE10) overridden higher than the rest: it's on the
    // electrode next to TOUCH3 (ELE9) and TOUCH4/OUT (ELE8), and at the
    // global 2/1 threshold, touching OUT bleeds enough field into its
    // neighbors to occasionally cross threshold on TOUCH2 too (confirmed via
    // touch-mask log: TOUCH3, unused, co-fires with nearly every OUT press;
    // TOUCH2 fires spuriously on rare occasion the same way). Raised just
    // enough to filter out that weaker neighbor bleed-through while still
    // catching genuine direct touches, which measured much larger deltas.
    {
        uint8_t e = s_pad_to_electrode[1]; // pad2 -> ELE10
        i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_TOUCHTH_0 + 2 * e, 5);
        i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_RELEASETH_0 + 2 * e, 2);
    }

    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_MHDR, 0x01);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_NHDR, 0x01);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_NCLR, 0x0E);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_FDLR, 0x00);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_MHDF, 0x01);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_NHDF, 0x05);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_NCLF, 0x01);
    // FDLF (Filter Delay Limit Falling) maxed out (0xFF) - this is the
    // actual fix, credited to a forum report of the identical symptom
    // (MPR121 behind 3mm acrylic, thresholds alone couldn't fix it). It
    // makes the baseline snap back immediately after a touch instead of
    // slowly drifting to follow it, which stops the baseline from eating
    // into the touch delta while it's happening.
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_FDLF, 0xFF);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_NHDT, 0x00);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_NCLT, 0x00);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_FDLT, 0x00);

    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_DEBOUNCE, 0x11);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_CONFIG1, 0x10);
    i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_CONFIG2, 0x20);

    // Run mode: baseline tracking enabled (CL=0b10), enable electrodes 0-11.
    err = i2c_bus_write_reg(MPR121_I2C_ADDR, MPR121_ECR, 0x80 | (MPR121_HIGHEST_ELECTRODE + 1));
    if (err != ESP_OK) return err;

    mpr121_log_config();
    return ESP_OK;
}

esp_err_t mpr121_read_pads(uint8_t *pad_mask) {
    uint8_t buf[2];
    esp_err_t err = i2c_bus_read_bytes(MPR121_I2C_ADDR, MPR121_TOUCHSTATUS_L, buf, 2);
    if (err != ESP_OK) return err;

    uint16_t touched = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);

    uint8_t mask = 0;
    for (int i = 0; i < MPR121_NUM_PADS; i++) {
        if (touched & (1u << s_pad_to_electrode[i])) {
            mask |= (1u << i);
        }
    }
    *pad_mask = mask;
    return ESP_OK;
}

void mpr121_log_debug(void) {
    uint8_t filt_buf[2 * (MPR121_HIGHEST_ELECTRODE + 1)];
    uint8_t base_buf[MPR121_HIGHEST_ELECTRODE + 1];

    if (i2c_bus_read_bytes(MPR121_I2C_ADDR, MPR121_FILTDATA_0L, filt_buf, sizeof(filt_buf)) != ESP_OK) return;
    if (i2c_bus_read_bytes(MPR121_I2C_ADDR, MPR121_BASELINE_0, base_buf, sizeof(base_buf)) != ESP_OK) return;

    // One row per sample, all pads together, so live changes (and their
    // timing) are easy to eyeball in a scrolling terminal.
    char line[128];
    int off = 0;
    for (int i = 0; i < MPR121_NUM_PADS; i++) {
        uint8_t e = s_pad_to_electrode[i];
        uint16_t filtered = (uint16_t)filt_buf[2 * e] | ((uint16_t)filt_buf[2 * e + 1] << 8);
        uint16_t baseline = (uint16_t)base_buf[e] << 2; // baseline reg holds bits 9:2 of the 10-bit value
        int16_t delta = (int16_t)baseline - (int16_t)filtered; // this is what TOUCHTH/RELEASETH compare against
        off += snprintf(line + off, sizeof(line) - off, "pad%d=%-4d", i + 1, delta);
    }
    ESP_LOGI(TAG, "%s", line);
}
