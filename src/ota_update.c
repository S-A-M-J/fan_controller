#include "ota_update.h"

#include <stdlib.h>
#include <string.h>

#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ota_update";

static volatile bool s_in_progress = false;

bool ota_update_in_progress(void) {
    return s_in_progress;
}

void ota_update_confirm_boot_ok(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY) {
        ESP_LOGI(TAG, "New image booted OK, cancelling rollback");
        esp_ota_mark_app_valid_cancel_rollback();
    }
}

static void ota_task(void *arg) {
    char *url = (char *)arg;
    ESP_LOGI(TAG, "Starting OTA from %s", url);

    esp_http_client_config_t http_cfg = {
        .url = url,
        .crt_bundle_attach = esp_crt_bundle_attach, // only used for https:// URLs
        .timeout_ms = 15000,
        .keep_alive_enable = true,
    };
    esp_https_ota_config_t ota_cfg = {
        .http_config = &http_cfg,
    };

    esp_err_t err = esp_https_ota(&ota_cfg);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "OTA succeeded, rebooting");
        free(url);
        s_in_progress = false;
        esp_restart();
    }

    ESP_LOGE(TAG, "OTA failed: %s", esp_err_to_name(err));
    free(url);
    s_in_progress = false;
    vTaskDelete(NULL);
}

void ota_update_start(const char *url) {
    if (s_in_progress) {
        ESP_LOGW(TAG, "OTA already in progress, ignoring request for %s", url);
        return;
    }

    char *url_copy = strdup(url);
    if (url_copy == NULL) {
        ESP_LOGE(TAG, "Out of memory copying OTA URL");
        return;
    }

    s_in_progress = true;
    if (xTaskCreate(ota_task, "ota_update", 8192, url_copy, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create OTA task");
        free(url_copy);
        s_in_progress = false;
    }
}
