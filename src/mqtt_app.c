#include "mqtt_app.h"

#include <stdio.h>
#include <string.h>

#include "app_control.h"
#include "cJSON.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mqtt_client.h"
#include "ota_update.h"
#include "secrets.h"

static const char *TAG = "mqtt_app";

#define TOPIC_STATUS       MQTT_TOPIC_BASE "/status"
#define TOPIC_AVAILABILITY MQTT_TOPIC_BASE "/availability"
#define TOPIC_SET           MQTT_TOPIC_BASE "/set"
#define TOPIC_OTA_SET       MQTT_TOPIC_BASE "/ota/set"

#define STATUS_HEARTBEAT_US (30 * 1000 * 1000)

static esp_mqtt_client_handle_t s_client;
static esp_timer_handle_t s_status_timer;
static app_control_status_t s_last_status;
static bool s_have_last_status = false;

static void publish_status(bool force) {
    app_control_status_t status;
    app_control_get_status(&status);

    if (!force && s_have_last_status && memcmp(&status, &s_last_status, sizeof(status)) == 0) {
        return;
    }

    char payload[160];
    snprintf(payload, sizeof(payload),
             "{\"a\":{\"enabled\":%s,\"speed\":%u},"
             "\"b\":{\"enabled\":%s,\"speed\":%u},"
             "\"fault\":%s,\"ota_in_progress\":%s}",
             status.dir_a.enabled ? "true" : "false", (unsigned)status.dir_a.speed,
             status.dir_b.enabled ? "true" : "false", (unsigned)status.dir_b.speed,
             status.fault ? "true" : "false", ota_update_in_progress() ? "true" : "false");

    esp_mqtt_client_publish(s_client, TOPIC_STATUS, payload, 0, 1, 1);
    s_last_status = status;
    s_have_last_status = true;
}

static void status_timer_cb(void *arg) {
    (void)arg;
    publish_status(false);
}

static bool parse_dir(const cJSON *dir_item, fan_direction_t *out) {
    if (!cJSON_IsString(dir_item) || dir_item->valuestring == NULL) {
        return false;
    }
    if (strcmp(dir_item->valuestring, "a") == 0) {
        *out = FAN_DIR_A;
        return true;
    }
    if (strcmp(dir_item->valuestring, "b") == 0) {
        *out = FAN_DIR_B;
        return true;
    }
    return false;
}

// Expected payload: {"dir":"a"|"b", "enabled":true|false, "speed":1..5}
// "enabled" and "speed" are each optional but at least one should be present.
static void handle_command(const char *data, int len) {
    cJSON *root = cJSON_ParseWithLength(data, (size_t)len);
    if (root == NULL) {
        ESP_LOGW(TAG, "Ignoring malformed command payload");
        return;
    }

    fan_direction_t dir;
    if (!parse_dir(cJSON_GetObjectItemCaseSensitive(root, "dir"), &dir)) {
        ESP_LOGW(TAG, "Command missing valid \"dir\" field (\"a\" or \"b\")");
        cJSON_Delete(root);
        return;
    }

    const cJSON *speed_item = cJSON_GetObjectItemCaseSensitive(root, "speed");
    if (cJSON_IsNumber(speed_item)) {
        app_control_set_speed(dir, (uint8_t)speed_item->valueint);
    }

    const cJSON *enabled_item = cJSON_GetObjectItemCaseSensitive(root, "enabled");
    if (cJSON_IsBool(enabled_item)) {
        app_control_set_enabled(dir, cJSON_IsTrue(enabled_item));
    }

    cJSON_Delete(root);
    publish_status(true);
}

// Payload is just the raw firmware URL (http:// or https://), e.g.
// published with: mosquitto_pub -t fan_controller/ota/set -m http://host/firmware.bin
static void handle_ota_command(const char *data, int len) {
    char url[256];
    if (len <= 0 || len >= (int)sizeof(url)) {
        ESP_LOGW(TAG, "Ignoring OTA URL of invalid length %d", len);
        return;
    }
    memcpy(url, data, (size_t)len);
    url[len] = '\0';

    ota_update_start(url);
    publish_status(true);
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected");
        esp_mqtt_client_subscribe(s_client, TOPIC_SET, 1);
        esp_mqtt_client_subscribe(s_client, TOPIC_OTA_SET, 1);
        esp_mqtt_client_publish(s_client, TOPIC_AVAILABILITY, "online", 0, 1, 1);
        s_have_last_status = false; // always re-publish a fresh status after (re)connect
        publish_status(true);
        // Reaching a working MQTT connection proves this firmware image is
        // good; cancel any pending OTA rollback now.
        ota_update_confirm_boot_ok();
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "MQTT disconnected");
        break;
    case MQTT_EVENT_DATA:
        if (event->topic_len == (int)strlen(TOPIC_SET) && strncmp(event->topic, TOPIC_SET, (size_t)event->topic_len) == 0) {
            handle_command(event->data, event->data_len);
        } else if (event->topic_len == (int)strlen(TOPIC_OTA_SET) &&
                   strncmp(event->topic, TOPIC_OTA_SET, (size_t)event->topic_len) == 0) {
            handle_ota_command(event->data, event->data_len);
        }
        break;
    default:
        break;
    }
}

void mqtt_app_start(void) {
    esp_mqtt_client_config_t cfg = {
        .uri = MQTT_BROKER_URI,
        .username = (strlen(MQTT_USERNAME) > 0) ? MQTT_USERNAME : NULL,
        .password = (strlen(MQTT_PASSWORD) > 0) ? MQTT_PASSWORD : NULL,
        .lwt_topic = TOPIC_AVAILABILITY,
        .lwt_msg = "offline",
        .lwt_qos = 1,
        .lwt_retain = 1,
    };

    s_client = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_register_event(s_client, MQTT_EVENT_ANY, mqtt_event_handler, NULL);
    esp_mqtt_client_start(s_client);

    const esp_timer_create_args_t timer_args = {
        .callback = &status_timer_cb,
        .name = "mqtt_status",
    };
    esp_timer_create(&timer_args, &s_status_timer);
    esp_timer_start_periodic(s_status_timer, STATUS_HEARTBEAT_US);
}
