#pragma once

// Topic base used for all published/subscribed topics. Not secret; change
// freely if you want a different device name on the broker.
#define MQTT_TOPIC_BASE "fan_controller"

// Connects to the broker configured in secrets.h, publishes fan status to
// MQTT_TOPIC_BASE "/status", accepts remote control commands on
// MQTT_TOPIC_BASE "/set", and accepts OTA firmware URLs (plain text,
// http:// or https://) on MQTT_TOPIC_BASE "/ota/set". Call after
// wifi_conn_init().
void mqtt_app_start(void);
