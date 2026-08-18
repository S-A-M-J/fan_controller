#pragma once

#include "esp_err.h"

// Brings up NVS-backed WiFi in station mode and connects using the
// credentials in secrets.h. Reconnects automatically on disconnect.
esp_err_t wifi_conn_init(void);
