#pragma once

#include <stdbool.h>

// Kicks off a background task that downloads and flashes the firmware at
// `url` (http:// or https://) via esp_https_ota, then reboots on success.
// Returns immediately; a request is ignored if an OTA is already running.
void ota_update_start(const char *url);

// True while a download/flash is in progress.
bool ota_update_in_progress(void);

// Marks the currently running app as good, cancelling the rollback that a
// freshly OTA'd image boots into. Call once the new firmware has proven
// itself (e.g. after the first successful MQTT connection); if this is
// never called and the app doesn't come up cleanly, the bootloader reverts
// to the previous slot on the next boot.
void ota_update_confirm_boot_ok(void);
