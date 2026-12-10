// Updates the ESP-Hosted firmware on the board's ESP32-C6 (the Wi-Fi chip) from the P4.
//
// The P4 talks to the C6 through ESP-Hosted, and both sides must run the same major
// version. A matching C6 image is built into this firmware (esp32/c6_firmware/); the
// web page's "Update Wi-Fi chip" button sends it to the C6 over the same link, then
// restarts the board so both chips start fresh on the new version.
#pragma once

#include "esp_err.h"
#include "esp_http_server.h"

// Registers GET /api/c6 (versions and update progress) and POST /api/c6/update.
esp_err_t c6_update_register(httpd_handle_t server);
