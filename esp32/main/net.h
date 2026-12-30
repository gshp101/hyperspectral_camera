// Wi-Fi (through the ESP32-C6 co-processor) and network time.
#pragma once

#include <stdbool.h>
#include "esp_err.h"

// Picks the Wi-Fi mode at boot from the hub switch (Kconfig HSI_WIFI_MODE_GPIO):
//  - hub: runs the scanner's own access point; clients join it and browse to
//    http://192.168.4.1/
//  - station: joins the configured network. If that fails (or no SSID is set),
//    falls back to hub mode so the scanner can still be reached.
// Either way it also answers at http://<HSI_HOSTNAME>.local/ (mDNS).
esp_err_t net_init(void);
bool net_is_station(void);
// "station", "hub", or "hub (fallback)" when joining the network failed.
const char *net_mode(void);
const char *net_ip(void);
