#ifndef WIFI_INIT_H
#define WIFI_INIT_H

#include "esp_err.h"

// Start WiFi (non-blocking). Connects in the background, keeps retrying while the AP is
// unreachable, and starts/stops the network services (NTP, WebSocket) with the connection.
esp_err_t wifi_init_start(void);

#endif // WIFI_INIT_H
