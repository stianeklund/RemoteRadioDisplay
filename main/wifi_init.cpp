#include "wifi_init.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "ntp_client.h"  // Start NTP once we have network
#include "websocket_client.h"  // Start WebSocket client once we have network
#include "mdns.h"  // For mDNS cleanup
#include "settings_storage.h"  // For antenna switch setting

#define WIFI_SSID CONFIG_ESP_WIFI_SSID
#define WIFI_PASS CONFIG_ESP_WIFI_PASSWORD

// Reconnect policy: CONFIG_ESP_MAXIMUM_RETRY immediate attempts, then one attempt per
// interval for as long as the AP is away. Never give up: the unit runs unattended and
// has to survive a router reboot.
static constexpr int FAST_RETRY_COUNT = CONFIG_ESP_MAXIMUM_RETRY;
static constexpr uint64_t RECONNECT_INTERVAL_US = 10ULL * 1000ULL * 1000ULL;

ESP_EVENT_DEFINE_BASE(WIFI_RECONNECT_EVENT);

static const char *TAG = "wifi_init";
static esp_timer_handle_t s_reconnect_timer = NULL;
static bool s_wifi_started = false;

// Only touched from the event loop task
static int s_retry_num = 0;
static bool s_network_services_started = false;

static void event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);
static void reconnect_timer_cb(void *arg);

esp_err_t wifi_init_start(void)
{
    if (s_wifi_started) {
        ESP_LOGW(TAG, "WiFi already started");
        return ESP_OK;
    }

    const esp_timer_create_args_t reconnect_timer_args = {
        .callback = reconnect_timer_cb,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_reconnect",
        .skip_unhandled_events = true,
    };
    esp_err_t ret = esp_timer_create(&reconnect_timer_args, &s_reconnect_timer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create WiFi reconnect timer: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, NULL, &instance_got_ip));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_RECONNECT_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .scan_method = WIFI_ALL_CHANNEL_SCAN,
            .threshold = {
                .authmode = WIFI_AUTH_WPA2_PSK,
            },
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    s_wifi_started = true;
    ESP_LOGI(TAG, "WiFi started (non-blocking), connecting to SSID:%s", WIFI_SSID);

    return ESP_OK;
}

static void schedule_reconnect(void)
{
    if (esp_timer_is_active(s_reconnect_timer)) {
        return;
    }
    esp_err_t ret = esp_timer_start_once(s_reconnect_timer, RECONNECT_INTERVAL_US);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to schedule WiFi reconnect: %s", esp_err_to_name(ret));
    }
}

// Hands the attempt to the event loop task instead of connecting here: on ESP32-P4
// esp_wifi_connect() is a blocking RPC to the C6, and the esp_timer task also drives
// the LVGL tick.
static void reconnect_timer_cb(void *arg)
{
    (void)arg;
    if (esp_event_post(WIFI_RECONNECT_EVENT, 0, NULL, 0, 0) != ESP_OK) {
        schedule_reconnect();  // Event queue full, try again next interval
    }
}

static void connect_to_ap(void)
{
    // A synchronous failure produces no DISCONNECTED event, so schedule the next attempt here
    esp_err_t ret = esp_wifi_connect();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(ret));
        schedule_reconnect();
    }
}

static void stop_network_services(void)
{
    deinit_ntp_client();
    websocket_client_stop();
    mdns_free();
    ESP_LOGI(TAG, "NTP, WebSocket and mDNS stopped due to WiFi disconnect");
}

static void event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) 
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        connect_to_ap();
    } else if (event_base == WIFI_RECONNECT_EVENT) {
        connect_to_ap();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *event = (const wifi_event_sta_disconnected_t *) event_data;
        if (s_retry_num < FAST_RETRY_COUNT) {
            s_retry_num++;
            ESP_LOGI(TAG, "WiFi disconnected (reason %d), retry %d/%d", event->reason, s_retry_num, FAST_RETRY_COUNT);
            connect_to_ap();
        } else {
            ESP_LOGI(TAG, "WiFi disconnected (reason %d), next retry in %llu s", event->reason,
                     RECONNECT_INTERVAL_US / 1000000ULL);
            schedule_reconnect();
        }

        // Every failed attempt also lands here; only tear down what an IP address brought up
        if (s_network_services_started) {
            s_network_services_started = false;
            stop_network_services();
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        s_network_services_started = true;

        // Initialize and start NTP as soon as we have an IP address
        esp_err_t ntp_ret = init_ntp_client();
        if (ntp_ret != ESP_OK) {
            ESP_LOGW(TAG, "NTP client init on IP event failed: %s", esp_err_to_name(ntp_ret));
        } else {
            ESP_LOGI(TAG, "NTP client started after IP acquisition");
        }
        
        // Initialize and start WebSocket client for antenna control (if enabled in settings)
        user_settings_t settings;
        esp_err_t set_ret = settings_load(&settings);

        if (set_ret == ESP_OK && settings.antenna_switch_enabled) {
            ESP_LOGI(TAG, "Antenna switch enabled in settings - initializing WebSocket client");
            esp_err_t ws_ret = websocket_client_init();
            if (ws_ret == ESP_OK) {
                ws_ret = websocket_client_start();
                if (ws_ret != ESP_OK) {
                    ESP_LOGW(TAG, "WebSocket client start failed: %s", esp_err_to_name(ws_ret));
                } else {
                    ESP_LOGI(TAG, "WebSocket client started after IP acquisition");
                }
            } else {
                ESP_LOGW(TAG, "WebSocket client init failed: %s", esp_err_to_name(ws_ret));
            }
        } else {
            if (set_ret != ESP_OK) {
                ESP_LOGW(TAG, "Failed to load settings for antenna switch check: %s", esp_err_to_name(set_ret));
            } else {
                ESP_LOGI(TAG, "Antenna switch disabled in settings - WebSocket client NOT initialized");
            }
        }
    }
}
