#include "antenna_link.h"
#include "websocket_client.h"
#include "radio/radio_subjects.h"
#include "radio/radio_subject_updater.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include <atomic>

static const char *TAG = "ANTENNA_LINK";

static constexpr uint32_t TASK_STACK_SIZE = 5120;  // In PSRAM: this task never writes flash
static constexpr UBaseType_t TASK_PRIORITY = 3;
static constexpr BaseType_t TASK_CORE = 0;         // Away from LVGL and the CAT parser
static constexpr TickType_t START_RETRY_TICKS = pdMS_TO_TICKS(5000);

#ifdef CONFIG_ANTENNA_APP_HEARTBEAT_ENABLE
static constexpr TickType_t IDLE_TICKS = pdMS_TO_TICKS(CONFIG_ANTENNA_APP_HEARTBEAT_INTERVAL * 1000);
#else
static constexpr TickType_t IDLE_TICKS = portMAX_DELAY;  // The server pushes every change
#endif

// What callers want. Kept as state rather than a queue of commands, so quick toggling while
// the task is waiting on the network ends in the last state asked for.
static std::atomic<bool> s_enabled{false};
static std::atomic<bool> s_network_up{false};
static std::atomic<uint8_t> s_requested_antenna{0};  // 0 = none

static TaskHandle_t s_task = nullptr;

static void wake_task(void)
{
    if (s_task != nullptr) {
        xTaskNotifyGive(s_task);
    }
}

static esp_err_t start_client(void)
{
    esp_err_t ret = websocket_client_init();
    if (ret == ESP_OK) {
        ret = websocket_client_start();
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Start failed, will retry: %s", esp_err_to_name(ret));
        websocket_client_cleanup();
    }
    return ret;
}

static void send_selection(uint8_t antenna_id)
{
    if (websocket_client_is_connected() &&
        websocket_client_select_antenna_default(antenna_id) == ESP_OK) {
        return;
    }

    ESP_LOGW(TAG, "Antenna %u not selected", antenna_id);
    radio_subject_notify_async(&radio_antenna_state_subject);

    if (!websocket_client_is_connected()) {
        websocket_client_trigger_reconnection();
        // Taps made while that was waiting would only abort the new attempt
        s_requested_antenna.store(0);
    }
}

static void antenna_link_task(void *arg)
{
    (void)arg;
    bool running = false;

    while (true) {
        const bool wanted = s_enabled.load() && s_network_up.load();
        if (wanted && !running) {
            running = start_client() == ESP_OK;
        } else if (!wanted && running) {
            websocket_client_cleanup();
            running = false;
        }

        const uint8_t antenna_id = s_requested_antenna.exchange(0);
        if (antenna_id != 0 && running) {
            send_selection(antenna_id);
        }

        const TickType_t wait = (wanted && !running) ? START_RETRY_TICKS : IDLE_TICKS;
        const bool woken = ulTaskNotifyTake(pdTRUE, wait) != 0;
        if (!woken && websocket_client_is_connected()) {
            websocket_client_get_status();
        }
    }
}

esp_err_t antenna_link_init(void)
{
    if (s_task != nullptr) {
        return ESP_OK;
    }
    if (xTaskCreatePinnedToCoreWithCaps(antenna_link_task, "antenna_link", TASK_STACK_SIZE, nullptr, TASK_PRIORITY,
                                        &s_task, TASK_CORE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create task");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void antenna_link_set_enabled(bool enabled)
{
    s_enabled.store(enabled);
    wake_task();
}

void antenna_link_set_network_up(bool up)
{
    s_network_up.store(up);
    wake_task();
}

void antenna_link_select(uint8_t antenna_id)
{
    s_requested_antenna.store(antenna_id);
    wake_task();
}
