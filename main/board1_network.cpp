#include "board1_network.h"

#include <atomic>
#include <cstring>

#include "board1_agent_client.h"
#include "dev_secrets.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

namespace {

constexpr const char* TAG = "B1_NET";
// Light calibration traffic is the high-frequency path. Once the backend is
// known online, a 30-second health cadence leaves BLE/Wi-Fi coexistence airtime
// for the one-second photoresistor reports.
constexpr uint32_t kHealthPeriodMs = 30000;

bool s_prepared = false;
bool s_started = false;
std::atomic<bool> s_wifi_online{false};
std::atomic<bool> s_agent_online{false};
std::atomic<bool> s_health_task_started{false};

esp_err_t InitNvs() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "erase NVS");
        err = nvs_flash_init();
    }
    return err;
}

void HealthTask(void*) {
    bool last_online = false;
    while (true) {
        if (Board1AgentVisionUploadActive()) {
            // Do not queue a health request ahead of a JPEG that is waiting for
            // the one shared HTTP slot.
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }
        if (!s_wifi_online.load(std::memory_order_acquire)) {
            s_agent_online.store(false, std::memory_order_release);
            last_online = false;
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        Board1HttpResult result = {};
        const esp_err_t err = Board1AgentHealthCheck(&result);
        const bool online = err == ESP_OK;
        s_agent_online.store(online, std::memory_order_release);
        if (online && !last_online) {
            ESP_LOGI(TAG, "backend health OK (HTTP %d)", result.http_status);
        } else if (!online) {
            ESP_LOGW(TAG, "backend health failed: result=%s http=%d",
                     esp_err_to_name(err), result.http_status);
        }
        last_online = online;
        vTaskDelay(pdMS_TO_TICKS(kHealthPeriodMs));
    }
}

void EnsureHealthTask() {
    if (s_health_task_started.exchange(true, std::memory_order_acq_rel)) return;
    if (xTaskCreate(&HealthTask, "b1_health", 5120, nullptr, 4, nullptr) !=
        pdPASS) {
        s_health_task_started.store(false, std::memory_order_release);
        ESP_LOGE(TAG, "health task allocation failed");
    }
}

void WifiEvent(void*, esp_event_base_t base, int32_t id, void*) {
    if (base != WIFI_EVENT) return;
    if (id == WIFI_EVENT_STA_START) {
        (void)esp_wifi_connect();
    } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
        s_wifi_online.store(false, std::memory_order_release);
        s_agent_online.store(false, std::memory_order_release);
        ESP_LOGW(TAG, "Wi-Fi disconnected; reconnecting");
        (void)esp_wifi_connect();
    }
}

void IpEvent(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base != IP_EVENT || id != IP_EVENT_STA_GOT_IP || !data) return;
    const auto* event = static_cast<const ip_event_got_ip_t*>(data);
    char ipv4[16] = {};
    esp_ip4addr_ntoa(&event->ip_info.ip, ipv4, sizeof(ipv4));
    s_wifi_online.store(true, std::memory_order_release);
    ESP_LOGI(TAG, "Wi-Fi connected, IPv4=%s", ipv4);
    EnsureHealthTask();
}

}  // namespace

esp_err_t Board1NetworkPrepare() {
    if (s_prepared) return ESP_ERR_INVALID_STATE;
    if (BOARD1_DEV_WIFI_SSID[0] == '\0') {
        ESP_LOGE(TAG,
                 "BOARD1_DEV_WIFI_SSID is empty; create main/dev_secrets.local.h");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(InitNvs(), TAG, "initialize NVS");
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "initialize TCP/IP");
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    if (!esp_netif_create_default_wifi_sta()) return ESP_ERR_NO_MEM;

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&config), TAG, "initialize Wi-Fi");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(
                            WIFI_EVENT, ESP_EVENT_ANY_ID, &WifiEvent, nullptr),
                        TAG, "register Wi-Fi events");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(
                            IP_EVENT, IP_EVENT_STA_GOT_IP, &IpEvent, nullptr),
                        TAG, "register IP events");
    s_prepared = true;
    return ESP_OK;
}

esp_err_t Board1NetworkStart() {
    if (!s_prepared || s_started) return ESP_ERR_INVALID_STATE;
    wifi_config_t config = {};
    strncpy(reinterpret_cast<char*>(config.sta.ssid), BOARD1_DEV_WIFI_SSID,
            sizeof(config.sta.ssid) - 1U);
    strncpy(reinterpret_cast<char*>(config.sta.password),
            BOARD1_DEV_WIFI_PASSWORD, sizeof(config.sta.password) - 1U);
    config.sta.pmf_cfg.capable = true;

    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG,
                        "set Wi-Fi RAM storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG,
                        "set Wi-Fi STA mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &config), TAG,
                        "set Wi-Fi credentials");
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG,
                        "disable Wi-Fi power save");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start Wi-Fi");
    s_started = true;
    ESP_LOGI(TAG, "Wi-Fi STA started with local development credentials");
    return ESP_OK;
}

bool Board1NetworkWifiOnline() {
    return s_wifi_online.load(std::memory_order_acquire);
}

bool Board1NetworkAgentOnline() {
    return s_agent_online.load(std::memory_order_acquire);
}
