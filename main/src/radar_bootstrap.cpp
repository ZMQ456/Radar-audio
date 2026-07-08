#include "radar_bootstrap.h"

#include <cstdio>
#include <cstdint>
#include <inttypes.h>

#include "app_config.h"
#include "ble_manager.h"
#include "device_identity.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "mqtt_manager.h"
#include "radar_manager.h"
#include "system_state.h"
#include "tasks_manager.h"

static const char *TAG = "radar_bootstrap";
static bool gRadarBootstrapStarted = false;

static void configure_radar_log_levels(void)
{
#if !APP_RADAR_LOGS_ENABLED
    static const char *kRadarLogTags[] = {
        "radar_bootstrap",
        "radar_manager",
        "radar_uart",
        "influx_manager",
        "device_identity",
        "device_command",
    };

    for (const char *tag : kRadarLogTags) {
        esp_log_level_set(tag, ESP_LOG_NONE);
    }

    esp_log_level_set("ble_manager", ESP_LOG_INFO);
    esp_log_level_set("mqtt_manager", ESP_LOG_INFO);
    esp_log_level_set("tasks_manager", ESP_LOG_WARN);
    esp_log_level_set("wifi_manager", ESP_LOG_WARN);
#endif
}

bool radar_bootstrap_is_started(void)
{
    return gRadarBootstrapStarted;
}

bool radar_bootstrap_start(void)
{
    configure_radar_log_levels();

    if (gRadarBootstrapStarted) {
        return true;
    }

    system_state_init();

    if (!device_identity_init()) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "device identity init failed");
        return false;
    }

    const SystemStateSnapshot bootState = system_state_get_snapshot();
    const uint32_t deviceSnHi = static_cast<uint32_t>(bootState.device_sn >> 32);
    const uint32_t deviceSnLo = static_cast<uint32_t>(bootState.device_sn & 0xFFFFFFFFULL);
    ESP_LOGI(TAG,
             "starting radar bootstrap device_id=%u device_sn=0x%08x%08x",
             (unsigned)bootState.current_device_id,
             (unsigned)deviceSnHi,
             (unsigned)deviceSnLo);

#if APP_RADAR_BLE_PREINIT_ENABLED
    ESP_LOGI(TAG,
             "preinit BLE before WiFi free_internal=%u free_psram=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    if (!ble_manager_init()) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "BLE preinit failed");
        return false;
    }
#endif

    if (!initRadarManager()) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "radar manager init failed");
        return false;
    }

    if (!initAllTasks()) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "task init failed");
        return false;
    }

    char mqttClientId[64] = {};
#if APP_RADAR_MQTT_ENABLED
    if (!mqtt_manager_init()) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "mqtt manager init failed");
        return false;
    }

    if (APP_MQTT_CLIENT_ID[0] != '\0') {
        std::snprintf(mqttClientId, sizeof(mqttClientId), "%s", APP_MQTT_CLIENT_ID);
    } else if (!radar_manager_get_default_mqtt_client_id(mqttClientId, sizeof(mqttClientId))) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "default mqtt client id build failed");
        return false;
    }

    if (!mqtt_manager_configure(APP_MQTT_BROKER_URI, mqttClientId)) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "mqtt manager configure failed");
        return false;
    }
#else
    std::snprintf(mqttClientId, sizeof(mqttClientId), "disabled");
    system_state_set_mqtt_ready(0U);
    ESP_LOGI(TAG, "radar mqtt disabled for Radar-first build");
#endif

    system_state_set_phase(SYSTEM_PHASE_RUNNING);
    gRadarBootstrapStarted = true;
    ESP_LOGI(TAG, "radar bootstrap complete mqtt_client_id=%s", mqttClientId);
    return true;
}
