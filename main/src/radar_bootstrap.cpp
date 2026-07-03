#include "radar_bootstrap.h"

#include <cstdio>
#include <inttypes.h>

#include "app_config.h"
#include "device_identity.h"
#include "esp_log.h"
#include "mqtt_manager.h"
#include "radar_manager.h"
#include "system_state.h"
#include "tasks_manager.h"

static const char *TAG = "radar_bootstrap";
static bool gRadarBootstrapStarted = false;

bool radar_bootstrap_is_started(void)
{
    return gRadarBootstrapStarted;
}

bool radar_bootstrap_start(void)
{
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
    ESP_LOGI(TAG,
             "starting radar bootstrap device_id=%u device_sn=%" PRIu64,
             (unsigned)bootState.current_device_id,
             bootState.device_sn);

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

    if (!mqtt_manager_init()) {
        system_state_set_error(1U);
        ESP_LOGE(TAG, "mqtt manager init failed");
        return false;
    }

    char mqttClientId[64] = {};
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

    system_state_set_phase(SYSTEM_PHASE_RUNNING);
    gRadarBootstrapStarted = true;
    ESP_LOGI(TAG, "radar bootstrap complete mqtt_client_id=%s", mqttClientId);
    return true;
}
