#include "radar_wifi_manager.h"

#include <cstring>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "radar_platform.h"
#include "system_state.h"
#include "tasks_manager.h"

static const char *TAG = "wifi_manager";
static WiFiManagerSnapshot gWifiState = {};
static char gSsid[33] = {};
static char gPassword[65] = {};
static constexpr uint32_t WIFI_MANAGER_MAX_SAVED_NETWORKS = 10U;
typedef struct {
    char ssid[33];
    char password[65];
} SavedWiFiCredential;
static SavedWiFiCredential gSavedNetworks[WIFI_MANAGER_MAX_SAVED_NETWORKS] = {};
static uint32_t gSavedNetworkCount = 0U;
static WiFiManagerConfigResult gLastConfigResult = WIFI_MANAGER_CONFIG_OK;
static esp_netif_t *gStaNetif = nullptr;
static EventGroupHandle_t gWifiEventGroup = nullptr;
static bool gEspNetifInitialized = false;
static bool gWifiDriverInitialized = false;
static bool gEventHandlersRegistered = false;
static TaskHandle_t gReconnectTaskHandle = nullptr;
static SemaphoreHandle_t gWifiOperationMutex = nullptr;
static volatile bool gManualConfigActive = false;
static volatile bool gScanInProgress = false;
static volatile bool gWifiConnecting = false;  // WiFi 连接中标志
static volatile bool gWifiAssociated = false;

static constexpr EventBits_t WIFI_CONNECTED_BIT = BIT0;
static constexpr EventBits_t WIFI_FAIL_BIT = BIT1;
static constexpr EventBits_t WIFI_ASSOCIATED_BIT = BIT2;
static constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000;
static constexpr uint32_t WIFI_DHCP_TIMEOUT_MS = 30000;
static constexpr uint32_t WIFI_RECONNECT_INTERVAL_MS = 3000;
static constexpr uint32_t WIFI_QUICK_RECONNECT_INTERVAL_MS = 1000;
static constexpr uint32_t WIFI_QUICK_RECONNECT_MAX = 3;
static constexpr uint32_t WIFI_SCAN_MAX_RETRIES = 3;
static constexpr uint32_t WIFI_SCAN_RESET_DELAY_MS = 200;
static constexpr uint32_t WIFI_SCAN_RESTART_DELAY_MS = 120;
static constexpr uint32_t WIFI_SCAN_RETRY_DELAY_MS = 250;
static constexpr uint32_t WIFI_SCAN_CACHE_TTL_MS = 30000;
static constexpr uint32_t WIFI_OPERATION_MUTEX_TIMEOUT_MS = 5000;
static constexpr int8_t WIFI_MIN_RSSI_THRESHOLD = -128;
static const char *WIFI_NVS_NAMESPACE = "wifi_cfg";
static const char *WIFI_NVS_KEY_SSID = "ssid";
static const char *WIFI_NVS_KEY_PASS = "pass";
static uint32_t gQuickReconnectCount = 0U;
static uint64_t gLastReconnectAttemptMs = 0U;
static WiFiScanRecord gLastScanRecords[16] = {};
static uint32_t gLastScanRecordCount = 0U;
static uint64_t gLastScanUpdatedMs = 0U;

static void wifi_manager_set_state_internal(WiFiManagerState state);

static WiFiManagerState wifi_manager_idle_state_after_operation(void)
{
    if (gManualConfigActive) {
        return WIFI_MANAGER_CONFIGURING;
    }
    return gWifiState.connected ? WIFI_MANAGER_CONNECTED : WIFI_MANAGER_DISCONNECTED;
}

static void wifi_manager_release_operation_mutex(void)
{
    if (gWifiOperationMutex != nullptr) {
        xSemaphoreGive(gWifiOperationMutex);
    }
}

static bool wifi_manager_find_cached_scan_result(const char *ssid,
                                                 int8_t *rssi,
                                                 bool *signalTooWeak)
{
    if (ssid == nullptr || ssid[0] == '\0' || gLastScanRecordCount == 0U ||
        gLastScanUpdatedMs == 0U ||
        (radar_now_ms() - gLastScanUpdatedMs) > WIFI_SCAN_CACHE_TTL_MS) {
        return false;
    }

    for (uint32_t i = 0; i < gLastScanRecordCount; ++i) {
        if (std::strcmp(gLastScanRecords[i].ssid, ssid) != 0) {
            continue;
        }
        if (rssi != nullptr) {
            *rssi = gLastScanRecords[i].rssi;
        }
        if (signalTooWeak != nullptr) {
            *signalTooWeak = gLastScanRecords[i].rssi < WIFI_MIN_RSSI_THRESHOLD;
        }
        return gLastScanRecords[i].rssi >= WIFI_MIN_RSSI_THRESHOLD;
    }

    return false;
}

static void wifi_manager_update_scan_cache(const WiFiScanRecord *records, uint32_t count)
{
    if (records == nullptr || count == 0U) {
        return;
    }

    const uint32_t copyCount =
        count < (sizeof(gLastScanRecords) / sizeof(gLastScanRecords[0]))
            ? count
            : (sizeof(gLastScanRecords) / sizeof(gLastScanRecords[0]));
    std::memset(gLastScanRecords, 0, sizeof(gLastScanRecords));
    for (uint32_t i = 0; i < copyCount; ++i) {
        gLastScanRecords[i] = records[i];
    }
    gLastScanRecordCount = copyCount;
    gLastScanUpdatedMs = radar_now_ms();
}

static const char *wifi_manager_authmode_to_string(wifi_auth_mode_t authmode)
{
    switch (authmode) {
    case WIFI_AUTH_OPEN:
        return "open";
    case WIFI_AUTH_WEP:
        return "WEP";
    case WIFI_AUTH_WPA_PSK:
        return "WPA";
    case WIFI_AUTH_WPA2_PSK:
        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:
        return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE:
        return "WPA2-EAP";
    case WIFI_AUTH_WPA3_PSK:
        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:
        return "WPA2/WPA3";
    default:
        return "unknown";
    }
}

static bool wifi_manager_find_saved_password(const char *ssid, char *password, size_t password_size)
{
    if (ssid == nullptr || password == nullptr || password_size == 0U) {
        return false;
    }

    for (uint32_t i = 0; i < gSavedNetworkCount; ++i) {
        if (std::strcmp(gSavedNetworks[i].ssid, ssid) == 0) {
            std::strncpy(password, gSavedNetworks[i].password, password_size - 1U);
            password[password_size - 1U] = '\0';
            return true;
        }
    }

    return false;
}

static void wifi_manager_copy_active_credentials(const char *ssid, const char *password)
{
    std::strncpy(gSsid, ssid, sizeof(gSsid) - 1U);
    gSsid[sizeof(gSsid) - 1U] = '\0';
    std::strncpy(gPassword, password, sizeof(gPassword) - 1U);
    gPassword[sizeof(gPassword) - 1U] = '\0';
    std::strncpy(gWifiState.ssid, gSsid, sizeof(gWifiState.ssid) - 1U);
    gWifiState.ssid[sizeof(gWifiState.ssid) - 1U] = '\0';
}

static void wifi_manager_make_indexed_key(char *buffer,
                                          size_t buffer_size,
                                          const char *prefix,
                                          uint32_t index)
{
    snprintf(buffer, buffer_size, "%s%u", prefix, (unsigned)index);
}

static bool wifi_manager_prepare_scan_radio(bool force_reset)
{
    if (force_reset) {
        ESP_LOGI(TAG, "reset wifi radio before scan");
        (void)esp_wifi_disconnect();
        gWifiState.connected = 0U;
        gWifiState.rssi = -127;
        gWifiState.ip[0] = '\0';
        radar_sleep_ms(WIFI_SCAN_RESET_DELAY_MS);

        const esp_err_t stopErr = esp_wifi_stop();
        if (stopErr != ESP_OK && stopErr != ESP_ERR_WIFI_NOT_STARTED) {
            ESP_LOGW(TAG, "esp_wifi_stop before scan failed: %s", esp_err_to_name(stopErr));
        }
        radar_sleep_ms(WIFI_SCAN_RESTART_DELAY_MS);
    }

    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK && err != ESP_ERR_WIFI_MODE && err != ESP_ERR_WIFI_STATE) {
        ESP_LOGE(TAG, "esp_wifi_set_mode before scan failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_wifi_start();
    if (err != ESP_OK && err != ESP_ERR_WIFI_STATE) {
        ESP_LOGE(TAG, "esp_wifi_start before scan failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_wifi_set_ps(WIFI_PS_NONE);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "wifi power save disabled");
    }

    radar_sleep_ms(WIFI_SCAN_RESTART_DELAY_MS);
    return true;
}

/**
 * @brief 使用指定的 SSID 和密码连接 WiFi
 * 
 * 关键改进：
 * 1. 添加状态机保护，避免并发连接冲突
 * 2. 对 ESP_ERR_WIFI_STATE 进行容忍处理
 * 3. 移除 ESP_ERROR_CHECK，改用普通错误处理
 * 4. 添加互斥锁保护，确保 WiFi 操作原子性
 * 
 * @param ssid - WiFi SSID
 * @param password - WiFi 密码
 * @return true - 连接成功
 * @return false - 连接失败或状态不允许
 */
static bool wifi_manager_connect_with_credentials(const char *ssid, const char *password)
{
    // 参数检查
    if (ssid == nullptr || ssid[0] == '\0') {
        ESP_LOGW(TAG, "wifi connect skipped: empty ssid");
        return false;
    }

    // 如果有互斥锁，先拿锁
    if (gWifiOperationMutex != nullptr) {
        if (xSemaphoreTake(gWifiOperationMutex,
                           pdMS_TO_TICKS(WIFI_OPERATION_MUTEX_TIMEOUT_MS)) != pdTRUE) {
            ESP_LOGW(TAG, "wifi connect skipped: operation mutex busy");
            return false;
        }
    }

    // 状态保护：如果已经在连接，直接返回
    if (gWifiState.state == WIFI_MANAGER_CONNECTING) {
        ESP_LOGW(TAG, "wifi connect skipped: already connecting");
        wifi_manager_release_operation_mutex();
        return false;
    }

    // 状态保护：如果正在扫描，直接返回
    if (gScanInProgress) {
        ESP_LOGW(TAG, "wifi connect skipped: scan in progress");
        wifi_manager_release_operation_mutex();
        return false;
    }

    // 设置状态为 CONNECTING
    wifi_manager_set_state_internal(WIFI_MANAGER_CONNECTING);
    gWifiConnecting = true;  // 一进入连接流程就设上，让 BLE 全程让路
    gWifiAssociated = false;
    gWifiState.connected = 0U;
    gWifiState.ip[0] = '\0';
    gWifiState.rssi = -127;

    // 复制到全局缓冲区（保持原有逻辑）
    wifi_manager_copy_active_credentials(ssid, password);

    (void)esp_wifi_disconnect();
    radar_sleep_ms(100);

    if (gWifiEventGroup != nullptr) {
        xEventGroupClearBits(gWifiEventGroup,
                             WIFI_CONNECTED_BIT | WIFI_FAIL_BIT | WIFI_ASSOCIATED_BIT);
    }

    // 准备 WiFi 配置
    wifi_config_t wifiConfig = {};
    std::strncpy(reinterpret_cast<char *>(wifiConfig.sta.ssid),
                 gSsid,
                 sizeof(wifiConfig.sta.ssid) - 1U);
    std::strncpy(reinterpret_cast<char *>(wifiConfig.sta.password),
                 gPassword,
                 sizeof(wifiConfig.sta.password) - 1U);
    wifiConfig.sta.threshold.authmode = WIFI_AUTH_OPEN;
    wifiConfig.sta.pmf_cfg.capable = true;
    wifiConfig.sta.pmf_cfg.required = false;

    // 设置模式：容忍 ESP_ERR_WIFI_STATE
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK && err != ESP_ERR_WIFI_STATE) {
        ESP_LOGE(TAG, "esp_wifi_set_mode failed: %s", esp_err_to_name(err));
        gWifiConnecting = false;
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        wifi_manager_release_operation_mutex();
        return false;
    }

    // 设置配置：容忍 ESP_ERR_WIFI_STATE
    err = esp_wifi_set_config(WIFI_IF_STA, &wifiConfig);
    if (err != ESP_OK) {
        if (err == ESP_ERR_WIFI_STATE) {
            ESP_LOGW(TAG, "esp_wifi_set_config skipped: station busy/connecting");
        } else {
            ESP_LOGE(TAG, "esp_wifi_set_config failed: %s", esp_err_to_name(err));
        }
        gWifiConnecting = false;
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        wifi_manager_release_operation_mutex();
        return false;
    }

    // 启动 WiFi：容忍 ESP_ERR_WIFI_STATE
    err = esp_wifi_start();
    if (err != ESP_OK && err != ESP_ERR_WIFI_STATE) {
        ESP_LOGE(TAG, "esp_wifi_start failed for ssid=%s: %s", gSsid, esp_err_to_name(err));
        gWifiConnecting = false;
        wifi_manager_set_state_internal(WIFI_MANAGER_ERROR);
        wifi_manager_release_operation_mutex();
        return false;
    }

    // 关闭 WiFi 省电模式，提高连接稳定性
    err = esp_wifi_set_ps(WIFI_PS_NONE);
    err = esp_wifi_set_ps(WIFI_PS_NONE);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "wifi power save disabled");
    }

    // 发起连接：容忍 ESP_ERR_WIFI_STATE
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        if (err == ESP_ERR_WIFI_STATE) {
            ESP_LOGW(TAG, "esp_wifi_connect skipped: station busy/connecting");
        } else {
            ESP_LOGE(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(err));
        }
        gWifiConnecting = false;
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        wifi_manager_release_operation_mutex();
        return false;
    }

    // 释放锁（等待连接结果时不持锁）
    wifi_manager_release_operation_mutex();

    // 检查事件组
    if (gWifiEventGroup == nullptr) {
        ESP_LOGE(TAG, "wifi event group missing");
        gWifiConnecting = false;
        wifi_manager_set_state_internal(WIFI_MANAGER_ERROR);
        return false;
    }

    // 等待连接结果
    EventBits_t bits = xEventGroupWaitBits(gWifiEventGroup,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT | WIFI_ASSOCIATED_BIT,
                                           pdTRUE,
                                           pdFALSE,
                                           pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS));

    if ((bits & WIFI_CONNECTED_BIT) != 0U) {
        ESP_LOGI(TAG, "wifi connected to ssid=%s", gSsid);
        return true;
    }

    if ((bits & WIFI_FAIL_BIT) != 0U) {
        ESP_LOGW(TAG, "wifi connect fail ssid=%s", gSsid);
        gWifiConnecting = false;
        gWifiAssociated = false;
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        return false;
    }

    if ((bits & WIFI_ASSOCIATED_BIT) != 0U || gWifiAssociated) {
        ESP_LOGW(TAG, "wifi associated with ssid=%s, waiting for ip", gSsid);
        bits = xEventGroupWaitBits(gWifiEventGroup,
                                   WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                   pdTRUE,
                                   pdFALSE,
                                   pdMS_TO_TICKS(WIFI_DHCP_TIMEOUT_MS));
        if ((bits & WIFI_CONNECTED_BIT) != 0U) {
            ESP_LOGI(TAG, "wifi connected to ssid=%s", gSsid);
            return true;
        }
        if ((bits & WIFI_FAIL_BIT) == 0U && gWifiAssociated) {
            ESP_LOGW(TAG, "wifi dhcp timeout ssid=%s, keep associated station running", gSsid);
            gWifiConnecting = false;
            wifi_manager_set_state_internal(WIFI_MANAGER_CONNECTING);
            return true;
        }
    }

    ESP_LOGW(TAG, "wifi connect timeout/fail ssid=%s", gSsid);
    gWifiConnecting = false;
    gWifiAssociated = false;
    wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
    return false;
}

static void wifi_manager_set_state_internal(WiFiManagerState state)
{
    gWifiState.state = state;
    gWifiState.last_state_change_ms = radar_now_ms();

    switch (state) {
    case WIFI_MANAGER_CONNECTED:
        setNetworkStatus(NET_CONNECTED);
        break;
    case WIFI_MANAGER_SCANNING:
    case WIFI_MANAGER_CONNECTING:
    case WIFI_MANAGER_CONFIGURING:
        setNetworkStatus(NET_CONNECTING);
        break;
    case WIFI_MANAGER_DISCONNECTED:
    case WIFI_MANAGER_IDLE:
    case WIFI_MANAGER_INITIALIZED:
        setNetworkStatus(NET_DISCONNECTED);
        break;
    case WIFI_MANAGER_ERROR:
        setNetworkStatus(NET_DISCONNECTED);
        break;
    default:
        setNetworkStatus(NET_INITIAL);
        break;
    }
}

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)arg;
    (void)event_data;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        WiFiEvent(TASK_WIFI_EVENT_STA_START);
        ESP_LOGI(TAG, "wifi sta started");
        return;
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_CONNECTED) {
        gWifiAssociated = true;
        WiFiEvent(TASK_WIFI_EVENT_STA_CONNECTED);
        if (gWifiEventGroup != nullptr) {
            xEventGroupSetBits(gWifiEventGroup, WIFI_ASSOCIATED_BIT);
        }
        ESP_LOGI(TAG, "wifi sta connected");
        return;
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        gWifiState.rssi = -127;
        gWifiState.connected = 0U;
        gWifiAssociated = false;
        gWifiConnecting = false;  // 连接失败/断开，清除标志
        gWifiState.rssi = -127;
        gWifiState.ip[0] = '\0';
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        WiFiEvent(TASK_WIFI_EVENT_STA_DISCONNECTED);
        if (gWifiEventGroup != nullptr) {
            xEventGroupSetBits(gWifiEventGroup, WIFI_FAIL_BIT);
        }
        ESP_LOGW(TAG, "wifi disconnected");
        return;
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        gWifiState.connected = 1U;
        gWifiAssociated = true;
        wifi_manager_set_state_internal(WIFI_MANAGER_CONNECTED);
        gWifiConnecting = false;  // 连接成功，清除标志
        gQuickReconnectCount = 0U;
        gQuickReconnectCount = 0U;
        gLastReconnectAttemptMs = 0U;
        WiFiEvent(TASK_WIFI_EVENT_STA_GOT_IP);

        wifi_ap_record_t apInfo = {};
        if (esp_wifi_sta_get_ap_info(&apInfo) == ESP_OK) {
            gWifiState.rssi = static_cast<int8_t>(apInfo.rssi);
        }

        esp_netif_ip_info_t ipInfo = {};
        if (gStaNetif != nullptr && esp_netif_get_ip_info(gStaNetif, &ipInfo) == ESP_OK) {
            snprintf(gWifiState.ip,
                     sizeof(gWifiState.ip),
                     IPSTR,
                     IP2STR(&ipInfo.ip));
        }

        if (gWifiEventGroup != nullptr) {
            xEventGroupSetBits(gWifiEventGroup, WIFI_CONNECTED_BIT);
        }
        ESP_LOGI(TAG,
                 "wifi got ip, ssid=%s ip=%s rssi=%d",
                 gSsid,
                 gWifiState.ip,
                 static_cast<int>(gWifiState.rssi));
    }
}

static void wifi_reconnect_task(void *parameter)
{
    (void)parameter;

    while (true) {
        const bool shouldReconnect =
            gWifiState.initialized != 0U &&
            gWifiState.has_credentials != 0U &&
            gWifiState.connected == 0U &&
            !gWifiAssociated &&
            !gManualConfigActive &&
            !gScanInProgress &&
            gWifiState.state != WIFI_MANAGER_CONNECTING &&
            gWifiState.state != WIFI_MANAGER_CONFIGURING &&
            gWifiState.state != WIFI_MANAGER_ERROR;

        if (shouldReconnect) {
            const uint64_t nowMs = radar_now_ms();
            const uint32_t retryInterval =
                gQuickReconnectCount < WIFI_QUICK_RECONNECT_MAX
                    ? WIFI_QUICK_RECONNECT_INTERVAL_MS
                    : WIFI_RECONNECT_INTERVAL_MS;

            if (gLastReconnectAttemptMs == 0U ||
                nowMs - gLastReconnectAttemptMs >= retryInterval) {
                gLastReconnectAttemptMs = nowMs;
                if (gQuickReconnectCount < WIFI_QUICK_RECONNECT_MAX) {
                    ++gQuickReconnectCount;
                    ESP_LOGI(TAG,
                             "background wifi quick reconnect attempt %u/%u",
                             (unsigned)gQuickReconnectCount,
                             (unsigned)WIFI_QUICK_RECONNECT_MAX);
                } else {
                    ESP_LOGI(TAG, "background wifi reconnect attempt");
                }

                if (wifi_manager_connect()) {
                    gQuickReconnectCount = 0U;
                    gLastReconnectAttemptMs = 0U;
                }
            }
        } else if (gWifiState.connected != 0U) {
            gQuickReconnectCount = 0U;
            gLastReconnectAttemptMs = 0U;
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static bool wifi_manager_ensure_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool wifi_manager_load_credentials_from_nvs(void)
{
    gSavedNetworkCount = 0U;

    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return false;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs open for read failed: %s", esp_err_to_name(err));
        return false;
    }

    for (uint32_t i = 0; i < WIFI_MANAGER_MAX_SAVED_NETWORKS; ++i) {
        char ssidKey[16] = {};
        char passKey[16] = {};
        wifi_manager_make_indexed_key(ssidKey, sizeof(ssidKey), "wifi_", i);
        wifi_manager_make_indexed_key(passKey, sizeof(passKey), "pass_", i);

        size_t ssidLen = sizeof(gSavedNetworks[i].ssid);
        size_t passLen = sizeof(gSavedNetworks[i].password);
        esp_err_t ssidErr = nvs_get_str(handle, ssidKey, gSavedNetworks[i].ssid, &ssidLen);
        if (ssidErr != ESP_OK) {
            continue;
        }

        esp_err_t passErr = nvs_get_str(handle, passKey, gSavedNetworks[i].password, &passLen);
        if (passErr != ESP_OK) {
            gSavedNetworks[i].ssid[0] = '\0';
            continue;
        }

        ++gSavedNetworkCount;
    }

    if (gSavedNetworkCount == 0U) {
        size_t ssidLen = sizeof(gSsid);
        size_t passLen = sizeof(gPassword);
        err = nvs_get_str(handle, WIFI_NVS_KEY_SSID, gSsid, &ssidLen);
        if (err == ESP_OK) {
            err = nvs_get_str(handle, WIFI_NVS_KEY_PASS, gPassword, &passLen);
        }
        if (err == ESP_OK) {
            wifi_manager_copy_active_credentials(gSsid, gPassword);
            std::strncpy(gSavedNetworks[0].ssid, gSsid, sizeof(gSavedNetworks[0].ssid) - 1U);
            std::strncpy(gSavedNetworks[0].password, gPassword, sizeof(gSavedNetworks[0].password) - 1U);
            gSavedNetworkCount = 1U;
        }
    } else {
        wifi_manager_copy_active_credentials(gSavedNetworks[0].ssid, gSavedNetworks[0].password);
    }

    gWifiState.has_credentials = gSavedNetworkCount > 0U ? 1U : 0U;
    nvs_close(handle);
    if (gSavedNetworkCount > 0U) {
        ESP_LOGI(TAG, "loaded %u wifi credential set(s) from nvs, active ssid=%s",
                 (unsigned)gSavedNetworkCount,
                 gSsid);
        return true;
    }
    return false;
}

static bool wifi_manager_save_credentials_to_nvs(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs open for write failed: %s", esp_err_to_name(err));
        return false;
    }

    for (uint32_t i = 0; i < WIFI_MANAGER_MAX_SAVED_NETWORKS && err == ESP_OK; ++i) {
        char ssidKey[16] = {};
        char passKey[16] = {};
        wifi_manager_make_indexed_key(ssidKey, sizeof(ssidKey), "wifi_", i);
        wifi_manager_make_indexed_key(passKey, sizeof(passKey), "pass_", i);

        if (i < gSavedNetworkCount && gSavedNetworks[i].ssid[0] != '\0') {
            err = nvs_set_str(handle, ssidKey, gSavedNetworks[i].ssid);
            if (err == ESP_OK) {
                err = nvs_set_str(handle, passKey, gSavedNetworks[i].password);
            }
        } else {
            esp_err_t ssidErr = nvs_erase_key(handle, ssidKey);
            if (ssidErr != ESP_OK && ssidErr != ESP_ERR_NVS_NOT_FOUND) {
                err = ssidErr;
            }
            if (err == ESP_OK) {
                esp_err_t passErr = nvs_erase_key(handle, passKey);
                if (passErr != ESP_OK && passErr != ESP_ERR_NVS_NOT_FOUND) {
                    err = passErr;
                }
            }
        }
    }
    if (err == ESP_OK) {
        err = nvs_set_str(handle, WIFI_NVS_KEY_SSID, gSsid);
    }
    if (err == ESP_OK) {
        err = nvs_set_str(handle, WIFI_NVS_KEY_PASS, gPassword);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "saving wifi credentials failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "saved %u wifi credential set(s) to nvs, active ssid=%s",
             (unsigned)gSavedNetworkCount,
             gSsid);
    return true;
}

bool wifi_manager_clear_credentials(void)
{
    if (!wifi_manager_ensure_nvs()) {
        return false;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs open for clear failed: %s", esp_err_to_name(err));
        return false;
    }

    err = nvs_erase_key(handle, WIFI_NVS_KEY_SSID);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        esp_err_t passErr = nvs_erase_key(handle, WIFI_NVS_KEY_PASS);
        if (passErr != ESP_OK && passErr != ESP_ERR_NVS_NOT_FOUND) {
            err = passErr;
        }
    }
    for (uint32_t i = 0; i < WIFI_MANAGER_MAX_SAVED_NETWORKS && err == ESP_OK; ++i) {
        char ssidKey[16] = {};
        char passKey[16] = {};
        wifi_manager_make_indexed_key(ssidKey, sizeof(ssidKey), "wifi_", i);
        wifi_manager_make_indexed_key(passKey, sizeof(passKey), "pass_", i);

        esp_err_t ssidErr = nvs_erase_key(handle, ssidKey);
        if (ssidErr != ESP_OK && ssidErr != ESP_ERR_NVS_NOT_FOUND) {
            err = ssidErr;
            break;
        }

        esp_err_t passErr = nvs_erase_key(handle, passKey);
        if (passErr != ESP_OK && passErr != ESP_ERR_NVS_NOT_FOUND) {
            err = passErr;
            break;
        }
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "clearing wifi credentials failed: %s", esp_err_to_name(err));
        return false;
    }

    gSsid[0] = '\0';
    gPassword[0] = '\0';
    gWifiState.ssid[0] = '\0';
    gWifiState.has_credentials = 0U;
    gWifiState.reconnect_attempts = 0U;
    gQuickReconnectCount = 0U;
    gLastReconnectAttemptMs = 0U;
    gSavedNetworkCount = 0U;
    std::memset(gSavedNetworks, 0, sizeof(gSavedNetworks));
    wifi_manager_disconnect();
    ESP_LOGI(TAG, "wifi credentials cleared");
    return true;
}

uint32_t wifi_manager_scan_networks(WiFiScanRecord *records, uint32_t max_records)
{
    if (records == nullptr || max_records == 0U || !gWifiState.initialized) {
        return 0U;
    }

    if (gWifiOperationMutex != nullptr &&
        xSemaphoreTake(gWifiOperationMutex,
                       pdMS_TO_TICKS(WIFI_OPERATION_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "wifi scan skipped because wifi operation is busy");
        return 0U;
    }

    if (gWifiConnecting) {
        ESP_LOGW(TAG, "wifi scan skipped because wifi connect is in progress");
        wifi_manager_release_operation_mutex();
        return 0U;
    }

    gScanInProgress = true;
    wifi_manager_set_state_internal(WIFI_MANAGER_SCANNING);

    wifi_scan_config_t scanConfig = {};
    scanConfig.show_hidden = true;
    scanConfig.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    // Keep active scan timing at ESP-IDF defaults when BLE is enabled; custom
    // timing is rejected by the WiFi/Bluetooth coexistence layer.

    if (!wifi_manager_prepare_scan_radio(true)) {
        gScanInProgress = false;
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        wifi_manager_release_operation_mutex();
        return 0U;
    }

    uint16_t apCount = 0U;
    esp_err_t err = ESP_FAIL;
    for (uint32_t retry = 0U; retry < WIFI_SCAN_MAX_RETRIES; ++retry) {
        if (retry > 0U) {
            ESP_LOGI(TAG, "wifi scan retry %u/%u", (unsigned)retry, (unsigned)WIFI_SCAN_MAX_RETRIES);
            if (!wifi_manager_prepare_scan_radio(false)) {
                err = ESP_FAIL;
                break;
            }
        }

        err = esp_wifi_scan_start(&scanConfig, true);
        if (err == ESP_OK) {
            err = esp_wifi_scan_get_ap_num(&apCount);
            if (err == ESP_OK && apCount > 0U) {
                break;
            }
        }
        
        // 如果是 STATE 错误，说明正在连接中，直接退出
        if (err == ESP_ERR_WIFI_STATE) {
            ESP_LOGW(TAG, "wifi scan skipped because sta is connecting");
            gScanInProgress = false;
            wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
            wifi_manager_release_operation_mutex();
            return 0U;
        }
        
        ESP_LOGW(TAG,
                 "wifi scan attempt %u failed/empty: %s",
                 (unsigned)(retry + 1U),
                 esp_err_to_name(err));
        radar_sleep_ms(WIFI_SCAN_RETRY_DELAY_MS);
    }

    if (err != ESP_OK || apCount == 0U) {
        ESP_LOGW(TAG, "wifi scan failed after retries, resetting station radio");
        (void)esp_wifi_stop();
        radar_sleep_ms(100);
        (void)esp_wifi_set_mode(WIFI_MODE_STA);
        (void)esp_wifi_start();
        gScanInProgress = false;
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        wifi_manager_release_operation_mutex();
        return 0U;
    }

    wifi_ap_record_t apRecords[16] = {};
    uint16_t fetchCount = apCount > 16U ? 16U : apCount;
    err = esp_wifi_scan_get_ap_records(&fetchCount, apRecords);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_scan_get_ap_records failed: %s", esp_err_to_name(err));
        gScanInProgress = false;
        wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
        wifi_manager_release_operation_mutex();
        return 0U;
    }

    uint32_t copyCount = 0U;
    for (uint16_t i = 0; i < fetchCount && copyCount < max_records; ++i) {
        if (apRecords[i].rssi < WIFI_MIN_RSSI_THRESHOLD) {
            continue;
        }

        std::strncpy(records[copyCount].ssid,
                     reinterpret_cast<const char *>(apRecords[i].ssid),
                     sizeof(records[copyCount].ssid) - 1U);
        records[copyCount].ssid[sizeof(records[copyCount].ssid) - 1U] = '\0';
        records[copyCount].rssi = static_cast<int8_t>(apRecords[i].rssi);
        records[copyCount].channel = static_cast<uint8_t>(apRecords[i].primary);
        std::strncpy(records[copyCount].encryption,
                     wifi_manager_authmode_to_string(apRecords[i].authmode),
                     sizeof(records[copyCount].encryption) - 1U);
        records[copyCount].encryption[sizeof(records[copyCount].encryption) - 1U] = '\0';
        ++copyCount;
    }

    gScanInProgress = false;
    wifi_manager_set_state_internal(wifi_manager_idle_state_after_operation());
    wifi_manager_release_operation_mutex();
    wifi_manager_update_scan_cache(records, copyCount);
    ESP_LOGI(TAG, "wifi scan finished with %u AP records", (unsigned)copyCount);
    return copyCount;
}

uint32_t wifi_manager_get_saved_networks(WiFiSavedNetwork *networks, uint32_t max_networks)
{
    if (networks == nullptr || max_networks == 0U || gSavedNetworkCount == 0U) {
        return 0U;
    }

    const uint32_t copyCount = gSavedNetworkCount < max_networks ? gSavedNetworkCount : max_networks;
    for (uint32_t i = 0; i < copyCount; ++i) {
        std::strncpy(networks[i].ssid, gSavedNetworks[i].ssid, sizeof(networks[i].ssid) - 1U);
        networks[i].ssid[sizeof(networks[i].ssid) - 1U] = '\0';
    }
    return copyCount;
}

bool wifi_manager_has_saved_network(const char *ssid)
{
    if (ssid == nullptr || ssid[0] == '\0') {
        return false;
    }

    for (uint32_t i = 0; i < gSavedNetworkCount; ++i) {
        if (std::strcmp(gSavedNetworks[i].ssid, ssid) == 0) {
            return true;
        }
    }

    return false;
}

bool wifi_manager_remove_saved_network(const char *ssid)
{
    if (ssid == nullptr || ssid[0] == '\0') {
        return false;
    }

    uint32_t removeIndex = WIFI_MANAGER_MAX_SAVED_NETWORKS;
    for (uint32_t i = 0; i < gSavedNetworkCount; ++i) {
        if (std::strcmp(gSavedNetworks[i].ssid, ssid) == 0) {
            removeIndex = i;
            break;
        }
    }

    if (removeIndex >= gSavedNetworkCount) {
        return false;
    }

    for (uint32_t i = removeIndex; i + 1U < gSavedNetworkCount; ++i) {
        gSavedNetworks[i] = gSavedNetworks[i + 1U];
    }
    if (gSavedNetworkCount > 0U) {
        --gSavedNetworkCount;
        std::memset(&gSavedNetworks[gSavedNetworkCount], 0, sizeof(gSavedNetworks[gSavedNetworkCount]));
    }

    if (std::strcmp(gSsid, ssid) == 0) {
        gSsid[0] = '\0';
        gPassword[0] = '\0';
        if (gSavedNetworkCount > 0U) {
            wifi_manager_copy_active_credentials(gSavedNetworks[0].ssid, gSavedNetworks[0].password);
        }
    }

    wifi_manager_set_credentials_present(gSavedNetworkCount > 0U ? 1U : 0U);
    return wifi_manager_save_credentials_to_nvs();
}

static bool wifi_manager_ensure_stack(void)
{
    if (!wifi_manager_ensure_nvs()) {
        return false;
    }

    if (!gEspNetifInitialized) {
        ESP_ERROR_CHECK(esp_netif_init());
        esp_err_t err = esp_event_loop_create_default();
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "event loop init failed: %s", esp_err_to_name(err));
            return false;
        }
        gEspNetifInitialized = true;
    }

    if (gStaNetif == nullptr) {
        gStaNetif = esp_netif_create_default_wifi_sta();
        if (gStaNetif == nullptr) {
            ESP_LOGE(TAG, "failed to create default wifi sta netif");
            return false;
        }
    }

    if (gWifiEventGroup == nullptr) {
        gWifiEventGroup = xEventGroupCreate();
        if (gWifiEventGroup == nullptr) {
            ESP_LOGE(TAG, "failed to create wifi event group");
            return false;
        }
    }

    if (gWifiOperationMutex == nullptr) {
        gWifiOperationMutex = xSemaphoreCreateMutex();
        if (gWifiOperationMutex == nullptr) {
            ESP_LOGE(TAG, "failed to create wifi operation mutex");
            return false;
        }
    }

    if (!gWifiDriverInitialized) {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t err = esp_wifi_init(&cfg);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
            return false;
        }
        gWifiDriverInitialized = true;
    }

    if (!gEventHandlersRegistered) {
        ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,
                                                   ESP_EVENT_ANY_ID,
                                                   &wifi_event_handler,
                                                   nullptr));
        ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,
                                                   IP_EVENT_STA_GOT_IP,
                                                   &wifi_event_handler,
                                                   nullptr));
        gEventHandlersRegistered = true;
    }

    return true;
}

bool wifi_manager_init(void)
{
    if (gWifiState.initialized) {
        return true;
    }

    if (!wifi_manager_ensure_stack()) {
        wifi_manager_set_state_internal(WIFI_MANAGER_ERROR);
        system_state_set_error(1U);
        return false;
    }

    gWifiState.initialized = 1U;
    gWifiState.connected = 0U;
    gWifiState.has_credentials = 0U;
    gWifiState.rssi = -127;
    gWifiState.reconnect_attempts = 0U;
    gSavedNetworkCount = 0U;
    std::memset(gSavedNetworks, 0, sizeof(gSavedNetworks));
    gWifiState.ssid[0] = '\0';
    gSsid[0] = '\0';
    gPassword[0] = '\0';
    (void)wifi_manager_load_credentials_from_nvs();
    wifi_manager_set_state_internal(WIFI_MANAGER_INITIALIZED);
    system_state_set_wifi_ready(1U);

    if (gReconnectTaskHandle == nullptr) {
        xTaskCreate(wifi_reconnect_task,
                    "wifi_reconnect_task",
                    6144,
                    nullptr,
                    2,
                    &gReconnectTaskHandle);
    }

    ESP_LOGI(TAG, "minimal wifi manager initialized");
    return true;
}

bool wifi_manager_is_initialized(void)
{
    return gWifiState.initialized != 0U;
}

bool wifi_manager_is_connected(void)
{
    return gWifiState.connected != 0U;
}

// 返回 WiFi 是否正在连接中（scan/auth/connect 阶段）
bool wifi_manager_is_connecting(void)
{
    return gWifiConnecting;
}

WiFiManagerState wifi_manager_get_state(void)
{
    return gWifiState.state;
}

WiFiManagerSnapshot wifi_manager_get_snapshot(void)
{
    return gWifiState;
}

WiFiManagerConfigResult wifi_manager_get_last_config_result(void)
{
    return gLastConfigResult;
}

void wifi_manager_set_credentials_present(uint8_t present)
{
    gWifiState.has_credentials = present ? 1U : 0U;
}

bool wifi_manager_set_credentials(const char *ssid, const char *password)
{
    if (ssid == nullptr || password == nullptr || ssid[0] == '\0') {
        ESP_LOGW(TAG, "wifi credentials rejected: empty ssid or null input");
        return false;
    }

    uint32_t targetIndex = gSavedNetworkCount;
    for (uint32_t i = 0; i < gSavedNetworkCount; ++i) {
        if (std::strcmp(gSavedNetworks[i].ssid, ssid) == 0) {
            targetIndex = i;
            break;
        }
    }

    if (targetIndex >= WIFI_MANAGER_MAX_SAVED_NETWORKS) {
        targetIndex = WIFI_MANAGER_MAX_SAVED_NETWORKS - 1U;
    }

    std::strncpy(gSavedNetworks[targetIndex].ssid, ssid, sizeof(gSavedNetworks[targetIndex].ssid) - 1U);
    gSavedNetworks[targetIndex].ssid[sizeof(gSavedNetworks[targetIndex].ssid) - 1U] = '\0';
    std::strncpy(gSavedNetworks[targetIndex].password, password, sizeof(gSavedNetworks[targetIndex].password) - 1U);
    gSavedNetworks[targetIndex].password[sizeof(gSavedNetworks[targetIndex].password) - 1U] = '\0';

    if (targetIndex == gSavedNetworkCount && gSavedNetworkCount < WIFI_MANAGER_MAX_SAVED_NETWORKS) {
        ++gSavedNetworkCount;
    }

    wifi_manager_copy_active_credentials(ssid, password);
    wifi_manager_set_credentials_present(1U);
    wifi_manager_set_state_internal(WIFI_MANAGER_CONFIGURING);

    if (!wifi_manager_save_credentials_to_nvs()) {
        ESP_LOGW(TAG, "wifi credentials stored in memory but not persisted");
    }

    ESP_LOGI(TAG, "wifi credentials stored for ssid=%s", gSsid);
    return true;
}

bool wifi_manager_configure_and_connect(const char *ssid, const char *password)
{
    gLastConfigResult = WIFI_MANAGER_CONFIG_BUSY;
    if (!gWifiState.initialized || ssid == nullptr || ssid[0] == '\0') {
        return false;
    }

    gManualConfigActive = true;
    wifi_manager_set_state_internal(WIFI_MANAGER_CONFIGURING);

    esp_err_t stopScanErr = esp_wifi_scan_stop();
    if (stopScanErr != ESP_OK && stopScanErr != ESP_ERR_WIFI_NOT_STARTED &&
        stopScanErr != ESP_ERR_WIFI_STATE) {
        ESP_LOGW(TAG, "esp_wifi_scan_stop during manual config failed: %s",
                 esp_err_to_name(stopScanErr));
    }
    gScanInProgress = false;
    (void)esp_wifi_disconnect();
    gWifiConnecting = false;

    char actualPassword[65] = {};
    if (password != nullptr && password[0] != '\0') {
        std::strncpy(actualPassword, password, sizeof(actualPassword) - 1U);
    } else {
        (void)wifi_manager_find_saved_password(ssid, actualPassword, sizeof(actualPassword));
    }

    bool networkFound = false;
    bool signalTooWeak = false;
    int8_t foundRssi = -127;

    networkFound = wifi_manager_find_cached_scan_result(ssid, &foundRssi, &signalTooWeak);
    if (networkFound) {
        ESP_LOGI(TAG, "manual wifi config using cached scan ssid=%s rssi=%d", ssid, (int)foundRssi);
    } else {
        WiFiScanRecord scanRecords[16] = {};
        const uint32_t scanCount = wifi_manager_scan_networks(scanRecords, 16U);
        for (uint32_t i = 0; i < scanCount; ++i) {
            if (std::strcmp(scanRecords[i].ssid, ssid) == 0) {
                foundRssi = scanRecords[i].rssi;
                if (scanRecords[i].rssi >= WIFI_MIN_RSSI_THRESHOLD) {
                    networkFound = true;
                    break;
                }
                signalTooWeak = true;
            }
        }
    }

    if (!networkFound) {
        ESP_LOGW(TAG,
                 "manual wifi config target not usable ssid=%s found_rssi=%d weak=%s",
                 ssid,
                 (int)foundRssi,
                 signalTooWeak ? "yes" : "no");
        gManualConfigActive = false;
        gLastConfigResult = signalTooWeak ? WIFI_MANAGER_CONFIG_SIGNAL_WEAK
                                          : WIFI_MANAGER_CONFIG_SSID_NOT_FOUND;
        wifi_manager_set_state_internal(WIFI_MANAGER_DISCONNECTED);
        return false;
    }

    const bool connected = wifi_manager_connect_with_credentials(ssid, actualPassword);
    if (connected) {
        if (!wifi_manager_set_credentials(ssid, actualPassword)) {
            ESP_LOGW(TAG, "manual wifi connected but credential persistence failed ssid=%s", ssid);
            gLastConfigResult = WIFI_MANAGER_CONFIG_STORAGE_FAIL;
            gManualConfigActive = false;
            wifi_manager_set_state_internal(WIFI_MANAGER_CONNECTED);
            return false;
        }
        gManualConfigActive = false;
        gQuickReconnectCount = 0U;
        gLastReconnectAttemptMs = 0U;
        gLastConfigResult = WIFI_MANAGER_CONFIG_OK;
        wifi_manager_set_state_internal(gWifiState.connected != 0U
                                            ? WIFI_MANAGER_CONNECTED
                                            : WIFI_MANAGER_CONNECTING);
        return true;
    }

    gManualConfigActive = false;
    gLastConfigResult = WIFI_MANAGER_CONFIG_WRONG_PASSWORD;
    wifi_manager_set_state_internal(WIFI_MANAGER_DISCONNECTED);
    return false;
}

bool wifi_manager_connect(void)
{
    if (!gWifiState.initialized) {
        ESP_LOGW(TAG, "wifi connect requested before init");
        return false;
    }

    if (!gWifiState.has_credentials) {
        wifi_manager_set_state_internal(WIFI_MANAGER_CONFIGURING);
        ESP_LOGW(TAG, "wifi connect requested without credentials");
        return false;
    }

    if (gWifiState.connected) {
        return true;
    }

    WiFiScanRecord scanRecords[16] = {};
    const uint32_t scanCount = wifi_manager_scan_networks(scanRecords, 16U);

    if (scanCount > 0U && gSavedNetworkCount > 0U) {
        struct CandidateNetwork {
            uint32_t saved_index;
            int8_t rssi;
        };

        CandidateNetwork candidates[WIFI_MANAGER_MAX_SAVED_NETWORKS] = {};
        uint32_t candidateCount = 0U;

        for (uint32_t savedIndex = 0; savedIndex < gSavedNetworkCount; ++savedIndex) {
            for (uint32_t scanIndex = 0; scanIndex < scanCount; ++scanIndex) {
                if (std::strcmp(gSavedNetworks[savedIndex].ssid, scanRecords[scanIndex].ssid) == 0 &&
                    scanRecords[scanIndex].rssi >= WIFI_MIN_RSSI_THRESHOLD) {
                    candidates[candidateCount].saved_index = savedIndex;
                    candidates[candidateCount].rssi = scanRecords[scanIndex].rssi;
                    ++candidateCount;
                    break;
                }
            }
        }

        for (uint32_t i = 0; i + 1U < candidateCount; ++i) {
            for (uint32_t j = 0; j + 1U < candidateCount - i; ++j) {
                if (candidates[j].rssi < candidates[j + 1U].rssi) {
                    const CandidateNetwork temp = candidates[j];
                    candidates[j] = candidates[j + 1U];
                    candidates[j + 1U] = temp;
                }
            }
        }

        for (uint32_t i = 0; i < candidateCount; ++i) {
            const uint32_t savedIndex = candidates[i].saved_index;
            ESP_LOGI(TAG,
                     "trying saved network match ssid=%s rssi=%d",
                     gSavedNetworks[savedIndex].ssid,
                     (int)candidates[i].rssi);
            if (wifi_manager_connect_with_credentials(gSavedNetworks[savedIndex].ssid,
                                                      gSavedNetworks[savedIndex].password)) {
                return true;
            }
        }
    }

    ESP_LOGI(TAG,
             "wifi reconnect skipped: no saved network visible in scan (scan_count=%u saved_count=%u)",
             (unsigned)scanCount,
             (unsigned)gSavedNetworkCount);
    return false;
}

void wifi_manager_disconnect(void)
{
    if (gWifiDriverInitialized) {
        esp_wifi_disconnect();
    }
    gWifiState.connected = 0U;
    gWifiState.rssi = -127;
    gWifiState.ip[0] = '\0';
    if (gWifiState.has_credentials != 0U) {
        gWifiState.reconnect_attempts = 0U;
    }
    gQuickReconnectCount = 0U;
    gLastReconnectAttemptMs = 0U;
    wifi_manager_set_state_internal(WIFI_MANAGER_DISCONNECTED);
    WiFiEvent(TASK_WIFI_EVENT_STA_STOP);
    ESP_LOGI(TAG, "wifi disconnected");
}

const char *wifi_manager_get_ssid(void)
{
    return gSsid;
}
