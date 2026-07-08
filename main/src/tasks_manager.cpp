#include "tasks_manager.h"

#include <inttypes.h>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "app_config.h"
#include "ble_manager.h"
#include "ble_tlv_protocol.h"
#include "device_identity.h"
#include "device_command.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "emotion_analyzer_simple.h"
#include "radar_manager.h"
#include "sleep_analyzer.h"
#include "radar_platform.h"
#include "radar_uart.h"
#include "system_state.h"
#include "radar_wifi_manager.h"
#include "mqtt_manager.h"
#include "unified_signal.h"

#if APP_RADAR_INFLUX_ENABLED
#include "influx_manager.h"
#endif

static const char *TAG = "tasks_manager";

static TaskHandle_t radarCommandTaskHandle = nullptr;
static TaskHandle_t radarStatusTaskHandle = nullptr;
static TaskHandle_t radarAnalysisTaskHandle = nullptr;
static TaskHandle_t deviceConsoleTaskHandle = nullptr;
static TaskHandle_t bootButtonTaskHandle = nullptr;
static TaskHandle_t ledControlTaskHandle = nullptr;
static TaskHandle_t wifiMonitorTaskHandle = nullptr;
static TaskHandle_t bleConfigTaskHandle = nullptr;
static TaskHandle_t wifiConfigWorkerTaskHandle = nullptr;
static QueueHandle_t wifiConfigRequestQueue = nullptr;
static bool tasksInitialized = false;
TaskNetworkStatus currentNetworkStatus = NET_INITIAL;
static uint64_t gLastBlinkTimeMs = 0U;
static bool gLedState = false;
static uint32_t gBreatheValue = APP_LED_BREATHE_MIN;
static bool gBreatheIncreasing = true;
static bool gClearConfigRequested = false;
static bool gForceLedOff = false;
static bool gContinuousSendEnabled = false;
static bool gRadarSleepQueryEnabled = true;
static uint32_t gContinuousSendIntervalMs = 500U;
static uint64_t gLastContinuousCheckMs = 0U;
static uint64_t gLastMqttHeartbeatMs = 0U;
static uint64_t gLastMqttDailySendMs = 0U;
static uint64_t gLastMqttSleepSendMs = 0U;

#if APP_RADAR_INFLUX_ENABLED
static RadarReportSnapshot gLastInfluxDailySnapshot = {};
static bool gHasLastInfluxDailySnapshot = false;
static uint64_t gLastInfluxDailySendMs = 0U;
static uint64_t gLastInfluxSleepSendMs = 0U;
#endif

#define RADAR_BOOT_BUTTON_ENABLED (APP_BOOT_BUTTON_PIN >= 0 && APP_CONFIG_CLEAR_PIN >= 0)
#define RADAR_NETWORK_LED_ENABLED (APP_NETWORK_LED_PIN >= 0 && APP_CONFIG_CLEAR_PIN >= 0)

struct WiFiConfigRequest {
    uint8_t request_type;
    uint8_t cmd;
    uint8_t seq;
    char ssid[33];
    char password[65];
};

static constexpr uint8_t kWiFiRequestScan = 1U;
static constexpr uint8_t kWiFiRequestConfigure = 2U;

static constexpr uint32_t kMqttHeartbeatIntervalMs = 10000U;
static constexpr uint32_t kMqttDailyDataIntervalMs = 5000U;
static constexpr uint32_t kMqttSleepDataIntervalMs = 10000U;
static constexpr uint32_t kAnalysisStackLogIntervalMs = 30000U;

#if APP_RADAR_INFLUX_ENABLED
static constexpr uint32_t kInfluxDailyForceSendIntervalMs = 60000U;
static constexpr uint32_t kInfluxDailyMinSendIntervalMs = 1500U;
static constexpr uint32_t kInfluxSleepSendIntervalMs = 5000U;
#endif

static uint8_t wifi_status_to_ble(const WiFiManagerSnapshot &snapshot);
static void make_compact_mac(const char *mac, char *buffer, size_t bufferSize);
static bool send_ble_device_info_push_to_ble(void);
static bool send_ble_radar_status_push_to_ble(void);

static bool ble_streaming_allowed(void)
{
#if APP_RADAR_BLE_STREAM_AFTER_MQTT_CONNECTED
    return true;
#else
    return !mqtt_manager_is_connected();
#endif
}

static void task_watchdog_register_current(const char *task_name)
{
    const esp_err_t status = esp_task_wdt_status(nullptr);
    if (status == ESP_OK) {
        return;
    }
    if (status == ESP_ERR_INVALID_STATE) {
        return;
    }

    const esp_err_t err = esp_task_wdt_add(nullptr);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "watchdog add failed for %s: %s", task_name, esp_err_to_name(err));
    }
}

static void task_watchdog_reset_current(void)
{
    if (esp_task_wdt_status(nullptr) == ESP_OK) {
        (void)esp_task_wdt_reset();
    }
}

#if APP_RADAR_INFLUX_ENABLED
static bool influx_daily_snapshot_changed(const RadarReportSnapshot &currentData)
{
    if (!gHasLastInfluxDailySnapshot) {
        return true;
    }

    return currentData.presence != gLastInfluxDailySnapshot.presence ||
           currentData.motion != gLastInfluxDailySnapshot.motion ||
           currentData.distance != gLastInfluxDailySnapshot.distance ||
           currentData.sleep_state != gLastInfluxDailySnapshot.sleep_state ||
           currentData.pos_x != gLastInfluxDailySnapshot.pos_x ||
           currentData.pos_y != gLastInfluxDailySnapshot.pos_y ||
           currentData.pos_z != gLastInfluxDailySnapshot.pos_z ||
           currentData.heartbeat_waveform != gLastInfluxDailySnapshot.heartbeat_waveform ||
           currentData.breathing_waveform != gLastInfluxDailySnapshot.breathing_waveform ||
           currentData.abnormal_state != gLastInfluxDailySnapshot.abnormal_state ||
           currentData.bed_status != gLastInfluxDailySnapshot.bed_status ||
           currentData.struggle_alert != gLastInfluxDailySnapshot.struggle_alert ||
           currentData.no_one_alert != gLastInfluxDailySnapshot.no_one_alert ||
           currentData.heart_rate != gLastInfluxDailySnapshot.heart_rate ||
           currentData.breath_rate != gLastInfluxDailySnapshot.breath_rate;
}
#endif

// Continuous radar data is sent only through the BLE TLV stream channel.
static bool send_continuous_radar_tlv_to_ble(void)
{
    static uint8_t seq = 0U;
    const SensorData currentData = radar_manager_get_sensor_data();
    std::vector<uint8_t> payload;
    BleProto::appendTlvU32(payload, BleProto::TLV_TIMESTAMP, static_cast<uint32_t>(radar_now_ms()));
    BleProto::appendTlvU8(payload, BleProto::TLV_PRESENCE, currentData.presence);
    BleProto::appendTlvU16(payload, BleProto::TLV_HEART_RATE_X10, static_cast<uint16_t>(currentData.heart_rate * 10.0f));
    BleProto::appendTlvU16(payload, BleProto::TLV_BREATH_RATE_X10, static_cast<uint16_t>(currentData.breath_rate * 10.0f));
    BleProto::appendTlvU8(payload, BleProto::TLV_MOTION, currentData.motion);
    BleProto::appendTlvU16(payload, BleProto::TLV_DISTANCE_CM, currentData.distance);
    BleProto::appendTlvU8(payload, BleProto::TLV_HEART_WAVEFORM, static_cast<uint8_t>(currentData.heartbeat_waveform + 128));
    BleProto::appendTlvU8(payload, BleProto::TLV_BREATH_WAVEFORM, static_cast<uint8_t>(currentData.breathing_waveform + 128));
    BleProto::appendTlvU8(payload, BleProto::TLV_BODY_MOVEMENT, currentData.body_movement);
    return ble_manager_send_tlv_frame(BleProto::CMD_CONTINUOUS_PUSH,
                                      seq++,
                                      payload.data(),
                                      static_cast<uint16_t>(payload.size()));
}

static bool send_ble_radar_status_push_to_ble(void)
{
    const SensorData data = radar_manager_get_sensor_data();
    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_PRESENCE, data.presence);
    BleProto::appendTlvU8(payload, BleProto::TLV_MOTION, data.motion);
    BleProto::appendTlvU16(payload, BleProto::TLV_DISTANCE_CM, data.distance);
    BleProto::appendTlvI16(payload, BleProto::TLV_POS_X_MM, data.pos_x);
    BleProto::appendTlvI16(payload, BleProto::TLV_POS_Y_MM, data.pos_y);
    BleProto::appendTlvI16(payload, BleProto::TLV_POS_Z_MM, data.pos_z);
    BleProto::appendTlvU8(payload, BleProto::TLV_BODY_MOVEMENT, data.body_movement);
    return ble_manager_send_tlv_frame(BleProto::CMD_RADAR_STATUS_PUSH,
                                      0U,
                                      payload.data(),
                                      static_cast<uint16_t>(payload.size()));
}

static NetworkStatus to_system_network_status(TaskNetworkStatus status)
{
    switch (status) {
    case NET_CONNECTED:
        return NETWORK_STATUS_CONNECTED;
    case NET_CONNECTING:
        return NETWORK_STATUS_CONNECTING;
    case NET_DISCONNECTED:
        return NETWORK_STATUS_DISCONNECTED;
    case NET_INITIAL:
    default:
        return NETWORK_STATUS_INITIAL;
    }
}

void setNetworkStatus(TaskNetworkStatus status)
{
    currentNetworkStatus = status;
    if (status == NET_CONNECTED) {
        gBreatheValue = APP_LED_BREATHE_MIN;
        gBreatheIncreasing = true;
    }
    system_state_set_network_status(to_system_network_status(status));
}

void WiFiEvent(TaskWiFiEvent event)
{
    switch (event) {
    case TASK_WIFI_EVENT_STA_START:
        setNetworkStatus(NET_INITIAL);
        break;
    case TASK_WIFI_EVENT_STA_CONNECTED:
        setNetworkStatus(NET_CONNECTING);
        break;
    case TASK_WIFI_EVENT_STA_GOT_IP:
        setNetworkStatus(NET_CONNECTED);
        break;
    case TASK_WIFI_EVENT_STA_DISCONNECTED:
    case TASK_WIFI_EVENT_STA_STOP:
        setNetworkStatus(NET_DISCONNECTED);
        break;
    default:
        break;
    }
}

static void configure_boot_button_gpio(void)
{
#if RADAR_BOOT_BUTTON_ENABLED
    gpio_config_t config = {};
    config.pin_bit_mask = (1ULL << APP_BOOT_BUTTON_PIN);
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&config);
#endif
}

static void configure_led_gpio(void)
{
#if RADAR_NETWORK_LED_ENABLED
    ledc_timer_config_t timerConfig = {};
    timerConfig.speed_mode = LEDC_LOW_SPEED_MODE;
    timerConfig.duty_resolution = LEDC_TIMER_8_BIT;
    timerConfig.timer_num = LEDC_TIMER_0;
    timerConfig.freq_hz = 5000;
    timerConfig.clk_cfg = LEDC_AUTO_CLK;
    timerConfig.deconfigure = false;
    ledc_timer_config(&timerConfig);

    ledc_channel_config_t channelConfig = {};
    channelConfig.gpio_num = APP_NETWORK_LED_PIN;
    channelConfig.speed_mode = LEDC_LOW_SPEED_MODE;
    channelConfig.channel = LEDC_CHANNEL_0;
    channelConfig.intr_type = LEDC_INTR_DISABLE;
    channelConfig.timer_sel = LEDC_TIMER_0;
    channelConfig.duty = 0;
    channelConfig.hpoint = 0;
    ledc_channel_config(&channelConfig);

    gpio_config_t clearLedConfig = {};
    clearLedConfig.pin_bit_mask = (1ULL << APP_CONFIG_CLEAR_PIN);
    clearLedConfig.mode = GPIO_MODE_OUTPUT;
    clearLedConfig.pull_up_en = GPIO_PULLUP_DISABLE;
    clearLedConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    clearLedConfig.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&clearLedConfig);
    gpio_set_level((gpio_num_t)APP_CONFIG_CLEAR_PIN, 0);
#endif
}

static void set_network_led_duty(uint32_t duty)
{
#if RADAR_NETWORK_LED_ENABLED
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
#else
    (void)duty;
#endif
}

static void clearStoredConfig(void)
{
    ESP_LOGW(TAG, "clearing stored wifi/device configuration");
    (void)wifi_manager_clear_credentials();
    (void)device_identity_reset_device_id_default();
    (void)mqtt_manager_refresh_identity();
    setNetworkStatus(NET_DISCONNECTED);
    sendStatusToBLE();
}

void sendStatusToBLE(void)
{
    const bool sent = send_ble_device_info_push_to_ble();
    ESP_LOGI(TAG, "BLE device info TLV %s", sent ? "sent" : "prepared");
}
static void send_ble_tlv_result(uint8_t cmd, uint8_t seq, uint8_t resultCode)
{
    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, resultCode);
    (void)ble_manager_send_tlv_frame(cmd, seq, payload.data(), static_cast<uint16_t>(payload.size()));
}

static uint8_t wifi_status_to_ble(const WiFiManagerSnapshot &snapshot)
{
    if (snapshot.connected != 0U) {
        return BleProto::DeviceStatus::WIFI_CONNECTED;
    }
    if (snapshot.state == WIFI_MANAGER_CONNECTING ||
        snapshot.state == WIFI_MANAGER_CONFIGURING ||
        snapshot.state == WIFI_MANAGER_SCANNING) {
        return BleProto::DeviceStatus::WIFI_CONNECTING;
    }
    if (snapshot.state == WIFI_MANAGER_ERROR) {
        return BleProto::DeviceStatus::WIFI_FAILED;
    }
    return BleProto::DeviceStatus::WIFI_DISCONNECTED;
}

static uint8_t wifi_config_result_to_ble(WiFiManagerConfigResult result)
{
    switch (result) {
    case WIFI_MANAGER_CONFIG_OK:
        return BleProto::ErrorCode::SUCCESS;
    case WIFI_MANAGER_CONFIG_SCAN_TIMEOUT:
        return BleProto::ErrorCode::ERR_WIFI_SCAN_TIMEOUT;
    case WIFI_MANAGER_CONFIG_SSID_NOT_FOUND:
        return BleProto::ErrorCode::ERR_WIFI_SSID_NOT_FOUND;
    case WIFI_MANAGER_CONFIG_WRONG_PASSWORD:
        return BleProto::ErrorCode::ERR_WIFI_WRONG_PASSWORD;
    case WIFI_MANAGER_CONFIG_SIGNAL_WEAK:
        return BleProto::ErrorCode::ERR_WIFI_SIGNAL_WEAK;
    case WIFI_MANAGER_CONFIG_STORAGE_FAIL:
        return BleProto::ErrorCode::ERR_DEV_STORAGE_FAIL;
    case WIFI_MANAGER_CONFIG_BUSY:
    default:
        return BleProto::ErrorCode::ERR_WIFI_BUSY;
    }
}

static bool send_ble_device_info_push_to_ble(void)
{
    const DeviceIdentity identity = device_identity_get();
    const WiFiManagerSnapshot wifiSnapshot = wifi_manager_get_snapshot();
    const MqttManagerSnapshot mqttSnapshot = mqtt_manager_get_snapshot();
    char mac[24] = {};
    char mqttUsername[16] = {};
    (void)radar_manager_get_device_mac(mac, sizeof(mac));
    make_compact_mac(mac, mqttUsername, sizeof(mqttUsername));

    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, BleProto::ErrorCode::SUCCESS);
    BleProto::appendTlvString(payload, BleProto::TLV_PROTOCOL_VERSION, "1");
    BleProto::appendTlvString(payload, BleProto::TLV_FIRMWARE_VERSION, "esp-idf");
    BleProto::appendTlvString(payload, BleProto::TLV_DEVICE_TYPE, "radar_1.0");
    BleProto::appendTlvString(payload, BleProto::TLV_MAC_ADDRESS, mac);
    if (mqttUsername[0] != '\0') {
        BleProto::appendTlvString(payload, BleProto::TLV_MQTT_USERNAME, mqttUsername);
    }
    if (identity.device_sn != 0ULL) {
        BleProto::appendTlvU64(payload, BleProto::TLV_DEVICE_SN, identity.device_sn);
    }
    BleProto::appendTlvU8(payload, BleProto::TLV_WIFI_CONFIGURED, wifiSnapshot.has_credentials);
    BleProto::appendTlvU8(payload, BleProto::TLV_WIFI_CONNECTED, wifiSnapshot.connected);
    if (wifiSnapshot.connected != 0U) {
        BleProto::appendTlvString(payload, BleProto::TLV_IP_ADDRESS, wifiSnapshot.ip);
    }
    BleProto::appendTlvU8(payload, BleProto::TLV_WIFI_STATUS, wifi_status_to_ble(wifiSnapshot));
    BleProto::appendTlvU8(payload,
                          BleProto::TLV_MQTT_STATUS,
                          mqttSnapshot.connected != 0U
                              ? BleProto::DeviceStatus::DEV_MQTT_CONNECTED
                              : BleProto::DeviceStatus::DEV_MQTT_DISCONNECTED);
    return ble_manager_send_tlv_frame(BleProto::CMD_DEVICE_INFO_PUSH,
                                      0U,
                                      payload.data(),
                                      static_cast<uint16_t>(payload.size()));
}

static void send_ble_tlv_status(const BleManagerTlvFrame &frame)
{
    const DeviceIdentity identity = device_identity_get();
    const WiFiManagerSnapshot wifiSnapshot = wifi_manager_get_snapshot();
    const MqttManagerSnapshot mqttSnapshot = mqtt_manager_get_snapshot();
    char mac[24] = {};
    char mqttUsername[16] = {};
    (void)radar_manager_get_device_mac(mac, sizeof(mac));
    make_compact_mac(mac, mqttUsername, sizeof(mqttUsername));

    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, BleProto::ErrorCode::SUCCESS);
    BleProto::appendTlvString(payload, BleProto::TLV_PROTOCOL_VERSION, "1");
    BleProto::appendTlvString(payload, BleProto::TLV_FIRMWARE_VERSION, "esp-idf");
    BleProto::appendTlvString(payload, BleProto::TLV_DEVICE_TYPE, "radar_1.0");
    BleProto::appendTlvString(payload, BleProto::TLV_MAC_ADDRESS, mac);
    if (mqttUsername[0] != '\0') {
        BleProto::appendTlvString(payload, BleProto::TLV_MQTT_USERNAME, mqttUsername);
    }
    if (identity.device_sn != 0ULL) {
        BleProto::appendTlvU64(payload, BleProto::TLV_DEVICE_SN, identity.device_sn);
    }
    BleProto::appendTlvU8(payload, BleProto::TLV_WIFI_CONFIGURED, wifiSnapshot.has_credentials);
    BleProto::appendTlvU8(payload, BleProto::TLV_WIFI_CONNECTED, wifiSnapshot.connected);
    if (wifiSnapshot.connected != 0U) {
        BleProto::appendTlvString(payload, BleProto::TLV_IP_ADDRESS, wifiSnapshot.ip);
    }
    BleProto::appendTlvU8(payload, BleProto::TLV_WIFI_STATUS, wifi_status_to_ble(wifiSnapshot));
    BleProto::appendTlvU8(payload,
                          BleProto::TLV_MQTT_STATUS,
                          mqttSnapshot.connected != 0U
                              ? BleProto::DeviceStatus::DEV_MQTT_CONNECTED
                              : BleProto::DeviceStatus::DEV_MQTT_DISCONNECTED);
    BleProto::appendTlvU8(payload,
                          BleProto::TLV_RADAR_SLEEP_STATUS,
                          gRadarSleepQueryEnabled
                              ? BleProto::DeviceStatus::RADAR_SLEEP_QUERY_ENABLED
                              : BleProto::DeviceStatus::RADAR_SLEEP_QUERY_DISABLED);
    (void)ble_manager_send_tlv_frame(frame.cmd, frame.seq, payload.data(), static_cast<uint16_t>(payload.size()));
}

static void send_ble_tlv_radar_snapshot(const BleManagerTlvFrame &frame)
{
    const SensorData data = radar_manager_get_sensor_data();
    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, BleProto::ErrorCode::SUCCESS);
    BleProto::appendTlvU8(payload, BleProto::TLV_PRESENCE, data.presence);
    BleProto::appendTlvU16(payload, BleProto::TLV_HEART_RATE_X10, static_cast<uint16_t>(data.heart_rate * 10.0f));
    BleProto::appendTlvU16(payload, BleProto::TLV_BREATH_RATE_X10, static_cast<uint16_t>(data.breath_rate * 10.0f));
    BleProto::appendTlvU8(payload, BleProto::TLV_MOTION, data.motion);
    BleProto::appendTlvU8(payload, BleProto::TLV_SLEEP_STATE, data.sleep_state);
    BleProto::appendTlvU16(payload, BleProto::TLV_DISTANCE_CM, data.distance);
    BleProto::appendTlvI16(payload, BleProto::TLV_POS_X_MM, data.pos_x);
    BleProto::appendTlvI16(payload, BleProto::TLV_POS_Y_MM, data.pos_y);
    BleProto::appendTlvI16(payload, BleProto::TLV_POS_Z_MM, data.pos_z);
    BleProto::appendTlvU8(payload, BleProto::TLV_BODY_MOVEMENT, data.body_movement);
    (void)ble_manager_send_tlv_frame(frame.cmd, frame.seq, payload.data(), static_cast<uint16_t>(payload.size()));
}

static bool read_ble_tlv_string(const BleManagerTlvFrame &frame,
                                uint8_t targetType,
                                char *buffer,
                                size_t bufferSize)
{
    if (buffer == nullptr || bufferSize == 0U) {
        return false;
    }

    std::vector<uint8_t> data(frame.payload, frame.payload + frame.payload_len);
    size_t offset = 0U;
    uint8_t type = 0U;
    uint16_t len = 0U;
    const uint8_t *value = nullptr;
    while (BleProto::readTlv(data, offset, type, len, value)) {
        if (type == targetType) {
            const size_t copyLen = len < (bufferSize - 1U) ? len : (bufferSize - 1U);
            std::memcpy(buffer, value, copyLen);
            buffer[copyLen] = '\0';
            return true;
        }
    }
    buffer[0] = '\0';
    return false;
}

static uint32_t read_ble_tlv_interval_ms(const BleManagerTlvFrame &frame, uint32_t fallback)
{
    std::vector<uint8_t> data(frame.payload, frame.payload + frame.payload_len);
    size_t offset = 0U;
    uint8_t type = 0U;
    uint16_t len = 0U;
    const uint8_t *value = nullptr;
    while (BleProto::readTlv(data, offset, type, len, value)) {
        if (type == BleProto::TLV_INTERVAL_MS && len == 2U) {
            return static_cast<uint32_t>((static_cast<uint16_t>(value[0]) << 8) | value[1]);
        }
    }
    return fallback;
}

static uint8_t wifi_encryption_to_ble_security(const char *encryption)
{
    if (encryption == nullptr || encryption[0] == '\0' ||
        std::strcmp(encryption, "OPEN") == 0) {
        return 0U;
    }
    if (std::strstr(encryption, "WEP") != nullptr) {
        return 1U;
    }
    if (std::strstr(encryption, "WPA3") != nullptr) {
        return 4U;
    }
    if (std::strstr(encryption, "WPA2") != nullptr) {
        return 3U;
    }
    if (std::strstr(encryption, "WPA") != nullptr) {
        return 2U;
    }
    return 255U;
}

static void make_compact_mac(const char *mac, char *buffer, size_t bufferSize)
{
    if (buffer == nullptr || bufferSize == 0U) {
        return;
    }

    size_t out = 0U;
    if (mac != nullptr) {
        for (size_t i = 0U; mac[i] != '\0' && out < bufferSize - 1U; ++i) {
            if (mac[i] != ':') {
                buffer[out++] = mac[i];
            }
        }
    }
    buffer[out] = '\0';
}

static bool start_wifi_monitor_task(void);

static bool ensure_wifi_manager_ready(void)
{
    if (wifi_manager_is_initialized()) {
        return true;
    }

    if (!wifi_manager_init()) {
        ESP_LOGE(TAG, "wifi manager lazy init failed");
        return false;
    }
    return true;
}

static void send_ble_tlv_wifi_scan_result(const BleManagerTlvFrame &frame)
{
    if (!ensure_wifi_manager_ready()) {
        send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_BUSY);
        return;
    }

    WiFiScanRecord records[16] = {};
    const uint32_t count = wifi_manager_scan_networks(records, 16U);

    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, BleProto::ErrorCode::SUCCESS);
    BleProto::appendTlvU16(payload, BleProto::TLV_WIFI_COUNT, static_cast<uint16_t>(count));
    for (uint32_t i = 0; i < count; ++i) {
        std::vector<uint8_t> item;
        BleProto::appendTlvString(item, BleProto::TLV_SSID, records[i].ssid);
        BleProto::appendTlvI8(item, BleProto::TLV_RSSI, records[i].rssi);
        BleProto::appendTlvU8(item,
                              BleProto::TLV_SECURITY,
                              wifi_encryption_to_ble_security(records[i].encryption));
        BleProto::appendTlvBlock(payload, BleProto::TLV_WIFI_ITEM, item);
    }
    (void)ble_manager_send_tlv_frame(frame.cmd, frame.seq, payload.data(), static_cast<uint16_t>(payload.size()));
}

static void send_ble_tlv_saved_networks(const BleManagerTlvFrame &frame)
{
    if (!ensure_wifi_manager_ready()) {
        send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_BUSY);
        return;
    }

    WiFiSavedNetwork networks[8] = {};
    const uint32_t count = wifi_manager_get_saved_networks(networks, 8U);

    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, BleProto::ErrorCode::SUCCESS);
    BleProto::appendTlvU16(payload, BleProto::TLV_WIFI_COUNT, static_cast<uint16_t>(count));
    for (uint32_t i = 0; i < count; ++i) {
        std::vector<uint8_t> item;
        BleProto::appendTlvString(item, BleProto::TLV_SSID, networks[i].ssid);
        BleProto::appendTlvBlock(payload, BleProto::TLV_WIFI_ITEM, item);
    }
    (void)ble_manager_send_tlv_frame(frame.cmd, frame.seq, payload.data(), static_cast<uint16_t>(payload.size()));
}

static bool read_ble_tlv_u8(const BleManagerTlvFrame &frame, uint8_t targetType, uint8_t *out)
{
    if (out == nullptr) {
        return false;
    }
    std::vector<uint8_t> data(frame.payload, frame.payload + frame.payload_len);
    size_t offset = 0U;
    uint8_t type = 0U;
    uint16_t len = 0U;
    const uint8_t *value = nullptr;
    while (BleProto::readTlv(data, offset, type, len, value)) {
        if (type == targetType && len == 1U) {
            *out = value[0];
            return true;
        }
    }
    return false;
}

static void process_ble_tlv_config(const BleManagerTlvFrame &frame)
{
    switch (frame.cmd) {
    case BleProto::CMD_PING:
        send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::SUCCESS);
        break;
    case BleProto::CMD_QUERY_STATUS:
        send_ble_tlv_status(frame);
        break;
    case BleProto::CMD_QUERY_RADAR:
        send_ble_tlv_radar_snapshot(frame);
        break;
    case BleProto::CMD_START_CONTINUOUS: {
        uint32_t intervalMs = read_ble_tlv_interval_ms(frame, gContinuousSendIntervalMs);
        if (intervalMs < 100U) {
            intervalMs = 100U;
        } else if (intervalMs > 10000U) {
            intervalMs = 10000U;
        }
        gContinuousSendIntervalMs = intervalMs;
        gContinuousSendEnabled = true;
        gLastContinuousCheckMs = 0U;
        send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::SUCCESS);
        break;
    }
    case BleProto::CMD_STOP_CONTINUOUS:
        gContinuousSendEnabled = false;
        send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::SUCCESS);
        break;
    case BleProto::CMD_RADAR_SLEEP_QUERY: {
        uint8_t enabled = 0U;
        if (!read_ble_tlv_u8(frame, BleProto::TLV_RADAR_SLEEP_ENABLED, &enabled)) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_PROTO_PARAM_MISSING);
            break;
        }
        if (enabled > 1U) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_PROTO_PARAM_INVALID);
            break;
        }
        gRadarSleepQueryEnabled = enabled != 0U;
        std::vector<uint8_t> payload;
        BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, BleProto::ErrorCode::SUCCESS);
        BleProto::appendTlvU8(payload, BleProto::TLV_RADAR_SLEEP_ENABLED, enabled);
        (void)ble_manager_send_tlv_frame(frame.cmd, frame.seq, payload.data(), static_cast<uint16_t>(payload.size()));

        std::vector<uint8_t> pushPayload;
        BleProto::appendTlvU8(pushPayload,
                              BleProto::TLV_DEVICE_STATUS,
                              enabled != 0U
                                  ? BleProto::DeviceStatus::RADAR_SLEEP_QUERY_ENABLED
                                  : BleProto::DeviceStatus::RADAR_SLEEP_QUERY_DISABLED);
        (void)ble_manager_send_tlv_frame(BleProto::CMD_DEVICE_INFO_PUSH,
                                         0U,
                                         pushPayload.data(),
                                         static_cast<uint16_t>(pushPayload.size()));
        break;
    }
    case BleProto::CMD_WIFI_SCAN:
        if (wifiConfigRequestQueue == nullptr) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_BUSY);
            break;
        }
        {
            WiFiConfigRequest request = {};
            request.request_type = kWiFiRequestScan;
            request.cmd = frame.cmd;
            request.seq = frame.seq;
            if (xQueueSend(wifiConfigRequestQueue, &request, 0) != pdTRUE) {
                ESP_LOGW(TAG, "wifi request queue busy for scan");
                send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_BUSY);
                break;
            }
        }
        send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::PROCESSING);
        break;
    case BleProto::CMD_WIFI_CONFIG: {
        char ssid[33] = {};
        char password[65] = {};
        if (!read_ble_tlv_string(frame, BleProto::TLV_SSID, ssid, sizeof(ssid))) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_PROTO_PARAM_MISSING);
            break;
        }
        (void)read_ble_tlv_string(frame, BleProto::TLV_PASSWORD, password, sizeof(password));

        if (wifiConfigRequestQueue == nullptr) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_BUSY);
            break;
        }

        WiFiConfigRequest request = {};
        request.request_type = kWiFiRequestConfigure;
        request.cmd = frame.cmd;
        request.seq = frame.seq;
        std::strncpy(request.ssid, ssid, sizeof(request.ssid) - 1U);
        std::strncpy(request.password, password, sizeof(request.password) - 1U);

        if (xQueueSend(wifiConfigRequestQueue, &request, 0) != pdTRUE) {
            ESP_LOGW(TAG, "wifi config request queue busy");
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_BUSY);
            break;
        }

        send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::PROCESSING);
        break;
    }
    case BleProto::CMD_GET_SAVED_WIFI:
        send_ble_tlv_saved_networks(frame);
        break;
    case BleProto::CMD_DELETE_SAVED_WIFI: {
        char ssid[33] = {};
        if (!read_ble_tlv_string(frame, BleProto::TLV_SSID, ssid, sizeof(ssid))) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_PROTO_PARAM_MISSING);
            break;
        }
        if (!ensure_wifi_manager_ready()) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_BUSY);
            break;
        }
        if (!wifi_manager_has_saved_network(ssid)) {
            send_ble_tlv_result(frame.cmd, frame.seq, BleProto::ErrorCode::ERR_WIFI_SSID_NOT_FOUND);
            break;
        }
        const bool removed = wifi_manager_remove_saved_network(ssid);
        send_ble_tlv_result(frame.cmd,
                            frame.seq,
                            removed ? BleProto::ErrorCode::SUCCESS
                                    : BleProto::ErrorCode::ERR_DEV_STORAGE_FAIL);
        sendStatusToBLE();
        break;
    }
    default:
        send_ble_tlv_result(BleProto::CMD_ERROR_RESP, frame.seq, BleProto::ErrorCode::ERR_PROTO_CMD_UNKNOWN);
        break;
    }
}

void processBLEConfig(void)
{
    BleManagerTlvFrame tlvFrame = {};
    if (ble_manager_consume_tlv_frame(&tlvFrame)) {
        process_ble_tlv_config(tlvFrame);
        return;
    }

    char legacyText[512] = {};
    if (ble_manager_consume_received_text(legacyText, sizeof(legacyText))) {
        ESP_LOGW(TAG, "legacy BLE text ignored; TLV protocol is required");
    }
}
void tasks_manager_set_continuous_send(bool enabled, unsigned long interval_ms)
{
    uint32_t clampedInterval = static_cast<uint32_t>(interval_ms);
    if (clampedInterval < 100U) {
        clampedInterval = 100U;
    } else if (clampedInterval > 10000U) {
        clampedInterval = 10000U;
    }

    gContinuousSendEnabled = enabled;
    gContinuousSendIntervalMs = clampedInterval;
    gLastContinuousCheckMs = 0U;
}

bool tasks_manager_get_continuous_send_enabled(void)
{
    return gContinuousSendEnabled;
}

unsigned long tasks_manager_get_continuous_send_interval_ms(void)
{
    return static_cast<unsigned long>(gContinuousSendIntervalMs);
}

void bootButtonMonitorTask(void *parameter)
{
    (void)parameter;

#if !RADAR_BOOT_BUTTON_ENABLED
    ESP_LOGI(TAG, "boot button monitor disabled for this board");
    vTaskDelete(nullptr);
    return;
#else
    configure_boot_button_gpio();
    gpio_set_level((gpio_num_t)APP_CONFIG_CLEAR_PIN, 0);

    uint64_t buttonPressStartMs = 0U;
    bool buttonPressed = false;

    ESP_LOGI(TAG, "boot button monitor task started");
    task_watchdog_register_current("boot_button_task");

    while (true) {
        task_watchdog_reset_current();
        const int buttonLevel = gpio_get_level((gpio_num_t)APP_BOOT_BUTTON_PIN);

        if (buttonLevel == 0 && !buttonPressed) {
            buttonPressed = true;
            buttonPressStartMs = radar_now_ms();
            gpio_set_level((gpio_num_t)APP_CONFIG_CLEAR_PIN, 1);
            ESP_LOGI(TAG, "boot button pressed, hold %u ms to clear config",
                     (unsigned)APP_CLEAR_CONFIG_DURATION_MS);
        } else if (buttonLevel != 0 && buttonPressed) {
            buttonPressed = false;
            if (!gClearConfigRequested) {
                gpio_set_level((gpio_num_t)APP_CONFIG_CLEAR_PIN, 0);
                ESP_LOGI(TAG, "boot button released, clear cancelled");
            }
        }

        if (buttonPressed &&
            !gClearConfigRequested &&
            (radar_now_ms() - buttonPressStartMs) >= APP_CLEAR_CONFIG_DURATION_MS) {
            gClearConfigRequested = true;
            gForceLedOff = true;
            clearStoredConfig();
            gpio_set_level((gpio_num_t)APP_CONFIG_CLEAR_PIN, 0);
            set_network_led_duty(0);
            ESP_LOGW(TAG, "configuration cleared, restarting");
            radar_sleep_ms(1000);
            esp_restart();
        }

        radar_sleep_ms(50);
    }
#endif
}

void ledControlTask(void *parameter)
{
    (void)parameter;

#if !RADAR_NETWORK_LED_ENABLED
    ESP_LOGI(TAG, "network led control disabled for this board");
    vTaskDelete(nullptr);
    return;
#else
    configure_led_gpio();
    set_network_led_duty(0);
    gLastBlinkTimeMs = radar_now_ms();

    ESP_LOGI(TAG, "network led control task started");
    task_watchdog_register_current("led_control_task");

    while (true) {
        task_watchdog_reset_current();
            const uint64_t nowMs = radar_now_ms();

        if (gForceLedOff) {
            set_network_led_duty(0);
            radar_sleep_ms(10);
            continue;
        }

        switch (currentNetworkStatus) {
        case NET_INITIAL:
        case NET_DISCONNECTED:
            if ((nowMs - gLastBlinkTimeMs) >= APP_LED_SLOW_BLINK_INTERVAL_MS) {
                gLedState = !gLedState;
                set_network_led_duty(gLedState ? 255U : 0U);
                gLastBlinkTimeMs = nowMs;
            }
            break;
        case NET_CONNECTING:
            if ((nowMs - gLastBlinkTimeMs) >= APP_LED_FAST_BLINK_INTERVAL_MS) {
                gLedState = !gLedState;
                set_network_led_duty(gLedState ? 255U : 0U);
                gLastBlinkTimeMs = nowMs;
            }
            break;
        case NET_CONNECTED:
            if ((nowMs - gLastBlinkTimeMs) >= APP_LED_BREATHE_INTERVAL_MS) {
                set_network_led_duty(gBreatheValue);
                if (gBreatheIncreasing) {
                    gBreatheValue += APP_LED_BREATHE_STEP;
                    if (gBreatheValue >= APP_LED_BREATHE_MAX) {
                        gBreatheValue = APP_LED_BREATHE_MAX;
                        gBreatheIncreasing = false;
                    }
                } else if (gBreatheValue > APP_LED_BREATHE_STEP) {
                    gBreatheValue -= APP_LED_BREATHE_STEP;
                } else {
                    gBreatheValue = APP_LED_BREATHE_MIN;
                    gBreatheIncreasing = true;
                }
                gLastBlinkTimeMs = nowMs;
            }
            break;
        }

        radar_sleep_ms(10);
    }
#endif
}

void wifiMonitorTask(void *parameter)
{
    (void)parameter;

    ESP_LOGI(TAG, "wifi monitor task started");

    if (!wifi_manager_init()) {
        ESP_LOGE(TAG, "wifi manager init failed inside wifi monitor task");
        return;
    }

    const WiFiManagerSnapshot initialSnapshot = wifi_manager_get_snapshot();
    if (initialSnapshot.has_credentials != 0U) {
        ESP_LOGI(TAG, "stored wifi credentials found, waiting for background reconnect");
        // 涓嶅啀涓诲姩璋冪敤 wifi_manager_connect()锛岃鍚庡彴閲嶈繛浠诲姟璐熻矗鍞竴杩炴帴鍏ュ彛
    } else if (APP_WIFI_DEFAULT_SSID[0] != '\0') {
        ESP_LOGI(TAG, "using default wifi credentials from app config");
        (void)wifi_manager_configure_and_connect(APP_WIFI_DEFAULT_SSID, APP_WIFI_DEFAULT_PASSWORD);
    } else {
        ESP_LOGI(TAG, "no wifi credentials configured yet");
    }

    while (true) {
        const WiFiManagerSnapshot snapshot = wifi_manager_get_snapshot();
        switch (snapshot.state) {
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
        case WIFI_MANAGER_ERROR:
            setNetworkStatus(NET_DISCONNECTED);
            break;
        default:
            setNetworkStatus(NET_INITIAL);
            break;
        }

        ESP_LOGI(TAG,
                 "wifi monitor state=%d connected=%u creds=%u retry=%u ssid=%s",
                 (int)snapshot.state,
                 (unsigned)snapshot.connected,
                 (unsigned)snapshot.has_credentials,
                 (unsigned)snapshot.reconnect_attempts,
                 snapshot.ssid[0] != '\0' ? snapshot.ssid : "-");

        radar_sleep_ms(30000);
    }
}

static bool start_wifi_monitor_task(void)
{
    if (wifiMonitorTaskHandle != nullptr) {
        return true;
    }

    if (xTaskCreate(wifiMonitorTask,
                    "wifi_monitor_task",
                    6144,
                    nullptr,
                    2,
                    &wifiMonitorTaskHandle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create wifi monitor task");
        return false;
    }
    return true;
}

static void wifi_config_worker_task(void *parameter)
{
    (void)parameter;

    ESP_LOGI(TAG, "wifi config worker task started");

    WiFiConfigRequest request = {};
    while (true) {
        if (wifiConfigRequestQueue == nullptr ||
            xQueueReceive(wifiConfigRequestQueue, &request, pdMS_TO_TICKS(1000)) != pdTRUE) {
            continue;
        }

        if (request.request_type == kWiFiRequestScan) {
            ESP_LOGI(TAG, "processing async wifi scan");
            BleManagerTlvFrame frame = {};
            frame.cmd = request.cmd;
            frame.seq = request.seq;
            send_ble_tlv_wifi_scan_result(frame);
            continue;
        }

        ESP_LOGI(TAG, "processing async wifi config ssid=%s", request.ssid);
        if (!ensure_wifi_manager_ready()) {
            std::vector<uint8_t> payload;
            BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, BleProto::ErrorCode::ERR_WIFI_BUSY);
            BleProto::appendTlvString(payload, BleProto::TLV_SSID, request.ssid);
            (void)ble_manager_send_tlv_frame(request.cmd,
                                             request.seq,
                                             payload.data(),
                                             static_cast<uint16_t>(payload.size()));
            continue;
        }
        const bool connected = wifi_manager_configure_and_connect(request.ssid, request.password);

        std::vector<uint8_t> payload;
        BleProto::appendTlvU8(payload,
                              BleProto::TLV_RESULT_CODE,
                              connected
                                  ? BleProto::ErrorCode::SUCCESS
                                  : wifi_config_result_to_ble(wifi_manager_get_last_config_result()));
        BleProto::appendTlvString(payload, BleProto::TLV_SSID, request.ssid);
        const WiFiManagerSnapshot wifiSnapshot = wifi_manager_get_snapshot();
        if (connected) {
            BleProto::appendTlvString(payload, BleProto::TLV_IP_ADDRESS, wifiSnapshot.ip);
        }
        (void)ble_manager_send_tlv_frame(request.cmd,
                                         request.seq,
                                         payload.data(),
                                         static_cast<uint16_t>(payload.size()));
        if (connected) {
            (void)start_wifi_monitor_task();
        }
        sendStatusToBLE();
    }
}

void bleConfigTask(void *parameter)
{
    (void)parameter;

    ESP_LOGI(TAG, "ble config task started");

    if (!ble_manager_init()) {
        ESP_LOGW(TAG, "ble manager init failed inside ble config task");
        return;
    }

    sendStatusToBLE();
    task_watchdog_register_current("ble_config_task");

    while (true) {
        task_watchdog_reset_current();
        processBLEConfig();
        const BleManagerSnapshot bleSnapshot = ble_manager_get_snapshot();
        if (bleSnapshot.initialized == 0U) {
            ESP_LOGW(TAG, "ble not initialized, retrying");
            (void)ble_manager_init();
        }

        static uint8_t lastConnected = 0U;
        static uint8_t lastNotifyEnabled = 0U;
        if (bleSnapshot.connected != lastConnected ||
            bleSnapshot.notify_enabled != lastNotifyEnabled) {
            // Send one TLV frame immediately after reconnect when continuous mode is enabled.
            if (lastConnected == 0U && bleSnapshot.connected != 0U &&
                gContinuousSendEnabled &&
                !wifi_manager_is_connecting() &&
                ble_streaming_allowed()) {
                ESP_LOGI(TAG, "BLE reconnected, sending initial continuous frame");
                gLastContinuousCheckMs = radar_now_ms();
                (void)send_continuous_radar_tlv_to_ble();
            }
            // Keep continuous mode unchanged across BLE reconnects.
            // if (lastConnected != 0U && bleSnapshot.connected == 0U) {
            //     gContinuousSendEnabled = false;
            // }
            lastConnected = bleSnapshot.connected;
            lastNotifyEnabled = bleSnapshot.notify_enabled;
            // Reduce BLE status traffic while WiFi is connecting.
            if (!wifi_manager_is_connecting()) {
                sendStatusToBLE();
            }
        }

        if (gContinuousSendEnabled &&
            ble_manager_is_client_connected() &&
            !wifi_manager_is_connecting() &&
            ble_streaming_allowed()) {
            const uint64_t nowMs = radar_now_ms();
            if (gLastContinuousCheckMs == 0U ||
                (nowMs - gLastContinuousCheckMs) >= gContinuousSendIntervalMs) {
                gLastContinuousCheckMs = nowMs;
                (void)send_continuous_radar_tlv_to_ble();
            }
        }

        radar_sleep_ms(10);
    }
}

static void radar_command_task(void *parameter)
{
    (void)parameter;

    static const uint8_t radarCommands[][3] = {
        {0x84, 0x81, 0x0F},
        {0x84, 0x8D, 0x0F},
        {0x84, 0x8F, 0x0F},
        {0x84, 0x8E, 0x0F},
        {0x84, 0x91, 0x0F},
        {0x84, 0x92, 0x0F},
        {0x84, 0x83, 0x0F},
        {0x84, 0x84, 0x0F},
        {0x84, 0x85, 0x0F},
        {0x84, 0x86, 0x0F},
        {0x84, 0x90, 0x0F},
        {0x85, 0x02, 0x0F},
        {0x81, 0x02, 0x0F},
    };
    static const size_t radarSleepCommandIndices[] = {1U, 10U};

    size_t commandIndex = 0;
    task_watchdog_register_current("radar_command_task");

    while (true) {
        task_watchdog_reset_current();
        bool skipCommand = false;
        for (size_t i = 0; i < sizeof(radarSleepCommandIndices) / sizeof(radarSleepCommandIndices[0]); ++i) {
            if (commandIndex == radarSleepCommandIndices[i] && !gRadarSleepQueryEnabled) {
                skipCommand = true;
                break;
            }
        }
        if (skipCommand) {
            commandIndex = (commandIndex + 1U) % (sizeof(radarCommands) / sizeof(radarCommands[0]));
            radar_sleep_ms(100);
            continue;
        }
        const uint8_t *command = radarCommands[commandIndex];
        sendRadarCommand(command[0], command[1], command[2]);

        commandIndex = (commandIndex + 1U) % (sizeof(radarCommands) / sizeof(radarCommands[0]));
        radar_sleep_ms(2000);
    }
}

static void radar_status_task(void *parameter)
{
    (void)parameter;
    task_watchdog_register_current("radar_status_task");

    // Use static storage to reduce stack usage.
    static RadarReportSnapshot snapshot = {};
    static RadarChangeFlags changeFlags = {};
    static SystemStateSnapshot systemState = {};
    static BleManagerSnapshot bleState = {};
    static WiFiManagerSnapshot wifiState = {};
    static MqttManagerSnapshot mqttState = {};

    while (true) {
        task_watchdog_reset_current();
        
        // Refresh snapshots on each loop.
        snapshot = radar_manager_get_report_snapshot(10000);
        changeFlags = radar_manager_get_change_flags();
        systemState = system_state_get_snapshot();
        bleState = ble_manager_get_snapshot();
        wifiState = wifi_manager_get_snapshot();
        mqttState = mqtt_manager_get_snapshot();
        const uint32_t deviceSnHi = static_cast<uint32_t>(systemState.device_sn >> 32);
        const uint32_t deviceSnLo = static_cast<uint32_t>(systemState.device_sn & 0xFFFFFFFFULL);
        const uint32_t uptimeMs = static_cast<uint32_t>(systemState.uptime_ms);
        const uint32_t sampleAgeMs = static_cast<uint32_t>(snapshot.sample_age_ms);

        ESP_LOGI(TAG,
                 "system phase=%d net=%d dev=%u sn=0x%08x%08x radar=%u tasks=%u ble=%u wifi=%u mqtt=%u err=%u uptime=%ums | ble init=%u adv=%u conn=%u notify=%u name=%s | wifi state=%d conn=%u creds=%u retry=%u ssid=%s | mqtt state=%d conn=%u cfg=%u retry=%u | radar uart=%s fresh=%s changed=%s person=%s bed=%s vitals=%s sample_age=%ums presence=%u motion=%u dist=%u hr=%.1f rr=%.1f sleep=%u body=%u abnormal=%u",
                 (int)systemState.phase,
                 (int)systemState.network_status,
                 (unsigned)systemState.current_device_id,
                 (unsigned)deviceSnHi,
                 (unsigned)deviceSnLo,
                 static_cast<unsigned>(systemState.radar_ready),
                 static_cast<unsigned>(systemState.tasks_ready),
                 static_cast<unsigned>(systemState.ble_ready),
                 static_cast<unsigned>(systemState.wifi_ready),
                 static_cast<unsigned>(systemState.mqtt_ready),
                 static_cast<unsigned>(systemState.error),
                 (unsigned)uptimeMs,
                 static_cast<unsigned>(bleState.initialized),
                 static_cast<unsigned>(bleState.advertising),
                 static_cast<unsigned>(bleState.connected),
                 static_cast<unsigned>(bleState.notify_enabled),
                 bleState.device_name[0] != '\0' ? bleState.device_name : "-",
                 (int)wifiState.state,
                 static_cast<unsigned>(wifiState.connected),
                 static_cast<unsigned>(wifiState.has_credentials),
                 static_cast<unsigned>(wifiState.reconnect_attempts),
                 wifiState.ssid[0] != '\0' ? wifiState.ssid : "-",
                 (int)mqttState.state,
                 static_cast<unsigned>(mqttState.connected),
                 static_cast<unsigned>(mqttState.configured),
                 static_cast<unsigned>(mqttState.reconnect_attempts),
                 radar_manager_is_initialized() ? "ready" : "down",
                 snapshot.has_fresh_sample ? "yes" : "no",
                 changeFlags.any_changed ? "yes" : "no",
                 snapshot.has_person ? "yes" : "no",
                 snapshot.bed_occupied ? "yes" : "no",
                 snapshot.has_valid_vitals ? "yes" : "no",
                 (unsigned)sampleAgeMs,
                 static_cast<unsigned>(snapshot.presence),
                 static_cast<unsigned>(snapshot.motion),
                 static_cast<unsigned>(snapshot.distance),
                 snapshot.heart_rate,
                 snapshot.breath_rate,
                 static_cast<unsigned>(snapshot.sleep_state),
                 static_cast<unsigned>(snapshot.body_movement),
                 static_cast<unsigned>(snapshot.abnormal_state));

        // 鏍堟按浣嶆棩蹇楋細杩涘叆閲嶅垎鏀墠
        if (changeFlags.any_changed) {
            ESP_LOGI(TAG, "radar_status_task watermark before publish=%u words",
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr));
            
            ESP_LOGI(TAG,
                     "change flags presence=%u motion=%u sleep=%u body=%u distance=%u hr=%u rr=%u abnormal=%u",
                     changeFlags.presence_changed,
                     changeFlags.motion_changed,
                     changeFlags.sleep_state_changed,
                     changeFlags.body_movement_changed,
                     changeFlags.distance_changed,
                     changeFlags.heart_rate_changed,
                     changeFlags.breath_rate_changed,
                     changeFlags.abnormal_state_changed);

            if (mqtt_manager_is_connected()) {
                const bool published = mqtt_manager_publish_radar_snapshot(&snapshot);
                const bool isNoOne = snapshot.presence == 0U ||
                                     (snapshot.heart_rate == 0.0f && snapshot.breath_rate == 0.0f);
                if (published) {
                    if (isNoOne) {
                        gLastMqttHeartbeatMs = radar_now_ms();
                    } else {
                        gLastMqttDailySendMs = radar_now_ms();
                    }
                }
            }

            radar_manager_mark_snapshot_consumed();
        }

        if (ble_manager_is_client_connected() && ble_streaming_allowed()) {
            (void)send_ble_radar_status_push_to_ble();
        }

            const uint64_t nowMs = radar_now_ms();
        const bool isMqttNoOne = snapshot.presence == 0U ||
                                 (snapshot.heart_rate == 0.0f && snapshot.breath_rate == 0.0f);
        if (mqtt_manager_is_connected() &&
            isMqttNoOne &&
            (gLastMqttHeartbeatMs == 0U ||
             (nowMs - gLastMqttHeartbeatMs) >= kMqttHeartbeatIntervalMs)) {
            task_watchdog_reset_current();
            if (mqtt_manager_publish_online()) {
                gLastMqttHeartbeatMs = radar_now_ms();
            }
            task_watchdog_reset_current();
        }

        if (mqtt_manager_is_connected() &&
            !isMqttNoOne &&
            (gLastMqttDailySendMs == 0U ||
             (nowMs - gLastMqttDailySendMs) >= kMqttDailyDataIntervalMs)) {
            task_watchdog_reset_current();
            if (mqtt_manager_publish_radar_snapshot(&snapshot)) {
                gLastMqttDailySendMs = radar_now_ms();
            }
            task_watchdog_reset_current();
        }

        if (mqtt_manager_is_connected() &&
            !isMqttNoOne &&
            (gLastMqttSleepSendMs == 0U ||
             (nowMs - gLastMqttSleepSendMs) >= kMqttSleepDataIntervalMs)) {
            task_watchdog_reset_current();
            if (mqtt_manager_publish_sleep_snapshot(&snapshot)) {
                gLastMqttSleepSendMs = radar_now_ms();
            }
            task_watchdog_reset_current();
        }

#if APP_RADAR_INFLUX_ENABLED
        const bool dailyChanged = influx_daily_snapshot_changed(snapshot);
        const bool dailyForceDue = (gLastInfluxDailySendMs == 0U) ||
                                   ((nowMs - gLastInfluxDailySendMs) >= kInfluxDailyForceSendIntervalMs);
        const bool dailyMinElapsed = (gLastInfluxDailySendMs == 0U) ||
                                     ((nowMs - gLastInfluxDailySendMs) >= kInfluxDailyMinSendIntervalMs);

        if ((dailyChanged || dailyForceDue) && dailyMinElapsed) {
            task_watchdog_reset_current();
            ESP_LOGI(TAG, "radar_status_task watermark before influx daily=%u words",
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr));
            if (influx_manager_send_daily_data(&snapshot)) {
                gLastInfluxDailySnapshot = snapshot;
                gHasLastInfluxDailySnapshot = true;
                gLastInfluxDailySendMs = radar_now_ms();
            }
            task_watchdog_reset_current();
        }

        if (gLastInfluxSleepSendMs == 0U ||
            (nowMs - gLastInfluxSleepSendMs) >= kInfluxSleepSendIntervalMs) {
            const SensorData currentData = radar_manager_get_sensor_data();
            task_watchdog_reset_current();
            ESP_LOGI(TAG, "radar_status_task watermark before influx sleep=%u words",
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr));
            (void)influx_manager_send_sleep_data(&currentData);
            gLastInfluxSleepSendMs = radar_now_ms();
            task_watchdog_reset_current();
        }
#endif

        radar_sleep_ms(5000);
    }
}

static void radar_analysis_task(void *parameter)
{
    (void)parameter;

    static UnifiedSignalProvider signalProvider;
    static SimpleEmotionAnalyzer emotionAnalyzer;
    static SleepAnalyzer sleepAnalyzer;
    uint64_t lastStackLogMs = 0U;
    task_watchdog_register_current("radar_analysis_task");

    while (true) {
        task_watchdog_reset_current();
        const uint64_t nowMs = radar_now_ms();
        if (lastStackLogMs == 0U || (nowMs - lastStackLogMs) >= kAnalysisStackLogIntervalMs) {
            ESP_LOGI(TAG,
                     "radar_analysis_task watermark=%u words",
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr));
            lastStackLogMs = nowMs;
        }

        const SensorData currentData = radar_manager_get_sensor_data();
        const bool hasVitalSample = (currentData.heart_valid != 0U) || (currentData.breath_valid != 0U);
        if (!hasVitalSample) {
            radar_sleep_ms(1000);
            continue;
        }

        const float hr = currentData.heart_valid ? currentData.heart_rate : 0.0f;
        const float rr = currentData.breath_valid ? currentData.breath_rate : 0.0f;
        if (hr <= 0.0f && rr <= 0.0f) {
            radar_sleep_ms(1000);
            continue;
        }

        signalProvider.ensureUpdated(hr,
                                     rr,
                                     currentData.heart_valid ? 80.0f : 0.0f,
                                     currentData.breath_valid ? 80.0f : 0.0f);
        signalProvider.updateMovement(currentData.body_movement);

        const HeartRateData hrData = signalProvider.getHeartRateData();
        const RespirationData rrData = signalProvider.getRespirationData();
        const HRVEstimate hrvData = signalProvider.getHRVEstimate();

        BodyMovementData movementData = {};
        movementData.movement = currentData.body_movement;
        movementData.movementSmoothed = static_cast<float>(currentData.body_movement);
        movementData.movementMean = static_cast<float>(currentData.body_movement);
        movementData.movementStd = 0.0f;
        movementData.activityLevel = static_cast<float>(currentData.body_movement) / 100.0f;
        movementData.isValid = true;
        movementData.timestamp = radar_now_ms();

        if (hrData.isValid || rrData.isValid) {
            emotionAnalyzer.calibrateBaseline(hrData, rrData, movementData);
        }

        const EmotionResult emotionResult =
            emotionAnalyzer.analyze(hrData, rrData, hrvData, movementData);
        sleepAnalyzer.update(hrData, rrData, hrvData, movementData);
        sleepAnalyzer.updateApneaDetection(hrData,
                                           rrData,
                                           movementData,
                                           currentData.breathing_waveform);

        const SleepState sleepState = sleepAnalyzer.getCurrentState();
        const SleepStatistics sleepStats = sleepAnalyzer.getStatistics();
        const SleepScore sleepScore = sleepAnalyzer.getScore();
        const SleepCycle sleepCycle = sleepAnalyzer.getCycle();
        const ApneaRiskResult apneaRisk = sleepAnalyzer.getApneaRisk();
        const bool isSleepPhase = sleepState == SLEEP_LIGHT_SLEEP ||
                                  sleepState == SLEEP_DEEP_SLEEP ||
                                  sleepState == SLEEP_REM_SLEEP;

        RadarAnalysisSnapshot analysisSnapshot = {};
        analysisSnapshot.algorithm_state = static_cast<int>(sleepState);
        analysisSnapshot.sleep_progress = constrain_value(sleepAnalyzer.getSleepiness() * 100.0f, 0.0f, 100.0f);
        analysisSnapshot.algo_total_sleep_time = sleepStats.totalSleepTime;
        analysisSnapshot.algo_deep_sleep_time = sleepStats.deepSleepTime;
        analysisSnapshot.algo_light_sleep_time = sleepStats.lightSleepTime;
        analysisSnapshot.algo_rem_sleep_time = sleepStats.remSleepTime;
        analysisSnapshot.algo_awake_time = sleepStats.awakeTime;
        analysisSnapshot.algo_out_of_bed_time = sleepStats.outOfBedTime;
        analysisSnapshot.algo_sleep_latency = sleepStats.sleepLatency;
        analysisSnapshot.algo_wake_count = sleepStats.wakeCount;
        analysisSnapshot.algo_sleep_cycles = sleepCycle.cycleCount > 0 ? sleepCycle.cycleCount : sleepStats.sleepCycles;
        analysisSnapshot.algo_total_score = sleepScore.totalScore;
        analysisSnapshot.avg_sleep_heart_rate = hrData.isValid ? hrData.bpmSmoothed : 0.0f;
        analysisSnapshot.avg_sleep_breath_rate = rrData.isValid ? rrData.rateSmoothed : 0.0f;
        analysisSnapshot.apnea_events = apneaRisk.apneaEvents;
        analysisSnapshot.hypopnea_events = apneaRisk.hypopneaEvents;
        analysisSnapshot.apnea_total_events = apneaRisk.totalEvents;
        analysisSnapshot.apnea_duration = apneaRisk.apneaDuration;
        analysisSnapshot.apnea_ahi = apneaRisk.ahi;
        analysisSnapshot.apnea_risk_score = apneaRisk.riskScore;
        analysisSnapshot.apnea_risk_level = static_cast<uint8_t>(apneaRisk.riskLevel);
        analysisSnapshot.apnea_valid = apneaRisk.valid ? 1U : 0U;
        analysisSnapshot.primary_emotion = static_cast<uint8_t>(emotionResult.primaryEmotion);
        analysisSnapshot.secondary_emotion = static_cast<uint8_t>(emotionResult.secondaryEmotion);
        analysisSnapshot.emotion_valid = (emotionResult.isValid && !isSleepPhase) ? 1U : 0U;
        analysisSnapshot.updated_at_ms = radar_now_ms();
        analysisSnapshot.valid = 1U;
        radar_manager_update_analysis_snapshot(&analysisSnapshot);

#if APP_RADAR_LOGS_ENABLED
        ESP_LOGI(TAG,
                 "analysis emotion=%s sleep=%s hr=%.1f rr=%.1f stress=%.1f relax=%.1f",
                 EmotionOutput::toBrief(emotionResult).c_str(),
                 sleepAnalyzer.formatState().c_str(),
                 hrData.bpmSmoothed,
                 rrData.rateSmoothed,
                 emotionResult.stressLevel,
                 emotionResult.relaxationLevel);
#endif

        radar_sleep_ms(1000);
    }
}

static void device_console_task(void *parameter)
{
    (void)parameter;

    ESP_LOGI(TAG, "device console ready, type 'help' or 'show_device'");

    char line[128];
    while (true) {
        if (std::fgets(line, sizeof(line), stdin) != nullptr) {
            (void)device_command_handle_line(line);
            continue;
        }

        radar_sleep_ms(200);
    }
}

bool tasks_manager_init(void)
{
    if (tasksInitialized) {
        return true;
    }

    ESP_LOGI(TAG, "initializing tasks manager");
    setNetworkStatus(NET_INITIAL);

    if (wifiConfigRequestQueue == nullptr) {
        wifiConfigRequestQueue = xQueueCreate(1, sizeof(WiFiConfigRequest));
        if (wifiConfigRequestQueue == nullptr) {
            ESP_LOGE(TAG, "failed to create wifi config request queue");
            return false;
        }
    }

    if (bleConfigTaskHandle == nullptr) {
        if (xTaskCreate(bleConfigTask,
                        "ble_config_task",
                        6144,
                        nullptr,
                        4,
                        &bleConfigTaskHandle) != pdPASS) {
            ESP_LOGE(TAG, "failed to create ble config task");
            return false;
        }
    }

    if (!start_wifi_monitor_task()) {
        ESP_LOGE(TAG, "failed to start wifi monitor task");
        return false;
    }

    if (radarCommandTaskHandle == nullptr) {
        if (xTaskCreate(radar_command_task,
                        "radar_command_task",
                        4096,
                        nullptr,
                        4,
                        &radarCommandTaskHandle) != pdPASS) {
            ESP_LOGE(TAG, "failed to create radar command task");
            return false;
        }
    }

    if (radarStatusTaskHandle == nullptr) {
        if (xTaskCreate(radar_status_task,
                        "radar_status_task",
                        6144,
                        nullptr,
                        2,
                        &radarStatusTaskHandle) != pdPASS) {
            ESP_LOGE(TAG, "failed to create radar status task");
            return false;
        }
    }

    if (radarAnalysisTaskHandle == nullptr) {
        if (xTaskCreate(radar_analysis_task,
                        "radar_analysis_task",
                        8192,
                        nullptr,
                        3,
                        &radarAnalysisTaskHandle) != pdPASS) {
            ESP_LOGE(TAG, "failed to create radar analysis task");
            return false;
        }
    }

    if (deviceConsoleTaskHandle == nullptr) {
        if (xTaskCreate(device_console_task,
                        "device_console_task",
                        4096,
                        nullptr,
                        1,
                        &deviceConsoleTaskHandle) != pdPASS) {
            ESP_LOGE(TAG, "failed to create device console task");
            return false;
        }
    }

#if RADAR_BOOT_BUTTON_ENABLED
    if (bootButtonTaskHandle == nullptr) {
        xTaskCreate(bootButtonMonitorTask,
                    "boot_button_task",
                    4096,
                    nullptr,
                    2,
                    &bootButtonTaskHandle);
    }
#endif

#if RADAR_NETWORK_LED_ENABLED
    if (ledControlTaskHandle == nullptr) {
        xTaskCreate(ledControlTask,
                    "led_control_task",
                    3072,
                    nullptr,
                    1,
                    &ledControlTaskHandle);
    }
#endif


    if (wifiConfigWorkerTaskHandle == nullptr) {
        if (xTaskCreate(wifi_config_worker_task,
                        "wifi_config_worker",
                        6144,
                        nullptr,
                        1,
                        &wifiConfigWorkerTaskHandle) != pdPASS) {
            ESP_LOGE(TAG, "failed to create wifi config worker task");
            return false;
        }
    }


    tasksInitialized = true;
    system_state_set_tasks_ready(1U);
    system_state_set_phase(SYSTEM_PHASE_TASKS_READY);
    ESP_LOGI(TAG, "tasks manager started");
    return true;
}

bool initAllTasks(void)
{
    ESP_LOGI(TAG, "initAllTasks called");
    return tasks_manager_init();
}
