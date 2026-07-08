#include "mqtt_manager.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "mbedtls/md.h"
#include "mqtt_client.h"
#include "app_config.h"
#include "ota_manager.h"
#include "radar_platform.h"
#include "system_state.h"
#include "tasks_manager.h"
#include "radar_wifi_manager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "mqtt_manager";
static MqttManagerSnapshot gMqttState = {};
static esp_mqtt_client_handle_t gMqttClient = nullptr;
static TaskHandle_t gMqttConnectTaskHandle = nullptr;
static uint32_t gMqttMessageId = 1U;
static char gMqttDeviceName[32] = {};
static char gMqttUsername[32] = {};
static char gMqttPassword[33] = {};
static char gMqttSubscribeTopic[128] = {};
static char gMqttPropertyPostTopic[128] = {};
static char gMqttOtaUpgradeTopic[128] = {};
static char gMqttOtaProgressTopic[128] = {};
static char gMqttOtaResultTopic[128] = {};
static bool gOtaBootResultChecked = false;
static bool gOtaExecutionRequested = false;
static int gMqttSubscribeMsgId = -1;
static int gMqttOtaSubscribeMsgId = -1;
static bool gMqttMainSubscribeAcked = false;
static bool gMqttInitialReportsSent = false;
static char gMqttPrimaryUri[128] = {};
static char gMqttFallbackUri[128] = {};
static bool gMqttUsingFallback = false;
static bool gMqttLastAttemptFailed = false;
static bool gMqttRegisterSucceeded = false;
static uint64_t gMqttLastRegisterAttemptMs = 0U;

#ifndef APP_MQTT_FALLBACK_BROKER_URI
#define APP_MQTT_FALLBACK_BROKER_URI ""
#endif

#ifndef APP_MQTT_AUTO_REGISTER_ENABLED
#define APP_MQTT_AUTO_REGISTER_ENABLED 0
#endif

#ifndef APP_MQTT_REGISTER_API_URL
#define APP_MQTT_REGISTER_API_URL ""
#endif

#ifndef APP_MQTT_REGISTER_FALLBACK_API_URL
#define APP_MQTT_REGISTER_FALLBACK_API_URL ""
#endif

#ifndef APP_MQTT_REGISTER_AUTH_HEADER
#define APP_MQTT_REGISTER_AUTH_HEADER ""
#endif

// Enjoy-iot uses the compact WiFi STA MAC as DeviceName/DN.
static bool mqtt_manager_make_compact_mac(char *buffer, size_t buffer_size)
{
    if (buffer == nullptr || buffer_size == 0U) {
        return false;
    }

    char mac[24] = {};
    if (!radar_manager_get_device_mac(mac, sizeof(mac))) {
        buffer[0] = '\0';
        return false;
    }

    size_t out = 0U;
    for (size_t i = 0U; mac[i] != '\0' && out < buffer_size - 1U; ++i) {
        if (mac[i] != ':') {
            buffer[out++] = mac[i];
        }
    }
    buffer[out] = '\0';
    return out > 0U;
}

static void mqtt_manager_make_payload_device_id(char *buffer, size_t buffer_size)
{
    if (!mqtt_manager_make_compact_mac(buffer, buffer_size)) {
        std::strncpy(buffer, "unknown", buffer_size - 1U);
        buffer[buffer_size - 1U] = '\0';
    }
}

static constexpr uint32_t MQTT_RECONNECT_INTERVAL_MS = 30000;
static constexpr const char *MQTT_PRODUCT_KEY = "dEkr5BkkXTFZFBdR";
static constexpr const char *MQTT_DEVICE_MODEL = "radar_1.0";
static constexpr const char *MQTT_PRODUCT_SECRET = "2e7957febfcb48b08a1c69b8deb56738";

static void mqtt_manager_refresh_enjoy_iot_identity(void);

static void mqtt_manager_make_device_name(char *buffer, size_t buffer_size)
{
    if (buffer == nullptr || buffer_size == 0U) {
        return;
    }

    if (!mqtt_manager_make_compact_mac(buffer, buffer_size)) {
        std::strncpy(buffer, "unknown", buffer_size - 1U);
        buffer[buffer_size - 1U] = '\0';
    }
}

static void mqtt_manager_make_password(const char *client_id, char *buffer, size_t buffer_size)
{
    if (client_id == nullptr || buffer == nullptr || buffer_size < 33U) {
        return;
    }

    char raw[160] = {};
    std::snprintf(raw, sizeof(raw), "%s%s", MQTT_PRODUCT_SECRET, client_id);

    unsigned char digest[16] = {};
    const mbedtls_md_info_t *mdInfo = mbedtls_md_info_from_type(MBEDTLS_MD_MD5);
    if (mdInfo == nullptr ||
        mbedtls_md(mdInfo,
                   reinterpret_cast<const unsigned char *>(raw),
                   std::strlen(raw),
                   digest) != 0) {
        ESP_LOGE(TAG, "failed to generate mqtt md5 password");
        return;
    }

    for (size_t i = 0U; i < sizeof(digest); ++i) {
        std::snprintf(buffer + (i * 2U), buffer_size - (i * 2U), "%02x", digest[i]);
    }
    buffer[32] = '\0';
}

static bool mqtt_manager_register_device_with_url(const char *url)
{
    if (url == nullptr || url[0] == '\0' ||
        APP_MQTT_REGISTER_AUTH_HEADER[0] == '\0' ||
        gMqttUsername[0] == '\0' ||
        gMqttPassword[0] == '\0') {
        return false;
    }

    char body[128] = {};
    std::snprintf(body,
                  sizeof(body),
                  "{\"user_id\":\"%s\",\"password\":\"%s\"}",
                  gMqttUsername,
                  gMqttPassword);

    esp_http_client_config_t config = {};
    config.url = url;
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 8000;
    config.keep_alive_enable = false;

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        ESP_LOGE(TAG, "mqtt register http client init failed");
        return false;
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Authorization", APP_MQTT_REGISTER_AUTH_HEADER);
    esp_http_client_set_header(client, "Connection", "close");
    esp_http_client_set_post_field(client, body, std::strlen(body));

    const esp_err_t err = esp_http_client_perform(client);
    const int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    const bool ok = err == ESP_OK &&
                    (status == 200 || status == 201 || status == 204 || status == 400 || status == 409);
    ESP_LOGI(TAG,
             "mqtt register url=%s user=%s status=%d err=%s ok=%s",
             url,
             gMqttUsername,
             status,
             esp_err_to_name(err),
             ok ? "yes" : "no");
    return ok;
}

static bool mqtt_manager_register_device_once()
{
#if !APP_MQTT_AUTO_REGISTER_ENABLED
    return true;
#else
    if (gMqttRegisterSucceeded) {
        return true;
    }

    const uint64_t nowMs = radar_now_ms();
    if (gMqttLastRegisterAttemptMs != 0U &&
        (nowMs - gMqttLastRegisterAttemptMs) < MQTT_RECONNECT_INTERVAL_MS) {
        return false;
    }

    gMqttLastRegisterAttemptMs = nowMs;
    mqtt_manager_refresh_enjoy_iot_identity();

    ESP_LOGI(TAG, "mqtt register attempt user=%s client_id=%s", gMqttUsername, gMqttState.client_id);
    if (mqtt_manager_register_device_with_url(APP_MQTT_REGISTER_API_URL)) {
        gMqttRegisterSucceeded = true;
        return true;
    }

    if (APP_MQTT_REGISTER_FALLBACK_API_URL[0] != '\0' &&
        std::strcmp(APP_MQTT_REGISTER_FALLBACK_API_URL, APP_MQTT_REGISTER_API_URL) != 0) {
        if (mqtt_manager_register_device_with_url(APP_MQTT_REGISTER_FALLBACK_API_URL)) {
            gMqttRegisterSucceeded = true;
            return true;
        }
    }

    ESP_LOGW(TAG, "mqtt register failed; mqtt connect will continue");
    return false;
#endif
}

static void mqtt_manager_refresh_enjoy_iot_identity(void)
{
    mqtt_manager_make_device_name(gMqttDeviceName, sizeof(gMqttDeviceName));
    std::strncpy(gMqttUsername, gMqttDeviceName, sizeof(gMqttUsername) - 1U);
    gMqttUsername[sizeof(gMqttUsername) - 1U] = '\0';

    std::snprintf(gMqttState.client_id,
                  sizeof(gMqttState.client_id),
                  "%s_%s_%s",
                  MQTT_PRODUCT_KEY,
                  gMqttDeviceName,
                  MQTT_DEVICE_MODEL);

    mqtt_manager_make_password(gMqttState.client_id, gMqttPassword, sizeof(gMqttPassword));

    std::snprintf(gMqttSubscribeTopic,
                  sizeof(gMqttSubscribeTopic),
                  "/sys/%s/%s/c/#",
                  MQTT_PRODUCT_KEY,
                  gMqttDeviceName);
    std::snprintf(gMqttPropertyPostTopic,
                  sizeof(gMqttPropertyPostTopic),
                  "/sys/%s/%s/s/event/property/post",
                  MQTT_PRODUCT_KEY,
                  gMqttDeviceName);
    std::snprintf(gMqttOtaUpgradeTopic,
                  sizeof(gMqttOtaUpgradeTopic),
                  "/ota/device/upgrade/%s/%s",
                  MQTT_PRODUCT_KEY,
                  gMqttDeviceName);
    std::snprintf(gMqttOtaProgressTopic,
                  sizeof(gMqttOtaProgressTopic),
                  "/ota/device/progress/%s/%s",
                  MQTT_PRODUCT_KEY,
                  gMqttDeviceName);
    std::snprintf(gMqttOtaResultTopic,
                  sizeof(gMqttOtaResultTopic),
                  "/ota/device/inform/%s/%s",
                  MQTT_PRODUCT_KEY,
                  gMqttDeviceName);

    std::strncpy(gMqttState.test_topic,
                 gMqttPropertyPostTopic,
                 sizeof(gMqttState.test_topic) - 1U);
    gMqttState.test_topic[sizeof(gMqttState.test_topic) - 1U] = '\0';
}

static const char *json_find_value_start(const char *json, const char *key)
{
    if (json == nullptr || key == nullptr) {
        return nullptr;
    }

    char pattern[48] = {};
    std::snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *keyPos = std::strstr(json, pattern);
    if (keyPos == nullptr) {
        return nullptr;
    }

    const char *colonPos = std::strchr(keyPos + std::strlen(pattern), ':');
    if (colonPos == nullptr) {
        return nullptr;
    }

    const char *valuePos = colonPos + 1;
    while (*valuePos == ' ' || *valuePos == '\t' || *valuePos == '\r' || *valuePos == '\n') {
        ++valuePos;
    }
    return valuePos;
}

// Find the start of the params object in an MQTT JSON payload.
static const char *json_find_params_object(const char *json)
{
    if (json == nullptr) {
        return nullptr;
    }

    const char *paramsPos = std::strstr(json, "\"params\"");
    if (paramsPos == nullptr) {
        return nullptr;
    }

    const char *colonPos = std::strchr(paramsPos + 8, ':');
    if (colonPos == nullptr) {
        return nullptr;
    }

    const char *bracePos = std::strchr(colonPos + 1, '{');
    if (bracePos == nullptr) {
        return nullptr;
    }

    return bracePos;
}

static int json_hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static bool json_extract_string(const char *json, const char *key, char *buffer, size_t buffer_size)
{
    if (buffer == nullptr || buffer_size == 0U) {
        return false;
    }

    const char *valuePos = json_find_value_start(json, key);
    if (valuePos == nullptr || *valuePos != '"') {
        return false;
    }

    ++valuePos;
    size_t out = 0U;
    while (*valuePos != '\0' && out < buffer_size - 1U) {
        if (*valuePos == '"') {
            buffer[out] = '\0';
            return true;
        }

        if (*valuePos != '\\') {
            buffer[out++] = *valuePos++;
            continue;
        }

        ++valuePos;
        if (*valuePos == '\0') {
            break;
        }

        switch (*valuePos) {
        case '"':
        case '\\':
        case '/':
            buffer[out++] = *valuePos++;
            break;
        case 'b':
            buffer[out++] = '\b';
            ++valuePos;
            break;
        case 'f':
            buffer[out++] = '\f';
            ++valuePos;
            break;
        case 'n':
            buffer[out++] = '\n';
            ++valuePos;
            break;
        case 'r':
            buffer[out++] = '\r';
            ++valuePos;
            break;
        case 't':
            buffer[out++] = '\t';
            ++valuePos;
            break;
        case 'u': {
            const int h0 = json_hex_nibble(valuePos[1]);
            const int h1 = json_hex_nibble(valuePos[2]);
            const int h2 = json_hex_nibble(valuePos[3]);
            const int h3 = json_hex_nibble(valuePos[4]);
            if (h0 < 0 || h1 < 0 || h2 < 0 || h3 < 0) {
                buffer[out] = '\0';
                return false;
            }
            const unsigned codepoint = (unsigned)((h0 << 12) | (h1 << 8) | (h2 << 4) | h3);
            if (codepoint <= 0x7FU) {
                buffer[out++] = static_cast<char>(codepoint);
            } else if (codepoint <= 0x7FFU && out + 1U < buffer_size - 1U) {
                buffer[out++] = static_cast<char>(0xC0U | (codepoint >> 6));
                buffer[out++] = static_cast<char>(0x80U | (codepoint & 0x3FU));
            } else if (out + 2U < buffer_size - 1U) {
                buffer[out++] = static_cast<char>(0xE0U | (codepoint >> 12));
                buffer[out++] = static_cast<char>(0x80U | ((codepoint >> 6) & 0x3FU));
                buffer[out++] = static_cast<char>(0x80U | (codepoint & 0x3FU));
            }
            valuePos += 5;
            break;
        }
        default:
            buffer[out++] = *valuePos++;
            break;
        }
    }
    buffer[out] = '\0';
    return false;
}

static bool json_extract_bool(const char *json, const char *key, bool *value)
{
    if (value == nullptr) {
        return false;
    }

    const char *valuePos = json_find_value_start(json, key);
    if (valuePos == nullptr) {
        return false;
    }

    if (std::strncmp(valuePos, "true", 4) == 0) {
        *value = true;
        return true;
    }
    if (std::strncmp(valuePos, "false", 5) == 0) {
        *value = false;
        return true;
    }
    return false;
}

static bool json_extract_ulong(const char *json, const char *key, unsigned long *value)
{
    if (value == nullptr) {
        return false;
    }

    const char *valuePos = json_find_value_start(json, key);
    if (valuePos == nullptr) {
        return false;
    }

    char *endPtr = nullptr;
    const unsigned long parsed = std::strtoul(valuePos, &endPtr, 10);
    if (endPtr == valuePos) {
        return false;
    }
    *value = parsed;
    return true;
}

static void mqtt_manager_build_reply_topic(const char *request_topic,
                                           char *buffer,
                                           size_t buffer_size)
{
    if (request_topic == nullptr || buffer == nullptr || buffer_size == 0U) {
        return;
    }

    std::strncpy(buffer, request_topic, buffer_size - 1U);
    buffer[buffer_size - 1U] = '\0';

    char *commandPos = std::strstr(buffer, "/c/");
    if (commandPos != nullptr) {
        commandPos[1] = 's';
    }

    const size_t used = std::strlen(buffer);
    if (used < buffer_size - 1U) {
        std::snprintf(buffer + used, buffer_size - used, "_reply");
    }
}

static bool mqtt_manager_publish_reply(const char *request_topic,
                                       const char *request_id,
                                       const char *request_method,
                                       int code,
                                       const char *params_json)
{
    char replyTopic[160] = {};
    mqtt_manager_build_reply_topic(request_topic, replyTopic, sizeof(replyTopic));
    if (replyTopic[0] == '\0') {
        return false;
    }

    char payload[512] = {};
    std::snprintf(payload,
                  sizeof(payload),
                  "{\"id\":\"%s\",\"method\":\"%s_reply\",\"code\":%d,\"params\":%s}",
                  request_id != nullptr ? request_id : "",
                  request_method != nullptr ? request_method : "",
                  code,
                  params_json != nullptr ? params_json : "{}");

    return mqtt_manager_publish_text(replyTopic, payload, 1, 0);
}

bool mqtt_manager_publish_ota_version_report(void)
{
    if (gMqttOtaResultTopic[0] == '\0') {
        return false;
    }
    char payload[256] = {};
    std::snprintf(payload,
                  sizeof(payload),
                  "{\"id\":\"%lu\",\"version\":\"%s\",\"module\":\"%s\"}",
                  static_cast<unsigned long>(gMqttMessageId++),
                  APP_VERSION,
                  OTA_MODULE_NAME);
    const bool ok = mqtt_manager_publish_text(gMqttOtaResultTopic, payload, 1, 0);
    ESP_LOGI(TAG, "mqtt ota version report topic=%s ok=%s", gMqttOtaResultTopic, ok ? "yes" : "no");
    return ok;
}

bool mqtt_manager_publish_ota_progress(const char *request_id,
                                       int step,
                                       const char *description,
                                       const char *module)
{
    if (gMqttOtaProgressTopic[0] == '\0') {
        return false;
    }
    char payload[512] = {};
    std::snprintf(payload,
                  sizeof(payload),
                  "{\"id\":\"%s\",\"params\":{\"step\":%d,\"desc\":\"%s\",\"module\":\"%s\"}}",
                  request_id != nullptr ? request_id : "",
                  step,
                  description != nullptr ? description : "",
                  module != nullptr && module[0] != '\0' ? module : OTA_MODULE_NAME);
    const bool ok = mqtt_manager_publish_text(gMqttOtaProgressTopic, payload, 1, 0);
    ESP_LOGI(TAG, "mqtt ota progress step=%d ok=%s", step, ok ? "yes" : "no");
    return ok;
}

bool mqtt_manager_publish_ota_result_inform(const char *request_id,
                                            int step,
                                            const char *description,
                                            const char *module)
{
    if (gMqttOtaResultTopic[0] == '\0') {
        return false;
    }
    char payload[512] = {};
    std::snprintf(payload,
                  sizeof(payload),
                  "{\"id\":\"%s\",\"version\":\"%s\",\"module\":\"%s\",\"step\":%d,\"desc\":\"%s\"}",
                  request_id != nullptr ? request_id : "",
                  APP_VERSION,
                  module != nullptr && module[0] != '\0' ? module : OTA_MODULE_NAME,
                  step,
                  description != nullptr ? description : "");
    const bool ok = mqtt_manager_publish_text(gMqttOtaResultTopic, payload, 1, 0);
    ESP_LOGI(TAG, "mqtt ota result inform ok=%s", ok ? "yes" : "no");
    return ok;
}

static void mqtt_manager_ota_progress_callback(const char *request_id,
                                               int step,
                                               const char *description,
                                               const char *module)
{
    (void)mqtt_manager_publish_ota_progress(request_id, step, description, module);
}

static void mqtt_manager_ota_result_callback(const char *request_id,
                                             int step,
                                             const char *description,
                                             const char *module)
{
    (void)mqtt_manager_publish_ota_result_inform(request_id, step, description, module);
}

static void mqtt_manager_handle_ota_upgrade(const char *payload)
{
    ota_manager_mark_state(OTA_NOTIFIED);
    OtaUpgradeTask task = {};
    char errorMsg[128] = {};
    int errorStep = -1;
    if (!ota_manager_parse_upgrade_message(payload, &task, errorMsg, sizeof(errorMsg))) {
        ota_manager_mark_state(OTA_REJECTED);
        (void)mqtt_manager_publish_ota_progress("", -1, errorMsg, OTA_MODULE_NAME);
        return;
    }

    if (task.code == 1000) {
        ota_manager_mark_state(OTA_IDLE);
        (void)mqtt_manager_publish_ota_progress(task.id, 100, "Current firmware is up to date", task.module);
        return;
    }

    ota_manager_mark_state(OTA_VALIDATING);
    if (!ota_manager_validate_task(&task, errorMsg, sizeof(errorMsg), &errorStep)) {
        ota_manager_mark_state(std::strncmp(errorMsg, "Only HTTPS", 10) == 0 ? OTA_UNSUPPORTED_PROTOCOL : OTA_REJECTED);
        (void)mqtt_manager_publish_ota_progress(task.id, errorStep, errorMsg, task.module);
        return;
    }

    ota_manager_store_task(&task);
    ota_manager_mark_state(OTA_READY);
    gOtaExecutionRequested = true;
    (void)mqtt_manager_publish_ota_progress(task.id, 1, "OTA task accepted, waiting for HTTPS download", task.module);
}

static void mqtt_manager_handle_downlink(const char *topic, const char *payload)
{
    if (topic != nullptr && gMqttOtaUpgradeTopic[0] != '\0' &&
        std::strcmp(topic, gMqttOtaUpgradeTopic) == 0) {
        mqtt_manager_handle_ota_upgrade(payload);
        return;
    }

    char method[64] = {};
    char id[32] = {};
    (void)json_extract_string(payload, "method", method, sizeof(method));
    (void)json_extract_string(payload, "id", id, sizeof(id));

    if (std::strcmp(method, "thing.service.property.set") == 0) {
        bool enabled = tasks_manager_get_continuous_send_enabled();
        unsigned long interval = tasks_manager_get_continuous_send_interval_ms();
        
        // 从 params 对象中读取字段（和 Arduino 一致）
        const char *paramsStart = json_find_params_object(payload);
        if (paramsStart != nullptr) {
            (void)json_extract_bool(paramsStart, "continuousSendEnabled", &enabled);
            (void)json_extract_ulong(paramsStart, "continuousSendInterval", &interval);
        }
        
        tasks_manager_set_continuous_send(enabled, interval);
        (void)mqtt_manager_publish_reply(topic, id, method, 0, "{\"success\":true}");
        return;
    }

    if (std::strcmp(method, "thing.service.property.get") == 0) {
        const SensorData data = radar_manager_get_sensor_data();
        char params[384] = {};
        std::snprintf(params,
                      sizeof(params),
                      "{\"heartRate\":%.1f,\"breathingRate\":%.1f,"
                      "\"personDetected\":%u,\"humanActivity\":%u,\"humanDistance\":%u,"
                      "\"sleepState\":%u,\"continuousSendEnabled\":%s,"
                      "\"continuousSendInterval\":%lu}",
                      data.heart_rate,
                      data.breath_rate,
                      (unsigned)data.presence,
                      (unsigned)data.motion,
                      (unsigned)data.distance,
                      (unsigned)data.sleep_state,
                      tasks_manager_get_continuous_send_enabled() ? "true" : "false",
                      tasks_manager_get_continuous_send_interval_ms());
        (void)mqtt_manager_publish_reply(topic, id, method, 0, params);
        return;
    }

    if (std::strcmp(method, "thing.event.property.post_reply") == 0) {
        ESP_LOGD(TAG, "mqtt property post reply id=%s", id);
        return;
    }

    if (std::strncmp(method, "thing.service.", 14) == 0) {
        (void)mqtt_manager_publish_reply(topic, id, method, 0, "{\"success\":true}");
        return;
    }

    ESP_LOGW(TAG, "unsupported mqtt method=%s", method);
}

static void mqtt_manager_set_state_internal(MqttManagerState state)
{
    gMqttState.state = state;
    gMqttState.last_state_change_ms = radar_now_ms();
}

static void mqtt_manager_copy_uri(char *target, size_t target_size, const char *source)
{
    if (target == nullptr || target_size == 0U) {
        return;
    }
    if (source == nullptr) {
        target[0] = '\0';
        return;
    }
    std::strncpy(target, source, target_size - 1U);
    target[target_size - 1U] = '\0';
}

static bool mqtt_manager_has_fallback_uri()
{
    return gMqttFallbackUri[0] != '\0' &&
           gMqttPrimaryUri[0] != '\0' &&
           std::strcmp(gMqttFallbackUri, gMqttPrimaryUri) != 0;
}

static void mqtt_manager_select_next_uri_after_failure()
{
    if (!mqtt_manager_has_fallback_uri()) {
        return;
    }

    gMqttUsingFallback = !gMqttUsingFallback;
    mqtt_manager_copy_uri(gMqttState.uri,
                          sizeof(gMqttState.uri),
                          gMqttUsingFallback ? gMqttFallbackUri : gMqttPrimaryUri);
    ESP_LOGW(TAG,
             "mqtt switch broker after failed attempt uri=%s fallback=%u",
             gMqttState.uri,
             (unsigned)gMqttUsingFallback);
}

static void mqtt_event_handler(void *handler_args,
                               esp_event_base_t base,
                               int32_t event_id,
                               void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event = static_cast<esp_mqtt_event_handle_t>(event_data);

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        gMqttState.connected = 1U;
        gMqttLastAttemptFailed = false;
        gMqttMainSubscribeAcked = false;
        gMqttInitialReportsSent = false;
        mqtt_manager_set_state_internal(MQTT_MANAGER_CONNECTED);
        ESP_LOGI(TAG, "mqtt connected uri=%s fallback=%u", gMqttState.uri, (unsigned)gMqttUsingFallback);
        if (gMqttSubscribeTopic[0] != '\0') {
            gMqttSubscribeMsgId = esp_mqtt_client_subscribe(gMqttClient, gMqttSubscribeTopic, 0);
            ESP_LOGI(TAG, "mqtt subscribe topic=%s msg_id=%d", gMqttSubscribeTopic, gMqttSubscribeMsgId);
        }
        if (gMqttOtaUpgradeTopic[0] != '\0') {
            gMqttOtaSubscribeMsgId = esp_mqtt_client_subscribe(gMqttClient, gMqttOtaUpgradeTopic, 0);
            ESP_LOGI(TAG, "mqtt subscribe ota topic=%s msg_id=%d", gMqttOtaUpgradeTopic, gMqttOtaSubscribeMsgId);
        }
        break;
    case MQTT_EVENT_SUBSCRIBED:
        ESP_LOGI(TAG, "mqtt subscribed ack msg_id=%d", event->msg_id);
        if (event->msg_id == gMqttSubscribeMsgId) {
            gMqttMainSubscribeAcked = true;
            ESP_LOGI(TAG,
                     "mqtt gateway registration prerequisites ready product_key=%s device_name=%s model=%s topic=%s",
                     MQTT_PRODUCT_KEY,
                     gMqttDeviceName,
                     MQTT_DEVICE_MODEL,
                     gMqttSubscribeTopic);
            if (!gMqttInitialReportsSent) {
                gMqttInitialReportsSent = true;
                (void)mqtt_manager_publish_online();
                (void)mqtt_manager_publish_ota_version_report();
                if (!gOtaBootResultChecked) {
                    gOtaBootResultChecked = true;
                    (void)ota_manager_check_pending_result(mqtt_manager_ota_progress_callback,
                                                           mqtt_manager_ota_result_callback);
                }
            }
        }
        break;
    case MQTT_EVENT_DISCONNECTED:
        if (gMqttState.state == MQTT_MANAGER_CONNECTING || gMqttState.state == MQTT_MANAGER_ERROR) {
            gMqttLastAttemptFailed = true;
        }
        gMqttState.connected = 0U;
        gMqttMainSubscribeAcked = false;
        gMqttInitialReportsSent = false;
        mqtt_manager_set_state_internal(MQTT_MANAGER_DISCONNECTED);
        ESP_LOGW(TAG, "mqtt disconnected");
        break;
    case MQTT_EVENT_ERROR:
        gMqttState.connected = 0U;
        gMqttMainSubscribeAcked = false;
        gMqttInitialReportsSent = false;
        gMqttLastAttemptFailed = true;
        mqtt_manager_set_state_internal(MQTT_MANAGER_ERROR);
        ESP_LOGE(TAG, "mqtt error");
        break;
    case MQTT_EVENT_DATA: {
        char topic[160] = {};
        char payload[1024] = {};
        const int topicLen = event->topic_len < (int)(sizeof(topic) - 1U)
                                 ? event->topic_len
                                 : (int)(sizeof(topic) - 1U);
        const int payloadLen = event->data_len < (int)(sizeof(payload) - 1U)
                                   ? event->data_len
                                   : (int)(sizeof(payload) - 1U);
        std::memcpy(topic, event->topic, static_cast<size_t>(topicLen));
        topic[topicLen] = '\0';
        std::memcpy(payload, event->data, static_cast<size_t>(payloadLen));
        payload[payloadLen] = '\0';
        ESP_LOGI(TAG, "mqtt downlink topic=%s payload=%s", topic, payload);
        mqtt_manager_handle_downlink(topic, payload);
        break;
    }
    default:
        break;
    }
}

static void mqtt_connect_task(void *parameter)
{
    (void)parameter;

    while (true) {
        // 安全清理：在错误/断开状态下回收 client 实例
        if (gMqttClient != nullptr &&
            (gMqttState.state == MQTT_MANAGER_ERROR ||
             gMqttState.state == MQTT_MANAGER_DISCONNECTED) &&
            gMqttState.connected == 0U) {
            ESP_LOGI(TAG, "mqtt client recycle state=%d", (int)gMqttState.state);
            esp_mqtt_client_destroy(gMqttClient);
            gMqttClient = nullptr;
            if (gMqttLastAttemptFailed) {
                mqtt_manager_select_next_uri_after_failure();
                gMqttLastAttemptFailed = false;
            }
        }

        const bool shouldConnect =
            gMqttState.initialized != 0U &&
            gMqttState.configured != 0U &&
            gMqttState.connected == 0U &&
            wifi_manager_is_connected() &&
            gMqttState.state != MQTT_MANAGER_CONNECTING;

        if (shouldConnect) {
            (void)mqtt_manager_register_device_once();

            if (gMqttClient == nullptr) {
                mqtt_manager_refresh_enjoy_iot_identity();
                esp_mqtt_client_config_t mqttCfg = {};
                mqttCfg.broker.address.uri = gMqttState.uri;
                mqttCfg.credentials.client_id = gMqttState.client_id;
                mqttCfg.credentials.username = gMqttUsername;
                mqttCfg.credentials.authentication.password = gMqttPassword;
                mqttCfg.buffer.size = 1024;
                mqttCfg.network.disable_auto_reconnect = true;
                gMqttClient = esp_mqtt_client_init(&mqttCfg);
                if (gMqttClient == nullptr) {
                    mqtt_manager_set_state_internal(MQTT_MANAGER_ERROR);
                    ESP_LOGE(TAG, "failed to init mqtt client");
                    vTaskDelay(pdMS_TO_TICKS(MQTT_RECONNECT_INTERVAL_MS));
                    continue;
                }
                esp_mqtt_client_register_event(gMqttClient,
                                               MQTT_EVENT_ANY,
                                               mqtt_event_handler,
                                               nullptr);
            }

            gMqttState.reconnect_attempts += 1U;
            mqtt_manager_set_state_internal(MQTT_MANAGER_CONNECTING);
            ESP_LOGI(TAG,
                     "mqtt connect attempt uri=%s fallback=%u client_id=%s username=%s password=%s",
                     gMqttState.uri,
                     (unsigned)gMqttUsingFallback,
                     gMqttState.client_id,
                     gMqttUsername,
                     gMqttPassword);

            esp_err_t err = esp_mqtt_client_start(gMqttClient);
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
                gMqttLastAttemptFailed = true;
                mqtt_manager_set_state_internal(MQTT_MANAGER_ERROR);
                ESP_LOGE(TAG, "esp_mqtt_client_start failed: %s", esp_err_to_name(err));
            }
        }

        if (gOtaExecutionRequested &&
            gMqttState.connected != 0U &&
            ota_manager_has_executable_task()) {
            gOtaExecutionRequested = false;
            (void)ota_manager_execute_https(mqtt_manager_ota_progress_callback,
                                            mqtt_manager_ota_result_callback);
        }

        vTaskDelay(pdMS_TO_TICKS(MQTT_RECONNECT_INTERVAL_MS));
    }
}

bool mqtt_manager_init(void)
{
    if (gMqttState.initialized) {
        return true;
    }

    gMqttState.initialized = 1U;
    gMqttState.connected = 0U;
    gMqttState.configured = 0U;
    gMqttState.reconnect_attempts = 0U;
    gMqttState.uri[0] = '\0';
    gMqttPrimaryUri[0] = '\0';
    gMqttFallbackUri[0] = '\0';
    gMqttUsingFallback = false;
    gMqttLastAttemptFailed = false;
    gMqttRegisterSucceeded = false;
    gMqttLastRegisterAttemptMs = 0U;
    gMqttSubscribeMsgId = -1;
    gMqttOtaSubscribeMsgId = -1;
    gMqttMainSubscribeAcked = false;
    gMqttInitialReportsSent = false;
    gMqttState.client_id[0] = '\0';
    gMqttState.test_topic[0] = '\0';
    ota_manager_init();
    mqtt_manager_set_state_internal(MQTT_MANAGER_INITIALIZED);
    system_state_set_mqtt_ready(1U);

    if (gMqttConnectTaskHandle == nullptr) {
        if (xTaskCreate(mqtt_connect_task,
                        "mqtt_connect_task",
                        4096,
                        nullptr,
                        2,
                        &gMqttConnectTaskHandle) != pdPASS) {
            system_state_set_mqtt_ready(0U);
            mqtt_manager_set_state_internal(MQTT_MANAGER_ERROR);
            ESP_LOGE(TAG, "failed to create mqtt_connect_task");
            return false;
        }
        ESP_LOGI(TAG, "mqtt_connect_task started");
    }

    ESP_LOGI(TAG, "minimal mqtt manager initialized");
    return true;
}

bool mqtt_manager_configure(const char *uri, const char *client_id)
{
    if (uri == nullptr || uri[0] == '\0') {
        ESP_LOGW(TAG, "mqtt config rejected: empty uri");
        return false;
    }

    mqtt_manager_copy_uri(gMqttPrimaryUri, sizeof(gMqttPrimaryUri), uri);
    mqtt_manager_copy_uri(gMqttFallbackUri, sizeof(gMqttFallbackUri), APP_MQTT_FALLBACK_BROKER_URI);
    mqtt_manager_copy_uri(gMqttState.uri, sizeof(gMqttState.uri), gMqttPrimaryUri);
    gMqttUsingFallback = false;
    gMqttLastAttemptFailed = false;
    gMqttRegisterSucceeded = false;
    gMqttLastRegisterAttemptMs = 0U;
    gMqttSubscribeMsgId = -1;
    gMqttOtaSubscribeMsgId = -1;
    gMqttMainSubscribeAcked = false;
    gMqttInitialReportsSent = false;
    (void)client_id;
    mqtt_manager_refresh_enjoy_iot_identity();
    gMqttState.configured = 1U;

    if (gMqttClient != nullptr) {
        esp_mqtt_client_stop(gMqttClient);
        esp_mqtt_client_destroy(gMqttClient);
        gMqttClient = nullptr;
    }

    mqtt_manager_set_state_internal(MQTT_MANAGER_INITIALIZED);
    ESP_LOGI(TAG,
             "mqtt configured uri=%s fallback_uri=%s client_id=%s username=%s sub=%s post=%s",
             gMqttState.uri,
             gMqttFallbackUri[0] != '\0' ? gMqttFallbackUri : "(none)",
             gMqttState.client_id,
             gMqttUsername,
             gMqttSubscribeTopic,
             gMqttPropertyPostTopic);
    // 打印完整鉴权三元组，用于和 Arduino 版逐字符对比
    ESP_LOGI(TAG,
             "mqtt auth client_id=%s username=%s password=%s",
             gMqttState.client_id,
             gMqttUsername,
             gMqttPassword);
    return true;
}

bool mqtt_manager_is_initialized(void)
{
    return gMqttState.initialized != 0U;
}

bool mqtt_manager_is_connected(void)
{
    return gMqttState.connected != 0U && gMqttMainSubscribeAcked;
}

MqttManagerSnapshot mqtt_manager_get_snapshot(void)
{
    return gMqttState;
}

bool mqtt_manager_refresh_identity(void)
{
    if (gMqttState.initialized == 0U) {
        return false;
    }

    if (gMqttClient != nullptr) {
        (void)esp_mqtt_client_stop(gMqttClient);
        esp_mqtt_client_destroy(gMqttClient);
        gMqttClient = nullptr;
    }

    gMqttState.connected = 0U;
    mqtt_manager_refresh_enjoy_iot_identity();
    mqtt_manager_set_state_internal(gMqttState.configured != 0U ? MQTT_MANAGER_INITIALIZED
                                                                 : MQTT_MANAGER_DISCONNECTED);
    ESP_LOGI(TAG,
             "mqtt identity refreshed client_id=%s username=%s sub=%s post=%s",
             gMqttState.client_id,
             gMqttUsername,
             gMqttSubscribeTopic,
             gMqttPropertyPostTopic);
    return true;
}

bool mqtt_manager_publish_text(const char *topic, const char *payload, int qos, int retain)
{
    if (gMqttClient == nullptr || !mqtt_manager_is_connected() || topic == nullptr || payload == nullptr) {
        return false;
    }

    const int msgId = esp_mqtt_client_publish(gMqttClient, topic, payload, 0, qos, retain);
    return msgId >= 0;
}

bool mqtt_manager_publish_online(void)
{
    if (gMqttPropertyPostTopic[0] == '\0') {
        return false;
    }

    // Use the compact WiFi STA MAC as the platform deviceId.
    static char deviceId[32] = {};
    mqtt_manager_make_payload_device_id(deviceId, sizeof(deviceId));

    static char payload[384];
    payload[0] = '\0';
    std::snprintf(payload,
                  sizeof(payload),
                  "{\"id\":\"%lu\",\"method\":\"thing.event.property.post\","
                  "\"params\":{\"deviceId\":\"%s\",\"reportType\":\"heartbeat\","
                  "\"personDetected\":0,\"heartbeat\":1,\"timestamp\":%llu}}",
                  static_cast<unsigned long>(gMqttMessageId++),
                  deviceId,
                  (unsigned long long)radar_now_ms());

    const bool ok = mqtt_manager_publish_text(gMqttPropertyPostTopic, payload, 1, 0);
    ESP_LOGI(TAG, "mqtt heartbeat publish topic=%s ok=%s", gMqttPropertyPostTopic, ok ? "yes" : "no");
    return ok;
}

bool mqtt_manager_publish_radar_snapshot(const RadarReportSnapshot *snapshot)
{
    if (snapshot == nullptr) {
        return false;
    }

    if (gMqttPropertyPostTopic[0] == '\0') {
        return false;
    }

    const bool isNoOne = snapshot->presence == 0U ||
                         (snapshot->heart_rate == 0.0f && snapshot->breath_rate == 0.0f);
    const WiFiManagerSnapshot wifiSnapshot = wifi_manager_get_snapshot();
    const uint8_t primaryEmotion =
        snapshot->emotion_valid != 0U ? snapshot->primary_emotion : 8U;
    const uint8_t secondaryEmotion =
        snapshot->emotion_valid != 0U ? snapshot->secondary_emotion : 8U;

    // Use the compact WiFi STA MAC as the platform deviceId.
    static char deviceId[32] = {};
    mqtt_manager_make_payload_device_id(deviceId, sizeof(deviceId));

    static char payload[1024];
    payload[0] = '\0';
    if (isNoOne) {
        std::snprintf(payload,
                      sizeof(payload),
                      "{\"id\":\"%lu\",\"method\":\"thing.event.property.post\","
                      "\"params\":{\"deviceId\":\"%s\",\"reportType\":\"heartbeat\","
                      "\"personDetected\":0,\"heartbeat\":1,\"timestamp\":%llu}}",
                      static_cast<unsigned long>(gMqttMessageId++),
                      deviceId,
                      (unsigned long long)radar_now_ms());
    } else {
        std::snprintf(payload,
                      sizeof(payload),
                      "{\"id\":\"%lu\",\"method\":\"thing.event.property.post\","
                      "\"params\":{\"deviceId\":\"%s\",\"reportType\":\"daily\","
                      "\"heartRate\":%.1f,\"breathingRate\":%.1f,"
                      "\"personDetected\":%u,\"humanActivity\":%u,\"humanDistance\":%u,"
                      "\"algorithmState\":%d,\"sleepProgress\":%.1f,"
                      "\"humanPositionX\":%d,\"humanPositionY\":%d,\"humanPositionZ\":%d,"
                      "\"wifiIP\":\"%s\",\"primaryEmotion\":%u,\"secondaryEmotion\":%u,"
                      "\"emotionValid\":%u,"
                      "\"bodyMovement\":%u,\"abnormalState\":%u,"
                      "\"heartbeatWaveform\":%d,\"breathingWaveform\":%d,"
                      "\"bedStatus\":%u,\"struggleAlert\":%u,\"noOneAlert\":%u,"
                      "\"sleepState\":%u}}",
                      static_cast<unsigned long>(gMqttMessageId++),
                      deviceId,
                      snapshot->heart_rate,
                      snapshot->breath_rate,
                      static_cast<unsigned>(snapshot->presence),
                      static_cast<unsigned>(snapshot->motion),
                      static_cast<unsigned>(snapshot->distance),
                      snapshot->algorithm_state,
                      snapshot->sleep_progress,
                      (int)snapshot->pos_x,
                      (int)snapshot->pos_y,
                      (int)snapshot->pos_z,
                      wifiSnapshot.ip,
                      static_cast<unsigned>(primaryEmotion),
                      static_cast<unsigned>(secondaryEmotion),
                      static_cast<unsigned>(snapshot->emotion_valid),
                      static_cast<unsigned>(snapshot->body_movement),
                      static_cast<unsigned>(snapshot->abnormal_state),
                      snapshot->heartbeat_waveform,
                      snapshot->breathing_waveform,
                      static_cast<unsigned>(snapshot->bed_status),
                      static_cast<unsigned>(snapshot->struggle_alert),
                      static_cast<unsigned>(snapshot->no_one_alert),
                      static_cast<unsigned>(snapshot->sleep_state));
    }

    const bool ok = mqtt_manager_publish_text(gMqttPropertyPostTopic, payload, 1, 0);
    ESP_LOGI(TAG, "mqtt property publish topic=%s ok=%s", gMqttPropertyPostTopic, ok ? "yes" : "no");
    return ok;
}

bool mqtt_manager_publish_sleep_snapshot(const RadarReportSnapshot *snapshot)
{
    if (snapshot == nullptr) {
        return false;
    }

    if (gMqttPropertyPostTopic[0] == '\0') {
        return false;
    }

    if (snapshot->sleep_state != 0U && snapshot->sleep_state != 1U) {
        ESP_LOGD(TAG, "skip mqtt sleep publish, sleep_state=%u", (unsigned)snapshot->sleep_state);
        return false;
    }

    // Use the compact WiFi STA MAC as the platform deviceId.
    static char deviceId[32] = {};
    mqtt_manager_make_payload_device_id(deviceId, sizeof(deviceId));

    const unsigned avgBreathingRate =
        snapshot->analysis_valid != 0U && snapshot->avg_sleep_breath_rate > 0.0f
            ? static_cast<unsigned>(snapshot->avg_sleep_breath_rate)
            : static_cast<unsigned>(snapshot->avg_breath_rate);
    const unsigned avgHeartRate =
        snapshot->analysis_valid != 0U && snapshot->avg_sleep_heart_rate > 0.0f
            ? static_cast<unsigned>(snapshot->avg_sleep_heart_rate)
            : static_cast<unsigned>(snapshot->avg_heart_rate);

    static char sleepPayload[1536];
    sleepPayload[0] = '\0';
    std::snprintf(sleepPayload,
                  sizeof(sleepPayload),
                  "{\"id\":\"%lu\",\"method\":\"thing.event.property.post\","
                  "\"params\":{\"deviceId\":\"%s\",\"reportType\":\"sleep\","
                  "\"outOfBedCount\":%u,\"turnCount\":%u,"
                  "\"avgBreathingRate\":%u,\"avgHeartRate\":%u,\"apneaCount\":%u,"
                  "\"abnormalState\":%u,\"bodyMovement\":%u,\"breathStatus\":%u,"
                  "\"sleepState\":%u,\"largeMoveRatio\":%u,\"smallMoveRatio\":%u,"
                  "\"struggleAlert\":%u,\"algoTotalSleepTime\":%llu,"
                  "\"algoDeepSleepTime\":%llu,\"algoLightSleepTime\":%llu,"
                  "\"algoRemSleepTime\":%llu,\"algoAwakeTime\":%llu,"
                  "\"algoOutOfBedTime\":%llu,\"algoSleepLatency\":%llu,"
                  "\"algoWakeCount\":%d,\"algoSleepCycles\":%d,"
                  "\"algoTotalScore\":%.1f,\"apneaEvents\":%d,"
                  "\"hypopneaEvents\":%d,\"apneaTotalEvents\":%d,"
                  "\"apneaDuration\":%llu,\"apneaAhi\":%.2f,"
                  "\"apneaRiskScore\":%.1f,\"apneaRiskLevel\":%u,"
                  "\"apneaValid\":%u}}",
                  static_cast<unsigned long>(gMqttMessageId++),
                  deviceId,
                  static_cast<unsigned>(snapshot->turn_count),
                  static_cast<unsigned>(snapshot->turnover_count),
                  avgBreathingRate,
                  avgHeartRate,
                  static_cast<unsigned>(snapshot->apnea_count),
                  static_cast<unsigned>(snapshot->abnormal_state),
                  static_cast<unsigned>(snapshot->body_movement),
                  static_cast<unsigned>(snapshot->breath_status),
                  static_cast<unsigned>(snapshot->sleep_state),
                  static_cast<unsigned>(snapshot->large_move_ratio),
                  static_cast<unsigned>(snapshot->small_move_ratio),
                  static_cast<unsigned>(snapshot->struggle_alert),
                  static_cast<unsigned long long>(snapshot->algo_total_sleep_time / 60000ULL),
                  static_cast<unsigned long long>(snapshot->algo_deep_sleep_time / 60000ULL),
                  static_cast<unsigned long long>(snapshot->algo_light_sleep_time / 60000ULL),
                  static_cast<unsigned long long>(snapshot->algo_rem_sleep_time / 60000ULL),
                  static_cast<unsigned long long>(snapshot->algo_awake_time / 60000ULL),
                  static_cast<unsigned long long>(snapshot->algo_out_of_bed_time / 60000ULL),
                  static_cast<unsigned long long>(snapshot->algo_sleep_latency / 60000ULL),
                  snapshot->algo_wake_count,
                  snapshot->algo_sleep_cycles,
                  snapshot->algo_total_score,
                  snapshot->apnea_events,
                  snapshot->hypopnea_events,
                  snapshot->apnea_total_events,
                  static_cast<unsigned long long>(snapshot->apnea_duration),
                  snapshot->apnea_ahi,
                  snapshot->apnea_risk_score,
                  static_cast<unsigned>(snapshot->apnea_risk_level),
                  static_cast<unsigned>(snapshot->apnea_valid));

    const bool ok = mqtt_manager_publish_text(gMqttPropertyPostTopic, sleepPayload, 1, 0);
    ESP_LOGI(TAG, "mqtt sleep publish topic=%s ok=%s", gMqttPropertyPostTopic, ok ? "yes" : "no");
    return ok;
}
