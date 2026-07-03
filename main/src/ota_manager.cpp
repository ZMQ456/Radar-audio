#include "ota_manager.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "app_config.h"
#include "esp_err.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "radar_platform.h"

static const char *TAG = "ota_manager";
static const char *OTA_NVS_NAMESPACE = "ota_state";

static OtaState gOtaState = OTA_IDLE;
static OtaUpgradeTask gCurrentOtaTask = {};

static void copy_field(char *dst, size_t dst_size, const char *src)
{
    if (dst == nullptr || dst_size == 0U) {
        return;
    }
    dst[0] = '\0';
    if (src == nullptr) {
        return;
    }
    std::strncpy(dst, src, dst_size - 1U);
    dst[dst_size - 1U] = '\0';
}

static const char *json_find_value_start(const char *json, const char *key)
{
    if (json == nullptr || key == nullptr) {
        return nullptr;
    }
    char pattern[48] = {};
    std::snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *key_pos = std::strstr(json, pattern);
    if (key_pos == nullptr) {
        return nullptr;
    }
    const char *colon_pos = std::strchr(key_pos + std::strlen(pattern), ':');
    if (colon_pos == nullptr) {
        return nullptr;
    }
    const char *value_pos = colon_pos + 1;
    while (*value_pos == ' ' || *value_pos == '\t' || *value_pos == '\r' || *value_pos == '\n') {
        ++value_pos;
    }
    return value_pos;
}

static bool json_extract_string(const char *json, const char *key, char *buffer, size_t buffer_size)
{
    if (buffer == nullptr || buffer_size == 0U) {
        return false;
    }
    buffer[0] = '\0';
    const char *value_pos = json_find_value_start(json, key);
    if (value_pos == nullptr || *value_pos != '"') {
        return false;
    }
    ++value_pos;
    size_t out = 0U;
    while (*value_pos != '\0' && out < buffer_size - 1U) {
        if (*value_pos == '"') {
            buffer[out] = '\0';
            return true;
        }
        if (*value_pos == '\\' && value_pos[1] != '\0') {
            ++value_pos;
        }
        buffer[out++] = *value_pos++;
    }
    buffer[out] = '\0';
    return false;
}

static bool json_extract_int(const char *json, const char *key, int *value)
{
    if (value == nullptr) {
        return false;
    }
    const char *value_pos = json_find_value_start(json, key);
    if (value_pos == nullptr) {
        return false;
    }
    if (*value_pos == '"') {
        ++value_pos;
    }
    char *end_ptr = nullptr;
    const long parsed = std::strtol(value_pos, &end_ptr, 10);
    if (end_ptr == value_pos) {
        return false;
    }
    *value = static_cast<int>(parsed);
    return true;
}

static bool json_extract_u32(const char *json, const char *key, uint32_t *value)
{
    int parsed = 0;
    if (!json_extract_int(json, key, &parsed) || parsed < 0) {
        return false;
    }
    *value = static_cast<uint32_t>(parsed);
    return true;
}

static bool json_extract_boolish(const char *json, const char *key, uint8_t *value)
{
    if (value == nullptr) {
        return false;
    }
    const char *value_pos = json_find_value_start(json, key);
    if (value_pos == nullptr) {
        return false;
    }
    if (std::strncmp(value_pos, "true", 4) == 0) {
        *value = 1U;
        return true;
    }
    if (std::strncmp(value_pos, "false", 5) == 0) {
        *value = 0U;
        return true;
    }
    int parsed = 0;
    if (!json_extract_int(json, key, &parsed)) {
        return false;
    }
    *value = parsed != 0 ? 1U : 0U;
    return true;
}

static void set_error(char *error_msg, size_t error_msg_size, const char *message)
{
    copy_field(error_msg, error_msg_size, message);
}

void ota_manager_init(void)
{
    ota_manager_reset_task();
    ESP_LOGI(TAG, "ota manager initialized");
}

void ota_manager_reset_task(void)
{
    gOtaState = OTA_IDLE;
    std::memset(&gCurrentOtaTask, 0, sizeof(gCurrentOtaTask));
}

bool ota_manager_has_pending_task(void)
{
    return gCurrentOtaTask.id[0] != '\0';
}

bool ota_manager_has_executable_task(void)
{
    return gOtaState == OTA_READY && gCurrentOtaTask.id[0] != '\0';
}

OtaState ota_manager_get_state(void)
{
    return gOtaState;
}

const OtaUpgradeTask *ota_manager_get_current_task(void)
{
    return &gCurrentOtaTask;
}

void ota_manager_mark_state(OtaState state)
{
    gOtaState = state;
}

void ota_manager_store_task(const OtaUpgradeTask *task)
{
    if (task == nullptr) {
        return;
    }
    gCurrentOtaTask = *task;
    gCurrentOtaTask.received_at_ms = radar_now_ms();
}

bool ota_manager_parse_upgrade_message(const char *payload,
                                       OtaUpgradeTask *task,
                                       char *error_msg,
                                       size_t error_msg_size)
{
    if (payload == nullptr || task == nullptr) {
        set_error(error_msg, error_msg_size, "Invalid OTA parse argument");
        return false;
    }
    if (std::strchr(payload, '{') == nullptr) {
        set_error(error_msg, error_msg_size, "OTA message JSON parse failed");
        return false;
    }
    if (!json_extract_string(payload, "id", task->id, sizeof(task->id))) {
        set_error(error_msg, error_msg_size, "Missing OTA request id");
        return false;
    }

    std::memset(task, 0, sizeof(*task));
    (void)json_extract_string(payload, "id", task->id, sizeof(task->id));
    (void)json_extract_int(payload, "code", &task->code);
    (void)json_extract_string(payload, "message", task->message, sizeof(task->message));
    (void)json_extract_string(payload, "version", task->version, sizeof(task->version));
    (void)json_extract_string(payload, "module", task->module, sizeof(task->module));
    (void)json_extract_string(payload, "signMethod", task->sign_method, sizeof(task->sign_method));
    (void)json_extract_string(payload, "md5", task->md5, sizeof(task->md5));
    (void)json_extract_string(payload, "sign", task->sign, sizeof(task->sign));
    (void)json_extract_string(payload, "url", task->url, sizeof(task->url));
    (void)json_extract_string(payload, "extData", task->ext_data, sizeof(task->ext_data));
    (void)json_extract_u32(payload, "size", &task->size);
    (void)json_extract_boolish(payload, "isDiff", &task->is_diff);
    if (task->module[0] == '\0') {
        copy_field(task->module, sizeof(task->module), OTA_MODULE_NAME);
    }
    task->received_at_ms = radar_now_ms();
    copy_field(task->raw_payload, sizeof(task->raw_payload), payload);
    return true;
}

bool ota_manager_validate_task(const OtaUpgradeTask *task,
                               char *error_msg,
                               size_t error_msg_size,
                               int *error_step)
{
    if (error_step != nullptr) {
        *error_step = -1;
    }
    if (task == nullptr || task->id[0] == '\0') {
        set_error(error_msg, error_msg_size, "Missing OTA request id");
        return false;
    }
    if (task->code != 200 && task->code != 1000) {
        set_error(error_msg, error_msg_size, "Invalid OTA task status");
        return false;
    }
    if (task->module[0] != '\0' && std::strcmp(task->module, OTA_MODULE_NAME) != 0) {
        set_error(error_msg, error_msg_size, "OTA module mismatch");
        return false;
    }
    if (task->version[0] == '\0') {
        set_error(error_msg, error_msg_size, "Missing target version");
        return false;
    }
    if (task->is_diff != 0U) {
        if (error_step != nullptr) *error_step = -2;
        set_error(error_msg, error_msg_size, "Diff OTA is not supported");
        return false;
    }
    if (task->url[0] == '\0') {
        if (error_step != nullptr) *error_step = -2;
        set_error(error_msg, error_msg_size, "Missing OTA package url");
        return false;
    }
    if (std::strncmp(task->url, "https://", 8) != 0) {
        if (error_step != nullptr) *error_step = -2;
        set_error(error_msg, error_msg_size, "Only HTTPS OTA url is supported");
        return false;
    }
    if (task->size == 0U) {
        set_error(error_msg, error_msg_size, "Invalid firmware size");
        return false;
    }
    if (task->sign_method[0] != '\0' && std::strcmp(task->sign_method, "MD5") != 0) {
        if (error_step != nullptr) *error_step = -3;
        set_error(error_msg, error_msg_size, "Only MD5 verification is supported");
        return false;
    }
    if (task->md5[0] == '\0' && task->sign[0] == '\0') {
        if (error_step != nullptr) *error_step = -3;
        set_error(error_msg, error_msg_size, "Missing OTA checksum");
        return false;
    }
    return true;
}

bool ota_manager_save_pending_result(const OtaUpgradeTask *task)
{
    if (task == nullptr) {
        return false;
    }
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(OTA_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return false;
    }
    err = nvs_set_u8(handle, "pending", 1U);
    if (err == ESP_OK) err = nvs_set_str(handle, "requestId", task->id);
    if (err == ESP_OK) err = nvs_set_str(handle, "version", task->version);
    if (err == ESP_OK) err = nvs_set_str(handle, "module", task->module);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err == ESP_OK;
}

bool ota_manager_clear_pending_result(void)
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(OTA_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return false;
    }
    err = nvs_erase_all(handle);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err == ESP_OK;
}

bool ota_manager_check_pending_result(OtaProgressCallback progress_cb,
                                      OtaProgressCallback result_cb)
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(OTA_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return false;
    }
    uint8_t pending = 0U;
    err = nvs_get_u8(handle, "pending", &pending);
    if (err != ESP_OK || pending == 0U) {
        nvs_close(handle);
        return false;
    }

    char request_id[64] = {};
    char version[32] = {};
    char module[32] = {};
    size_t len = sizeof(request_id);
    (void)nvs_get_str(handle, "requestId", request_id, &len);
    len = sizeof(version);
    (void)nvs_get_str(handle, "version", version, &len);
    len = sizeof(module);
    (void)nvs_get_str(handle, "module", module, &len);
    nvs_close(handle);
    if (module[0] == '\0') {
        copy_field(module, sizeof(module), OTA_MODULE_NAME);
    }

    if (std::strcmp(version, APP_VERSION) == 0) {
        if (result_cb != nullptr) result_cb(request_id, 100, "OTA upgrade successful", module);
        if (progress_cb != nullptr) progress_cb(request_id, 100, "OTA upgrade successful", module);
    } else if (progress_cb != nullptr) {
        progress_cb(request_id, -4, "OTA result version mismatch after reboot", module);
    }
    (void)ota_manager_clear_pending_result();
    return true;
}

bool ota_manager_execute_https(OtaProgressCallback progress_cb,
                               OtaProgressCallback result_cb)
{
    if (!ota_manager_has_executable_task()) {
        return false;
    }
    const OtaUpgradeTask task = gCurrentOtaTask;
    ota_manager_mark_state(OTA_DOWNLOADING);
    if (progress_cb != nullptr) {
        progress_cb(task.id, 5, "Starting HTTPS OTA download", task.module);
    }

    esp_http_client_config_t http_config = {};
    http_config.url = task.url;
    http_config.timeout_ms = 15000;
    http_config.keep_alive_enable = true;

    esp_https_ota_config_t ota_config = {};
    ota_config.http_config = &http_config;

    const esp_err_t err = esp_https_ota(&ota_config);
    if (err != ESP_OK) {
        ota_manager_mark_state(OTA_FAILED);
        if (progress_cb != nullptr) {
            progress_cb(task.id, -4, esp_err_to_name(err), task.module);
        }
        return false;
    }

    ota_manager_mark_state(OTA_PENDING_REBOOT);
    (void)ota_manager_save_pending_result(&task);
    if (progress_cb != nullptr) {
        progress_cb(task.id, 95, "OTA written successfully, rebooting", task.module);
    }
    if (result_cb != nullptr) {
        result_cb(task.id, 95, "OTA written successfully, rebooting", task.module);
    }
    esp_restart();
    return true;
}
