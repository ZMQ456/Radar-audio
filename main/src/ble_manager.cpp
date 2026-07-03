#include "ble_manager.h"

#include "ble_tlv_protocol.h"
#include "radar_manager.h"
#include "radar_platform.h"
#include "system_state.h"

#include <cstring>
#include <vector>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if CONFIG_BT_ENABLED
#include "esp_bt.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_common_api.h"
#include "esp_gatts_api.h"
#endif

static const char *TAG = "ble_manager";

static BleManagerSnapshot gBleState = {};

static char gReceivedText[512] = {};
static bool gHasPendingText = false;
static char gReceiveBuffer[512] = {};
static size_t gReceiveLength = 0U;
static uint64_t gLastReceiveTimeMs = 0U;

static BleProto::FrameParser gTlvFrameParser;
static constexpr size_t BLE_PENDING_TLV_FRAME_QUEUE_SIZE = 4U;
static BleManagerTlvFrame gPendingTlvFrames[BLE_PENDING_TLV_FRAME_QUEUE_SIZE] = {};
static constexpr size_t BLE_MAX_TLV_PAYLOAD_LEN = sizeof(gPendingTlvFrames[0].payload);
static size_t gPendingTlvFrameHead = 0U;
static size_t gPendingTlvFrameCount = 0U;
static bool gTlvReceiveInProgress = false;
static uint64_t gLastTlvReceiveTimeMs = 0U;

static constexpr size_t BLE_JSON_PACKET_SIZE = 20U;
static constexpr size_t BLE_FIXED_NOTIFY_PACKET_SIZE = 20U;
static constexpr uint32_t BLE_RECEIVE_TIMEOUT_MS = 5000U;

enum class BleNotifyChannel : uint8_t {
    RadarStream,
    RadarStatus,
    DeviceResult,
    DeviceInfo,
};

static BleNotifyChannel ble_tlv_channel_for_cmd(uint8_t cmd)
{
    switch (cmd) {
    case BleProto::CMD_CONTINUOUS_PUSH:
        return BleNotifyChannel::RadarStream;
    case BleProto::CMD_RADAR_STATUS_PUSH:
        return BleNotifyChannel::RadarStatus;
    case BleProto::CMD_DEVICE_INFO_PUSH:
        return BleNotifyChannel::DeviceInfo;
    default:
        return BleNotifyChannel::DeviceResult;
    }
}

static bool ble_store_tlv_frame(const BleProto::Frame &frame)
{
    if (frame.data.size() > BLE_MAX_TLV_PAYLOAD_LEN) {
        ESP_LOGW(TAG, "BLE TLV frame too large: %u", (unsigned)frame.data.size());
        return false;
    }

    if (gPendingTlvFrameCount >= BLE_PENDING_TLV_FRAME_QUEUE_SIZE) {
        ESP_LOGW(TAG, "BLE TLV pending queue full, dropped cmd=0x%02X", frame.cmd);
        return false;
    }

    const size_t tail =
        (gPendingTlvFrameHead + gPendingTlvFrameCount) % BLE_PENDING_TLV_FRAME_QUEUE_SIZE;
    BleManagerTlvFrame &pendingFrame = gPendingTlvFrames[tail];
    pendingFrame = {};
    pendingFrame.version = frame.version;
    pendingFrame.cmd = frame.cmd;
    pendingFrame.seq = frame.seq;
    pendingFrame.payload_len = static_cast<uint16_t>(frame.data.size());
    if (!frame.data.empty()) {
        std::memcpy(pendingFrame.payload, frame.data.data(), frame.data.size());
    }
    ++gPendingTlvFrameCount;
    return true;
}

static bool ble_try_extract_tlv_frame(const uint8_t *data, size_t length)
{
    BleProto::Frame frame;
    if (!gTlvFrameParser.input(data, length, frame)) {
        return false;
    }

    bool storedAny = ble_store_tlv_frame(frame);
    while (gPendingTlvFrameCount < BLE_PENDING_TLV_FRAME_QUEUE_SIZE &&
           gTlvFrameParser.input(nullptr, 0U, frame)) {
        storedAny = ble_store_tlv_frame(frame) || storedAny;
    }
    return storedAny;
}

static bool ble_try_extract_complete_payload(void)
{
    if (gHasPendingText || gReceiveLength == 0U) {
        return false;
    }

    char *openBrace = static_cast<char *>(std::memchr(gReceiveBuffer, '{', gReceiveLength));
    if (openBrace == nullptr) {
        return false;
    }

    const size_t openIndex = static_cast<size_t>(openBrace - gReceiveBuffer);
    int depth = 0;
    for (size_t i = openIndex; i < gReceiveLength; ++i) {
        if (gReceiveBuffer[i] == '{') {
            ++depth;
        } else if (gReceiveBuffer[i] == '}') {
            --depth;
            if (depth == 0) {
                const size_t payloadLen = i - openIndex + 1U;
                const size_t copyLen = payloadLen < (sizeof(gReceivedText) - 1U)
                                           ? payloadLen
                                           : (sizeof(gReceivedText) - 1U);
                std::memcpy(gReceivedText, gReceiveBuffer + openIndex, copyLen);
                gReceivedText[copyLen] = '\0';
                gHasPendingText = true;

                const size_t remaining = gReceiveLength - (i + 1U);
                if (remaining > 0U) {
                    std::memmove(gReceiveBuffer, gReceiveBuffer + i + 1U, remaining);
                }
                gReceiveLength = remaining;
                gReceiveBuffer[gReceiveLength] = '\0';
                return true;
            }
        }
    }

    if (openIndex > 0U) {
        const size_t remaining = gReceiveLength - openIndex;
        std::memmove(gReceiveBuffer, gReceiveBuffer + openIndex, remaining);
        gReceiveLength = remaining;
        gReceiveBuffer[gReceiveLength] = '\0';
    }

    return false;
}

static void ble_append_received_fragment(const uint8_t *data, size_t length)
{
    if (data == nullptr || length == 0U) {
        return;
    }

    const size_t freeLen = (sizeof(gReceiveBuffer) - 1U) - gReceiveLength;
    const size_t copyLen = length < freeLen ? length : freeLen;
    if (copyLen > 0U) {
        std::memcpy(gReceiveBuffer + gReceiveLength, data, copyLen);
        gReceiveLength += copyLen;
        gReceiveBuffer[gReceiveLength] = '\0';
        gLastReceiveTimeMs = radar_now_ms();
    }

    if (copyLen < length) {
        ESP_LOGW(TAG, "BLE receive buffer full, dropped %u bytes", (unsigned)(length - copyLen));
    }

    if (!gHasPendingText) {
        (void)ble_try_extract_complete_payload();
    }
}

static bool ble_update_device_name_from_identity(void)
{
    char deviceName[32] = {};
    if (!radar_manager_get_device_name(deviceName, sizeof(deviceName))) {
        std::strncpy(deviceName, "Radar_Unknown", sizeof(deviceName) - 1U);
        deviceName[sizeof(deviceName) - 1U] = '\0';
    }

    std::strncpy(gBleState.device_name, deviceName, sizeof(gBleState.device_name) - 1U);
    gBleState.device_name[sizeof(gBleState.device_name) - 1U] = '\0';
    return true;
}

#if CONFIG_BT_ENABLED
static constexpr uint16_t BLE_APP_ID = 0x55AA;
static constexpr uint16_t BLE_DESCRIPTOR_UUID = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;

static bool gBleControllerReady = false;
static bool gGattRegistered = false;
static bool gAdvDataConfigured = false;
static bool gScanRspDataConfigured = false;
static bool gServicesReady = false;
static uint16_t gCurrentMtu = 23U;
static esp_gatt_if_t gGattIf = ESP_GATT_IF_NONE;
static uint16_t gConnectionId = 0U;

static uint16_t gRadarDataServiceHandle = 0U;
static uint16_t gDeviceConfigServiceHandle = 0U;
static uint16_t gRadarStreamCharHandle = 0U;
static uint16_t gRadarStatusCharHandle = 0U;
static uint16_t gDeviceCommandCharHandle = 0U;
static uint16_t gDeviceResultCharHandle = 0U;
static uint16_t gDeviceInfoCharHandle = 0U;
static uint16_t gRadarStreamDescrHandle = 0U;
static uint16_t gRadarStatusDescrHandle = 0U;
static uint16_t gDeviceResultDescrHandle = 0U;
static uint16_t gDeviceInfoDescrHandle = 0U;

static bool gRadarStreamNotifyEnabled = false;
static bool gRadarStatusNotifyEnabled = false;
static bool gDeviceResultNotifyEnabled = false;
static bool gDeviceInfoNotifyEnabled = false;

static uint8_t gAttributeValue[256] = {};
static uint16_t gAttributeValueLength = 0U;
static esp_ble_adv_params_t gAdvParams = {};

static uint8_t gRadarDataServiceUuidBytes[ESP_UUID_LEN_128] = {
    0x1A, 0x2F, 0x4E, 0x6A, 0x8B, 0x7C, 0x5E, 0x8D,
    0x9D, 0x4A, 0x5D, 0x3D, 0xC0, 0xE5, 0xC1, 0xA8,
};
static uint8_t gRadarStreamCharUuidBytes[ESP_UUID_LEN_128] = {
    0xA1, 0x26, 0x1B, 0x36, 0x07, 0xEA, 0xF5, 0xB7,
    0x88, 0x46, 0xE1, 0x36, 0x3E, 0x48, 0xB5, 0xBE,
};
static uint8_t gRadarStatusCharUuidBytes[ESP_UUID_LEN_128] = {
    0xA2, 0x26, 0x1B, 0x36, 0x07, 0xEA, 0xF5, 0xB7,
    0x88, 0x46, 0xE1, 0x36, 0x3E, 0x48, 0xB5, 0xBE,
};
static uint8_t gDeviceConfigServiceUuidBytes[ESP_UUID_LEN_128] = {
    0x1B, 0x2F, 0x4E, 0x6A, 0x8B, 0x7C, 0x5E, 0x8D,
    0x9D, 0x4A, 0x5D, 0x3D, 0xC0, 0xE5, 0xC1, 0xA8,
};
static uint8_t gDeviceCommandCharUuidBytes[ESP_UUID_LEN_128] = {
    0xB1, 0x26, 0x1B, 0x36, 0x07, 0xEA, 0xF5, 0xB7,
    0x88, 0x46, 0xE1, 0x36, 0x3E, 0x48, 0xB5, 0xBE,
};
static uint8_t gDeviceResultCharUuidBytes[ESP_UUID_LEN_128] = {
    0xB2, 0x26, 0x1B, 0x36, 0x07, 0xEA, 0xF5, 0xB7,
    0x88, 0x46, 0xE1, 0x36, 0x3E, 0x48, 0xB5, 0xBE,
};
static uint8_t gDeviceInfoCharUuidBytes[ESP_UUID_LEN_128] = {
    0xB3, 0x26, 0x1B, 0x36, 0x07, 0xEA, 0xF5, 0xB7,
    0x88, 0x46, 0xE1, 0x36, 0x3E, 0x48, 0xB5, 0xBE,
};

enum class BleBuildStep : uint8_t {
    None,
    RadarStreamChar,
    RadarStreamDescr,
    RadarStatusChar,
    RadarStatusDescr,
    DeviceCommandChar,
    DeviceResultChar,
    DeviceResultDescr,
    DeviceInfoChar,
    DeviceInfoDescr,
};

static BleBuildStep gPendingBuildStep = BleBuildStep::None;

static void ble_update_notify_snapshot(void)
{
    gBleState.notify_enabled =
        (gRadarStreamNotifyEnabled || gRadarStatusNotifyEnabled ||
         gDeviceResultNotifyEnabled || gDeviceInfoNotifyEnabled)
            ? 1U
            : 0U;
}

static bool ble_channel_notify_enabled(BleNotifyChannel channel)
{
    switch (channel) {
    case BleNotifyChannel::RadarStream:
        return gRadarStreamNotifyEnabled;
    case BleNotifyChannel::RadarStatus:
        return gRadarStatusNotifyEnabled;
    case BleNotifyChannel::DeviceResult:
        return gDeviceResultNotifyEnabled;
    case BleNotifyChannel::DeviceInfo:
        return gDeviceInfoNotifyEnabled;
    default:
        return false;
    }
}

static uint16_t ble_channel_handle(BleNotifyChannel channel)
{
    switch (channel) {
    case BleNotifyChannel::RadarStream:
        return gRadarStreamCharHandle;
    case BleNotifyChannel::RadarStatus:
        return gRadarStatusCharHandle;
    case BleNotifyChannel::DeviceResult:
        return gDeviceResultCharHandle;
    case BleNotifyChannel::DeviceInfo:
        return gDeviceInfoCharHandle;
    default:
        return 0U;
    }
}

static void ble_start_advertising_if_ready(void)
{
    if (!gAdvDataConfigured || !gScanRspDataConfigured || !gServicesReady || gBleState.connected != 0U) {
        return;
    }

    esp_err_t err = esp_ble_gap_start_advertising(&gAdvParams);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_ble_gap_start_advertising failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "BLE advertising requested name=%s", gBleState.device_name);
}

static void ble_configure_advertising_payloads(void)
{
    esp_ble_adv_data_t advData = {};
    advData.set_scan_rsp = false;
    advData.include_name = false;
    advData.include_txpower = false;
    advData.min_interval = 0x20;
    advData.max_interval = 0x40;
    advData.appearance = 0x00;
    advData.manufacturer_len = 0;
    advData.p_manufacturer_data = nullptr;
    advData.service_data_len = 0;
    advData.p_service_data = nullptr;
    advData.service_uuid_len = sizeof(gDeviceConfigServiceUuidBytes);
    advData.p_service_uuid = gDeviceConfigServiceUuidBytes;
    advData.flag = ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT;

    esp_err_t err = esp_ble_gap_config_adv_data(&advData);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "config adv data failed: %s", esp_err_to_name(err));
    }

    esp_ble_adv_data_t scanRspData = {};
    scanRspData.set_scan_rsp = true;
    scanRspData.include_name = true;
    scanRspData.include_txpower = false;
    scanRspData.min_interval = 0x20;
    scanRspData.max_interval = 0x40;
    scanRspData.appearance = 0x00;
    scanRspData.manufacturer_len = 0;
    scanRspData.p_manufacturer_data = nullptr;
    scanRspData.service_data_len = 0;
    scanRspData.p_service_data = nullptr;
    scanRspData.service_uuid_len = 0;
    scanRspData.p_service_uuid = nullptr;
    scanRspData.flag = ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT;

    err = esp_ble_gap_config_adv_data(&scanRspData);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "config scan response failed: %s", esp_err_to_name(err));
    }
}

static void ble_create_service(const uint8_t *uuidBytes, uint8_t instId, uint16_t handleCount)
{
    esp_gatt_srvc_id_t serviceId = {};
    serviceId.is_primary = true;
    serviceId.id.inst_id = instId;
    serviceId.id.uuid.len = ESP_UUID_LEN_128;
    std::memcpy(serviceId.id.uuid.uuid.uuid128,
                uuidBytes,
                sizeof(serviceId.id.uuid.uuid.uuid128));
    esp_ble_gatts_create_service(gGattIf, &serviceId, handleCount);
}

static void ble_add_char(uint16_t serviceHandle,
                         const uint8_t *uuidBytes,
                         esp_gatt_perm_t permissions,
                         esp_gatt_char_prop_t properties,
                         BleBuildStep nextStep)
{
    esp_bt_uuid_t characteristicUuid = {};
    characteristicUuid.len = ESP_UUID_LEN_128;
    std::memcpy(characteristicUuid.uuid.uuid128,
                uuidBytes,
                sizeof(characteristicUuid.uuid.uuid128));
    gPendingBuildStep = nextStep;
    esp_ble_gatts_add_char(serviceHandle, &characteristicUuid, permissions, properties, nullptr, nullptr);
}

static void ble_add_cccd(uint16_t serviceHandle, BleBuildStep nextStep)
{
    esp_bt_uuid_t descriptorUuid = {};
    descriptorUuid.len = ESP_UUID_LEN_16;
    descriptorUuid.uuid.uuid16 = BLE_DESCRIPTOR_UUID;
    gPendingBuildStep = nextStep;
    esp_ble_gatts_add_char_descr(serviceHandle,
                                 &descriptorUuid,
                                 ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                                 nullptr,
                                 nullptr);
}

static void ble_send_protocol_error(uint8_t seq, uint8_t code)
{
    std::vector<uint8_t> payload;
    BleProto::appendTlvU8(payload, BleProto::TLV_RESULT_CODE, code);
    (void)ble_manager_send_tlv_frame(BleProto::CMD_ERROR_RESP,
                                     seq,
                                     payload.data(),
                                     static_cast<uint16_t>(payload.size()));
}

static void ble_handle_command_write(const uint8_t *data, size_t length)
{
    if (data == nullptr || length == 0U) {
        return;
    }

    const size_t copyLen = length < (sizeof(gAttributeValue) - 1U)
                               ? length
                               : (sizeof(gAttributeValue) - 1U);
    std::memcpy(gAttributeValue, data, copyLen);
    gAttributeValue[copyLen] = '\0';
    gAttributeValueLength = static_cast<uint16_t>(copyLen);

    if (length > BLE_MAX_TLV_PAYLOAD_LEN) {
        const uint8_t seq = length >= 5U ? data[4] : 0U;
        ble_send_protocol_error(seq, BleProto::ErrorCode::ERR_PROTO_FRAME_TOO_LARGE);
        return;
    }

    const uint64_t nowMs = radar_now_ms();
    if (gTlvReceiveInProgress && gLastTlvReceiveTimeMs != 0U &&
        (nowMs - gLastTlvReceiveTimeMs) > BLE_RECEIVE_TIMEOUT_MS) {
        ESP_LOGW(TAG, "BLE TLV receive timeout, reset parser");
        gTlvFrameParser.reset();
        gTlvReceiveInProgress = false;
        gLastTlvReceiveTimeMs = 0U;
    }

    const bool startsTlvFrame =
        length >= 2U && data[0] == BleProto::SOF1 && data[1] == BleProto::SOF2;
    if (startsTlvFrame && gTlvReceiveInProgress) {
        ESP_LOGW(TAG, "BLE TLV new frame started before previous frame completed, reset parser");
        gTlvFrameParser.reset();
        gTlvReceiveInProgress = false;
    }

    if (startsTlvFrame || gTlvReceiveInProgress) {
        gLastTlvReceiveTimeMs = nowMs;
        if (ble_try_extract_tlv_frame(data, length)) {
            gTlvReceiveInProgress = false;
            gLastTlvReceiveTimeMs = 0U;
        } else {
            gTlvReceiveInProgress = true;
            ESP_LOGD(TAG, "BLE TLV write buffered len=%u", (unsigned)length);
        }
        return;
    }

    ble_append_received_fragment(data, length);
}

static bool ble_send_bytes_on_channel(BleNotifyChannel channel,
                                      const uint8_t *data,
                                      size_t length,
                                      const char *label)
{
    const uint16_t charHandle = ble_channel_handle(channel);
    if (!gBleState.connected || !ble_channel_notify_enabled(channel) ||
        gGattIf == ESP_GATT_IF_NONE || charHandle == 0U) {
        ESP_LOGI(TAG, "BLE %s staged without notify", label);
        return false;
    }

    // Radar-16 keeps notify chunks fixed at 20 bytes for mini-program compatibility.
    const size_t maxPayload = BLE_FIXED_NOTIFY_PACKET_SIZE;

    bool allSent = true;
    for (size_t offset = 0U; offset < length; offset += maxPayload) {
        const size_t remain = length - offset;
        const size_t chunkLen = remain < maxPayload ? remain : maxPayload;
        const esp_err_t err = esp_ble_gatts_send_indicate(
            gGattIf,
            gConnectionId,
            charHandle,
            static_cast<uint16_t>(chunkLen),
            const_cast<uint8_t *>(data + offset),
            false);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "BLE %s notify failed: %s", label, esp_err_to_name(err));
            allSent = false;
            break;
        }
        if ((offset + chunkLen) < length) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    ESP_LOGI(TAG, "BLE %s notify %s len=%u",
             label,
             allSent ? "sent" : "partial",
             (unsigned)length);
    return allSent;
}

static void ble_gap_callback(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    (void)param;

    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        gAdvDataConfigured = true;
        ble_start_advertising_if_ready();
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
        gScanRspDataConfigured = true;
        ble_start_advertising_if_ready();
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        gBleState.advertising = 1U;
        ESP_LOGI(TAG, "BLE advertising started name=%s", gBleState.device_name);
        break;
    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        gBleState.advertising = 0U;
        ESP_LOGI(TAG, "BLE advertising stopped");
        break;
    default:
        break;
    }
}

static void ble_gatts_callback(esp_gatts_cb_event_t event,
                               esp_gatt_if_t gatts_if,
                               esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT:
        gGattIf = gatts_if;
        esp_ble_gap_set_device_name(gBleState.device_name);
        ble_configure_advertising_payloads();
        ble_create_service(gRadarDataServiceUuidBytes, 0x00, 8U);
        break;

    case ESP_GATTS_CREATE_EVT:
        if (param->create.service_id.id.inst_id == 0x00) {
            gRadarDataServiceHandle = param->create.service_handle;
            esp_ble_gatts_start_service(gRadarDataServiceHandle);
            ble_add_char(gRadarDataServiceHandle,
                         gRadarStreamCharUuidBytes,
                         ESP_GATT_PERM_READ,
                         ESP_GATT_CHAR_PROP_BIT_NOTIFY,
                         BleBuildStep::RadarStreamChar);
        } else {
            gDeviceConfigServiceHandle = param->create.service_handle;
            esp_ble_gatts_start_service(gDeviceConfigServiceHandle);
            ble_add_char(gDeviceConfigServiceHandle,
                         gDeviceCommandCharUuidBytes,
                         ESP_GATT_PERM_WRITE,
                         ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR,
                         BleBuildStep::DeviceCommandChar);
        }
        break;

    case ESP_GATTS_ADD_CHAR_EVT:
        switch (gPendingBuildStep) {
        case BleBuildStep::RadarStreamChar:
            gRadarStreamCharHandle = param->add_char.attr_handle;
            ble_add_cccd(gRadarDataServiceHandle, BleBuildStep::RadarStreamDescr);
            break;
        case BleBuildStep::RadarStatusChar:
            gRadarStatusCharHandle = param->add_char.attr_handle;
            ble_add_cccd(gRadarDataServiceHandle, BleBuildStep::RadarStatusDescr);
            break;
        case BleBuildStep::DeviceCommandChar:
            gDeviceCommandCharHandle = param->add_char.attr_handle;
            ble_add_char(gDeviceConfigServiceHandle,
                         gDeviceResultCharUuidBytes,
                         ESP_GATT_PERM_READ,
                         ESP_GATT_CHAR_PROP_BIT_NOTIFY,
                         BleBuildStep::DeviceResultChar);
            break;
        case BleBuildStep::DeviceResultChar:
            gDeviceResultCharHandle = param->add_char.attr_handle;
            ble_add_cccd(gDeviceConfigServiceHandle, BleBuildStep::DeviceResultDescr);
            break;
        case BleBuildStep::DeviceInfoChar:
            gDeviceInfoCharHandle = param->add_char.attr_handle;
            ble_add_cccd(gDeviceConfigServiceHandle, BleBuildStep::DeviceInfoDescr);
            break;
        default:
            break;
        }
        break;

    case ESP_GATTS_ADD_CHAR_DESCR_EVT:
        switch (gPendingBuildStep) {
        case BleBuildStep::RadarStreamDescr:
            gRadarStreamDescrHandle = param->add_char_descr.attr_handle;
            ble_add_char(gRadarDataServiceHandle,
                         gRadarStatusCharUuidBytes,
                         ESP_GATT_PERM_READ,
                         ESP_GATT_CHAR_PROP_BIT_NOTIFY,
                         BleBuildStep::RadarStatusChar);
            break;
        case BleBuildStep::RadarStatusDescr:
            gRadarStatusDescrHandle = param->add_char_descr.attr_handle;
            ble_create_service(gDeviceConfigServiceUuidBytes, 0x01, 10U);
            break;
        case BleBuildStep::DeviceResultDescr:
            gDeviceResultDescrHandle = param->add_char_descr.attr_handle;
            ble_add_char(gDeviceConfigServiceHandle,
                         gDeviceInfoCharUuidBytes,
                         ESP_GATT_PERM_READ,
                         ESP_GATT_CHAR_PROP_BIT_NOTIFY,
                         BleBuildStep::DeviceInfoChar);
            break;
        case BleBuildStep::DeviceInfoDescr:
            gDeviceInfoDescrHandle = param->add_char_descr.attr_handle;
            gServicesReady = true;
            gPendingBuildStep = BleBuildStep::None;
            ble_start_advertising_if_ready();
            break;
        default:
            break;
        }
        break;

    case ESP_GATTS_CONNECT_EVT:
        gBleState.connected = 1U;
        gConnectionId = param->connect.conn_id;
        ESP_LOGI(TAG, "BLE client connected conn_id=%u", gConnectionId);
        break;

    case ESP_GATTS_DISCONNECT_EVT:
        gBleState.connected = 0U;
        gBleState.advertising = 0U;
        gRadarStreamNotifyEnabled = false;
        gRadarStatusNotifyEnabled = false;
        gDeviceResultNotifyEnabled = false;
        gDeviceInfoNotifyEnabled = false;
        ble_update_notify_snapshot();
        ESP_LOGI(TAG, "BLE client disconnected");
        ble_start_advertising_if_ready();
        break;

    case ESP_GATTS_WRITE_EVT:
        if (!param->write.is_prep) {
            if (param->write.len >= 2U &&
                (param->write.handle == gRadarStreamDescrHandle ||
                 param->write.handle == gRadarStatusDescrHandle ||
                 param->write.handle == gDeviceResultDescrHandle ||
                 param->write.handle == gDeviceInfoDescrHandle)) {
                const uint16_t cccdValue =
                    static_cast<uint16_t>(param->write.value[1] << 8) |
                    static_cast<uint16_t>(param->write.value[0]);
                const bool enabled = (cccdValue & 0x0001U) != 0U;
                if (param->write.handle == gRadarStreamDescrHandle) {
                    gRadarStreamNotifyEnabled = enabled;
                } else if (param->write.handle == gRadarStatusDescrHandle) {
                    gRadarStatusNotifyEnabled = enabled;
                } else if (param->write.handle == gDeviceResultDescrHandle) {
                    gDeviceResultNotifyEnabled = enabled;
                } else {
                    gDeviceInfoNotifyEnabled = enabled;
                }
                ble_update_notify_snapshot();
                ESP_LOGI(TAG, "BLE notify flags stream=%u status=%u result=%u info=%u",
                         (unsigned)gRadarStreamNotifyEnabled,
                         (unsigned)gRadarStatusNotifyEnabled,
                         (unsigned)gDeviceResultNotifyEnabled,
                         (unsigned)gDeviceInfoNotifyEnabled);
            } else if (param->write.handle == gDeviceCommandCharHandle) {
                ble_handle_command_write(param->write.value, param->write.len);
            }

            if (param->write.need_rsp) {
                esp_ble_gatts_send_response(gatts_if,
                                            param->write.conn_id,
                                            param->write.trans_id,
                                            ESP_GATT_OK,
                                            nullptr);
            }
        }
        break;

    case ESP_GATTS_MTU_EVT:
        gCurrentMtu = param->mtu.mtu;
        ESP_LOGI(TAG, "BLE MTU updated: %u", (unsigned)gCurrentMtu);
        break;

    default:
        break;
    }
}
#endif

bool ble_manager_init(void)
{
    if (gBleState.initialized != 0U) {
        return true;
    }

    ble_update_device_name_from_identity();

#if !CONFIG_BT_ENABLED
    gBleState.initialized = 1U;
    gBleState.advertising = 0U;
    gBleState.connected = 0U;
    gBleState.notify_enabled = 0U;
    system_state_set_ble_ready(1U);
    ESP_LOGW(TAG, "BLE is disabled in sdkconfig, skeleton loaded with name=%s", gBleState.device_name);
    return true;
#else
    if (!gBleControllerReady) {
        esp_bt_controller_config_t btCfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
        esp_err_t err = esp_bt_controller_init(&btCfg);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "esp_bt_controller_init failed: %s", esp_err_to_name(err));
            return false;
        }

        err = esp_bt_controller_enable(ESP_BT_MODE_BLE);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "esp_bt_controller_enable failed: %s", esp_err_to_name(err));
            return false;
        }

        err = esp_bluedroid_init();
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "esp_bluedroid_init failed: %s", esp_err_to_name(err));
            return false;
        }

        err = esp_bluedroid_enable();
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "esp_bluedroid_enable failed: %s", esp_err_to_name(err));
            return false;
        }

        std::memset(&gAdvParams, 0, sizeof(gAdvParams));
        gAdvParams.adv_int_min = 0x20;
        gAdvParams.adv_int_max = 0x40;
        gAdvParams.adv_type = ADV_TYPE_IND;
        gAdvParams.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
        gAdvParams.channel_map = ADV_CHNL_ALL;
        gAdvParams.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;

        esp_err_t errGap = esp_ble_gap_register_callback(ble_gap_callback);
        if (errGap != ESP_OK) {
            ESP_LOGE(TAG, "esp_ble_gap_register_callback failed: %s", esp_err_to_name(errGap));
            return false;
        }

        esp_err_t errGatt = esp_ble_gatts_register_callback(ble_gatts_callback);
        if (errGatt != ESP_OK) {
            ESP_LOGE(TAG, "esp_ble_gatts_register_callback failed: %s", esp_err_to_name(errGatt));
            return false;
        }

        gBleControllerReady = true;
    }

    if (!gGattRegistered) {
        esp_err_t err = esp_ble_gatts_app_register(BLE_APP_ID);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "esp_ble_gatts_app_register failed: %s", esp_err_to_name(err));
            return false;
        }

        esp_ble_gatt_set_local_mtu(247);
        gGattRegistered = true;
    }

    gBleState.initialized = 1U;
    gBleState.advertising = 0U;
    gBleState.connected = 0U;
    gBleState.notify_enabled = 0U;
    system_state_set_ble_ready(1U);
    ESP_LOGI(TAG, "BLE manager initialized name=%s", gBleState.device_name);
    return true;
#endif
}

bool ble_manager_refresh_advertising_data(void)
{
#if !CONFIG_BT_ENABLED
    ble_update_device_name_from_identity();
    return true;
#else
    if (gBleState.initialized == 0U || !gBleControllerReady) {
        ble_update_device_name_from_identity();
        return true;
    }

    ble_update_device_name_from_identity();
    esp_ble_gap_set_device_name(gBleState.device_name);

    if (gBleState.advertising != 0U) {
        const esp_err_t stopErr = esp_ble_gap_stop_advertising();
        if (stopErr != ESP_OK && stopErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "esp_ble_gap_stop_advertising failed before refresh: %s",
                     esp_err_to_name(stopErr));
        }
    }

    gAdvDataConfigured = false;
    gScanRspDataConfigured = false;
    ble_configure_advertising_payloads();
    ESP_LOGI(TAG, "BLE advertising data refreshed name=%s", gBleState.device_name);
    return true;
#endif
}

bool ble_manager_is_initialized(void)
{
    return gBleState.initialized != 0U;
}

bool ble_manager_is_client_connected(void)
{
    return gBleState.connected != 0U;
}

bool ble_manager_consume_received_text(char *buffer, uint32_t buffer_size)
{
    if (!gHasPendingText && gReceiveLength > 0U && gLastReceiveTimeMs != 0U &&
        (radar_now_ms() - gLastReceiveTimeMs) > BLE_RECEIVE_TIMEOUT_MS) {
        const size_t copyLen = gReceiveLength < (sizeof(gReceivedText) - 1U)
                                   ? gReceiveLength
                                   : (sizeof(gReceivedText) - 1U);
        std::memcpy(gReceivedText, gReceiveBuffer, copyLen);
        gReceivedText[copyLen] = '\0';
        gReceiveBuffer[0] = '\0';
        gReceiveLength = 0U;
        gHasPendingText = true;
        ESP_LOGW(TAG, "BLE receive timeout, forwarding partial payload");
    }

    if (buffer == nullptr || buffer_size == 0U || !gHasPendingText) {
        return false;
    }

    const size_t copyLen = std::strlen(gReceivedText) < (buffer_size - 1U)
                               ? std::strlen(gReceivedText)
                               : (buffer_size - 1U);
    std::memcpy(buffer, gReceivedText, copyLen);
    buffer[copyLen] = '\0';
    gReceivedText[0] = '\0';
    gHasPendingText = false;

    (void)ble_try_extract_complete_payload();
    return true;
}

bool ble_manager_send_tlv_frame(uint8_t cmd, uint8_t seq, const uint8_t *payload, uint16_t payload_len)
{
    BleProto::Frame frame;
    frame.cmd = cmd;
    frame.seq = seq;
    if (payload != nullptr && payload_len > 0U) {
        frame.data.assign(payload, payload + payload_len);
    }

    const std::vector<uint8_t> encoded = BleProto::encodeFrame(frame);

#if !CONFIG_BT_ENABLED
    ESP_LOGW(TAG, "BLE TLV send skipped because BT is disabled cmd=0x%02X", cmd);
    return false;
#else
    const BleNotifyChannel channel = ble_tlv_channel_for_cmd(cmd);
    return ble_send_bytes_on_channel(channel, encoded.data(), encoded.size(), "tlv");
#endif
}

bool ble_manager_consume_tlv_frame(BleManagerTlvFrame *frame)
{
    if (frame == nullptr || gPendingTlvFrameCount == 0U) {
        return false;
    }

    *frame = gPendingTlvFrames[gPendingTlvFrameHead];
    gPendingTlvFrames[gPendingTlvFrameHead] = {};
    gPendingTlvFrameHead = (gPendingTlvFrameHead + 1U) % BLE_PENDING_TLV_FRAME_QUEUE_SIZE;
    --gPendingTlvFrameCount;
    return true;
}

BleManagerSnapshot ble_manager_get_snapshot(void)
{
    return gBleState;
}
