#ifndef BLE_TLV_PROTOCOL_H
#define BLE_TLV_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#include <vector>

namespace BleProto {

static constexpr uint8_t SOF1 = 0xAA;
static constexpr uint8_t SOF2 = 0x55;
static constexpr uint8_t VERSION = 0x01;

enum Command : uint8_t {
    CMD_PING = 0x01,
    CMD_QUERY_STATUS = 0x10,
    CMD_QUERY_RADAR = 0x12,
    CMD_START_CONTINUOUS = 0x14,
    CMD_STOP_CONTINUOUS = 0x16,
    CMD_RADAR_SLEEP_QUERY = 0x17,
    CMD_CONTINUOUS_PUSH = 0x18,
    CMD_DEVICE_INFO_PUSH = 0x19,
    CMD_RADAR_STATUS_PUSH = 0x1A,
    CMD_WIFI_SCAN = 0x20,
    CMD_WIFI_CONFIG = 0x22,
    CMD_GET_SAVED_WIFI = 0x24,
    CMD_DELETE_SAVED_WIFI = 0x26,
    CMD_ERROR_RESP = 0x7E,
};

enum TlvType : uint8_t {
    TLV_RESULT_CODE = 0x02,
    TLV_TIMESTAMP = 0x04,
    TLV_PROTOCOL_VERSION = 0x05,
    TLV_DEVICE_SN = 0x06,
    TLV_FIRMWARE_VERSION = 0x07,
    TLV_DEVICE_TYPE = 0x08,
    TLV_MAC_ADDRESS = 0x09,
    TLV_HEART_RATE_X10 = 0x10,
    TLV_BREATH_RATE_X10 = 0x11,
    TLV_PRESENCE = 0x12,
    TLV_MOTION = 0x13,
    TLV_SLEEP_STATE = 0x14,
    TLV_DISTANCE_CM = 0x15,
    TLV_POS_X_MM = 0x16,
    TLV_POS_Y_MM = 0x17,
    TLV_POS_Z_MM = 0x18,
    TLV_BODY_MOVEMENT = 0x19,
    TLV_SSID = 0x20,
    TLV_PASSWORD = 0x21,
    TLV_WIFI_COUNT = 0x22,
    TLV_WIFI_ITEM = 0x23,
    TLV_RSSI = 0x24,
    TLV_SECURITY = 0x25,
    TLV_INTERVAL_MS = 0x31,
    TLV_RADAR_SLEEP_ENABLED = 0x32,
    TLV_DEVICE_STATUS = 0x33,
    TLV_WIFI_STATUS = 0x34,
    TLV_MQTT_STATUS = 0x35,
    TLV_RADAR_SLEEP_STATUS = 0x36,
    TLV_MQTT_USERNAME = 0x37,
    TLV_IP_ADDRESS = 0x41,
    TLV_WIFI_CONFIGURED = 0x42,
    TLV_WIFI_CONNECTED = 0x43,
    TLV_ECHO_CONTENT = 0x44,
    TLV_HEART_WAVEFORM = 0x60,
    TLV_BREATH_WAVEFORM = 0x61,
};

namespace ErrorCode {
static constexpr uint8_t SUCCESS = 0x00;
static constexpr uint8_t PROCESSING = 0x01;
static constexpr uint8_t ERR_PROTO_CMD_UNKNOWN = 0x13;
static constexpr uint8_t ERR_PROTO_PARAM_MISSING = 0x14;
static constexpr uint8_t ERR_PROTO_PARAM_INVALID = 0x15;
static constexpr uint8_t ERR_PROTO_BUSY = 0x16;
static constexpr uint8_t ERR_PROTO_FRAME_TOO_LARGE = 0x18;
static constexpr uint8_t ERR_WIFI_SCAN_TIMEOUT = 0x20;
static constexpr uint8_t ERR_WIFI_SSID_NOT_FOUND = 0x21;
static constexpr uint8_t ERR_WIFI_WRONG_PASSWORD = 0x22;
static constexpr uint8_t ERR_WIFI_SIGNAL_WEAK = 0x25;
static constexpr uint8_t ERR_WIFI_BUSY = 0x26;
static constexpr uint8_t ERR_DEV_STATE_INVALID = 0x40;
static constexpr uint8_t ERR_DEV_STORAGE_FAIL = 0x41;
static constexpr uint8_t ERR_DEV_QUEUE_FULL = 0x42;
}  // namespace ErrorCode

namespace DeviceStatus {
static constexpr uint8_t WIFI_DISCONNECTED = 0x10;
static constexpr uint8_t WIFI_CONNECTING = 0x11;
static constexpr uint8_t WIFI_CONNECTED = 0x12;
static constexpr uint8_t WIFI_FAILED = 0x13;
static constexpr uint8_t DEV_MQTT_DISCONNECTED = 0x20;
static constexpr uint8_t DEV_MQTT_CONNECTING = 0x21;
static constexpr uint8_t DEV_MQTT_CONNECTED = 0x22;
static constexpr uint8_t DEV_MQTT_FAILED = 0x23;
static constexpr uint8_t RADAR_SLEEP_QUERY_DISABLED = 0x30;
static constexpr uint8_t RADAR_SLEEP_QUERY_ENABLED = 0x31;
}  // namespace DeviceStatus

struct Frame {
    uint8_t version = VERSION;
    uint8_t cmd = 0;
    uint8_t seq = 0;
    std::vector<uint8_t> data;
};

class FrameParser {
public:
    bool input(const uint8_t *bytes, size_t len, Frame &outFrame);
    void reset();

private:
    bool tryParseOne(Frame &outFrame);
    std::vector<uint8_t> buffer;
};

uint16_t crc16Ccitt(const uint8_t *data, size_t len);
std::vector<uint8_t> encodeFrame(const Frame &frame);

void appendU8(std::vector<uint8_t> &out, uint8_t value);
void appendU16(std::vector<uint8_t> &out, uint16_t value);
void appendI16(std::vector<uint8_t> &out, int16_t value);
void appendU32(std::vector<uint8_t> &out, uint32_t value);
void appendU64(std::vector<uint8_t> &out, uint64_t value);
void appendBytes(std::vector<uint8_t> &out, const uint8_t *data, size_t len);
void appendString(std::vector<uint8_t> &out, const char *value);
void appendTlvU8(std::vector<uint8_t> &out, uint8_t type, uint8_t value);
void appendTlvI8(std::vector<uint8_t> &out, uint8_t type, int8_t value);
void appendTlvU16(std::vector<uint8_t> &out, uint8_t type, uint16_t value);
void appendTlvI16(std::vector<uint8_t> &out, uint8_t type, int16_t value);
void appendTlvU32(std::vector<uint8_t> &out, uint8_t type, uint32_t value);
void appendTlvU64(std::vector<uint8_t> &out, uint8_t type, uint64_t value);
void appendTlvString(std::vector<uint8_t> &out, uint8_t type, const char *value);
void appendTlvBlock(std::vector<uint8_t> &out, uint8_t type, const std::vector<uint8_t> &value);
bool readTlv(const std::vector<uint8_t> &data,
             size_t &offset,
             uint8_t &type,
             uint16_t &len,
             const uint8_t *&value);

}  // namespace BleProto

#endif
