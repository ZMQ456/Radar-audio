#include "ble_tlv_protocol.h"

namespace BleProto {

static uint16_t readBe16(const uint8_t *p)
{
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

void FrameParser::reset()
{
    buffer.clear();
}

bool FrameParser::input(const uint8_t *bytes, size_t len, Frame &outFrame)
{
    if (bytes != nullptr && len > 0U) {
        buffer.insert(buffer.end(), bytes, bytes + len);
    }
    return tryParseOne(outFrame);
}

bool FrameParser::tryParseOne(Frame &outFrame)
{
    while (buffer.size() >= 2U) {
        if (buffer[0] == SOF1 && buffer[1] == SOF2) {
            break;
        }
        buffer.erase(buffer.begin());
    }

    if (buffer.size() < 9U) {
        return false;
    }

    const uint16_t dataLen = readBe16(&buffer[5]);
    const size_t fullLen = 2U + 1U + 1U + 1U + 2U + dataLen + 2U;
    if (buffer.size() < fullLen) {
        return false;
    }

    const uint16_t expectedCrc = readBe16(&buffer[fullLen - 2U]);
    const uint16_t actualCrc = crc16Ccitt(&buffer[2], fullLen - 4U);
    if (expectedCrc != actualCrc) {
        buffer.erase(buffer.begin());
        return false;
    }

    outFrame.version = buffer[2];
    outFrame.cmd = buffer[3];
    outFrame.seq = buffer[4];
    outFrame.data.assign(buffer.begin() + 7, buffer.begin() + 7 + dataLen);
    buffer.erase(buffer.begin(), buffer.begin() + fullLen);
    return true;
}

uint16_t crc16Ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

std::vector<uint8_t> encodeFrame(const Frame &frame)
{
    std::vector<uint8_t> out;
    out.reserve(frame.data.size() + 9U);
    out.push_back(SOF1);
    out.push_back(SOF2);
    out.push_back(frame.version);
    out.push_back(frame.cmd);
    out.push_back(frame.seq);
    appendU16(out, static_cast<uint16_t>(frame.data.size()));
    out.insert(out.end(), frame.data.begin(), frame.data.end());
    const uint16_t crc = crc16Ccitt(&out[2], out.size() - 2U);
    appendU16(out, crc);
    return out;
}

void appendU8(std::vector<uint8_t> &out, uint8_t value)
{
    out.push_back(value);
}

void appendU16(std::vector<uint8_t> &out, uint16_t value)
{
    out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFU));
    out.push_back(static_cast<uint8_t>(value & 0xFFU));
}

void appendI16(std::vector<uint8_t> &out, int16_t value)
{
    appendU16(out, static_cast<uint16_t>(value));
}

void appendU32(std::vector<uint8_t> &out, uint32_t value)
{
    out.push_back(static_cast<uint8_t>((value >> 24) & 0xFFU));
    out.push_back(static_cast<uint8_t>((value >> 16) & 0xFFU));
    out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFU));
    out.push_back(static_cast<uint8_t>(value & 0xFFU));
}

void appendU64(std::vector<uint8_t> &out, uint64_t value)
{
    for (int shift = 56; shift >= 0; shift -= 8) {
        out.push_back(static_cast<uint8_t>((value >> shift) & 0xFFU));
    }
}

void appendBytes(std::vector<uint8_t> &out, const uint8_t *data, size_t len)
{
    if (data != nullptr && len > 0U) {
        out.insert(out.end(), data, data + len);
    }
}

void appendString(std::vector<uint8_t> &out, const char *value)
{
    if (value == nullptr) {
        return;
    }
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(value);
    size_t len = 0U;
    while (value[len] != '\0') {
        ++len;
    }
    appendBytes(out, bytes, len);
}

void appendTlvU8(std::vector<uint8_t> &out, uint8_t type, uint8_t value)
{
    out.push_back(type);
    appendU16(out, 1U);
    out.push_back(value);
}

void appendTlvI8(std::vector<uint8_t> &out, uint8_t type, int8_t value)
{
    appendTlvU8(out, type, static_cast<uint8_t>(value));
}

void appendTlvU16(std::vector<uint8_t> &out, uint8_t type, uint16_t value)
{
    out.push_back(type);
    appendU16(out, 2U);
    appendU16(out, value);
}

void appendTlvI16(std::vector<uint8_t> &out, uint8_t type, int16_t value)
{
    out.push_back(type);
    appendU16(out, 2U);
    appendI16(out, value);
}

void appendTlvU32(std::vector<uint8_t> &out, uint8_t type, uint32_t value)
{
    out.push_back(type);
    appendU16(out, 4U);
    appendU32(out, value);
}

void appendTlvU64(std::vector<uint8_t> &out, uint8_t type, uint64_t value)
{
    out.push_back(type);
    appendU16(out, 8U);
    appendU64(out, value);
}

void appendTlvString(std::vector<uint8_t> &out, uint8_t type, const char *value)
{
    out.push_back(type);
    const size_t start = out.size();
    appendU16(out, 0U);
    const size_t before = out.size();
    appendString(out, value);
    const uint16_t len = static_cast<uint16_t>(out.size() - before);
    out[start] = static_cast<uint8_t>((len >> 8) & 0xFFU);
    out[start + 1U] = static_cast<uint8_t>(len & 0xFFU);
}

void appendTlvBlock(std::vector<uint8_t> &out, uint8_t type, const std::vector<uint8_t> &value)
{
    out.push_back(type);
    appendU16(out, static_cast<uint16_t>(value.size()));
    out.insert(out.end(), value.begin(), value.end());
}

bool readTlv(const std::vector<uint8_t> &data,
             size_t &offset,
             uint8_t &type,
             uint16_t &len,
             const uint8_t *&value)
{
    if (offset + 3U > data.size()) {
        return false;
    }

    type = data[offset++];
    len = readBe16(&data[offset]);
    offset += 2U;
    if (offset + len > data.size()) {
        return false;
    }

    value = &data[offset];
    offset += len;
    return true;
}

}  // namespace BleProto
