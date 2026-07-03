#ifndef BLE_MANAGER_H
#define BLE_MANAGER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t initialized;
    uint8_t advertising;
    uint8_t connected;
    uint8_t notify_enabled;
    char device_name[32];
} BleManagerSnapshot;

typedef struct {
    uint8_t version;
    uint8_t cmd;
    uint8_t seq;
    uint16_t payload_len;
    uint8_t payload[256];
} BleManagerTlvFrame;

bool ble_manager_init(void);
bool ble_manager_is_initialized(void);
bool ble_manager_is_client_connected(void);
bool ble_manager_refresh_advertising_data(void);
bool ble_manager_consume_received_text(char *buffer, uint32_t buffer_size);
bool ble_manager_send_tlv_frame(uint8_t cmd, uint8_t seq, const uint8_t *payload, uint16_t payload_len);
bool ble_manager_consume_tlv_frame(BleManagerTlvFrame *frame);
BleManagerSnapshot ble_manager_get_snapshot(void);

#ifdef __cplusplus
}
#endif

#endif
