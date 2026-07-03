#ifndef RADAR_WIFI_MANAGER_H
#define RADAR_WIFI_MANAGER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WIFI_MANAGER_IDLE = 0,
    WIFI_MANAGER_INITIALIZED,
    WIFI_MANAGER_SCANNING,
    WIFI_MANAGER_CONNECTING,
    WIFI_MANAGER_CONNECTED,
    WIFI_MANAGER_DISCONNECTED,
    WIFI_MANAGER_CONFIGURING,
    WIFI_MANAGER_ERROR
} WiFiManagerState;

typedef struct {
    WiFiManagerState state;
    uint8_t initialized;
    uint8_t connected;
    uint8_t has_credentials;
    int8_t rssi;
    uint32_t reconnect_attempts;
    uint64_t last_state_change_ms;
    char ssid[33];
    char ip[16];
} WiFiManagerSnapshot;

typedef struct {
    char ssid[33];
    int8_t rssi;
    uint8_t channel;
    char encryption[16];
} WiFiScanRecord;

typedef struct {
    char ssid[33];
} WiFiSavedNetwork;

typedef enum {
    WIFI_MANAGER_CONFIG_OK = 0,
    WIFI_MANAGER_CONFIG_BUSY,
    WIFI_MANAGER_CONFIG_SCAN_TIMEOUT,
    WIFI_MANAGER_CONFIG_SSID_NOT_FOUND,
    WIFI_MANAGER_CONFIG_WRONG_PASSWORD,
    WIFI_MANAGER_CONFIG_SIGNAL_WEAK,
    WIFI_MANAGER_CONFIG_STORAGE_FAIL
} WiFiManagerConfigResult;

bool wifi_manager_init(void);
bool wifi_manager_is_initialized(void);
bool wifi_manager_is_connected(void);
bool wifi_manager_is_connecting(void);
WiFiManagerState wifi_manager_get_state(void);
WiFiManagerSnapshot wifi_manager_get_snapshot(void);
WiFiManagerConfigResult wifi_manager_get_last_config_result(void);
void wifi_manager_set_credentials_present(uint8_t present);
bool wifi_manager_set_credentials(const char *ssid, const char *password);
bool wifi_manager_configure_and_connect(const char *ssid, const char *password);
bool wifi_manager_connect(void);
void wifi_manager_disconnect(void);
bool wifi_manager_clear_credentials(void);
uint32_t wifi_manager_scan_networks(WiFiScanRecord *records, uint32_t max_records);
uint32_t wifi_manager_get_saved_networks(WiFiSavedNetwork *networks, uint32_t max_networks);
bool wifi_manager_has_saved_network(const char *ssid);
bool wifi_manager_remove_saved_network(const char *ssid);
const char *wifi_manager_get_ssid(void);

#ifdef __cplusplus
}
#endif

#endif
