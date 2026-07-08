#ifndef APP_CONFIG_H
#define APP_CONFIG_H

// Optional WiFi defaults. Keep these empty unless you want boot-time auto-connect.
#define APP_WIFI_DEFAULT_SSID     ""  
#define APP_WIFI_DEFAULT_PASSWORD ""

// MQTT configuration aligned with the original Radar-16 firmware.
#define APP_MQTT_BROKER_URI "mqtt://mqtt.lmhrt.cn:11883"
#define APP_MQTT_FALLBACK_BROKER_URI "mqtt://8.134.11.76:11883"
#define APP_MQTT_AUTO_REGISTER_ENABLED 0
#define APP_MQTT_REGISTER_API_URL "http://mqtt.lmhrt.cn/api/v5/authentication/id/built-in-database/users"
#define APP_MQTT_REGISTER_FALLBACK_API_URL "http://8.134.11.76:18083/api/v5/authentication/id/built-in-database/users"
#define APP_MQTT_REGISTER_AUTH_HEADER "Basic MDU4ZmM5ODQ0ZjAxYmFlODpWdjhSeXJ1cU53ZUJSak9aOUMzT1BSTVB0bTVJQ3BDdlJ0RUg5Q0w5QjR1U0ZL"
#define APP_MQTT_CLIENT_ID  "dEkr5BkkXTFZFBdR"  // MQTT client ID
#define APP_VERSION "1.0.0"
#define OTA_MODULE_NAME "MCU"

// Merged firmware profile for the current board. Keep Xiaozhi voice enabled,
// use MQTT for Radar cloud upload, and leave heavier optional workloads off.
#define APP_XIAOZHI_VOICE_ENABLED 1
#define APP_XIAOZHI_ACTIVATION_ENABLED 1
#define APP_DISPLAY_ENABLED 0
#define APP_RADAR_MQTT_ENABLED 1
#define APP_RADAR_INFLUX_ENABLED 0
#define APP_RADAR_LOGS_ENABLED 0
#define APP_RADAR_BLE_PREINIT_ENABLED 1
#define APP_RADAR_BLE_STREAM_AFTER_MQTT_CONNECTED 0

// InfluxDB endpoint aligned with the Arduino prototype.
#define APP_INFLUXDB_HOST   "www.lmhrt.cn"
#define APP_INFLUXDB_PORT   8086
#define APP_INFLUXDB_TOKEN  "KuTa5ZsqoHIhi2IglOO06zExUYw1_mJ6K0mcA9X1y6O6CJDog3_Cgr8mUw1SwpuCCKRElqxa6wAhrrhsYPytkg=="
#define APP_INFLUXDB_ORG    "gzlg"
#define APP_INFLUXDB_BUCKET "gzlg"

// Temporary bootstrap identity defaults.
#define APP_DEVICE_ID_DEFAULT 1001U
#define APP_DEVICE_SN_DEFAULT 0ULL

// The original Radar prototype used dedicated GPIOs for button/LED indicators.
// The xiaozhi bread-compact-wifi-lcd board already uses GPIO0 for BOOT,
// GPIO5 for audio MCLK, and LEDC channel 0 for LCD backlight, so these
// optional Radar controls stay disabled on the merged board.
#define APP_BOOT_BUTTON_PIN (-1)
#define APP_NETWORK_LED_PIN (-1)
#define APP_CONFIG_CLEAR_PIN (-1)

// Task timing aligned to the original tasks_manager.cpp behavior.
#define APP_CLEAR_CONFIG_DURATION_MS 3000U
#define APP_LED_SLOW_BLINK_INTERVAL_MS 1000U
#define APP_LED_FAST_BLINK_INTERVAL_MS 200U
#define APP_LED_BREATHE_INTERVAL_MS 40U
#define APP_LED_BREATHE_MIN 0U
#define APP_LED_BREATHE_MAX 155U
#define APP_LED_BREATHE_STEP 5U

#endif
