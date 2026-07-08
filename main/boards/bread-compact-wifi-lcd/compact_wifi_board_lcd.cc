#include "wifi_board.h"
#include "codecs/es8375_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "app_config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "radar_bootstrap.h"
#include "radar_wifi_manager.h"
#include "system_info.h"
#include "assets/lang_config.h"

#include <esp_log.h>
#include <esp_wifi.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include <cJSON.h>
#include <font_awesome.h>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif
 
#define TAG "CompactWifiBoardLCD"

class CompactWifiBoardLCD : public WifiBoard {
private:
 
    Button boot_button_;
    Display* display_;
    i2c_master_bus_handle_t codec_i2c_bus_ = nullptr;
    TaskHandle_t radar_network_monitor_task_ = nullptr;
    WiFiManagerState last_radar_wifi_state_ = WIFI_MANAGER_IDLE;
    uint8_t last_radar_has_credentials_ = 0xFF;

    static void RadarNetworkMonitorTask(void* arg) {
        auto* self = static_cast<CompactWifiBoardLCD*>(arg);
        while (true) {
            self->PublishRadarWifiState(wifi_manager_get_snapshot());
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    void StartRadarNetworkMonitor() {
        if (radar_network_monitor_task_ != nullptr) {
            return;
        }
        xTaskCreate(RadarNetworkMonitorTask, "radar_net_mon", 3072, this, 4, &radar_network_monitor_task_);
    }

    void PublishRadarWifiState(const WiFiManagerSnapshot& snapshot) {
        if (snapshot.state == last_radar_wifi_state_ &&
            snapshot.has_credentials == last_radar_has_credentials_) {
            return;
        }

        last_radar_wifi_state_ = snapshot.state;
        last_radar_has_credentials_ = snapshot.has_credentials;

        switch (snapshot.state) {
        case WIFI_MANAGER_SCANNING:
            OnNetworkEvent(NetworkEvent::Scanning);
            break;
        case WIFI_MANAGER_CONNECTING:
        case WIFI_MANAGER_CONFIGURING:
            OnNetworkEvent(NetworkEvent::Connecting,
                           snapshot.ssid[0] != '\0' ? snapshot.ssid : "Radar BLE WiFi");
            break;
        case WIFI_MANAGER_CONNECTED:
            OnNetworkEvent(NetworkEvent::Connected,
                           snapshot.ssid[0] != '\0' ? snapshot.ssid : "WiFi");
            break;
        case WIFI_MANAGER_INITIALIZED:
        case WIFI_MANAGER_IDLE:
            if (snapshot.has_credentials == 0U) {
                EnterRadarBleConfigMode();
            }
            break;
        case WIFI_MANAGER_DISCONNECTED:
        case WIFI_MANAGER_ERROR:
        default:
            OnNetworkEvent(NetworkEvent::Disconnected);
            break;
        }
    }

    void EnterRadarBleConfigMode() {
        ESP_LOGI(TAG, "enter Radar BLE config mode");
        in_config_mode_ = true;
        Application::GetInstance().SetDeviceState(kDeviceStateWifiConfiguring);
        OnNetworkEvent(NetworkEvent::WifiConfigModeEnter);
        Application::GetInstance().Schedule([]() {
            Application::GetInstance().Alert("BLE配网",
                                             "请使用雷达 BLE 配网写入 WiFi",
                                             "bluetooth",
                                             Lang::Sounds::OGG_WIFICONFIG);
        });
    }

    void InitializeCodecI2c() {
        ESP_LOGI(TAG, "Initialize codec I2C port=%d sda=%d scl=%d", AUDIO_CODEC_I2C_NUM, AUDIO_CODEC_I2C_SDA_PIN, AUDIO_CODEC_I2C_SCL_PIN);
        i2c_master_bus_config_t bus_config = {
            .i2c_port = AUDIO_CODEC_I2C_NUM,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &codec_i2c_bus_));
    }

    void InitializeSpi() {
#if APP_DISPLAY_ENABLED
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
#else
        ESP_LOGI(TAG, "Display disabled, skip SPI init");
#endif
    }

    void InitializeLcdDisplay() {
#if APP_DISPLAY_ENABLED
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };        
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        
        esp_lcd_panel_reset(panel);

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef  LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
#else
        static NoDisplay no_display;
        display_ = &no_display;
        ESP_LOGI(TAG, "Display disabled, using NoDisplay");
#endif
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterRadarBleConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    // 物联网初始化，添加对 AI 可见设备
    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeCodecI2c();
        InitializeButtons();
        InitializeTools();
#if APP_DISPLAY_ENABLED
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
#endif
        
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
        static Es8375AudioCodec audio_codec(
            codec_i2c_bus_,
            AUDIO_CODEC_I2C_NUM,
            AUDIO_INPUT_SAMPLE_RATE,
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DOUT,
            AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN,
            AUDIO_CODEC_ES8375_ADDR,
            true);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
#if APP_DISPLAY_ENABLED
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
#endif
        return nullptr;
    }

    virtual void StartNetwork() override {
        ESP_LOGI(TAG, "StartNetwork uses Radar BLE WiFi bridge");
        OnNetworkEvent(NetworkEvent::Connecting, "Radar BLE WiFi");
        if (!radar_bootstrap_is_started()) {
            ESP_LOGE(TAG, "Radar services are not started");
            OnNetworkEvent(NetworkEvent::Disconnected);
            return;
        }

        StartRadarNetworkMonitor();
        PublishRadarWifiState(wifi_manager_get_snapshot());
    }

    virtual const char* GetNetworkStateIcon() override {
        const WiFiManagerSnapshot snapshot = wifi_manager_get_snapshot();
        if (in_config_mode_ || snapshot.has_credentials == 0U) {
            return FONT_AWESOME_BLUETOOTH;
        }
        if (snapshot.connected == 0U) {
            return FONT_AWESOME_WIFI_SLASH;
        }
        if (snapshot.rssi >= -65) {
            return FONT_AWESOME_WIFI;
        }
        if (snapshot.rssi >= -75) {
            return FONT_AWESOME_WIFI_FAIR;
        }
        return FONT_AWESOME_WIFI_WEAK;
    }

    virtual std::string GetBoardJson() override {
        const WiFiManagerSnapshot snapshot = wifi_manager_get_snapshot();
        std::string json = R"({"type":")" + std::string(BOARD_TYPE) + R"(",)";
        json += R"("name":")" + std::string(BOARD_NAME) + R"(",)";
        if (snapshot.connected != 0U) {
            json += R"("ssid":")" + std::string(snapshot.ssid) + R"(",)";
            json += R"("rssi":)" + std::to_string(snapshot.rssi) + R"(,)";
            json += R"("ip":")" + std::string(snapshot.ip) + R"(",)";
        }
        json += R"("mac":")" + SystemInfo::GetMacAddress() + R"("})";
        return json;
    }

    virtual std::string GetDeviceStatusJson() override {
        auto root = cJSON_CreateObject();
        auto audio_speaker = cJSON_CreateObject();
        if (auto codec = GetAudioCodec()) {
            cJSON_AddNumberToObject(audio_speaker, "volume", codec->output_volume());
        }
        cJSON_AddItemToObject(root, "audio_speaker", audio_speaker);

        auto screen = cJSON_CreateObject();
        if (auto backlight = GetBacklight()) {
            cJSON_AddNumberToObject(screen, "brightness", backlight->brightness());
        }
        cJSON_AddItemToObject(root, "screen", screen);

        const WiFiManagerSnapshot snapshot = wifi_manager_get_snapshot();
        auto network = cJSON_CreateObject();
        cJSON_AddStringToObject(network, "type", "wifi");
        cJSON_AddStringToObject(network, "provisioning", "radar_ble");
        cJSON_AddStringToObject(network, "ssid", snapshot.ssid);
        const char* signal = snapshot.rssi >= -60 ? "strong" : (snapshot.rssi >= -70 ? "medium" : "weak");
        cJSON_AddStringToObject(network, "signal", signal);
        cJSON_AddBoolToObject(network, "connected", snapshot.connected != 0U);
        cJSON_AddItemToObject(root, "network", network);

        float temp = 0.0f;
        if (GetTemperature(temp)) {
            auto chip = cJSON_CreateObject();
            cJSON_AddNumberToObject(chip, "temperature", temp);
            cJSON_AddItemToObject(root, "chip", chip);
        }

        auto str = cJSON_PrintUnformatted(root);
        std::string result(str);
        cJSON_free(str);
        cJSON_Delete(root);
        return result;
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        wifi_ps_type_t ps_type = WIFI_PS_NONE;
        if (level == PowerSaveLevel::LOW_POWER) {
            ps_type = WIFI_PS_MAX_MODEM;
        } else if (level == PowerSaveLevel::BALANCED) {
            ps_type = WIFI_PS_MIN_MODEM;
        }
        esp_wifi_set_ps(ps_type);
    }
};

DECLARE_BOARD(CompactWifiBoardLCD);
