#include "wifi_board.h"
#include "codecs/box_audio_codec.h"
#include "display/lcd_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "i2c_device.h"
#include "led/single_led.h"
#include "assets/lang_config.h"
#include "settings.h"
#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ESP32-S3 内置电容触摸：TOUCH1/2/3 分别接 GPIO7/13/3（touch channel 与 GPIO 号相同）
#if __has_include("driver/touch_pad.h")
#define CPF_HAS_CAP_TOUCH 1
// IDF 6.1 把 legacy 触摸 API 标为 deprecated，项目开启 -Werror=cpp，需就地抑制
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"
#include "driver/touch_pad.h"
#pragma GCC diagnostic pop
#else
#define CPF_HAS_CAP_TOUCH 0
#endif

#define TAG "cpf_boxaudio_0_85"

class CpfBoxAudioBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_;
    LcdDisplay* display_ = nullptr;
    Button boot_button_;
    Button function_button_;
    // 功放使能极性：true = 高电平有效，双击 BOOT 可切换并实测
    bool pa_active_high_ = true;

#if CPF_HAS_CAP_TOUCH
    struct TouchCtx {
        touch_pad_t pads[3];
        uint32_t baseline[3];
    };
#else
    Button touch1_button_, touch2_button_, touch3_button_;
#endif

    // 三个电容触摸按键：按下切换对话状态（唤醒/打断）
    void InitializeTouchButtons() {
#if CPF_HAS_CAP_TOUCH
        // ESP32-S3 的 touch_pad_t 是通道号 0..14，对应 GPIO(channel+1)。
        // 之前直接把 GPIO 号当通道，实际读的是 GPIO8/14/4 三个浮空脚，
        // 基线出现 160 万~300 万的饱和值，手指按真电极自然毫无反应。
        touch_pad_t pads[3] = {
            static_cast<touch_pad_t>(TOUCH1_BUTTON_GPIO - 1),  // GPIO7  -> ch6
            static_cast<touch_pad_t>(TOUCH2_BUTTON_GPIO - 1),  // GPIO13 -> ch12
            static_cast<touch_pad_t>(TOUCH3_BUTTON_GPIO - 1),  // GPIO3  -> ch2
        };
        if (touch_pad_init() != ESP_OK) {
            ESP_LOGW(TAG, "touch_pad_init failed, touch keys disabled");
            return;
        }
#ifdef TOUCH_FSM_MODE_TIMER
        touch_pad_set_fsm_mode(TOUCH_FSM_MODE_TIMER);
#else
        // 枚举 TIMER 值固定为 1，保证触摸 FSM 持续采样
        touch_pad_set_fsm_mode(static_cast<touch_fsm_mode_t>(1));
#endif
        for (int i = 0; i < 3; i++) {
            touch_pad_config(pads[i]);
        }
        // legacy touch driver: FSM 不显式启动则 raw 值永远不刷新，按键读不到变化
        touch_pad_fsm_start();
        vTaskDelay(pdMS_TO_TICKS(150));

        auto* ctx = new TouchCtx();
        for (int i = 0; i < 3; i++) {
            ctx->pads[i] = pads[i];
            uint32_t sum = 0, samples = 0;
            for (int k = 0; k < 10; k++) {
                uint32_t v = 0;
                if (touch_pad_read_raw_data(pads[i], &v) == ESP_OK && v > 0) {
                    sum += v;
                    samples++;
                }
                vTaskDelay(pdMS_TO_TICKS(12));
            }
            ctx->baseline[i] = samples ? (sum / samples) : 0;
            ESP_LOGI(TAG, "Touch ch%d baseline=%u", (int)pads[i], (unsigned)ctx->baseline[i]);
        }
        xTaskCreatePinnedToCore(TouchPollTask, "cpf_touch", 3072, ctx, 3, nullptr, 1);
        ESP_LOGI(TAG, "Capacitive touch keys enabled (GPIO7/13/3)");
#else
        auto toggle = []() { Application::GetInstance().ToggleChatState(); };
        touch1_button_.OnClick(toggle);
        touch2_button_.OnClick(toggle);
        touch3_button_.OnClick(toggle);
        ESP_LOGI(TAG, "GPIO touch keys enabled (fallback)");
#endif
    }

#if CPF_HAS_CAP_TOUCH
    static void TouchPollTask(void* arg) {
        auto* ctx = static_cast<TouchCtx*>(arg);
        uint8_t hit[3] = {0, 0, 0};
        bool pressed[3] = {false, false, false};
        uint32_t raw[3] = {0, 0, 0};
        int32_t diffv[3] = {0, 0, 0};
        uint32_t tick = 0;
        while (true) {
            for (int i = 0; i < 3; i++) {
                uint32_t v = 0;
                if (touch_pad_read_raw_data(ctx->pads[i], &v) != ESP_OK || v == 0) {
                    continue;
                }
                raw[i] = v;
                uint32_t base = ctx->baseline[i];
                if (base == 0) {
                    ctx->baseline[i] = v;
                    continue;
                }
                int32_t diff = (int32_t)v - (int32_t)base;
                diffv[i] = diff;
                uint32_t adiff = diff < 0 ? (uint32_t)(-diff) : (uint32_t)diff;
                // 0.5% 相对变化即可判定，电容触摸实测变化量通常远小于旧版 2.5% 阈值
                uint32_t thr = base / 200;
                if (thr < 20) thr = 20;
                if (adiff > thr) {
                    if (!pressed[i] && ++hit[i] >= 2) {
                        pressed[i] = true;
                        ESP_LOGI(TAG, "Touch ch%d ACTIVE raw=%u base=%u diff=%d",
                                 (int)ctx->pads[i], (unsigned)v, (unsigned)base, (int)diff);
                        Application::GetInstance().ToggleChatState();
                    }
                } else {
                    hit[i] = 0;
                    pressed[i] = false;
                    // 缓慢跟随环境漂移
                    ctx->baseline[i] = (base * 127 + v) / 128;
                }
            }
            // 每 500ms 打印一次原始采样，按不按键都能从日志看出信号是否变化
            if (++tick % 20 == 0) {
                ESP_LOGI(TAG, "Touch raw: ch%d=%u d=%d | ch%d=%u d=%d | ch%d=%u d=%d",
                         (int)ctx->pads[0], (unsigned)raw[0], (int)diffv[0],
                         (int)ctx->pads[1], (unsigned)raw[1], (int)diffv[1],
                         (int)ctx->pads[2], (unsigned)raw[2], (int)diffv[2]);
            }
            vTaskDelay(pdMS_TO_TICKS(25));
        }
    }
#endif

    // 功放使能脚由板型直接常控，避免 codec 驱动在 open/close 时关断或极性相反
    void InitializePa() {
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = 1ULL << AUDIO_PA_ENABLE_PIN;
        cfg.mode = GPIO_MODE_OUTPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&cfg));
        // 极性由双击 BOOT 切换并持久化到 NVS，避免每次上电都要重按
        Settings settings("cpf_pa", false);
        pa_active_high_ = settings.GetInt("polarity", 1) != 0;
        gpio_set_level(AUDIO_PA_ENABLE_PIN, pa_active_high_ ? 1 : 0);
        ESP_LOGI(TAG, "PA GPIO%d held %s (always-on), level=%d",
                 AUDIO_PA_ENABLE_PIN, pa_active_high_ ? "HIGH" : "LOW",
                 gpio_get_level(AUDIO_PA_ENABLE_PIN));
    }

    // 电源开关检测脚：开机必须拉低，否则屏幕/功放不供电
    void InitializePowerDet() {
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = 1ULL << PWR_DET_GPIO;
        cfg.mode = GPIO_MODE_OUTPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&cfg));
        gpio_set_level(PWR_DET_GPIO, 0);
        ESP_LOGI(TAG, "Power det pin %d held low", PWR_DET_GPIO);
    }

    void InitializeI2c() {
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = DISPLAY_MISO_PIN;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;

        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));

        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        display_ = new SpiLcdDisplay(panel_io, panel,
                                     DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                     DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
                                     DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y,
                                     DISPLAY_SWAP_XY);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            app.ToggleChatState();
        });
        boot_button_.OnDoubleClick([this]() {
            // 诊断：切换功放使能极性、音量拉满、立刻播一段测试音
            pa_active_high_ = !pa_active_high_;
            gpio_set_level(AUDIO_PA_ENABLE_PIN, pa_active_high_ ? 1 : 0);
            Settings pa_settings("cpf_pa", true);
            pa_settings.SetInt("polarity", pa_active_high_ ? 1 : 0);
            auto codec = Board::GetInstance().GetAudioCodec();
            codec->SetOutputVolume(100);
            ESP_LOGI(TAG, "PA polarity -> %s, level=%d, volume=100",
                     pa_active_high_ ? "HIGH" : "LOW", gpio_get_level(AUDIO_PA_ENABLE_PIN));
            Application::GetInstance().PlaySound(Lang::Sounds::OGG_POPUP);
            std::string msg = std::string("PA ") + (pa_active_high_ ? "HIGH" : "LOW") + " VOL 100";
            display_->ShowNotification(msg.c_str());
        });
        boot_button_.OnLongPress([this]() {
            EnterWifiConfigMode();
        });

        function_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            app.ToggleChatState();
        });
    }

    void InitializeTools() {
        auto& mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.system.reconfigure_wifi",
            "Reboot the device and enter WiFi configuration mode.\n"
            "**CAUTION** You must ask the user to confirm this action.",
            PropertyList(), [this](const PropertyList&) {
                EnterWifiConfigMode();
                return true;
            });
    }

public:
    CpfBoxAudioBoard()
        : boot_button_(BOOT_BUTTON_GPIO),
          function_button_(FUNCTION_BUTTON_GPIO)
#if !CPF_HAS_CAP_TOUCH
        , touch1_button_(TOUCH1_BUTTON_GPIO, true)
        , touch2_button_(TOUCH2_BUTTON_GPIO, true)
        , touch3_button_(TOUCH3_BUTTON_GPIO, true)
#endif
    {
        InitializePowerDet();
        InitializePa();
        InitializeI2c();
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeTouchButtons();
        InitializeTools();
        GetBacklight()->RestoreBrightness();
    }

    virtual AudioCodec* GetAudioCodec() override {
        // ES7210 双麦 + ES8311 功放，AEC 参考通道开启
        static BoxAudioCodec audio_codec(
            i2c_bus_,
            AUDIO_INPUT_SAMPLE_RATE,
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DOUT,
            AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN,
            AUDIO_CODEC_ES8311_ADDR,
            AUDIO_CODEC_ES7210_ADDR,
            AUDIO_INPUT_REFERENCE);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }
};

DECLARE_BOARD(CpfBoxAudioBoard);
