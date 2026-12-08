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
#include <vector>
#include <cmath>
#include <cstdint>

// ESP32-S3 内置电容触摸：TOUCH1/2/3 分别接 GPIO7/13/3
// IDF 头文件 soc/touch_sensor_channel.h 明确 TOUCH_PAD_NUMn_GPIO_NUM == n，
// 即通道号就等于 GPIO 号，不能做 GPIO-1 换算。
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
        // 通道号 == GPIO 号（ESP32-S3 soc/touch_sensor_channel.h）
        // 旧版曾误改成 GPIO-1，实际读的是 GPIO6/12/2，其中 GPIO2 还是 I2C SCL。
        // 基线饱和值 160万~300万 的真正原因是没有 touch_pad_fsm_start()。
        touch_pad_t pads[3] = {
            static_cast<touch_pad_t>(TOUCH1_BUTTON_GPIO),  // GPIO7  -> ch7
            static_cast<touch_pad_t>(TOUCH2_BUTTON_GPIO),  // GPIO13 -> ch13
            static_cast<touch_pad_t>(TOUCH3_BUTTON_GPIO),  // GPIO3  -> ch3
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

    // 功放使能脚：按原厂文档交给 es8311_codec_cfg.pa_pin / esp_codec_dev 管理。
    // EnableOutput(true) -> esp_codec_dev_open -> PA 拉高；close -> PA 拉低。
    // 板型不再手动 gpio_config / gpio_set_level，避免与 codec 抢同一个 GPIO。
    void InitializePa() {
        ESP_LOGI(TAG, "PA GPIO%d managed by esp_codec_dev (factory default)", AUDIO_CODEC_PA_PIN);
    }

    // 开机自动扬声器诊断：不依赖任何按键操作，绕开 OGG 解码与事件队列，
    // 直接把 1kHz 正弦 PCM 推到 I2S，并分别用 PA 低/高电平各播 1 秒。
    // 用户只要上电听：哪一段响 = 哪种极性正确；全部不响 = ES8311/功放供电链路问题。
    static void SpeakerTestTask(void* arg) {
        int delay_ms = (int)(intptr_t)arg;
        if (delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(delay_ms));
        }
        auto* codec = Board::GetInstance().GetAudioCodec();
        codec->EnableOutput(true);          // 必须先 open，SetOutputVolume 才能写 codec 寄存器
        codec->SetOutputVolume(100);
        std::vector<int16_t> buf(480);
        const double kPi = 3.14159265358979323846;
        const double sr = 24000.0;
        for (int pass = 0; pass < 2; pass++) {
            for (int lvl = 0; lvl < 2; lvl++) {
                gpio_set_level(AUDIO_PA_ENABLE_PIN, lvl);
                uint32_t n = 0;
                for (int c = 0; c < 50; c++) {  // 50 x 20ms = 1 秒
                    for (int i = 0; i < 480; i++, n++) {
                        buf[i] = (int16_t)(12000.0 * sin(2.0 * kPi * 1000.0 * n / sr));
                    }
                    codec->OutputData(buf);
                }
                ESP_LOGI(TAG, "SPEAKER TEST pass=%d PA=%d level=%d written=24000 samples",
                         pass, lvl, (int)gpio_get_level(AUDIO_PA_ENABLE_PIN));
            }
        }
        codec->EnableOutput(false);
        ESP_LOGI(TAG, "SPEAKER TEST finished (4 x 1s tone)");
        vTaskDelete(nullptr);
    }

    void StartSpeakerTest(int delay_ms = 7000) {
        xTaskCreatePinnedToCore(SpeakerTestTask, "cpf_spk_test", 3072,
                                (void*)(intptr_t)delay_ms, 3, nullptr, 1);
        ESP_LOGI(TAG, "Speaker self-test scheduled (+%d ms)", delay_ms);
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
            // 立即重放 4 段诊断音，并在日志里打印功放脚/输出开关真实状态
            auto* codec = Board::GetInstance().GetAudioCodec();
            ESP_LOGI(TAG, "BOOT double click: PA level=%d out_enabled=%d volume=%d",
                     (int)gpio_get_level(AUDIO_PA_ENABLE_PIN),
                     (int)codec->output_enabled(), (int)codec->output_volume());
            StartSpeakerTest(0);
            display_->ShowNotification("SPEAKER TEST 4s");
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
        StartSpeakerTest();
    }

    virtual AudioCodec* GetAudioCodec() override {
        // ES7210 双麦 + ES8311 功放，AEC 参考通道开启，PA 由 codec 驱动控制
        ESP_LOGI(TAG, "Audio codec PA pin = GPIO%d (esp_codec_dev controlled)", AUDIO_CODEC_PA_PIN);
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
