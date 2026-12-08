#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

// 双麦 ES7210 (4ch) + ES8311 功放，24kHz 输入含参考通道用于 AEC
// 语言与唤醒词由 CI 构建参数指定：zh-CN（默认自动选择"你好小智"唤醒词）
// 注意：不要显式指定 --wake-word nihaoxiaozhi，该模型会导致启动崩溃
#define AUDIO_INPUT_SAMPLE_RATE  24000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000
#define AUDIO_INPUT_REFERENCE    true

// 双麦 I2S 引脚
#define AUDIO_I2S_GPIO_MCLK GPIO_NUM_21
#define AUDIO_I2S_GPIO_WS   GPIO_NUM_15
#define AUDIO_I2S_GPIO_BCLK GPIO_NUM_17
#define AUDIO_I2S_GPIO_DIN  GPIO_NUM_18
#define AUDIO_I2S_GPIO_DOUT GPIO_NUM_16

// 功放与 codec I2C —— 严格按原厂文档：PA 使能脚为 GPIO5，
// 交给 es8311_codec / esp_codec_dev 原生控制（open 时使能、close 时关断）。
// 之前改成 GPIO_NUM_NC 并在板型里手动常拉高，破坏了 ES8311 与功放的时序，是没声音的主因。
#define AUDIO_CODEC_PA_PIN       GPIO_NUM_5
#define AUDIO_PA_ENABLE_PIN      GPIO_NUM_5
#define AUDIO_CODEC_I2C_SDA_PIN  GPIO_NUM_1
#define AUDIO_CODEC_I2C_SCL_PIN  GPIO_NUM_2
#define AUDIO_CODEC_ES8311_ADDR  ES8311_CODEC_DEFAULT_ADDR
#define AUDIO_CODEC_ES7210_ADDR  0x82

// 电源开关检测：开机保持拉低
#define PWR_DET_GPIO GPIO_NUM_4

// 按键
#define BUILTIN_LED_GPIO        GPIO_NUM_46
#define BOOT_BUTTON_GPIO        GPIO_NUM_0
#define FUNCTION_BUTTON_GPIO    GPIO_NUM_8
#define TOUCH1_BUTTON_GPIO      GPIO_NUM_7
#define TOUCH2_BUTTON_GPIO      GPIO_NUM_13
#define TOUCH3_BUTTON_GPIO      GPIO_NUM_3

// 4G 模块 ML307（预留，本版本不启用）
#define ML307_RX_PIN GPIO_NUM_12
#define ML307_TX_PIN GPIO_NUM_11
#define ML307_EN_PIN GPIO_NUM_10

// 马达 / 离线唤醒（预留）
#define MOTOR_EN_GPIO GPIO_NUM_9
#define OFFLINE_WAKEUP_BUTTON_GPIO GPIO_NUM_14

// 加速度计 SC7A20HTR (0x19)（预留）
#define ICM_I2C_SDA_PIN GPIO_NUM_38
#define ICM_I2C_SCL_PIN GPIO_NUM_39

// ST7789 128x128 圆屏 SPI
#define DISPLAY_SPI_MODE 0
#define DISPLAY_BACKLIGHT_PIN GPIO_NUM_44
#define DISPLAY_MOSI_PIN      GPIO_NUM_41
#define DISPLAY_MISO_PIN      GPIO_NUM_NC
#define DISPLAY_CLK_PIN       GPIO_NUM_40
#define DISPLAY_DC_PIN        GPIO_NUM_42
#define DISPLAY_RST_PIN       GPIO_NUM_45
#define DISPLAY_CS_PIN        GPIO_NUM_43

#define DISPLAY_WIDTH   128
#define DISPLAY_HEIGHT  128
#define DISPLAY_MIRROR_X false
#define DISPLAY_MIRROR_Y false
#define DISPLAY_SWAP_XY  false
#define DISPLAY_INVERT_COLOR false
#define DISPLAY_RGB_ORDER LCD_RGB_ELEMENT_ORDER_RGB
#define DISPLAY_OFFSET_X 0
#define DISPLAY_OFFSET_Y 0
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false

#endif // _BOARD_CONFIG_H_
