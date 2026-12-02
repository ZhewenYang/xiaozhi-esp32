#include "s3cam_dual_mic_codec.h"

#include <esp_log.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#define TAG "S3CamDualMicCodec"

// 512 ms of 16 kHz playback reference; plenty for the AFE delay estimator.
static constexpr size_t kRefBufferSamples = 8192;

S3CamDualMicCodec::S3CamDualMicCodec(int input_sample_rate, int output_sample_rate,
                                     gpio_num_t mic_a_sck, gpio_num_t mic_a_ws, gpio_num_t mic_a_din,
                                     gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout,
                                     gpio_num_t mic_b_din) {
    duplex_ = true;
    input_reference_ = true;
    input_channels_ = 3;  // mic A, mic B, playback reference
    output_channels_ = 1;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;
    ref_buffer_.resize(kRefBufferSamples);

    // I2S0 runs duplex: speaker TX and mic B RX share BCLK/WS.
    i2s_chan_config_t chan_cfg = {
        .id = XIAOZHI_I2S_PORT(0),
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
        .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle_, &rx_handle_));

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = (uint32_t)output_sample_rate_,
            .clk_src = I2S_CLK_SRC_DEFAULT,
#if SOC_I2S_HW_VERSION_2
            .ext_clk_freq_hz = 0,
#endif
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_32BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_MONO,
            .slot_mask = I2S_STD_SLOT_LEFT,
            .ws_width = I2S_DATA_BIT_WIDTH_32BIT,
            .ws_pol = false,
            .bit_shift = true,
#if SOC_I2S_HW_VERSION_2
            .left_align = true,
            .big_endian = false,
            .bit_order_lsb = false,
#endif
        },
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = spk_bclk,
            .ws = spk_ws,
            .dout = spk_dout,
            .din = mic_b_din,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle_, &std_cfg));

    // I2S1: mic A on its original pins.
    chan_cfg.id = XIAOZHI_I2S_PORT(1);
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, nullptr, &mic_a_rx_handle_));
    std_cfg.gpio_cfg.bclk = mic_a_sck;
    std_cfg.gpio_cfg.ws = mic_a_ws;
    std_cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.din = mic_a_din;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(mic_a_rx_handle_, &std_cfg));

    ESP_LOGI(TAG, "Created: 2 mics + playback ref, %d Hz in / %d Hz out",
             input_sample_rate_, output_sample_rate_);
}

S3CamDualMicCodec::~S3CamDualMicCodec() {
    if (mic_a_rx_handle_ != nullptr) {
        i2s_channel_disable(mic_a_rx_handle_);
    }
    if (rx_handle_ != nullptr) {
        i2s_channel_disable(rx_handle_);
    }
    if (tx_handle_ != nullptr) {
        i2s_channel_disable(tx_handle_);
    }
}

void S3CamDualMicCodec::EnableInput(bool enable) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (enable == input_enabled_) {
        return;
    }
    if (enable) {
        ESP_ERROR_CHECK(i2s_channel_enable(mic_a_rx_handle_));
        ESP_ERROR_CHECK(i2s_channel_enable(rx_handle_));
    } else {
        ESP_ERROR_CHECK(i2s_channel_disable(mic_a_rx_handle_));
        ESP_ERROR_CHECK(i2s_channel_disable(rx_handle_));
    }
    AudioCodec::EnableInput(enable);
}

void S3CamDualMicCodec::EnableOutput(bool enable) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (enable == output_enabled_) {
        return;
    }
    if (enable) {
        ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
    } else {
        ESP_ERROR_CHECK(i2s_channel_disable(tx_handle_));
    }
    AudioCodec::EnableOutput(enable);
}

int S3CamDualMicCodec::Read(int16_t* dest, int samples) {
    constexpr uint32_t kReadTimeoutMs = 200;
    const int frames = samples / input_channels_;
    if (frames <= 0) {
        return 0;
    }

    std::vector<int32_t> buf_a(frames), buf_b(frames);
    size_t bytes_a = 0, bytes_b = 0;
    if (i2s_channel_read(mic_a_rx_handle_, buf_a.data(), frames * sizeof(int32_t),
                         &bytes_a, kReadTimeoutMs) != ESP_OK ||
        i2s_channel_read(rx_handle_, buf_b.data(), frames * sizeof(int32_t),
                         &bytes_b, kReadTimeoutMs) != ESP_OK) {
        return 0;
    }

    const int n_a = bytes_a / sizeof(int32_t);
    const int n_b = bytes_b / sizeof(int32_t);
    const int n = std::min(n_a, n_b);

    std::lock_guard<std::mutex> ref_lock(ref_mutex_);
    int written = 0;
    for (int i = 0; i < n; ++i) {
        const int32_t a = buf_a[i] >> 12;
        const int32_t b = buf_b[i] >> 12;
        dest[written++] = (a > INT16_MAX) ? INT16_MAX : (a < -INT16_MAX) ? -INT16_MAX : (int16_t)a;
        dest[written++] = (b > INT16_MAX) ? INT16_MAX : (b < -INT16_MAX) ? -INT16_MAX : (int16_t)b;
        dest[written++] = (ref_read_pos_ < ref_write_pos_) ? ref_buffer_[ref_read_pos_++] : 0;
    }
    if (ref_read_pos_ == ref_write_pos_) {
        ref_read_pos_ = ref_write_pos_ = 0;
    }
    return written;
}

int S3CamDualMicCodec::Write(const int16_t* data, int samples) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    std::vector<int32_t> buffer(samples);
    std::vector<int16_t> ref_data(samples);

    const int32_t volume_factor = (int32_t)(pow(double(output_volume_) / 100.0, 2) * 65536);
    for (int i = 0; i < samples; ++i) {
        const int64_t temp = int64_t(data[i]) * volume_factor;
        int32_t value;
        if (temp > INT32_MAX) {
            value = INT32_MAX;
        } else if (temp < INT32_MIN) {
            value = INT32_MIN;
        } else {
            value = static_cast<int32_t>(temp);
        }
        buffer[i] = value;
        // The AFE needs what actually reaches the DAC, i.e. after volume scaling.
        const int32_t ref = value >> 16;
        ref_data[i] = (ref > INT16_MAX) ? INT16_MAX : (ref < -INT16_MAX) ? -INT16_MAX : (int16_t)ref;
    }

    size_t bytes_written = 0;
    ESP_ERROR_CHECK(i2s_channel_write(tx_handle_, buffer.data(), samples * sizeof(int32_t),
                                      &bytes_written, portMAX_DELAY));

    {
        std::lock_guard<std::mutex> ref_lock(ref_mutex_);
        if (ref_write_pos_ - ref_read_pos_ + samples > ref_buffer_.size()) {
            const size_t overflow = ref_write_pos_ + samples - ref_buffer_.size();
            ref_read_pos_ = std::max(ref_read_pos_, overflow);
        }
        if (ref_read_pos_ > 0) {
            if (ref_write_pos_ > ref_read_pos_) {
                memmove(ref_buffer_.data(), ref_buffer_.data() + ref_read_pos_,
                        (ref_write_pos_ - ref_read_pos_) * sizeof(int16_t));
            }
            ref_write_pos_ -= ref_read_pos_;
            ref_read_pos_ = 0;
        }
        memcpy(ref_buffer_.data() + ref_write_pos_, ref_data.data(), samples * sizeof(int16_t));
        ref_write_pos_ += samples;
    }

    return bytes_written / sizeof(int32_t);
}
