#include "s3cam_dual_mic_codec.h"

#include <esp_log.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#define TAG "S3CamDualMicCodec"

// 512 ms of 24 kHz playback reference; plenty for the AFE delay estimator.
static constexpr size_t kRefBufferSamples = 12288;

S3CamDualMicCodec::S3CamDualMicCodec(int input_sample_rate, int output_sample_rate,
                                     gpio_num_t mic_sck, gpio_num_t mic_ws, gpio_num_t mic_din,
                                     gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout) {
    input_reference_ = true;
    // v46: feed a SINGLE mic + playback reference so the AFE sees "MR" and uses
    // the proven single-mic AEC path. The dual-mic "MMR" beamforming (v43-v45)
    // is suspect for the "XiaoZhi interrupted by its own TTS echo" symptom:
    // two mics sharing one I2S bus (L/R pin selects slot) may not be phase/time
    // aligned, so beamforming can reinforce rather than cancel the speaker echo.
    // Mic B stays wired and is still measured in diagnostics, but is not fed.
    input_channels_ = 2;  // mic A (left) + playback reference
    output_channels_ = 1;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;
    ref_buffer_.resize(kRefBufferSamples);

    i2s_chan_config_t chan_cfg = {
        .id = XIAOZHI_I2S_PORT(0),
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
        .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };
    // I2S0: speaker TX only (simplex), on the board's original speaker pins.
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle_, nullptr));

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
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &std_cfg));

    // I2S1: RX-only stereo. Both mics share SCK/WS/SD; L/R pin selects slot.
    chan_cfg.id = XIAOZHI_I2S_PORT(1);
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, nullptr, &rx_handle_));

    std_cfg.clk_cfg.sample_rate_hz = (uint32_t)input_sample_rate_;
    std_cfg.slot_cfg.slot_mode = I2S_SLOT_MODE_STEREO;
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;
    std_cfg.gpio_cfg.bclk = mic_sck;
    std_cfg.gpio_cfg.ws = mic_ws;
    std_cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.din = mic_din;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle_, &std_cfg));

    ESP_LOGI(TAG, "Created: 1 mic (A/left) + playback ref (single-mic AEC), %d Hz in / %d Hz out (aligned rates)",
             input_sample_rate_, output_sample_rate_);
}

S3CamDualMicCodec::~S3CamDualMicCodec() {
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
        ESP_ERROR_CHECK(i2s_channel_enable(rx_handle_));
    } else {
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

    // Stereo I2S delivers [left, right, left, right, ...] as 32-bit slots.
    std::vector<int32_t> raw(frames * 2);
    size_t bytes_read = 0;
    if (i2s_channel_read(rx_handle_, raw.data(), raw.size() * sizeof(int32_t),
                         &bytes_read, kReadTimeoutMs) != ESP_OK) {
        return 0;
    }
    const int slots = bytes_read / sizeof(int32_t);

    std::lock_guard<std::mutex> ref_lock(ref_mutex_);
    int written = 0;
    int64_t sum_a = 0, sum_b = 0;
    int level_frames = 0;
    // v47: emit only [mic A, playback ref] per frame -> AFE input "MR".
    // The I2S bus is still read as stereo (both slots arrive), but mic B is
    // dropped from the AFE input; we keep its RMS in the log for reference.
    for (int i = 0; i + 1 < slots && written + input_channels_ <= samples; i += 2) {
        // v50: 4x headroom. UDP capture showed 8.2% of mic samples clip at
        // full scale while the speaker is active (vs 0.4% when idle).
        // Clipped echo is non-linear distortion that AEC cannot cancel -
        // this is the real cause of self-interruption. AFE AGC restores
        // the level for near-mic speech.
        const int32_t a = raw[i] >> 14;      // mic A, left slot (L/R -> GND)
        const int32_t b = raw[i + 1] >> 14;  // mic B, right slot (L/R -> VDD) - diag only
        dest[written++] = (a > INT16_MAX) ? INT16_MAX : (a < -INT16_MAX) ? -INT16_MAX : (int16_t)a;
        dest[written++] = (ref_read_pos_ < ref_write_pos_) ? ref_buffer_[ref_read_pos_++] : 0;
        sum_a += (int64_t)a * a;
        sum_b += (int64_t)b * b;
        ++level_frames;
    }
    if (ref_read_pos_ == ref_write_pos_) {
        ref_read_pos_ = ref_write_pos_ = 0;
    }

    // Diagnostics: log mic levels every ~2s so we can confirm both mics work
    // and see whether AEC has a live reference during playback.
    if (level_frames > 0 && ++log_frame_count_ >= 200) {
        log_frame_count_ = 0;
        const int rms_a = (int)sqrt((double)sum_a / level_frames);
        const int rms_b = (int)sqrt((double)sum_b / level_frames);
        ESP_LOGI(TAG, "micA rms=%d micB rms=%d ref_pending=%u", rms_a, rms_b,
                 (unsigned)(ref_write_pos_ - ref_read_pos_));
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
        // v48: the AEC reference must be the POST-VOLUME signal actually sent
        // to the speaker. This board applies volume in software (default 70
        // => x0.49); official box-lite stores raw data only because its volume
        // is set in hardware on the ES8156 codec. v47 stored raw full-scale
        // data, making the ref ~2x the real echo so the AEC could not cancel
        // it (self-interruption, worst on short utterances before convergence).
        const int32_t ref = value >> 16;
        ref_data[i] = (ref > INT16_MAX) ? INT16_MAX : (ref < -INT16_MAX) ? -INT16_MAX : (int16_t)ref;
    }

    size_t bytes_written = 0;
    ESP_ERROR_CHECK(i2s_channel_write(tx_handle_, buffer.data(), samples * sizeof(int32_t),
                                      &bytes_written, portMAX_DELAY));

    {
        std::lock_guard<std::mutex> ref_lock(ref_mutex_);
        // v48: input and output are both 24 kHz -> reference is 1:1 with the
        // mic, no decimation. AudioService resamples mic+ref together to the
        // 16 kHz the AFE requires.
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
