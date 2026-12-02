#ifndef _S3CAM_DUAL_MIC_CODEC_H
#define _S3CAM_DUAL_MIC_CODEC_H

#include "audio_codec.h"

#include <driver/gpio.h>

#include <cstddef>
#include <mutex>
#include <vector>

// I2S0: speaker TX + mic B RX (duplex, shared BCLK/WS)
// I2S1: mic A RX
// Output frame layout fed to AFE: [micA, micB, playback_reference]
// AFE sees "MMR" (2 mics + 1 ref) so device-side AEC can cancel the speaker
// signal while beam-forming on the two microphones.
class S3CamDualMicCodec : public AudioCodec {
public:
    S3CamDualMicCodec(int input_sample_rate, int output_sample_rate,
                      gpio_num_t mic_a_sck, gpio_num_t mic_a_ws, gpio_num_t mic_a_din,
                      gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout,
                      gpio_num_t mic_b_din);
    virtual ~S3CamDualMicCodec();

    virtual void EnableInput(bool enable) override;
    virtual void EnableOutput(bool enable) override;

protected:
    virtual int Read(int16_t* dest, int samples) override;
    virtual int Write(const int16_t* data, int samples) override;

private:
    i2s_chan_handle_t mic_a_rx_handle_ = nullptr;

    std::mutex data_if_mutex_;
    std::mutex ref_mutex_;
    std::vector<int16_t> ref_buffer_;
    size_t ref_read_pos_ = 0;
    size_t ref_write_pos_ = 0;
};

#endif
