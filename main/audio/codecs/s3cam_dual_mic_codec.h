#ifndef _S3CAM_DUAL_MIC_CODEC_H
#define _S3CAM_DUAL_MIC_CODEC_H

#include "audio_codec.h"

#include <driver/gpio.h>

#include <cstddef>
#include <mutex>
#include <vector>

// Two INMP441-class I2S mics share ONE I2S bus:
//   mic A: L/R -> GND (left slot)
//   mic B: L/R -> VDD (right slot)
//   SCK/WS/SD are wired in parallel to the existing mic pins.
// I2S1 is RX-only (stereo). I2S0 stays TX-only for the speaker.
// v47: only mic A (left) is fed, plus a software copy of the playback stream
// as channel 2 -> the AFE sees "MR" and uses the proven single-mic AEC path.
// The "MMR" dual-mic beamforming (v43-v45) is suspected of reinforcing the
// speaker echo (self-interruption), so mic B is dropped from the AFE input
// while remaining wired and measured in diagnostics for future use.
// Input and output both run at 24 kHz: the reference stays 1:1 with the mic,
// no decimation, and AudioService resamples both channels to 16 kHz for the
// AFE. The reference is the POST-VOLUME playback signal (v48): volume is
// applied in software on this board, unlike box-lite's hardware codec volume.
class S3CamDualMicCodec : public AudioCodec {
public:
    S3CamDualMicCodec(int input_sample_rate, int output_sample_rate,
                      gpio_num_t mic_sck, gpio_num_t mic_ws, gpio_num_t mic_din,
                      gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout);
    virtual ~S3CamDualMicCodec();

    virtual void EnableInput(bool enable) override;
    virtual void EnableOutput(bool enable) override;

protected:
    virtual int Read(int16_t* dest, int samples) override;
    virtual int Write(const int16_t* data, int samples) override;

private:
    std::mutex data_if_mutex_;
    std::mutex ref_mutex_;
    std::vector<int16_t> ref_buffer_;
    size_t ref_read_pos_ = 0;
    size_t ref_write_pos_ = 0;
    uint32_t log_frame_count_ = 0;
};

#endif
