#include "countdown_timer.h"

#include "application.h"
#include "assets/lang_config.h"
#include "audio_service.h"
#include "board.h"
#include "display.h"
#include "mcp_server.h"

#include <esp_log.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#define TAG "CountdownTimer"

// One tick per second while counting down.
static constexpr int kTickPeriodUs = 1000000;
// Alarm beeps every 1.5s, 7 beeps total (~10.5s) then auto-exit.
static constexpr int kRingPeriodUs = 1500000;
static constexpr int kRingCount = 7;
static constexpr int kMaxSeconds = 7200;  // 2 hours
static constexpr int kMinSeconds = 1;

CountdownTimer::CountdownTimer() {
    esp_timer_create_args_t tick_args = {
        .callback = TickCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "countdown_tick",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &tick_timer_));

    esp_timer_create_args_t ring_args = {
        .callback = RingCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "countdown_ring",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&ring_args, &ring_timer_));
}

CountdownTimer::~CountdownTimer() {
    if (tick_timer_ != nullptr) {
        esp_timer_stop(tick_timer_);
        esp_timer_delete(tick_timer_);
    }
    if (ring_timer_ != nullptr) {
        esp_timer_stop(ring_timer_);
        esp_timer_delete(ring_timer_);
    }
}

void CountdownTimer::TickCallback(void* arg) {
    auto* self = static_cast<CountdownTimer*>(arg);
    // Timer callbacks run in the esp_timer task; hop onto the main loop so all
    // display / state-machine / audio operations stay on the same task.
    Application::GetInstance().Schedule([self]() { self->DoTick(); });
}

void CountdownTimer::RingCallback(void* arg) {
    auto* self = static_cast<CountdownTimer*>(arg);
    Application::GetInstance().Schedule([self]() { self->DoRing(); });
}

void CountdownTimer::Initialize() {
    auto& mcp = McpServer::GetInstance();

    mcp.AddTool(
        "self.timer.start",
        "Start a countdown timer. Use this whenever the user asks to set a timer, "
        "countdown or reminder, e.g. \"计时五分钟\" -> seconds=300, \"倒计时十秒\" -> seconds=10. "
        "The device shows the countdown on its screen, keeps chatting normally while it "
        "runs, and plays a loud alarm when time is up. Always confirm to the user that "
        "the countdown has started.",
        PropertyList({
            Property("seconds", kPropertyTypeInteger, 300, kMinSeconds, kMaxSeconds),
        }),
        [](const PropertyList& properties) -> ReturnValue {
            int seconds = properties["seconds"].value<int>();
            seconds = std::clamp(seconds, kMinSeconds, kMaxSeconds);
            Application::GetInstance().Schedule([seconds]() {
                CountdownTimer::GetInstance().Start(seconds);
            });
            return std::string("Countdown started for ") + std::to_string(seconds) + " seconds.";
        });

    mcp.AddTool(
        "self.timer.cancel",
        "Cancel the current countdown timer. Use this when the user asks to cancel or "
        "stop the timer/countdown.",
        PropertyList(), [](const PropertyList& properties) -> ReturnValue {
            Application::GetInstance().Schedule([]() {
                CountdownTimer::GetInstance().Cancel();
            });
            return std::string("Countdown cancelled.");
        });
}

void CountdownTimer::StopTimers() {
    if (tick_timer_ != nullptr) {
        esp_timer_stop(tick_timer_);
    }
    if (ring_timer_ != nullptr) {
        esp_timer_stop(ring_timer_);
    }
}

void CountdownTimer::UpdateLabel() {
    auto display = Board::GetInstance().GetDisplay();
    if (display == nullptr) {
        return;
    }
    int minutes = remaining_seconds_ / 60;
    int seconds = remaining_seconds_ % 60;
    char text[32];
    snprintf(text, sizeof(text), "倒计时 %02d:%02d", minutes, seconds);
    display->SetCountdown(text);
}

void CountdownTimer::PlayBeep() {
    auto* codec = Board::GetInstance().GetAudioCodec();
    if (codec == nullptr) {
        return;
    }
    int sample_rate = codec->output_sample_rate();
    if (sample_rate <= 0) {
        return;
    }

    // Two short "di-di" tones, 880 Hz, 90 ms each with a 60 ms gap.
    // A raised-cosine envelope avoids clicks at the tone edges.
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kToneHz = 880.0;
    static constexpr int kToneMs = 90;
    static constexpr int kGapMs = 60;
    static constexpr float kPeak = 0.28f;

    int tone_samples = sample_rate * kToneMs / 1000;
    int gap_samples = sample_rate * kGapMs / 1000;
    std::vector<int16_t> pcm;
    pcm.reserve(static_cast<size_t>(tone_samples) * 2 + gap_samples);

    for (int tone = 0; tone < 2; ++tone) {
        for (int i = 0; i < tone_samples; ++i) {
            double envelope = 0.5 * (1.0 - std::cos(2.0 * kPi * i / tone_samples));
            double value = std::sin(2.0 * kPi * kToneHz * i / sample_rate);
            pcm.push_back(static_cast<int16_t>(kPeak * envelope * value * 32767.0));
        }
        if (tone == 0) {
            pcm.insert(pcm.end(), gap_samples, 0);
        }
    }

    // EnqueuePlaybackPcm throttles to realtime; we are on the main task, so
    // keep the beep short (~0.24 s) to avoid blocking other main-loop work.
    Application::GetInstance().GetAudioService().EnqueuePlaybackPcm(std::move(pcm));
}

void CountdownTimer::Start(int seconds) {
    StopTimers();

    // If a previous alarm was ringing, leave notifying so the device is usable.
    auto& app = Application::GetInstance();
    if (phase_ == Phase::kRinging && app.GetDeviceState() == kDeviceStateNotifying) {
        app.SetDeviceState(kDeviceStateIdle);
    }

    remaining_seconds_ = std::clamp(seconds, kMinSeconds, kMaxSeconds);
    ring_count_ = 0;
    phase_ = Phase::kRunning;

    UpdateLabel();
    esp_timer_stop(tick_timer_);
    ESP_ERROR_CHECK(esp_timer_start_periodic(tick_timer_, kTickPeriodUs));
    ESP_LOGI(TAG, "countdown started: %d seconds", remaining_seconds_);
}

void CountdownTimer::Cancel() {
    StopTimers();
    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        display->SetCountdown("");
        display->SetEmotion("neutral");
    }
    auto& app = Application::GetInstance();
    if (phase_ == Phase::kRinging && app.GetDeviceState() == kDeviceStateNotifying) {
        app.SetDeviceState(kDeviceStateIdle);
    }
    phase_ = Phase::kIdle;
    remaining_seconds_ = 0;
    ring_count_ = 0;
    ESP_LOGI(TAG, "countdown cancelled");
}

void CountdownTimer::CancelRingingIfActive() {
    if (phase_ != Phase::kRinging) {
        return;
    }
    StopTimers();
    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        display->SetCountdown("");
    }
    auto& app = Application::GetInstance();
    if (app.GetDeviceState() == kDeviceStateNotifying) {
        app.SetDeviceState(kDeviceStateIdle);
    }
    phase_ = Phase::kIdle;
    remaining_seconds_ = 0;
    ring_count_ = 0;
    ESP_LOGI(TAG, "alarm cancelled by user interaction");
}

void CountdownTimer::DoTick() {
    if (phase_ != Phase::kRunning) {
        return;
    }

    remaining_seconds_--;
    if (remaining_seconds_ > 0) {
        UpdateLabel();
        return;
    }

    // Reached zero: interrupt whatever is going on and start the alarm.
    remaining_seconds_ = 0;
    EnterRinging();
}

void CountdownTimer::EnterRinging() {
    auto& app = Application::GetInstance();

    phase_ = Phase::kRinging;
    ring_count_ = 0;

    // Stop TTS / current conversation. speaking/listening cannot jump straight
    // to notifying, so go back to idle first.
    app.AbortSpeaking(kAbortReasonNone);
    if (app.GetDeviceState() != kDeviceStateIdle) {
        app.SetDeviceState(kDeviceStateIdle);
    }
    app.SetDeviceState(kDeviceStateNotifying);

    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        display->SetStatus("时间到");
        display->SetEmotion("surprised");
        display->SetCountdown("时间到！");
    }

    // Play the first beep immediately, then let the ring timer continue.
    PlayBeep();
    ring_count_ = 1;
    esp_timer_stop(ring_timer_);
    ESP_ERROR_CHECK(esp_timer_start_periodic(ring_timer_, kRingPeriodUs));
    ESP_LOGI(TAG, "countdown alarm fired");
}

void CountdownTimer::DoRing() {
    if (phase_ != Phase::kRinging) {
        return;
    }

    ring_count_++;
    PlayBeep();

    if (ring_count_ >= kRingCount) {
        FinishRinging();
    }
}

void CountdownTimer::FinishRinging() {
    StopTimers();

    auto& app = Application::GetInstance();
    if (app.GetDeviceState() == kDeviceStateNotifying) {
        app.SetDeviceState(kDeviceStateIdle);
    }

    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        // Countdown text disappears; return to the normal idle look.
        display->SetCountdown("");
        display->SetStatus(Lang::Strings::STANDBY);
        display->SetEmotion("neutral");
    }

    phase_ = Phase::kIdle;
    remaining_seconds_ = 0;
    ring_count_ = 0;
    ESP_LOGI(TAG, "countdown alarm finished");
}
