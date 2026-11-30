#ifndef COUNTDOWN_TIMER_H_
#define COUNTDOWN_TIMER_H_

#include <esp_timer.h>

#include <cstdint>

// Device-side countdown timer.
//
// Flow:
//   wake word -> "start a 5 minute timer" -> self.timer.start tool
//   -> screen shows a dedicated countdown label (independent from chat/system
//      messages, so it survives conversations and power-save mode)
//   -> at 0: abort the current conversation, enter notifying, beep for ~10s,
//      then return to idle (screen stays on throughout; no sleep handling).
//
// All mutable state is touched only on the main task. esp_timer callbacks just
// marshal work onto the main loop via Application::Schedule().
class CountdownTimer {
public:
    static CountdownTimer& GetInstance() {
        static CountdownTimer instance;
        return instance;
    }

    CountdownTimer(const CountdownTimer&) = delete;
    CountdownTimer& operator=(const CountdownTimer&) = delete;

    // Register self.timer.start / self.timer.cancel. Call once at startup.
    void Initialize();

    // Main-task entry points.
    void Start(int seconds);
    void Cancel();                 // full cancel from the tool
    void CancelRingingIfActive();  // user interaction during the alarm

private:
    enum class Phase { kIdle, kRunning, kRinging };

    CountdownTimer();
    ~CountdownTimer();

    static void TickCallback(void* arg);
    static void RingCallback(void* arg);

    void DoTick();
    void DoRing();
    void EnterRinging();
    void FinishRinging();
    void UpdateLabel();
    void PlayBeep();  // synthesize a short "di-di" beep as PCM (no asset file)
    void StopTimers();

    esp_timer_handle_t tick_timer_ = nullptr;
    esp_timer_handle_t ring_timer_ = nullptr;

    Phase phase_ = Phase::kIdle;
    int remaining_seconds_ = 0;
    int ring_count_ = 0;
};

#endif  // COUNTDOWN_TIMER_H_
