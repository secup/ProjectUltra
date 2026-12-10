#pragma once

#include <cstdlib>
#include <SDL.h>
#include <vector>
#include <queue>
#include <mutex>
#include <atomic>
#include <string>
#include <functional>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#ifdef ERROR
#undef ERROR
#endif
#endif

namespace ultra {
namespace gui {

#ifdef _WIN32
class AudioEngineMutex {
public:
    AudioEngineMutex() noexcept = default;
    AudioEngineMutex(const AudioEngineMutex&) = delete;
    AudioEngineMutex& operator=(const AudioEngineMutex&) = delete;

    void lock() noexcept { AcquireSRWLockExclusive(&lock_); }
    void unlock() noexcept { ReleaseSRWLockExclusive(&lock_); }

private:
    SRWLOCK lock_ = SRWLOCK_INIT;
};
#else
using AudioEngineMutex = std::mutex;
#endif

// Audio engine for real-time audio I/O using SDL2
class AudioEngine {
public:
    enum class InputCaptureMode {
        Auto,
        Callback,
        Queue
    };

    AudioEngine();
    ~AudioEngine();

    // Initialize SDL audio subsystem
    bool initialize();
    void shutdown();
    bool isInitialized() const { return initialized_; }

    // Device enumeration
    std::vector<std::string> getOutputDevices();
    std::vector<std::string> getInputDevices();

    // Open/close devices
    bool openOutput(const std::string& device = "");  // Empty = default
    bool openInput(const std::string& device = "");
    void closeOutput();
    void closeInput();
    bool hasOutputDevice() const { return output_device_ != 0; }

    // SDL's live endpoint count for one direction (hotplug-maintained, no device I/O).
    // -1 when the audio subsystem is not initialized or the backend cannot tell.
    int liveDeviceCount(bool capture) const;
    // True when the last openInput() failed because the OS has no recording endpoint at all
    // (nothing to retry until one is connected), as opposed to a device that failed to open.
    bool lastInputOpenNoEndpoint() const { return last_input_open_no_endpoint_; }

    // TX: Queue samples to play
    void queueTxSamples(const std::vector<float>& samples);
    void clearTxQueue();
    bool isTxQueueEmpty() const;
    size_t getTxQueueSize() const;
    // A transmission ends when its last sample is on the air, not when the queue empties
    // (INV-TX-AIR-END-001): the device plays a callback's buffer one buffer after the callback
    // hands it out, so the last sample handed out airs at callback + (buffer + its position) /
    // rate. Measured on CoreAudio through a loopback (tools/measure_tx_playout): the device adds
    // 15-26 ms beyond that, which the PTT tail covers. Until 2026-12-10 both frontends ended the
    // transmission at the queue's end (BUG-PTT-RELEASE-BEFORE-AIR-END).
    bool isTxPlayedOut() const;
    bool isTxPlayedOut(int64_t now_ns) const;  // steady_clock nanoseconds
    int64_t txAirEndNs() const;                 // 0 before any transmission
    // The output callback's body on the given steady_clock time (outputCallback passes now; tests
    // drive it with their own clock): `samples` samples of the queue, silence after it.
    void renderOutput(float* output, int samples, int64_t now_ns);

    // RX: Get captured samples (for real input mode)
    std::vector<float> getRxSamples(size_t max_samples);
    size_t getRxBufferSize() const;

    // Input capture backend selection (for Linux USB edge cases)
    void setInputCaptureMode(InputCaptureMode mode) { input_capture_mode_ = mode; }
    bool isInputQueueMode() const {
        std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);
        return input_queue_mode_;
    }

    // Playback control
    void startPlayback();
    void stopPlayback();

    // Capture control
    void startCapture();
    void stopCapture();
    void pauseInput();
    void drainInput();
    void resumeInput();
    bool isCapturing() const { return capturing_; }
    void clearRxBuffer();  // Clear captured audio buffer
    // Half duplex: while the transmitter is keyed the captured audio is delivered as zeros, sample
    // for sample, and for receiveRecoveryMs() after the release. Capture keeps running, so the
    // receiver's timeline keeps the device clock (every fed-sample timing counts real time) and
    // nothing this station transmits reaches it - the received audio of a keyed transceiver, and
    // what the simulator's half-duplex blanking feeds (BUG-GUI-RADIO-TX-CAPTURE-GAP: until
    // 2026-12-10 the GUI stopped capture while keyed). ultra_tnc blanks with the same hold.
    void setRxKeyed(bool keyed);
    bool rxKeyed() const { return rx_keyed_.load(std::memory_order_acquire); }
    // After the transmitter releases, the received audio is still ours for the receiver's T/R
    // recovery (kRxRecoveryMs, the figure OTASim's half-duplex model uses; real rigs 5-30 ms) plus
    // the capture path's buffering (one device buffer): samples recorded while keyed are read up to
    // that much later.
    static constexpr int kRxRecoveryMs = 20;
    int receiveRecoveryMs() const;
    SDL_AudioStatus getInputStatus() const;
    Uint32 getQueuedInputBytes() const;

    // Audio parameters
    // Override the SDL2 period size (samples per callback). Must be called
    // before openInput/openOutput. Larger = more jitter cushion, more latency.
    void setBufferSize(int n) { if (n >= 64 && n <= 16384) buffer_size_ = n; }
    int getBufferSize() const { return buffer_size_; }

    // Audio level metering
    float getInputLevel() const { return input_level_; }

    // Callback for when RX has data ready
    using RxCallback = std::function<void(const std::vector<float>&)>;
    void setRxCallback(RxCallback callback);

private:
    // SDL audio callbacks
    static void outputCallback(void* userdata, Uint8* stream, int len);
    static void inputCallback(void* userdata, Uint8* stream, int len);

    void appendCapturedSamples(const float* input, size_t samples);

    SDL_AudioDeviceID output_device_ = 0;
    // The input device and its mode: opened / closed / recovered on the render thread (the GUI's audio
    // reset and input recovery; ultra_tnc's start / stop), paused / drained / resumed by the station's
    // quiesce hook on a protocol thread at a session's end. Recursive (openInput closes first). SDL's
    // capture callback never takes it, so holding it across SDL_CloseAudioDevice (which waits for that
    // callback) cannot deadlock (BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD).
    mutable std::recursive_mutex input_device_mutex_;
    SDL_AudioDeviceID input_device_ = 0;
    bool input_queue_mode_ = false;
    bool last_input_open_no_endpoint_ = false;
    InputCaptureMode input_capture_mode_ = InputCaptureMode::Auto;

    // TX buffer (samples waiting to be played)
    std::queue<float> tx_queue_;
    mutable AudioEngineMutex tx_mutex_;
    int64_t tx_air_end_ns_ = 0;  // under tx_mutex_: the last handed-out TX sample's air time

    // RX buffer (captured samples)
    std::vector<float> rx_buffer_;
    mutable AudioEngineMutex rx_mutex_;

    // State
    std::atomic<bool> capturing_{false};
    std::atomic<bool> resume_capture_after_pause_{false};
    std::atomic<bool> rx_keyed_{false};  // setRxKeyed: captured audio delivered as zeros
    std::atomic<int64_t> rx_keyed_hold_until_ns_{0};  // steady_clock: zeros after the release
    bool initialized_ = false;
    bool owns_audio_subsystem_ = false;

    // Audio parameters
    int sample_rate_ = 48000;
    // Period size requested from SDL2 (samples per callback). SDL2 uses a
    // 2-period buffer internally, so total ALSA buffer = 2 × buffer_size_.
    // 8192 → 170 ms period → 340 ms total: comfortable cushion even on
    // USB-1.1 audio dongles and Linux scheduler jitter. Smaller buffers
    // (1024-4096) work on macOS/CoreAudio but were causing XRUNs on the Pi 5 +
    // C-Media USB-1.1 dongle test rig (avail_max running at 96% of buffer
    // capacity → drops on any jitter).
    //
    // The latency cost is NOT negligible: compared against one frame's duration it
    // looks small, but on a HALF-DUPLEX link this buffer is crossed FOUR times per turnaround (sender TX
    // out → receiver RX in → receiver ACK out → sender RX in), and turnaround is
    // 16-19% of wall clock. Rig decomposition on the sender's own clock put the gap
    // from burst-end to ACK-heard at 1.79-1.91 s, of which only ~760 ms is named
    // (lead-in/tail 200 + decode 2 + ACK lead-in 150 + ACK tone 408). The unnamed
    // ~1.1 s matches 4 × 170 ms plus SDL double-buffering. The receiver itself is
    // NOT slow: "Burst group complete" → "TX ToneBurstAck" measures 2 ms.
    //
    // It also explains why the gap LOOKS variable on the waterfall — sometimes the
    // ACK butts against the OFDM, sometimes ~2 s follows it: the delay depends on
    // where each event lands within the callback period.
    //
    // ULTRA_AUDIO_BUFFER overrides it (samples, clamped 64..16384). Default 8192 —
    // the Pi 5 XRUN finding above is real hardware evidence; a smaller buffer is
    // opt-in. macOS/CoreAudio is the safe end to test.
    int buffer_size_ = [] {
        if (const char* e = std::getenv("ULTRA_AUDIO_BUFFER"); e && *e) {
            const int n = std::atoi(e);
            if (n >= 64 && n <= 16384) return n;
        }
        return 8192;
    }();

    // Buffer limits (prevent unbounded growth if main loop stalls)
    static constexpr size_t MAX_RX_BUFFER_SAMPLES = 96000;  // 2 seconds at 48kHz

    // RX callback
    RxCallback rx_callback_;
    mutable AudioEngineMutex rx_callback_mutex_;

    // Audio level metering (RMS, 0.0-1.0)
    std::atomic<float> input_level_{0.0f};

    float input_dc_x_prev_ = 0.0f;
    float input_dc_y_prev_ = 0.0f;
};

} // namespace gui
} // namespace ultra
