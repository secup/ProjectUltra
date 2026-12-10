#define _USE_MATH_DEFINES  // For M_PI on MSVC
#include <chrono>
#include <cmath>
#include "audio_engine.hpp"
#include "audio_device_policy.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "ultra/logging.hpp"
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <cstdio>

namespace ultra {
namespace gui {

AudioEngine::AudioEngine() {
    // ULTRA_AUDIO_BUFFER overrides the per-period audio buffer (samples). The
    // device double-buffers, so total latency ≈ 2× this. Smaller = lower
    // half-duplex T/R turnaround latency (faster ACK round-trip → higher file
    // goodput) but more underrun risk on slow hosts. Default 8192 (~170 ms @
    // 48 kHz). Read here (before initialize()/openOutput()) so it always applies.
    if (const char* env = std::getenv("ULTRA_AUDIO_BUFFER")) {
        const int n = std::atoi(env);
        if (n >= 64 && n <= 16384) {
            setBufferSize(n);
            LOG_INFO("AUDIO", "AudioEngine: ULTRA_AUDIO_BUFFER=%d (requested period)", n);
        } else {
            LOG_WARN("AUDIO", "AudioEngine: ignoring ULTRA_AUDIO_BUFFER=%s (out of [64,16384])", env);
        }
    }
}

AudioEngine::~AudioEngine() {
    shutdown();
}

bool AudioEngine::initialize() {
    if (initialized_) return true;


    if (SDL_WasInit(SDL_INIT_AUDIO) & SDL_INIT_AUDIO) {
        initialized_ = true;
        owns_audio_subsystem_ = false;
        return true;
    }

    if (SDL_InitSubSystem(SDL_INIT_AUDIO) < 0) {
        return false;
    }

    initialized_ = true;
    owns_audio_subsystem_ = true;
    return true;
}

void AudioEngine::shutdown() {
    closeOutput();
    closeInput();

    if (initialized_ && owns_audio_subsystem_) {
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
    initialized_ = false;
    owns_audio_subsystem_ = false;
}

std::vector<std::string> AudioEngine::getOutputDevices() {
    std::vector<std::string> devices;
    devices.push_back("Default");

    int count = SDL_GetNumAudioDevices(0);  // 0 = output devices
    for (int i = 0; i < count; ++i) {
        const char* name = SDL_GetAudioDeviceName(i, 0);
        if (name) {
            devices.push_back(name);
        }
    }
    return devices;
}

std::vector<std::string> AudioEngine::getInputDevices() {
    std::vector<std::string> devices;
    devices.push_back("Default");

    int count = SDL_GetNumAudioDevices(1);  // 1 = input devices
    for (int i = 0; i < count; ++i) {
        const char* name = SDL_GetAudioDeviceName(i, 1);
        if (name) {
            devices.push_back(name);
        }
    }
    return devices;
}

int AudioEngine::liveDeviceCount(bool capture) const {
    if (!initialized_) return -1;
    return SDL_GetNumAudioDevices(capture ? 1 : 0);
}

void AudioEngine::setRxCallback(RxCallback callback) {
    std::lock_guard<AudioEngineMutex> lock(rx_callback_mutex_);
    rx_callback_ = std::move(callback);
}

bool AudioEngine::openOutput(const std::string& device) {
    if (!initialized_) {
        if (!initialize()) return false;
    }

    closeOutput();

    // Never block on an open SDL already knows cannot succeed (audio_device_policy.hpp).
    if (gateAudioDeviceOpen(device, liveDeviceCount(false)) == AudioOpenGate::NoEndpoint) {
        LOG_ERROR("AUDIO", "AudioEngine: no playback device present; not opening OUTPUT: Default");
        return false;
    }

    SDL_AudioSpec want, have;
    SDL_zero(want);
    want.freq = sample_rate_;
    want.format = AUDIO_F32SYS;  // 32-bit float, system byte order
    want.channels = 1;           // Mono
    want.samples = buffer_size_;
    want.callback = outputCallback;
    want.userdata = this;

    const char* dev_name = (device.empty() || device == "Default") ? nullptr : device.c_str();

    output_device_ = SDL_OpenAudioDevice(dev_name, 0, &want, &have, 0);
    if (output_device_ == 0) {
        LOG_ERROR("AUDIO", "AudioEngine: Failed to open OUTPUT device: %s (error: %s)",
                  dev_name ? dev_name : "Default", SDL_GetError());
        return false;
    }

    LOG_INFO("AUDIO", "AudioEngine: Opened OUTPUT device: %s (id=%d, rate=%d, period=%d)",
             dev_name ? dev_name : "Default", output_device_, have.freq, have.samples);
    sample_rate_ = have.freq;
    return true;
}

bool AudioEngine::openInput(const std::string& device) {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    last_input_open_no_endpoint_ = false;
    if (!initialized_) {
        if (!initialize()) return false;
    }

    closeInput();

    // Never block on an open SDL already knows cannot succeed (audio_device_policy.hpp).
    if (gateAudioDeviceOpen(device, liveDeviceCount(true)) == AudioOpenGate::NoEndpoint) {
        last_input_open_no_endpoint_ = true;
        LOG_ERROR("AUDIO", "AudioEngine: no recording device present; not opening INPUT: Default");
        return false;
    }

    SDL_AudioSpec want, have;
    SDL_zero(want);
    want.freq = sample_rate_;
    want.format = AUDIO_F32SYS;
    want.channels = 1;
    want.samples = buffer_size_;
    want.callback = inputCallback;
    want.userdata = this;

    bool use_queue_capture = false;
    switch (input_capture_mode_) {
        case InputCaptureMode::Queue:
            use_queue_capture = true;
            break;
        case InputCaptureMode::Callback:
            use_queue_capture = false;
            break;
        case InputCaptureMode::Auto:
#ifdef _WIN32
            // Win10 low-end stability: prefer queued capture by default.
            use_queue_capture = true;
#else
            use_queue_capture = false;
#endif
            break;
    }

    if (use_queue_capture) {
        // Queued capture: no SDL callback thread; main thread dequeues samples.
        want.callback = nullptr;
        want.userdata = nullptr;
        input_queue_mode_ = true;
    } else {
        input_queue_mode_ = false;
    }

    const char* dev_name = (device.empty() || device == "Default") ? nullptr : device.c_str();

    input_device_ = SDL_OpenAudioDevice(dev_name, 1, &want, &have, 0);
    if (input_device_ == 0) {
        LOG_ERROR("AUDIO", "AudioEngine: Failed to open INPUT device: %s (error: %s)",
                  dev_name ? dev_name : "Default", SDL_GetError());
        return false;
    }

    LOG_INFO("AUDIO", "AudioEngine: Opened INPUT device: %s (id=%d, rate=%d, period=%d, mode=%s)",
             dev_name ? dev_name : "Default", input_device_, have.freq,
             have.samples, input_queue_mode_ ? "queue" : "callback");
    input_dc_x_prev_ = 0.0f;
    input_dc_y_prev_ = 0.0f;
    return true;
}

void AudioEngine::closeOutput() {
    if (output_device_ != 0) {
        SDL_CloseAudioDevice(output_device_);
        output_device_ = 0;
    }
}

void AudioEngine::closeInput() {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (input_device_ != 0) {
        SDL_CloseAudioDevice(input_device_);
        input_device_ = 0;
    }
    capturing_ = false;
    resume_capture_after_pause_ = false;
    input_queue_mode_ = false;
}

void AudioEngine::queueTxSamples(const std::vector<float>& samples) {
    std::lock_guard<AudioEngineMutex> lock(tx_mutex_);
    // TXLAT (ULTRA_TXLAT_DIAG): queue depth AT THE MOMENT OF SUBMISSION.
    //
    // Tests the operator's hypothesis for the variable ACK timing seen on the waterfall:
    // if residual audio is sitting in tx_queue_ when the ACK is submitted, the ACK plays
    // BEHIND it and its time-to-air varies with whatever was left over. depth_ms > 0 means
    // a flush-before-send would help; depth_ms == 0 everywhere means the variability is
    // callback phase (0..buffer_size_/48 ms) plus fixed device latency instead, and a flush
    // is a no-op. Distinguishing those two is the whole question — do not guess it.
    if (std::getenv("ULTRA_TXLAT_DIAG")) {
        const auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        LOG_MODEM(WARN, "TXLAT queue_submit us=%lld n=%zu depth_before=%zu depth_ms=%.1f",
                  static_cast<long long>(now_us), samples.size(), tx_queue_.size(),
                  tx_queue_.size() * 1000.0 / 48000.0);
    }
    for (float s : samples) {
        tx_queue_.push(s);
    }
    LOG_MODEM(DEBUG, "AudioEngine: TX queueing %zu samples", samples.size());
}

void AudioEngine::clearTxQueue() {
    std::lock_guard<AudioEngineMutex> lock(tx_mutex_);
    std::queue<float> empty;
    std::swap(tx_queue_, empty);
}

bool AudioEngine::isTxQueueEmpty() const {
    std::lock_guard<AudioEngineMutex> lock(tx_mutex_);
    return tx_queue_.empty();
}

size_t AudioEngine::getTxQueueSize() const {
    std::lock_guard<AudioEngineMutex> lock(tx_mutex_);
    return tx_queue_.size();
}

std::vector<float> AudioEngine::getRxSamples(size_t max_samples) {
    std::unique_lock<std::recursive_mutex> input_lock(input_device_mutex_);
    if (input_queue_mode_ && input_device_ != 0) {
        // Dequeue capture data in main thread (no SDL callback thread).
        Uint32 queued_bytes = SDL_GetQueuedAudioSize(input_device_);
        if (queued_bytes > 0) {
            size_t queued_samples = queued_bytes / sizeof(float);
            // Drain a bounded chunk each poll to keep latency low without UI stalls.
            size_t drain_samples = std::min(queued_samples, std::max<size_t>(max_samples * 4, max_samples));
            if (drain_samples > 0) {
                std::vector<float> raw(drain_samples, 0.0f);
                Uint32 got_bytes = SDL_DequeueAudio(input_device_, raw.data(),
                                                    static_cast<Uint32>(drain_samples * sizeof(float)));
                size_t got_samples = got_bytes / sizeof(float);
                if (got_samples > 0) {
                    appendCapturedSamples(raw.data(), got_samples);
                }
            }
        }
    }

    input_lock.unlock();
    std::lock_guard<AudioEngineMutex> lock(rx_mutex_);

    size_t count = std::min(max_samples, rx_buffer_.size());
    std::vector<float> samples(rx_buffer_.begin(), rx_buffer_.begin() + count);
    rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + count);

    return samples;
}

size_t AudioEngine::getRxBufferSize() const {
    std::lock_guard<AudioEngineMutex> lock(rx_mutex_);
    return rx_buffer_.size();
}

void AudioEngine::startPlayback() {
    if (output_device_ != 0) {
        SDL_PauseAudioDevice(output_device_, 0);  // 0 = unpause
    }
}

void AudioEngine::stopPlayback() {
    if (output_device_ != 0) {
        SDL_PauseAudioDevice(output_device_, 1);  // 1 = pause
    }
}

void AudioEngine::startCapture() {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (input_device_ != 0) {
        SDL_PauseAudioDevice(input_device_, 0);
        capturing_ = true;
        resume_capture_after_pause_ = false;
    }
}

void AudioEngine::stopCapture() {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (input_device_ != 0) {
        SDL_PauseAudioDevice(input_device_, 1);
        capturing_ = false;
        resume_capture_after_pause_ = false;
    }
}

void AudioEngine::pauseInput() {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (input_device_ == 0) {
        resume_capture_after_pause_ = false;
        return;
    }

    const bool was_capturing = capturing_.exchange(false);
    resume_capture_after_pause_ = was_capturing;
    SDL_PauseAudioDevice(input_device_, 1);
}

void AudioEngine::drainInput() {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (input_device_ != 0 && input_queue_mode_) {
        SDL_ClearQueuedAudio(input_device_);
    }
    clearRxBuffer();
}

void AudioEngine::resumeInput() {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (input_device_ == 0) {
        resume_capture_after_pause_ = false;
        return;
    }

    if (resume_capture_after_pause_.exchange(false)) {
        SDL_PauseAudioDevice(input_device_, 0);
        capturing_ = true;
    }
}

void AudioEngine::clearRxBuffer() {
    std::lock_guard<AudioEngineMutex> lock(rx_mutex_);
    rx_buffer_.clear();
}

SDL_AudioStatus AudioEngine::getInputStatus() const {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (input_device_ == 0) {
        return SDL_AUDIO_STOPPED;
    }
    return SDL_GetAudioDeviceStatus(input_device_);
}

Uint32 AudioEngine::getQueuedInputBytes() const {
    std::lock_guard<std::recursive_mutex> input_lock(input_device_mutex_);  // BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD
    if (!input_queue_mode_ || input_device_ == 0) {
        return 0;
    }
    return SDL_GetQueuedAudioSize(input_device_);
}

namespace {
int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
}  // namespace

bool AudioEngine::isTxPlayedOut() const { return isTxPlayedOut(steadyNowNs()); }

bool AudioEngine::isTxPlayedOut(int64_t now_ns) const {
    std::lock_guard<AudioEngineMutex> lock(tx_mutex_);
    return tx_queue_.empty() && now_ns >= tx_air_end_ns_;
}

int64_t AudioEngine::txAirEndNs() const {
    std::lock_guard<AudioEngineMutex> lock(tx_mutex_);
    return tx_air_end_ns_;
}

void AudioEngine::outputCallback(void* userdata, Uint8* stream, int len) {
    AudioEngine* engine = static_cast<AudioEngine*>(userdata);
    engine->renderOutput(reinterpret_cast<float*>(stream), len / static_cast<int>(sizeof(float)),
                         steadyNowNs());
}

void AudioEngine::renderOutput(float* output, int samples, int64_t now_ns) {
    std::lock_guard<AudioEngineMutex> lock(tx_mutex_);

    // TXLAT: the empty->playing transition is when audio ACTUALLY starts leaving for the
    // DAC. queue_submit -> first_out is the queue+phase latency the operator is asking about.
    static bool txlat_was_playing = false;
    if (!tx_queue_.empty() && !txlat_was_playing && std::getenv("ULTRA_TXLAT_DIAG")) {
        const auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        LOG_MODEM(WARN, "TXLAT first_out us=%lld queued=%zu",
                  static_cast<long long>(now_us), tx_queue_.size());
    }
    txlat_was_playing = !tx_queue_.empty();

    int handed_out = 0;
    for (int i = 0; i < samples; ++i) {
        float out = 0.0f;
        if (!tx_queue_.empty()) {
            out = tx_queue_.front();  // TX drive is embedded per burst: unity output
            tx_queue_.pop();
            handed_out = i + 1;
        } else {
            out = 0.0f;  // Silence when no data
        }
        output[i] = std::clamp(out, -1.0f, 1.0f);
    }
    // The queue is always handed out from the buffer's start, so the last TX sample is sample
    // handed_out - 1; it airs after the buffer ahead of this one has played (INV-TX-AIR-END-001).
    if (handed_out > 0) {
        tx_air_end_ns_ = now_ns + static_cast<int64_t>(samples + handed_out) * 1'000'000'000LL /
                                      static_cast<int64_t>(sample_rate_);
    }
}

void AudioEngine::inputCallback(void* userdata, Uint8* stream, int len) {
    AudioEngine* engine = static_cast<AudioEngine*>(userdata);

    const float* input = reinterpret_cast<const float*>(stream);
    int samples = len / sizeof(float);

    engine->appendCapturedSamples(input, static_cast<size_t>(samples));

    std::vector<float> captured;
    {
        std::lock_guard<AudioEngineMutex> lock(engine->rx_mutex_);
        size_t count = std::min<size_t>(samples, engine->rx_buffer_.size());
        if (count > 0) {
            captured.assign(engine->rx_buffer_.end() - count, engine->rx_buffer_.end());
        }
    }

    // Notify via callback (zeros while keyed, as everything captured then)
    AudioEngine::RxCallback rx_cb;
    {
        std::lock_guard<AudioEngineMutex> cb_lock(engine->rx_callback_mutex_);
        rx_cb = engine->rx_callback_;
    }
    if (rx_cb) {
        rx_cb(captured);
    }
}

void AudioEngine::setRxKeyed(bool keyed) {
    if (keyed) {
        rx_keyed_.store(true, std::memory_order_release);
        return;
    }
    if (!rx_keyed_.load(std::memory_order_acquire)) return;
    const auto hold_until = std::chrono::steady_clock::now() +
                            std::chrono::milliseconds(receiveRecoveryMs());
    rx_keyed_hold_until_ns_.store(
        std::chrono::duration_cast<std::chrono::nanoseconds>(hold_until.time_since_epoch()).count(),
        std::memory_order_release);
    rx_keyed_.store(false, std::memory_order_release);
}

int AudioEngine::receiveRecoveryMs() const {
    const double capture_ms = 1000.0 * static_cast<double>(buffer_size_) / static_cast<double>(sample_rate_);
    return kRxRecoveryMs + static_cast<int>(std::ceil(capture_ms));
}

void AudioEngine::appendCapturedSamples(const float* input, size_t samples) {
    if (!input || samples == 0) {
        return;
    }

    // DC blocking filter.
    constexpr float DC_ALPHA = 0.995f;

    std::vector<float> captured(samples);
    for (size_t i = 0; i < samples; ++i) {
        float x = input[i];
        float y = x - input_dc_x_prev_ + DC_ALPHA * input_dc_y_prev_;
        input_dc_x_prev_ = x;
        input_dc_y_prev_ = y;
        captured[i] = y;
    }
    // Keyed (and the receiver's recovery after the release): zeros at the device clock
    // (setRxKeyed). The DC filter keeps tracking the input, so the release brings no step.
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (rx_keyed_.load(std::memory_order_acquire) ||
        now_ns < rx_keyed_hold_until_ns_.load(std::memory_order_acquire)) {
        std::fill(captured.begin(), captured.end(), 0.0f);
    }

    float sum_sq = 0.0f;
    for (float s : captured) {
        sum_sq += s * s;
    }
    float rms = std::sqrt(sum_sq / static_cast<float>(samples));
    input_level_ = rms;
    ultra::diagnostics::DiagnosticsRecorder::instance().recordRx(
        SampleSpan(captured.data(), captured.size()));

    std::lock_guard<AudioEngineMutex> lock(rx_mutex_);

    // Cap buffer size to prevent unbounded growth if main loop stalls.
    // When this fires we silently drop OLD samples — log it so we know
    // when the consumer is starving and which frames were lost. Without
    // this log, audio drops are invisible above the modem layer.
    if (rx_buffer_.size() + captured.size() > MAX_RX_BUFFER_SAMPLES) {
        size_t to_remove = rx_buffer_.size() + captured.size() - MAX_RX_BUFFER_SAMPLES;
        // Throttle the log so a sustained stall doesn't spam the log.
        // We log every 1 second of dropped audio (48000 samples).
        static thread_local size_t s_dropped_since_log = 0;
        static thread_local int s_drop_event_count = 0;
        s_dropped_since_log += to_remove;
        if (s_dropped_since_log >= 48000) {
            s_drop_event_count++;
            LOG_MODEM(WARN,
                "AudioEngine: RX buffer overrun — dropped %.1fs of audio "
                "(%zu samples this batch, event #%d). Consumer can't keep up.",
                static_cast<double>(s_dropped_since_log) / 48000.0,
                to_remove, s_drop_event_count);
            char fields[160];
            std::snprintf(fields, sizeof(fields),
                          "{\"dropped_samples\":%zu,\"event_count\":%d}",
                          s_dropped_since_log, s_drop_event_count);
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "audio", "audio.overrun", fields);
            s_dropped_since_log = 0;
        }
        if (to_remove >= rx_buffer_.size()) {
            rx_buffer_.clear();
        } else {
            rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + to_remove);
        }
    }
    rx_buffer_.insert(rx_buffer_.end(), captured.begin(), captured.end());
}

} // namespace gui
} // namespace ultra
