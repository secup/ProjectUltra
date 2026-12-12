// ModemEngine RX - Thread Management and Audio Input
// Decode logic is in modem_rx_decode.cpp

#include "modem_engine.hpp"
#include "modem_rx_constants.hpp"
#include "ultra/logging.hpp"
#include <cstdlib>
#include <fstream>

namespace ultra {
namespace gui {

using namespace rx_constants;

// ============================================================================
// RX/DECODE THREAD
// ============================================================================

void ModemEngine::setSynchronousMode(bool enabled) {
    if (synchronous_mode_ == enabled) return;

    synchronous_mode_ = enabled;

    if (enabled) {
        // Stop decode threads — caller will drive processRxBuffer() directly
        stopRxIdleThread();
        stopRxListenerThread();
        stopRxDecodeThread();
        // What they captured is delivered, then outcomes are delivered inline (INV-RX-THREAD-001).
        stopRxDispatchThread(/*drain=*/true);
        LOG_MODEM(INFO, "[%s] Synchronous RX mode enabled (no decode thread)", log_prefix_.c_str());
    } else {
        // Restart decode threads for async operation
        startRxDecodeThread();
        startRxListenerThread();
        startRxIdleThread();
        LOG_MODEM(INFO, "[%s] Asynchronous RX mode enabled (decode thread)", log_prefix_.c_str());
    }
}

void ModemEngine::drainDecodedFrames(StreamingDecoder* decoder) {
    // Frame delivery happens via callback (set when the decoder was wired); this queue is for
    // stats. A listener's failures are not this session's evidence (dual-listen design).
    const bool primary = streaming_decoder_.isPrimary(decoder);
    while (decoder->hasFrame()) {
        auto result = decoder->getFrame();
        if (result.success) {
            updateStats([&](LoopbackStats& s) {
                s.frames_received++;
                copyDecodeSnrMetrics(s, result);
                s.synced = true;
            });
        } else if (primary && result.codewords_failed > 0) {
            updateStats([](LoopbackStats& s) { s.frames_failed++; });
        }
    }
}

void ModemEngine::processRxBuffer() {
    if (!streaming_decoder_) return;

    // Same as one iteration of rxDecodeLoop — process + deliver frames (both decoders while
    // dual-listen runs; each slot is an object, whichever role it has)
    for (int slot = 0; slot < 2; ++slot) {
        StreamingDecoder* decoder = streaming_decoder_.slot(slot);
        if (decoder == nullptr ||
            (!streaming_decoder_.isPrimary(decoder) && !streaming_decoder_.listenerActive())) {
            continue;
        }
        decoder->processBuffer();
        drainDecodedFrames(decoder);
    }
    // The idle receiver beside the session, while it runs (close grace, half-open 500 Hz responder).
    if (idleReceiverActive()) {
        processIdleReceiver();
    }
}

// ============================================================================
// THE RECEIVER'S DISPATCHER (INV-RX-THREAD-001, Layer 5 slice 5b)
// ============================================================================
// One thread delivers every outcome the decode threads capture, in the order they were posted: the
// protocol's reaction to the receiver runs on it, never on a decode thread (which kept decoding
// while the protocol rendered a reply under its mutex, or stalled behind it).

void ModemEngine::postRx(PendingRx&& item) {
    if (rx_shutdown_.load()) return;  // the engine is being destroyed
    {
        std::lock_guard<std::mutex> lock(rx_dispatch_mutex_);
        if (rx_dispatch_running_) {
            rx_dispatch_queue_.push_back(std::move(item));
            rx_dispatch_cv_.notify_one();
            return;
        }
    }
    // No dispatcher (synchronous mode, or no decode thread yet): delivered here, as the caller of
    // processRxBuffer would see it.
    dispatchRx(item);
}

void ModemEngine::startRxDispatchThread() {
    std::lock_guard<std::mutex> lock(rx_dispatch_mutex_);
    if (rx_dispatch_running_ || rx_shutdown_) return;
    rx_dispatch_running_ = true;
    rx_dispatch_stop_ = false;
    rx_dispatch_thread_ = std::thread(&ModemEngine::rxDispatchLoop, this);
    rx_dispatch_thread_id_ = rx_dispatch_thread_.get_id();
}

void ModemEngine::stopRxDispatchThread(bool drain) {
    {
        std::lock_guard<std::mutex> lock(rx_dispatch_mutex_);
        if (!rx_dispatch_running_) return;
        if (std::this_thread::get_id() == rx_dispatch_thread_id_) {
            // A delivery cannot stop its own thread (it would join itself).
            LOG_MODEM(ERROR, "[%s] RX dispatcher: stop requested from its own thread - ignored",
                      log_prefix_.c_str());
            return;
        }
        rx_dispatch_stop_ = true;
        if (!drain) rx_dispatch_queue_.clear();
        rx_dispatch_cv_.notify_all();
    }
    if (rx_dispatch_thread_.joinable()) rx_dispatch_thread_.join();
    std::lock_guard<std::mutex> lock(rx_dispatch_mutex_);
    rx_dispatch_running_ = false;
    rx_dispatch_thread_id_ = std::thread::id{};
    rx_dispatch_queue_.clear();
}

void ModemEngine::rxDispatchLoop() {
    for (;;) {
        PendingRx item;
        {
            std::unique_lock<std::mutex> lock(rx_dispatch_mutex_);
            rx_dispatch_cv_.wait(lock, [this] { return rx_dispatch_stop_ || !rx_dispatch_queue_.empty(); });
            if (rx_dispatch_queue_.empty()) return;  // stop requested, nothing left to deliver
            item = std::move(rx_dispatch_queue_.front());
            rx_dispatch_queue_.pop_front();
        }
        dispatchRx(item);
    }
}

void ModemEngine::startRxDecodeThread() {
    if (rx_decode_running_ || synchronous_mode_ || rx_shutdown_) return;

    startRxDispatchThread();  // before the first outcome can be captured
    rx_decode_running_ = true;
    rx_decode_thread_ = std::thread(&ModemEngine::rxDecodeLoop, this);
    LOG_MODEM(INFO, "[%s] RX decode thread started", log_prefix_.c_str());
}

void ModemEngine::stopRxDecodeThread() {
    if (!rx_decode_running_) return;

    rx_decode_running_ = false;

    // Signal the slot-0 StreamingDecoder (this thread's object) to wake up and exit
    StreamingDecoder* decoder = streaming_decoder_.slot(0);
    if (decoder) {
        decoder->stop();
    }

    if (rx_decode_thread_.joinable()) {
        rx_decode_thread_.join();
    }

    // Clear shutdown flag so decoder can be reused:
    // - In synchronous mode via processRxBuffer()
    // - Or via a new decode thread (startRxDecodeThread)
    if (decoder) {
        decoder->clearShutdown();
    }

    LOG_MODEM(INFO, "[%s] RX decode thread stopped", log_prefix_.c_str());
}

void ModemEngine::rxDecodeLoop() {
    // The slot-0 decoder object: the primary unless dual-listen flipped the roles.
    rxDecodeLoopFor(streaming_decoder_.slot(0), rx_decode_running_);
}

void ModemEngine::rxDecodeLoopFor(StreamingDecoder* decoder, std::atomic<bool>& running) {
    LOG_MODEM(INFO, "[%s] RX decode loop starting", log_prefix_.c_str());

    while (running) {
        // ====================================================================
        // StreamingDecoder handles BOTH connected and disconnected modes:
        // - Circular buffer with sliding window chirp detection
        // - Correct IWaveform call sequence (fixes BUG-002)
        // - Frame delivery via callbacks (set when the decoder was wired)
        // This loop drives one decoder object; dual-listen runs a second loop on the other slot.
        // ====================================================================

        if (decoder == nullptr) {
            // Fallback: no decoder available, just sleep
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        // Drive the decode process (blocks until data available or timeout)
        decoder->processBuffer();
        drainDecodedFrames(decoder);
    }

    LOG_MODEM(INFO, "[%s] RX decode loop exiting", log_prefix_.c_str());
}

void ModemEngine::stopRxListenerThread() {
    if (!rx_listener_running_) {
        return;
    }
    rx_listener_running_ = false;
    StreamingDecoder* decoder = streaming_decoder_.slot(1);
    if (decoder) {
        decoder->stop();
    }
    if (rx_listener_thread_.joinable()) {
        rx_listener_thread_.join();
    }
    if (decoder) {
        decoder->clearShutdown();
    }
}

// ============================================================================
// AUDIO INPUT
// ============================================================================

void ModemEngine::feedAudio(const float* samples, size_t count) {
    if (count == 0 || samples == nullptr) return;
    // THE station's time (ultra/station_clock.hpp): this chunk is now heard.
    clock_.advance(count);

    // INV-RX-BLANKER-001: atmospheric / man-made bursts are cut before anything reads the audio
    // (sync, noise and SNR estimates, fading index, demodulation, carrier sense).
    static const bool blanker_env_on = [] {
        const char* e = std::getenv("ULTRA_RX_BLANKER");
        return !(e && e[0] == '0');
    }();
    if (blanker_env_on) {
        rx_blank_buf_.resize(count);
        rx_blanker_.process(samples, rx_blank_buf_.data(), count);
        samples = rx_blank_buf_.data();
        rx_blank_samples_since_log_ += count;
        if (rx_blank_samples_since_log_ >= 10 * 48000) {
            const uint64_t blanked = rx_blanker_.blankedSamples();
            if (blanked != rx_blanked_at_last_log_) {
                LOG_MODEM(INFO, "[%s] RX blanker: %llu samples blanked in the last %.0f s "
                          "(%.2f %%; threshold %.1f x envelope)",
                          log_prefix_.c_str(),
                          static_cast<unsigned long long>(blanked - rx_blanked_at_last_log_),
                          rx_blank_samples_since_log_ / 48000.0,
                          100.0 * static_cast<double>(blanked - rx_blanked_at_last_log_) /
                              static_cast<double>(rx_blank_samples_since_log_),
                          rx_blanker_.threshold());
            }
            rx_blanked_at_last_log_ = blanked;
            rx_blank_samples_since_log_ = 0;
        }
    }

    // Lazy-start async decode thread on first audio, instead of in constructor.
    if (!synchronous_mode_ && !rx_decode_running_) {
        startRxDecodeThread();
    }

    // ========================================================================
    // AUDIO ROUTING - StreamingDecoder is PRIMARY
    // ========================================================================
    // StreamingDecoder handles BOTH connected and disconnected modes:
    // - Circular buffer with bounded size (4 seconds)
    // - Sliding window chirp detection
    // - Correct IWaveform call sequence (fixes BUG-002)
    // - Thread-safe with condition variable
    // ========================================================================

    if (streaming_decoder_) {
        streaming_decoder_->feedAudio(samples, count);
    }
    // Dual-listen: the listener on the other waveform hears the same audio.
    if (StreamingDecoder* listener = streaming_decoder_.listener()) {
        listener->feedAudio(samples, count);
    }
    // The idle receiver beside the session hears it too while it runs.
    if (idleReceiverActive() && idle_rx_) {
        idle_rx_->feedAudio(samples, count);
    }

    // Carrier sense (listen-before-talk, INV-CS-SPECTRAL-001): every RX chunk, every mode.
    spectral_carrier_sense_.observe(samples, count, clock_.samples());
    cca_samples_since_log_ += count;
    if (cca_samples_since_log_ >= 48000) {  // ~1 s at 48 kHz
        cca_samples_since_log_ = 0;
        LOG_MODEM(INFO, "[%s] CCA: spectral=%s active=%d peak=%.1f thr=%.1f band=%.2f thr=%.2f",
                  log_prefix_.c_str(),
                  !spectral_carrier_sense_.ready() ? "learning"
                      : (spectral_carrier_sense_.busy(clock_.samples()) ? "busy" : "idle"),
                  spectral_carrier_sense_.active(clock_.samples()) ? 1 : 0,
                  spectral_carrier_sense_.lastPeakRatio(),
                  spectral_carrier_sense_.lastThreshold(),
                  spectral_carrier_sense_.lastBandRatio(),
                  spectral_carrier_sense_.lastBandThreshold());
    }
}

void ModemEngine::feedAudio(const std::vector<float>& samples) {
    feedAudio(samples.data(), samples.size());
}

size_t ModemEngine::injectSignalFromFile(const std::string& filepath) {
    std::ifstream file(filepath, std::ios::binary | std::ios::ate);
    if (!file) {
        LOG_MODEM(ERROR, "Failed to open signal file: %s", filepath.c_str());
        return 0;
    }

    size_t file_size = file.tellg();
    size_t num_samples = file_size / sizeof(float);
    file.seekg(0);

    std::vector<float> samples(num_samples);
    file.read(reinterpret_cast<char*>(samples.data()), file_size);

    if (!file) {
        LOG_MODEM(ERROR, "Failed to read signal file: %s", filepath.c_str());
        return 0;
    }

    LOG_MODEM(INFO, "Injecting %zu samples from %s", num_samples, filepath.c_str());

    for (size_t offset = 0; offset < num_samples; offset += INJECT_CHUNK_SIZE) {
        size_t chunk = std::min(INJECT_CHUNK_SIZE, num_samples - offset);
        feedAudio(samples.data() + offset, chunk);
        std::this_thread::sleep_for(std::chrono::milliseconds(INJECT_CHUNK_DELAY_MS));
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(INJECT_FINAL_DELAY_MS));
    return num_samples;
}

} // namespace gui
} // namespace ultra
