#pragma once

// MonitorRunner: the monitor station live, on its own thread - what ultra_gui's Monitor mode and
// ultra_tnc's MONITOR ON run (docs/MONITOR_MODE_DESIGN_2026_12_07.md, "Front ends").
//
// The threads, as a station's own receiver runs (the front end's loop hands ModemEngine its audio,
// the engine's decode thread decodes), so nothing but the monitor's work runs on the monitor's
// thread and the front end's loop never waits on it (the real-time isolation rule; ultra_gui feeds
// RX audio from its render loop, which must never block):
//  - producer, the front end's audio loop (ultra_gui pollRadioRx / pollOtaRx, ultra_tnc tick):
//    pushAudio() copies the block into a bounded single-producer ring - lock-free, no allocation; a
//    full ring keeps what fits and counts the rest (droppedSamples: the monitor fell behind real
//    time);
//  - the monitor's thread: 20 ms blocks from the ring (the block `ultra prx --monitor` and the replay
//    feed) into MonitorStation (every receiver synchronous on this thread), the DATA payloads into
//    MonitorTraffic (messages, blocks, files), the audio into a carrier sense of its own (channel
//    activity, whatever receivers come and go), then every event into a bounded queue;
//  - consumer, the front end's loop: popEvent(); a queue the front end does not drain in time drops
//    the newest events and counts them (droppedEvents).
// The MonitorStation is built and destroyed on the monitor's thread. requestStop() never blocks;
// the destructor joins (at most one block's processing after requestStop()).

#include "audio/spectral_carrier_sense.hpp"
#include "gui/modem/monitor_station.hpp"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace ultra {
namespace gui {

class MonitorRunner {
public:
    // The audio the ring holds: 20 s at 48 kHz (a station's own receiver holds 50 s,
    // SyncRingBuffer::kDefaultBufferSamples).
    static constexpr size_t kAudioQueueSamples = 960000;
    // The block the monitor station is fed: 20 ms at 48 kHz, as `ultra prx --monitor` and the
    // replay feed it (the corpus gate's block alignment).
    static constexpr size_t kBlockSamples = 960;
    static constexpr size_t kSampleRate = 48000;
    // The MC-DPSK seed solve's CPU bound (BUG-MONITOR-MCDPSK-NO-JOIN): the scouts solve a first
    // frame's seed only while the ring holds less than this much unprocessed audio. A monitor that
    // keeps up holds under one block; 2 s behind it is not keeping up, and a solve (0.24 s of CPU
    // per chirp measured, all six rung x codeword hypotheses) would push it toward the ring's 20 s,
    // where audio - every session's - is dropped. A skipped solve costs only that frame's join
    // chance: the next frame of the session is solved again.
    static constexpr size_t kSeedSolveBacklogSamples = 2 * kSampleRate;

    struct Options {
        size_t event_capacity = 4096;
        // Remembered callsigns (MonitorStation::Options::callbook, INV-CALLBOOK-001). Null: none.
        std::shared_ptr<Callbook> callbook;
    };
    MonitorRunner();
    explicit MonitorRunner(const Options& options);
    ~MonitorRunner();
    MonitorRunner(const MonitorRunner&) = delete;
    MonitorRunner& operator=(const MonitorRunner&) = delete;

    // Producer thread only.
    void pushAudio(const float* samples, size_t count);
    void pushAudio(const std::vector<float>& samples) { pushAudio(samples.data(), samples.size()); }

    // Consumer thread only. false: no event waiting.
    bool popEvent(MonitorEvent& out);

    // Ask the monitor's thread to end (never blocks); finished() once it has.
    void requestStop();
    bool finished() const { return finished_.load(std::memory_order_acquire); }

    // Any thread.
    uint64_t droppedSamples() const { return dropped_samples_.load(std::memory_order_relaxed); }
    uint64_t droppedEvents() const { return events_.dropped(); }
    int64_t audioMs() const { return audio_ms_.load(std::memory_order_relaxed); }
    size_t followedSessions() const { return sessions_.load(std::memory_order_relaxed); }
    size_t receivers() const { return receivers_.load(std::memory_order_relaxed); }
    // First frames whose MC-DPSK seed solve the CPU bound skipped (kSeedSolveBacklogSamples).
    uint64_t seedSolvesSkipped() const { return seed_solves_skipped_.load(std::memory_order_relaxed); }
    // Channel activity: the spectral carrier sense's block test (the station's channelBusyForTx
    // sensor), the audio time its current busy span began (-1: idle), and of the last frame or
    // PING decoded (-1: none). Busy since before the last decode = something on the air decodes.
    bool channelBusy() const { return channel_busy_.load(std::memory_order_relaxed); }
    int64_t busySinceMs() const { return busy_since_ms_.load(std::memory_order_relaxed); }
    int64_t lastDecodeMs() const { return last_decode_ms_.load(std::memory_order_relaxed); }

private:
    void run();
    size_t available() const;

    MonitorEventQueue events_;
    ultra::audio::SpectralCarrierSense carrier_sense_;

    std::vector<float> ring_;
    std::atomic<size_t> ring_head_{0};  // consumer: next sample to take
    std::atomic<size_t> ring_tail_{0};  // producer: next sample to write
    std::atomic<uint64_t> dropped_samples_{0};
    std::atomic<bool> channel_busy_{false};  // the carrier sense at the last block, on audio time

    std::atomic<bool> stop_{false};
    std::atomic<bool> finished_{false};
    std::mutex wake_mutex_;
    std::condition_variable wake_cv_;

    std::atomic<int64_t> audio_ms_{0};
    std::atomic<size_t> sessions_{0};
    std::atomic<size_t> receivers_{0};
    std::atomic<uint64_t> seed_solves_skipped_{0};
    std::atomic<int64_t> busy_since_ms_{-1};
    std::atomic<int64_t> last_decode_ms_{-1};
    std::shared_ptr<Callbook> callbook_;

    std::thread thread_;  // last: started once every member above exists
};

}  // namespace gui
}  // namespace ultra
