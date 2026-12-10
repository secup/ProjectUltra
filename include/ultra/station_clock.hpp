#pragma once

// THE station's time: the receive audio heard so far, counted in samples at 48 kHz.
//
// One writer advances it: ModemEngine::feedAudio, the one receive entry. Every input sample reaches
// it (while the station is keyed its receive is fed zeros: INV-RX-KEYED-001), so the count runs with
// the sound card's clock, and a decision taken on it sees exactly the audio that was fed before it:
// a stalled feed holds the time instead of letting a deadline fire ahead of audio not yet read, and a
// replay at 20x real time keeps every interval. Wall time stays for what is about the CPU or the
// feed itself (a decode budget, "the feed stopped").

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace ultra {

class StationClock {
public:
    static constexpr int64_t kSampleRateHz = 48000;

    static constexpr int64_t samplesToMs(int64_t samples) { return samples * 1000 / kSampleRateHz; }
    static constexpr int64_t msToSamples(int64_t ms) { return ms * kSampleRateHz / 1000; }

    // The receive feed only.
    void advance(size_t samples) { samples_.fetch_add(samples, std::memory_order_acq_rel); }

    // Any thread.
    uint64_t samples() const { return samples_.load(std::memory_order_acquire); }
    int64_t ms() const { return samplesToMs(static_cast<int64_t>(samples())); }
    // The same instant as a steady_clock time point (epoch = the station's first sample), for code
    // that keeps time points (the protocol's injectable clock).
    std::chrono::steady_clock::time_point timePoint() const {
        // 1e9 / 48000 = 62500 / 3 ns per sample: exact, and no overflow for 97 years of audio.
        const auto ns = static_cast<int64_t>(samples()) * 62500 / 3;
        return std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::nanoseconds(ns)));
    }

private:
    std::atomic<uint64_t> samples_{0};
};

}  // namespace ultra
