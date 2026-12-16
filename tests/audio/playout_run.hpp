#pragma once

// A Playout run card period by card period from position 0, and the key-downs and keying the
// Playout tests share.

#include <cstddef>
#include <memory>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"

namespace ultra::audio::playout_run {

constexpr std::size_t kPeriod = 480;

struct Run {
    std::vector<float> air;  // every sample played, by card position
    std::vector<bool> ptt;   // the PTT line, per sample
};

// Runs `periods` card periods from position 0; `before` runs ahead of each, given its start.
template <typename Before>
Run play(Playout& playout, std::size_t periods, Before before) {
    Run run;
    std::vector<float> played(kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        const SampleTime now = static_cast<SampleTime>(p) * static_cast<SampleTime>(kPeriod);
        before(now);
        const bool ptt = playout.period(now, played);
        run.air.insert(run.air.end(), played.begin(), played.end());
        run.ptt.insert(run.ptt.end(), kPeriod, ptt);
    }
    return run;
}

inline Run play(Playout& playout, std::size_t periods) {
    return play(playout, periods, [](SampleTime /*now*/) {});
}

inline KeyDown ones(SampleTime not_before, std::size_t samples, std::size_t lead_in = 0) {
    return {.not_before = not_before,
            .lead_in = lead_in,
            .audio = std::make_unique<KeyDownAudio>(std::vector<float>(samples, 1.0F))};
}

inline std::size_t firstNonZero(const std::vector<float>& air) {
    std::size_t n = 0;
    while (n < air.size() && air[n] == 0.0F)
        ++n;
    return n;
}

// PTT by CAT: 240 samples to reach the radio, 480 more for its relay and PA; 960 to recover.
constexpr KeyingTiming kCat{.method = KeyingMethod::Ptt,
                            .output_latency = 0,
                            .input_latency = 0,
                            .command_latency = 240,
                            .tx_delay = 480,
                            .ptt_tail = 100,
                            .vox_attack = 0,
                            .vox_hang = 0,
                            .rx_recovery = 960};

}  // namespace ultra::audio::playout_run
