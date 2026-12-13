#pragma once

// Playout's tests' card and radios: periods played from position 0 and recorded sample by sample.

#include <cstddef>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"

namespace ultra::audio::playout_test {

constexpr std::size_t kPeriod = 480;

struct Run {
    std::vector<float> air;  // every sample played, by card position
    std::vector<bool> ptt;   // the PTT line, per sample
};

// Runs `periods` card periods from position 0.
inline Run play(Playout& playout, std::size_t periods) {
    Run run;
    std::vector<float> played(kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        const bool ptt =
            playout.period(static_cast<SampleTime>(p) * static_cast<SampleTime>(kPeriod), played);
        run.air.insert(run.air.end(), played.begin(), played.end());
        run.ptt.insert(run.ptt.end(), kPeriod, ptt);
    }
    return run;
}

inline KeyDown ones(SampleTime not_before, std::size_t samples, std::size_t lead_in = 0) {
    return {
        .not_before = not_before, .lead_in = lead_in, .audio = std::vector<float>(samples, 1.0F)};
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

}  // namespace ultra::audio::playout_test
