#pragma once

// One ack_probe trial: an ACK, or the channel's noise alone, through the simulated air (sim's
// transmitter, path and receiver) into rx::AckReceiver, the modem's own (docs/design/tools.md).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "sim/path.hpp"

namespace ultra::ackprobe {

struct Channel {
    double snr_db = 0.0;  // PEP over the noise in 3 kHz (sim's scale)
    std::optional<sim::FadingProfile> fading = std::nullopt;
    double dial_hz = 37.0;      // the receiver hears the ACK this far up
    double cfo_error_hz = 0.0;  // the window's CFO less the truth: link's tracking error
    double window_s = 1.5;      // where the ACK may start: link's bound
};

struct AckTrial {
    bool decoded = false;        // the sent block, at the window's decision
    SampleTime start_error = 0;  // the event's start less the ACK's first sample, as heard
};

// One ACK at a start drawn uniformly over its window; its block and start from `seed`. The
// acceptance is the genie's (the sent block): false acceptances are the noise trial's. Throws
// when the receiver gives the window other than one event.
AckTrial ackTrial(const Channel& channel, std::uint64_t seed);

struct NoiseTrial {
    std::size_t events = 0;  // the receiver's events for the window: one, or the study is void
    std::vector<std::vector<std::uint8_t>> offered{};  // every block the decoder offered, in turn
    double sync = 0.0;                                 // the window's best sync statistic
};

// The channel's noise alone over a window. The acceptance refuses every block, so the decode runs
// as it would against a check that never matches.
NoiseTrial noiseTrial(const Channel& channel, std::uint64_t seed);

}  // namespace ultra::ackprobe
