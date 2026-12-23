#pragma once

// One ack_probe trial: an ACK, or the channel's noise alone, through the simulated air (sim's
// transmitter, path and receiver) into rx::AckReceiver, the modem's own (docs/design/tools.md).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"
#include "tx/ack_tx.hpp"

namespace ultra::ackprobe {

struct Channel {
    double snr_db = 0.0;  // PEP over the noise in 3 kHz (sim's scale)
    std::optional<sim::FadingProfile> fading = std::nullopt;
    double dial_hz = 37.0;      // the receiver hears the ACK this far up
    double cfo_error_hz = 0.0;  // the window's CFO less the truth: link's tracking error
    double window_s = 1.5;      // where the ACK may start: link's bound
    // The ACK's start in the window, seconds; none: uniform over the window.
    std::optional<double> place_s = std::nullopt;
    // The ACK's code: tx's full ACK, or its study shape (--ack short).
    fec::CodeSpec ack = tx::ackShapeFor(Band::Wide, kNoRung).code;
    Band band = Band::Wide;
    std::optional<sim::IfFilter> if_filter = std::nullopt;  // the receiving radio's
};

struct AckTrial {
    bool decoded = false;        // the sent block, at the window's decision
    SampleTime start_error = 0;  // the event's start less the ACK's first sample, as heard
    SampleTime offset = 0;       // the ACK's first sample less the window's first start
    double sync = 0.0;           // the event's sync statistic
    std::size_t attempts = 0;    // the window's decodes
    bool early = false;          // the event's path
    SampleTime latency = 0;      // the event's push less the ACK's last sample, as heard
};

// One ACK at a start drawn uniformly over its window (or at place_s); its block and start from
// `seed`. The acceptance is the genie's (the sent block): false acceptances are the noise trial's.
// Throws when the receiver gives the window other than one event.
AckTrial ackTrial(const Channel& channel, std::uint64_t seed);

struct NoiseTrial {
    std::size_t events = 0;  // the receiver's events for the window: one, or the study is void
    std::vector<std::vector<std::uint8_t>> offered{};  // every block the decoder offered, in turn
    double sync = 0.0;                                 // the window's best sync statistic
    std::size_t attempts = 0;                          // the window's decodes
};

// The channel's noise alone over a window, or with another call's ACK in it at channel.snr_db
// (`mismatched`). The acceptance refuses every block, so the decode runs as it would against a
// check that never matches.
NoiseTrial noiseTrial(const Channel& channel, std::uint64_t seed, bool mismatched);

}  // namespace ultra::ackprobe
