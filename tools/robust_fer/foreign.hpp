#pragma once

// One opportunity in the short-call study (docs/study/short_call, question 1).
// The real station receives the traffic. The trial supplies no receiver decisions.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "sim/path.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {

struct Listening {
    const char* callsign;
    // Empty: idle. Otherwise call this silent peer and listen in its answer window.
    std::optional<wire::Callsign> peer;
    std::optional<sim::FadingProfile> fading;
};

struct Transmission {
    std::span<const float> audio;
    double snr_db;
};

struct StationReply {
    std::uint32_t noise_s = 0;  // completed seconds, noise-only trials
    std::size_t heard = 0;      // FrameHeard, including failures
    std::size_t accepted = 0;   // signatures decoded at the awaited role
    std::size_t keyed = 0;      // actual AnswerSignature (idle) or ShortConnect (window)
};

// One or two simultaneous transmissions. Intention is known only to the scorer.
StationReply listenTo(const Listening& listener, std::span<const Transmission> signals,
                      std::uint64_t seed);

// Whole seconds of receiver input after the card's startup silence.
StationReply listenToNoise(std::uint64_t seed, std::uint32_t seconds);

int foreignSelfTest();

}  // namespace ultra::robustfer
