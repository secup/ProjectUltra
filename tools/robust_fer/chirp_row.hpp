#pragma once

// The short call's frames 3 and 4 behind the short chirp (#368, rate.md Short chirps): each trial
// decodes the signature the receiving station hears first, builds the prior the station names a
// short chirp at from it (engine::namedChirpPrior), and sends the frame behind the full and the
// short chirp on one channel draw.

#include <array>
#include <cstdint>
#include <span>
#include <string>

#include "robust_fer/frame.hpp"
#include "wire/control_frame.hpp"

namespace ultra::robustfer {

struct ChirpRowPoint {
    int frame =
        3;  // 3: ShortConnect, after the call signature; 4: ShortConnectAck, after the answer
    wire::ControlCode code = wire::ControlCode::Bits336;
    FrameSetup channel{};
};

struct ChirpArm {
    bool found = false;    // a reception at the chirp, decoded or not
    bool decoded = false;  // the first live acceptance on time (shortAccepted)
};

struct ChirpRowResult {
    bool signature = false;  // the prior's source decoded; without it no arm runs
    double reading_db = 0.0;
    double prior_error_hz = 0.0;  // the prior's centre less the offset the receiver hears
    double prior_bound_hz = 0.0;
    std::array<ChirpArm, 2> arms{};  // Full, Short
};

class ChirpRowRunner {
   public:
    explicit ChirpRowRunner(const ChirpRowPoint& point) : point_(point) {}
    ChirpRowResult run(std::uint64_t seed) const;

   private:
    ChirpRowPoint point_;
};

// robust_fer --control chirp-row --frame 3|4 --code 224|336 --fading CHANNEL --snr-db S[,S...]
// --seed N --frames N [--dial-hz D] [--jobs N] --outcomes FILE
int chirpRowSweep(std::span<const std::string> args);
void checkChirpRow();

}  // namespace ultra::robustfer
