#pragma once

// One OFDM data frame through the simulated air and the modem's own OFDM receiver (front end,
// LTS, channel estimate, soft bits) into the turbo decoder: decoded or not (docs/design/tools.md,
// ofdm_fer).

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"

namespace ultra::ofdmfer {

// What every frame of a measurement point shares.
struct FrameSetup {
    phy::OfdmGeometry geometry;
    Rung rung;
    std::size_t pilot_spacing;
    std::optional<sim::FadingProfile> fading;  // none: AWGN
    double snr_db;                             // per-carrier Es/N0: a cell's power over its noise
    phy::ChannelPrior prior;                   // the estimate's
    double dial_hz;                            // removed exactly: sync is not measured here
};

// The frame's codeword: v1's production frames, 2592 data cells at every modulation (QPSK 8 x 648
// air bits, 8PSK 12, 16QAM 16, 32QAM 20, 64QAM 24), the information the rate's share in whole
// bytes.
std::size_t airBitsOf(const Rung& rung);
std::size_t infoBitsOf(const Rung& rung);

struct FrameResult {
    bool decoded;
    int iterations;
};

// Builds the setup's tables and codec once; run() is then a function of the seed alone.
class FrameRunner {
   public:
    explicit FrameRunner(const FrameSetup& setup);
    ~FrameRunner();
    FrameRunner(const FrameRunner&) = delete;
    FrameRunner& operator=(const FrameRunner&) = delete;

    FrameResult run(std::uint64_t seed);

   private:
    struct State;
    FrameSetup setup_;
    std::unique_ptr<State> state_;
};

}  // namespace ultra::ofdmfer
