#pragma once

// The TX arms of ofdm_fer share one recording clock. A seed fixes the path and noise at
// each absolute sample. Moving just the receiver grid would give an arm different draws.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "phy/ofdm.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::ofdmfer {

// The arms' longest precursor and tail around the same nominal PHY frame.
struct RecordingInterval {
    std::size_t before = 0;
    std::size_t nominal = 0;
    std::size_t after = 0;

    void include(const tx::OfdmFrameOnAir& frame);

    // Append the complete render with zero padding and return the first LTS CP's index.
    // Reject a changed shape or a render outside the interval before changing the audio.
    std::size_t append(const tx::OfdmFrameOnAir& frame, std::vector<float>& audio) const;
};

// The rendered frame's envelope peak: any level, the noise follows it.
inline constexpr double kTxPeak = 0.2;

struct TxRender {
    tx::OfdmPeakControl control;
    std::vector<float> taps;
    double final_limit = 0.0;  // OfdmAirSettings::final_limit; 0: none
    double peak = kTxPeak;     // the level the frame is held at (the noise is set at kTxPeak)
    RecordingInterval interval{};

    tx::OfdmFrameOnAir render(const phy::OfdmTables& tables,
                              std::span<const std::uint8_t> air) const;
};

// One measurement at a point: PHY alone, or the transmitter rendering the frame at equal PEP.
struct Arm {
    std::string name;
    std::optional<TxRender> tx;
};

// Probe each TX arm once per rung, before the SNR and seed loops.
void alignRecordings(std::span<Arm> arms, const phy::OfdmShape& shape);

int recordingSelfTest();

}  // namespace ultra::ofdmfer
