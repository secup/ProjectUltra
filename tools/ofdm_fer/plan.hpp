#pragma once

// ofdm_fer's command line (main.cpp's header comment): the plan it asks for, or none when it is
// malformed (exit 2).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "ofdm_fer/frame.hpp"
#include "phy/ofdm.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"

namespace ultra::ofdmfer {

struct Plan {
    std::vector<std::uint8_t> rungs;
    std::vector<double> snrs;
    std::string fading = "good";
    bool narrow = false;
    // The estimate's prior: chosen from the frame (phy::choosePrior, the receiver's), the design
    // channel's, or the fading profile's own (a simulation's reference).
    const char* prior = "chosen";
    NoiseSource noise = NoiseSource::Truth;
    EstimateSource estimate = EstimateSource::Read;  // --estimate (frame.hpp)
    std::optional<sim::IfFilter> if_filter;
    std::size_t pilot_spacing = 0;
    std::uint64_t frames = 200;
    std::uint64_t seed = 1;
    std::uint64_t jobs = 1;
    double dial_hz = 7.3;
    double require_fer = 2.0;
    std::string outcomes;           // a CSV file each frame's outcome is appended to; none if empty
    std::optional<double> advance;  // none: phy::defaultOfdmAdvance
    std::optional<double> lock_error;
    // --tx-clip C: every point twice, the frame as the transmitter renders it (tx::ofdmFrameOnAir)
    // without and with a clip at C x the envelope RMS; SNR is then the channel SNR (PEP over the
    // noise in 3 kHz). tx_taps: the in-band filter both arms go through.
    std::optional<double> tx_clip;
    // --tx-clip station: one arm, each rung as the station sends it (tx::ofdmAirSettings: its held
    // clip, limit and band), on the same channel SNR scale.
    bool tx_station = false;
    // --frame-cells N: the codeword's data cells, a tool-only comparison; none: phy's 2592.
    std::optional<std::size_t> frame_cells;
    std::optional<std::size_t> observations;  // --observations: each cell's budget (phy's 32)
    // --extrinsic-scale A (resoft): the extrinsic LLRs scaled by A before they make soft symbols.
    std::optional<double> extrinsic_scale;  // --extrinsic-scale as given (resoft only)
    std::string reliability;                // --reliability: resoft's per-frame CSV; none if empty
    std::optional<std::size_t> cp;          // nonstandard wideband prefix, measurement only
    double clock_ppm = 0.0;                 // receiver clock relative to the transmitter
    double rx_gain_db = 0.0;                // --rx-gain-db: ahead of the card's full scale
    std::vector<float> tx_taps;
};

// The extrinsic scale a run's key and label name: given and not 1 (a unit scale keeps the
// unsuffixed key of the runs before the option).
inline std::optional<double> scaleTag(const Plan& plan) {
    if (!plan.extrinsic_scale || *plan.extrinsic_scale == 1.0) return std::nullopt;
    return plan.extrinsic_scale;
}

// The ITU profile of that name; none for awgn (or an unknown name).
std::optional<sim::FadingProfile> profileOf(const std::string& name);
phy::OfdmGeometry geometryOf(const Plan& plan);
// A zero override selects the geometry's pilot spacing.
std::size_t spacingOf(const Plan& plan);
std::optional<Plan> planOf(int argc, char** argv);

}  // namespace ultra::ofdmfer
