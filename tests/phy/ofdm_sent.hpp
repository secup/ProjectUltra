#pragma once

// The OFDM front end's tests' sent frame: random air bits through the modulator between two leads
// of silence, and each cell as it was sent; the per-carrier error's summaries.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/bits.hpp"
#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "sim/random.hpp"

namespace ultra::phy::test {

inline constexpr double kRms = 0.05;
inline constexpr std::size_t kLead = 3000;

// The geometry's own pilot spacing (8 wideband, 6 at 500 Hz: pilotSpacing, the same on every
// rung).
inline OfdmTables tablesFor(const OfdmGeometry& geometry, Modulation modulation) {
    return ofdmTables({.geometry = geometry,
                       .modulation = modulation,
                       .pilot_spacing = geometry == kNarrowOfdm ? std::size_t{6} : std::size_t{8},
                       .air_bits = std::size_t{648} * 2});
}

// A cell of unit value reads as this in the receiver's FFT of the analytic signal: the
// modulator's scale (a real cosine's analytic signal has its full amplitude).
inline double cellScale(const OfdmGeometry& geometry) {
    return kRms * static_cast<double>(geometry.fft_size) *
           std::sqrt(2.0 / static_cast<double>(geometry.carriers));
}

struct Sent {
    std::vector<std::uint8_t> air;
    std::vector<float> audio;  // kLead of silence, the frame, `tail` of silence
};

// `tail` must cover every filter's delay after the frame (each analytic filter's, at least), or
// the last symbols are read past the end and come back unheard.
inline Sent send(const OfdmTables& tables, std::uint64_t seed, std::size_t tail = kLead) {
    sim::Random random(seed);
    Sent sent;
    sent.air.resize((tables.shape.air_bits + 7) / 8);
    for (std::uint8_t& byte : sent.air)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    sent.audio.assign(kLead, 0.0F);
    ofdmModulate(tables, sent.air, kRms, sent.audio);
    sent.audio.resize(sent.audio.size() + tail, 0.0F);
    return sent;
}

// The sent cell at frame symbol s, carrier c (the LTS pair first).
inline dsp::Complex sentCell(const OfdmTables& tables, std::span<const std::uint8_t> air,
                             std::size_t s, std::size_t c) {
    if (s < kLtsSymbols) return tables.lts[c];
    const std::size_t data = s - kLtsSymbols;
    const std::int32_t role = tables.roles[data * tables.shape.geometry.carriers + c];
    return role >= 0 ? dataCellPoint(tables, air, static_cast<std::size_t>(role))
                     : knownCell(tables.constellation, data, c, role == kPilotCell);
}

// Every value finite: checked before a summary, since a max over values skips a NaN that is not
// the first.
inline bool allFinite(const std::vector<double>& values) {
    return !values.empty() &&
           std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

inline double meanDb(const std::vector<double>& values) {
    double sum = 0.0;
    for (const double v : values)
        sum += v;
    return 10.0 * std::log10(sum / static_cast<double>(values.size()));
}

inline double worstDb(const std::vector<double>& values) {
    return 10.0 * std::log10(*std::max_element(values.begin(), values.end()));
}

}  // namespace ultra::phy::test
