#pragma once

// The LTS phases' derivation (docs/design/phy.md, OFDM): Newman's phases refined by alternating
// projections for the lowest envelope crest. The frozen table in src/phy/ofdm_lts.cpp is this
// search's output in 1/65536 turns; tests/phy/test_ofdm_frame.cpp pins one to the other.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"

namespace ultra::phy::test {

inline double envelopeCrest(const OfdmGeometry& geometry, std::span<const dsp::Complex> cells) {
    // Fourfold oversampling reads the envelope peak within 0.1 dB.
    constexpr std::size_t kCrestOversampling = 4;
    const std::size_t length = kCrestOversampling * geometry.fft_size;
    std::vector<dsp::Complex> bins(length);
    for (std::size_t carrier = 0; carrier < geometry.carriers; ++carrier)
        bins[carrierBin(geometry, carrier)] = cells[carrier];
    const dsp::Fft fft(length);
    fft.inverse(bins);
    double peak = 0.0;
    double power = 0.0;
    for (const dsp::Complex sample : bins) {
        peak = std::max(peak, static_cast<double>(std::norm(sample)));
        power += static_cast<double>(std::norm(sample));
    }
    return peak / (power / static_cast<double>(length));
}

inline std::vector<dsp::Complex> cellsOfTurns(const std::vector<std::uint16_t>& turns) {
    std::vector<dsp::Complex> cells;
    cells.reserve(turns.size());
    for (const std::uint16_t turn : turns) {
        const double angle = 2.0 * std::numbers::pi * turn / 65536.0;
        cells.emplace_back(static_cast<float>(std::cos(angle)),
                           static_cast<float>(std::sin(angle)));
    }
    return cells;
}

// One run of the search: from the start's phases (start 0: Newman's, pi k^2 / N_c; others:
// uniform from SplitMix64), `rounds` alternations of the two projections, the envelope clipped to
// its mean power plus kClipDb and every carrier's magnitude restored to 1 (every other bin 0); the
// lowest crest seen, in turns. Clipping only what stands out (not making the envelope constant)
// lets the small samples be, which is what lets the search past 2.4 dB on 21 carriers.
inline constexpr double kClipDb = 0.5;

struct LtsSearchResult {
    std::vector<std::uint16_t> turns;
    double crest_db;
};

inline std::vector<std::uint16_t> turnsOfAngles(const std::vector<double>& angles) {
    std::vector<std::uint16_t> turns;
    turns.reserve(angles.size());
    for (const double angle : angles) {
        const double turn = std::remainder(angle / (2.0 * std::numbers::pi), 1.0);
        turns.push_back(static_cast<std::uint16_t>(
            static_cast<std::uint64_t>(std::llround(turn * 65536.0)) & 0xFFFFU));
    }
    return turns;
}

inline std::vector<double> startPhases(std::size_t carriers, std::uint64_t start) {
    std::vector<double> phases(carriers);
    std::uint64_t state = 0x4C5453ULL + start;
    for (std::size_t k = 0; k < carriers; ++k)
        phases[k] = start == 0 ? std::numbers::pi * static_cast<double>(k * k) /
                                     static_cast<double>(carriers)
                               : 2.0 * std::numbers::pi *
                                     static_cast<double>(splitmix64Next(state) >> 11U) * 0x1.0p-53;
    return phases;
}

inline LtsSearchResult searchLtsTurns(const OfdmGeometry& geometry, std::uint64_t start,
                                      int rounds) {
    const std::size_t length = 4 * geometry.fft_size;
    std::vector<double> phases = startPhases(geometry.carriers, start);
    LtsSearchResult best{.turns = turnsOfAngles(phases), .crest_db = 1e9};
    const dsp::Fft fft(length);
    std::vector<dsp::Complex> bins(length);
    for (int round = 0; round < rounds; ++round) {
        const std::vector<std::uint16_t> turns = turnsOfAngles(phases);
        const double crest = 10.0 * std::log10(envelopeCrest(geometry, cellsOfTurns(turns)));
        if (crest < best.crest_db) best = {.turns = turns, .crest_db = crest};
        std::fill(bins.begin(), bins.end(), dsp::Complex{});
        for (std::size_t k = 0; k < geometry.carriers; ++k)
            bins[carrierBin(geometry, k)] = std::polar(1.0F, static_cast<float>(phases[k]));
        fft.inverse(bins);
        double power = 0.0;
        for (const dsp::Complex x : bins)
            power += static_cast<double>(std::norm(x));
        const double limit =
            std::sqrt(power / static_cast<double>(length) * std::pow(10.0, kClipDb / 10.0));
        for (dsp::Complex& x : bins)
            if (static_cast<double>(std::abs(x)) > limit)
                x *= static_cast<float>(limit / static_cast<double>(std::abs(x)));
        fft.forward(bins);
        for (std::size_t k = 0; k < geometry.carriers; ++k)
            phases[k] = std::arg(bins[carrierBin(geometry, k)]);
    }
    return best;
}

// The starts searched (Newman's and 31 drawn) and the rounds of each: the table is the lowest
// crest over all of them; kWideBestStart and kNarrowBestStart record which start gave it, so a
// test reruns that one alone.
inline constexpr std::uint64_t kLtsStarts = 32;
inline constexpr int kLtsRounds = 400;
inline constexpr std::uint64_t kWideBestStart = 0;
inline constexpr std::uint64_t kNarrowBestStart = 7;

}  // namespace ultra::phy::test
