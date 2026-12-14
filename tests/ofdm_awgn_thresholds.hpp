#pragma once

// Each OFDM rung's measured AWGN decode thresholds, on both geometries: the per-carrier Es/N0 (dB)
// where its frame error rate crosses 50 % and 10 %, as docs/design/phy.md records them
// (Measured, AWGN: each rung's decode threshold; ofdm_fer, 200 frames a point on a 0.25 dB grid,
// build 0a04e5ea). One copy for every module's tests that price a setting against a threshold.
// Their basis is the geometry they were measured on: wideband CP 96 at advance 0, 500 Hz CP 192 at
// advance 48. A change of CP or advance moves them (Codex, 64QAM R3/4 wideband 10 % point: CP 96 /
// a0 16.13 dB, CP 128 / a24 15.99, 400 seeds), so it re-measures this table and re-derives the
// clip tables (tx.md, The clip ratio); theBasisIsTheGeometry holds the two together.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "phy/ofdm.hpp"

namespace ultra::test {

// The geometry the table was measured on: its CP and its FFT window's advance into it.
inline constexpr std::size_t kThresholdWideCp = 96;
inline constexpr std::size_t kThresholdWideAdvance = 0;
inline constexpr std::size_t kThresholdNarrowCp = 192;
inline constexpr std::size_t kThresholdNarrowAdvance = 48;

struct AwgnThresholds {
    std::uint8_t rung;
    double wide_50_db;
    double wide_10_db;
    double narrow_50_db;
    double narrow_10_db;
};

inline constexpr std::array<AwgnThresholds, 10> kOfdmAwgnThresholds = {{
    {4, -2.28, -1.87, -2.13, -1.68},
    {5, 1.11, 1.38, 1.13, 1.43},
    {6, 3.21, 3.46, 3.21, 3.46},
    {7, 4.30, 4.56, 4.28, 4.57},
    {8, 7.00, 7.23, 7.03, 7.23},
    {9, 9.17, 9.43, 9.15, 9.40},
    {10, 10.48, 10.72, 10.51, 10.72},
    {11, 12.71, 12.96, 12.67, 12.92},
    {12, 14.25, 14.47, 14.17, 14.42},
    {13, 15.91, 16.18, 15.83, 15.98},
}};

// A rung's 50 % or 10 % point on `geometry` (wideband or 500 Hz); nullopt for a rung the table
// does not hold.
inline std::optional<double> awgnThresholdDb(const phy::OfdmGeometry& geometry, std::uint8_t rung,
                                             bool ten_percent) {
    const bool narrow = geometry == phy::kNarrowOfdm;
    for (const AwgnThresholds& row : kOfdmAwgnThresholds) {
        if (row.rung != rung) continue;
        if (narrow) return ten_percent ? row.narrow_10_db : row.narrow_50_db;
        return ten_percent ? row.wide_10_db : row.wide_50_db;
    }
    return std::nullopt;
}

// The margin a floor needs under the noise so that a reader taking floor plus noise for the noise
// misses by no more than 0.4 dB: -10 log10(1 - 10^(-m/10)) = 0.4 dB at m = 10.556 dB (Mac and
// Codex; the strict threshold-cost form, since deterministic distortion need not act Gaussian).
// A literal (log10 is not constexpr); test_clip_rule.cpp pins it to the formula.
inline constexpr double kLeakMarginDb = 10.555708251498663;

// The densest OFDM rung: the highest SNR any receiver meter has to serve.
inline constexpr std::uint8_t kDensestOfdmRung = kOfdmAwgnThresholds.back().rung;

}  // namespace ultra::test
