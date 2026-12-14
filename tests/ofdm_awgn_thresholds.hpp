#pragma once

// The OFDM AWGN decode thresholds the tests read, on both geometries: the per-carrier Es/N0 (dB)
// where a rung's frame error rate crosses 50 %, every rung, and 10 % for the densest rung alone
// (the highest SNR a receiver meter serves). phy.md records them with the rest (Measured, AWGN:
// each rung's decode threshold). One copy for every module's tests that price a setting against
// a threshold; it holds only what they read.
//
// Their basis is the geometry they were measured on, and a change of CP or advance moves them
// (the wideband 64QAM R3/4 10 % point: CP 96 / a0 16.13 dB, CP 128 / a24 16.00), so such a change
// re-measures this table and re-derives the clip tables (tx.md, The clip ratio);
// theBasisIsTheGeometry holds the two together.
// Both geometries on one basis: ofdm_fer d13742b9 (executable SHA-256 0ea367a2...), seeds
// 1001-1400 at every level, 0.1 dB steps over +-0.4 dB around each point, linear interpolation
// between the straddling levels (linear and logit agree within 0.0015 dB at 50 %, 0.009 at 10 %).
// Wideband at CP 128 / advance 24 / pilots every 8, 500 Hz at CP 192 / advance 48 / every 6. The
// raw outcomes and SHA256SUMS: phy.md (Measured, AWGN).

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "phy/ofdm.hpp"

namespace ultra::test {

// The geometry the table was measured on: its CP and its FFT window's advance into it.
inline constexpr std::size_t kThresholdWideCp = 128;
inline constexpr std::size_t kThresholdWideAdvance = 24;
inline constexpr std::size_t kThresholdNarrowCp = 192;
inline constexpr std::size_t kThresholdNarrowAdvance = 48;

struct AwgnThresholds {
    std::uint8_t rung;
    double wide_50_db;
    double narrow_50_db;
};

inline constexpr std::array<AwgnThresholds, 10> kOfdmAwgnThresholds = {{
    {4, -2.276471, -2.137463},
    {5, 1.097059, 1.135333},
    {6, 3.205510, 3.211149},
    {7, 4.284762, 4.281124},
    {8, 7.000909, 7.014946},
    {9, 9.142373, 9.151835},
    {10, 10.469796, 10.491553},
    {11, 12.656154, 12.676195},
    {12, 14.185556, 14.190325},
    {13, 15.808679, 15.799231},
}};

// The densest OFDM rung: the highest SNR any receiver meter has to serve.
inline constexpr std::uint8_t kDensestOfdmRung = kOfdmAwgnThresholds.back().rung;

// The densest rung's 10 % points, on the same bases.
inline constexpr double kWideDensest10Db = 16.000303;
inline constexpr double kNarrowDensest10Db = 15.969157;

// A rung's 50 % point on `geometry` (wideband or 500 Hz), or with `ten_percent` the densest
// rung's 10 % point; nullopt for a point the table does not hold.
inline std::optional<double> awgnThresholdDb(const phy::OfdmGeometry& geometry, std::uint8_t rung,
                                             bool ten_percent) {
    const bool narrow = geometry == phy::kNarrowOfdm;
    if (ten_percent) {
        if (rung != kDensestOfdmRung) return std::nullopt;
        return narrow ? kNarrowDensest10Db : kWideDensest10Db;
    }
    for (const AwgnThresholds& row : kOfdmAwgnThresholds)
        if (row.rung == rung) return narrow ? row.narrow_50_db : row.wide_50_db;
    return std::nullopt;
}

// The margin a floor needs under the noise so that a reader taking floor plus noise for the noise
// misses by no more than 0.4 dB: -10 log10(1 - 10^(-m/10)) = 0.4 dB at m = 10.556 dB (Mac and
// Codex; the strict threshold-cost form, since deterministic distortion need not act Gaussian).
// Conservative: a floor m dB under the noise biases the reading by 10 log10(1 + 10^(-m/10)), so
// 0.367 dB at this margin (exactly 0.4 at 10.155 dB), consistent with the floor rule.
// A literal (log10 is not constexpr); test_clip_rule.cpp pins it to the formula.
inline constexpr double kLeakMarginDb = 10.555708251498663;

}  // namespace ultra::test
