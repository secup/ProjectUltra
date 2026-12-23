#pragma once

// The OFDM rungs' anchors (docs/design/rate.md): per rung, the equivalent SNR in dB a member reads
// where its error rate crosses 50 % (a) and 10 % (b). Wideband's are fitted to what calls read and
// decoded (The reading's own anchors). 500 Hz still has a lone frame's AWGN thresholds against the
// true Es/N0 (AWGN anchors and the low-error tail; tests/ofdm_awgn_thresholds.hpp), 0.5 to 0.8 dB
// high for a reading if wideband is a guide. Re-measured on any change of geometry, estimator or
// code.

#include <array>
#include <cmath>
#include <optional>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"

namespace ultra::rate {

struct OfdmAnchor {
    double fifty_db;  // a_r
    double ten_db;    // b_r
};

using OfdmAnchors = std::array<OfdmAnchor, kOfdmRungCodes.size()>;

// In kOfdmRungCodes order (codes 4 to 13).
inline constexpr OfdmAnchors kWideOfdmAnchors = {{
    {-3.061, -1.990},
    {0.585, 1.250},
    {2.709, 3.344},
    {3.742, 4.306},
    {6.491, 7.119},
    {8.642, 9.157},
    {9.894, 10.511},
    {12.077, 12.565},
    {13.692, 14.143},
    {15.363, 15.690},
}};

inline constexpr OfdmAnchors kNarrowOfdmAnchors = {{
    {-2.137463, -1.7433},
    {1.135333, 1.3879},
    {3.211149, 3.4333},
    {4.281124, 4.5285},
    {7.014946, 7.2191},
    {9.151835, 9.3341},
    {10.491553, 10.6892},
    {12.676195, 12.8471},
    {14.190325, 14.3527},
    {15.799231, 15.9692},
}};

// The same against the mean reading of a steady channel, and one reading's variance there in dB^2.
inline constexpr OfdmAnchors kWideSteadyAnchors = {{
    {-2.78, -2.44},
    {0.70, 0.89},
    {2.85, 3.02},
    {3.95, 4.14},
    {6.66, 6.84},
    {8.73, 8.85},
    {10.14, 10.36},
    {12.23, 12.43},
    {13.77, 13.94},
    {15.35, 15.56},
}};
inline constexpr std::array<double, kOfdmRungCodes.size()> kWideReadingNoiseDb2 = {
    0.22, 0.12, 0.09, 0.07, 0.05, 0.05, 0.07, 0.04, 0.05, 0.04};

// A geometry's anchors; nullopt for a geometry they were not measured on.
inline std::optional<OfdmAnchors> ofdmAnchors(const phy::OfdmGeometry& geometry) {
    if (geometry == phy::kWideOfdm) return kWideOfdmAnchors;
    if (geometry == phy::kNarrowOfdm) return kNarrowOfdmAnchors;
    return std::nullopt;
}

// The decode log odds at AWGN-equivalent x dB through a rung's two anchors with margin m dB:
// 0 at a + m and ln 9 at b + m (rate.md, From a received frame to a candidate rung, step 3).
// Finite for every finite x, where the probability itself rounds to exactly 1 a few dB above b.
inline double decodeLogit(const OfdmAnchor& anchor, double x_db, double margin_db = 0.0) {
    const double slope = std::log(9.0) / (anchor.ten_db - anchor.fifty_db);
    return slope * (x_db - anchor.fifty_db - margin_db);
}

}  // namespace ultra::rate
