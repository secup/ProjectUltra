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
    {-3.186, -2.092},
    {0.594, 1.298},
    {2.728, 3.284},
    {3.766, 4.294},
    {6.417, 7.014},
    {8.626, 9.152},
    {9.839, 10.416},
    {12.028, 12.545},
    {13.648, 14.147},
    {15.265, 15.657},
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
    {-2.82, -2.54},
    {0.70, 0.90},
    {2.85, 3.05},
    {3.95, 4.15},
    {6.63, 6.83},
    {8.76, 8.94},
    {10.06, 10.25},
    {12.18, 12.37},
    {13.73, 13.89},
    {15.32, 15.52},
}};
inline constexpr std::array<double, kOfdmRungCodes.size()> kWideReadingNoiseDb2 = {
    0.21, 0.12, 0.10, 0.08, 0.06, 0.05, 0.05, 0.07, 0.05, 0.05};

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
