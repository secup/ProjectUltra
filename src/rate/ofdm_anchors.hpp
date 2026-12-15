#pragma once

// The OFDM rungs' AWGN anchors (docs/design/rate.md, AWGN anchors and the low-error tail): per
// rung, the per-carrier Es/N0 in dB where a frame's error rate crosses 50 % (a) and 10 % (b), on
// each geometry's held basis (wideband CP 128 / advance 24 / pilots every 8, 500 Hz CP 192 / 48 /
// 6). The 50 % points are tests/ofdm_awgn_thresholds.hpp's, which a test holds equal; the 10 %
// points are rate.md's table. Re-measured on any change of geometry or estimator.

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

using OfdmAnchors = std::array<OfdmAnchor, phy::kOfdmDataRungs.size()>;

// In phy::kOfdmDataRungs order (codes 4 to 13).
inline constexpr OfdmAnchors kWideOfdmAnchors = {{
    {-2.276471, -1.9559},
    {1.097059, 1.3142},
    {3.205510, 3.4100},
    {4.284762, 4.5362},
    {7.000909, 7.2155},
    {9.142373, 9.3409},
    {10.469796, 10.6848},
    {12.656154, 12.8408},
    {14.185556, 14.3495},
    {15.808679, 16.0003},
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

// The decode probability: the logistic of decodeLogit.
inline double decodeProbability(const OfdmAnchor& anchor, double x_db, double margin_db = 0.0) {
    return 1.0 / (1.0 + std::exp(-decodeLogit(anchor, x_db, margin_db)));
}

}  // namespace ultra::rate
