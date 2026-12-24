#pragma once

// The OFDM rungs' anchors (docs/design/rate.md): per rung, the equivalent SNR in dB a member reads
// where its error rate crosses 50 % (a) and 10 % (b), fitted to what calls read and decoded (The
// reading's own anchors). Re-measured on any change of geometry, estimator or code.

#include <array>
#include <cmath>

#include "base/rung.hpp"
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
    {-2.824, -2.025},
    {0.641, 1.204},
    {2.591, 3.056},
    {3.496, 4.081},
    {6.324, 6.805},
    {8.353, 8.884},
    {9.565, 10.178},
    {11.627, 12.419},
    {13.082, 14.110},
    {14.771, 15.779},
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

inline constexpr OfdmAnchors kNarrowSteadyAnchors = {{
    {-2.65, -2.34},
    {0.78, 0.98},
    {2.82, 3.01},
    {3.91, 4.12},
    {6.57, 6.74},
    {8.66, 8.82},
    {9.96, 10.10},
    {11.99, 12.18},
    {13.54, 13.71},
    {15.15, 15.41},
}};
inline constexpr std::array<double, kOfdmRungCodes.size()> kNarrowReadingNoiseDb2 = {
    0.20, 0.08, 0.07, 0.06, 0.06, 0.05, 0.04, 0.06, 0.05, 0.08};

// The decode log odds at AWGN-equivalent x dB through a rung's two anchors with margin m dB:
// 0 at a + m and ln 9 at b + m (rate.md, From a received frame to a candidate rung, step 3).
// Finite for every finite x, where the probability itself rounds to exactly 1 a few dB above b.
inline double decodeLogit(const OfdmAnchor& anchor, double x_db, double margin_db = 0.0) {
    const double slope = std::log(9.0) / (anchor.ten_db - anchor.fifty_db);
    return slope * (x_db - anchor.fifty_db - margin_db);
}

}  // namespace ultra::rate
