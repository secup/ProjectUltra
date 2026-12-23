#pragma once

// The share of a window's members a rung decodes, from what they read (docs/design/rate.md, The
// share of a window that decodes). One reading is noisy, a window's mean is not: on a steady
// channel the code's own steep curve holds at that mean, on a fading one each member's reading
// does.

#include <array>
#include <cstddef>
#include <optional>
#include <span>

#include "rate/ofdm_anchors.hpp"

namespace ultra::rate {

struct ReadingLaw {
    OfdmAnchor member;  // against one member's reading, its noise included
    OfdmAnchor steady;  // against the mean reading of a steady channel
    double noise_db2;   // the variance of a reading there; 0: not known, the member curve alone
};

using OfdmReadingLaws = std::array<ReadingLaw, kOfdmRungCodes.size()>;

// A geometry's laws, in kOfdmRungCodes order; nullopt for one they were not measured on.
std::optional<OfdmReadingLaws> ofdmReadingLaws(const phy::OfdmGeometry& geometry);

// Of a window's members, how many decode alone and how many of their pairs decode joined.
struct WindowShares {
    double once;
    double twice;
};

// From what the members read, in linear power, finite and above 0, and how many more of them
// arrived as nothing: such a one decodes nothing alone and leaves its pair what the other brings.
WindowShares windowShares(const ReadingLaw& law, std::span<const double> powers,
                          std::size_t missing);

// The shares of a window whose `live` members decode `once` of themselves and `twice` of their
// pairs, each member's pair with a second copy like it included, with `missing` more silent ones.
WindowShares withMissing(WindowShares live_shares, std::size_t live, std::size_t missing);

}  // namespace ultra::rate
