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

// How much of the readings' spread is the channel's, 0 (steady) to 1. Few readings say little: a
// weak prior holds the channel to fade.
double fadingShare(const ReadingLaw& law, std::span<const double> readings_db);

// The share of the sends that decode whose readings these are, members or joined pairs of them:
// `fading` is their window's share, of `members` readings.
double decodedShare(const ReadingLaw& law, std::span<const double> readings_db, double fading,
                    std::size_t members);

}  // namespace ultra::rate
