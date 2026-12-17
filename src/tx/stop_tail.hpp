#pragma once

// The streamed burst's safe stop (tx.md, The safe stop): what a key-down sends after a released
// prefix when it must end there (its next core refused, or its render late). A hard cut would put a
// step on the air, the analytic signal's log singularity, splatter past the band. The stop fades
// the burst out as a correction through the band filter: the prefix is exact (no sample before the
// boundary changes), the change is in band by construction. Past the fade's reach what is left is
// the burst's residue outside the filter (x - Hx), already part of the whole burst's emission: the
// same fade takes it to zero, so the tail ends without a step.

#include <cstddef>
#include <span>
#include <vector>

namespace ultra::tx {

// The samples from `boundary` that end `audio` (a filtered, limited burst; zeros past its end)
// there: x + h * c, c = (w - 1) x from boundary + D (D the taps' half), w a raised cosine over the
// taps' length K falling from 1 to 0, then the residue x - Hx under the same fade; 2 D + 2 K
// samples. With no taps, nothing (the burst stops at
// the boundary as it is).
std::vector<float> stopTail(std::span<const float> audio, std::size_t boundary,
                            std::span<const float> taps);

// stopTail's length for a band of `taps` taps: 2 D + 2 K, none with no taps.
constexpr std::size_t stopTailSamples(std::size_t taps) {
    return taps == 0 ? 0 : 2 * ((taps - 1) / 2) + 2 * taps;
}

}  // namespace ultra::tx
