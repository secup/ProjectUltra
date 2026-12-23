#pragma once

// The time a rung takes to finish what a sender still owes (docs/design/rate.md, The end of the
// file is counted in bursts): near its end a transfer is a few whole turns, and one lost frame
// costs another turn whatever the steady rate says.

#include <cstddef>
#include <vector>

#include "rate/frame_sends.hpp"

namespace ultra::rate {

// The bursts a sender makes at a rung.
struct RungBursts {
    double member_s = 0.0;    // one member's air
    double overhead_s = 0.0;  // a turn's other time: the burst's head, the ACK, the turnarounds
    // The fewest members a burst carries when k frames are owed in all, fewest[k - 1], k from 1 to
    // the window. Empty: the band carries no data at this rung.
    std::vector<std::size_t> fewest{};

    std::size_t window() const { return fewest.size(); }
};

struct FramesOwed {
    std::size_t fresh = 0;  // no copy held
    std::size_t held = 0;   // at least one failed copy held; a window's at most
    // Decoded frames the sender does not know of: they take their slots in the next burst, after
    // the frames owed and before any copy.
    std::size_t unreported = 0;
};

// Expected seconds until every frame is decoded. Each turn sends the held frames first, then fresh
// ones, up to the window. The last burst takes the length that costs least from its fewest members
// up, its frames going round again in the slots left. +inf where a frame never decodes.
double finishSeconds(const RungBursts& rung, const FrameSends& sends, FramesOwed owed);

}  // namespace ultra::rate
