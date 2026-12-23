#pragma once

// The time a rung takes to finish what a sender still owes (docs/design/rate.md, The end of the
// file is counted in bursts): near its end a transfer is a few whole turns, and one lost frame
// costs another turn whatever the steady rate says.

#include <cstddef>

namespace ultra::rate {

struct RungTurns {
    std::size_t window;    // the members of a full burst
    double member_s;       // one member's air
    double overhead_s;     // a turn's other time: the burst's head, the ACK, the turnarounds
    double first_fails;    // the chance a frame's first copy fails
    double another_fails;  // the chance the next copy fails too, joined with those held
};

struct FramesOwed {
    std::size_t fresh;  // no copy held
    std::size_t held;   // at least one failed copy held
};

// Expected seconds until every frame is decoded, each turn sending the held frames first, then
// fresh ones, up to the window; +inf where a held frame never decodes.
double finishSeconds(const RungTurns& rung, FramesOwed owed);

}  // namespace ultra::rate
