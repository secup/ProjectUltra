#pragma once

// Which rate controller runs a call's receiver (docs/design/rate.md, The crossing and the connect
// pick): both live for the call, and the active one is the settled rung's side. A burst settling
// a rung of the other side hands the call over. A crossing up is judged here, once:
// - failed when a drop back across comes before the OFDM side holds a window of its own, or when
//   the command to cross is still outstanding as a robust burst settles (the sender never came,
//   or came and stepped back on probation; a lost ACK counts the same), which retires it;
// - held once the OFDM side has settled a full window (rate::kOfdmWindowBursts, the entering
//   burst its first) with an accepted DATA member among them.

#include <cstddef>
#include <optional>

#include "base/rung.hpp"

namespace ultra::engine {

// What one settled burst asks, applied in this order: the robust side told a crossing failed or
// held, the outstanding command retired, then the side entered at its rung.
struct SideChange {
    bool crossing_failed = false;
    bool crossing_held = false;
    bool retire_command = false;
    std::optional<RungCode> enter;  // the newly active side, at this rung

    bool operator==(const SideChange&) const = default;
};

class ControllerSide {
   public:
    // The side of `first`, the call's first rung.
    explicit ControllerSide(RungCode first);

    bool ofdm() const { return ofdm_; }
    // A closed burst proved `rung` (a decoded descriptor or member); `accepted`: a DATA member of
    // it decoded and wire took it.
    SideChange settle(RungCode rung, bool accepted);
    // The command outstanding once a burst's wish is in (link's RungCommander::ackRung): a
    // crossing up, commanded on the robust side, is pending until a burst settles.
    void commanded(RungCode outstanding);

   private:
    struct Trial {
        std::size_t settled = 0;
        bool accepted = false;
    };
    SideChange enter(RungCode rung, bool ofdm, bool accepted);
    // The trial held once a full window settled with an accepted DATA member: ends it.
    SideChange heldIfWhole(SideChange change);

    bool ofdm_;
    bool attempt_ = false;        // a crossing-up command outstanding since an earlier burst
    std::optional<Trial> trial_;  // a crossing up on trial
};

}  // namespace ultra::engine
