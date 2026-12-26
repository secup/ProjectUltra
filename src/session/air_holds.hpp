#pragma once

// The air this station still owes others once a call is over (docs/design/session.md): nothing of
// its own keys before freeAt(), whatever call follows. Air time.

#include <algorithm>
#include <optional>

#include "base/sample_time.hpp"
#include "link/turn_timing.hpp"
#include "wire/station.hpp"

namespace ultra::session {

class AirHolds {
   public:
    // An answer or a reply someone may still send.
    void hold(SampleTime until) { held_ = std::max(held_, until); }

    // The span of a grant whose call this station has left; the peer's word on the turn, or its own
    // end of the call, gives it back.
    void holdForGrant(SampleTime until) { granted_ = std::max(granted_, until); }
    void grantOver() { granted_ = 0; }

    // The Ident a station may still send behind this one's Disconnect or closing Ident, started by
    // `start_by` and over by `until`; `from` unknown: nothing heard ends the wait. That station is
    // deaf for `deaf_after` past it.
    void awaitIdent(const std::optional<wire::Callsign>& from, SampleTime start_by,
                    SampleTime until, SampleTime deaf_after) {
        ident_ = {from, start_by, until, deaf_after};
    }
    // Whether that is the one starting at `start`: a later one says nothing of the frame before.
    bool awaits(const wire::Callsign& from, SampleTime start) const {
        return ident_.from == from && start <= ident_.start_by;
    }
    // Whose; no station once it cannot come any more.
    wire::StationHash identFrom() const {
        return ident_.from ? wire::hashCallsign(*ident_.from) : wire::kNoStation;
    }
    // An Ident was heard.
    void identHeard(const wire::Callsign& from, SampleTime start, SampleTime end) {
        if (awaits(from, start)) endIdent(from, link::replyNotBefore(end, ident_.deaf_after));
    }
    // That station's Connect carries its callsign in the Ident's place, and its answer may start at
    // `due`. By callsign, not address: two stations can share one.
    void calledBy(const wire::Callsign& caller, SampleTime due) { endIdent(caller, due); }
    // That station grants the turn again, and may be answered at `due`: it heard nothing to answer
    // with an Ident.
    void grantedBy(wire::StationHash granter, SampleTime due) {
        if (ident_.from && identFrom() == granter) endIdent(*ident_.from, due);
    }
    void advance(SampleTime decided_through) {
        if (decided_through > ident_.until) ident_.from.reset();
    }

    SampleTime freeAt() const { return std::max({held_, granted_, ident_.until}); }

   private:
    void endIdent(const wire::Callsign& from, SampleTime free_at) {
        if (ident_.from != from) return;
        ident_.until = std::min(ident_.until, free_at);
        ident_.from.reset();
    }

    struct AwaitedIdent {
        std::optional<wire::Callsign> from;
        SampleTime start_by = 0;
        SampleTime until = 0;
        SampleTime deaf_after = 0;
    };
    SampleTime held_ = 0;
    SampleTime granted_ = 0;
    AwaitedIdent ident_;
};

}  // namespace ultra::session
