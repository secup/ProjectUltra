#pragma once

// When a station owes its callsign (docs/design/session.md, Identification): at the end of a
// contact, and inside a long one, where the DATA's sender names itself between two bursts and the
// station it calls names itself in answer.

#include <optional>

#include "base/sample_time.hpp"

namespace ultra::session {

// An Ident heard this long after a call came up asks its callee for its own. Before it, one may be
// the Ident of a caller whose first burst went unanswered, which expects an ACK. Such a caller has
// lost the link by then. Both ends count it from their own setup, the callee's the earlier.
inline constexpr SampleTime kNamingAfter = samplesFromMs(180'000);

// A station's callsign is on the air at least this often while it keys, one interval for every
// station. The two of a call then need no word of each other's.
inline constexpr SampleTime kNamingEvery = samplesFromMs(600'000);

class CallNaming {
   public:
    // A key-down's frames left the air, reported in air order; `named`: whole, with this
    // station's callsign in them.
    void keyed(bool named, SampleTime frame_end) {
        if (named)
            unnamed_since_.reset();
        else if (!unnamed_since_)
            unnamed_since_ = frame_end;
    }
    // It keyed since its callsign was last on the air: it names itself when its call ends.
    bool owed() const { return unnamed_since_.has_value(); }

    void callUp(SampleTime at) {
        up_at_ = at;
        over_ = 0;
        asking_ = false;
    }

    // The sender, its next burst due at `next`: whether it names itself first. `room`: the air
    // until it surely has another chance. The interval counts from its first unnamed key-down.
    // While the callee's answer has not been heard it goes ahead of every burst, but only while
    // the callee answers those (`answered`: the last one): a fade's time is the data's.
    bool due(SampleTime next, SampleTime room, bool answered) const {
        if (!unnamed_since_ || next < up_at_ + kNamingAfter) return false;
        return (asking_ && answered) || next + room > *unnamed_since_ + kNamingEvery;
    }
    // The sender's Ident is queued, its answer over by `bound` at the latest.
    void ask(SampleTime bound) {
        over_ = bound;
        asking_ = true;
    }
    // Its Ident left the air (`over`: when its latest answer is over), or the answer was heard
    // (when its sender hears again).
    void askEnds(SampleTime over) {
        if (asking_) over_ = over;
    }
    void answered(SampleTime over) {
        askEnds(over);
        asking_ = false;
    }
    // Nothing else of the call keys before it.
    SampleTime over() const { return over_; }

    // The callee: whether an Ident starting at `start` asks for its own.
    bool answers(SampleTime start) const { return start >= up_at_ + kNamingAfter; }

   private:
    std::optional<SampleTime> unnamed_since_;
    SampleTime up_at_ = 0;
    SampleTime over_ = 0;
    bool asking_ = false;  // the callee's answer has not been heard
};

}  // namespace ultra::session
