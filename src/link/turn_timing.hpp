#pragma once

// When each side of a burst exchange keys (docs/design/link.md), from the protocol's reply rule
// (wire/reply_timing.hpp). The receiver's ACK answers the burst, and the sender's next burst
// answers the ACK, by the same rule.

#include "base/sample_time.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::link {

// The replier's not_before: `end` is its reading of the transmission's end on its own clock,
// `deaf_after` the deaf-after the transmitting station announced. The guard covers the reading's
// error (either way) and the clock offset, so the reply never starts while that station is deaf.
constexpr SampleTime replyNotBefore(SampleTime end, SampleTime deaf_after) {
    return end + deaf_after + wire::kReplyGuard;
}

struct ReplyWindow {
    SampleTime earliest;
    SampleTime latest;
};

// The path's round trip at its longest: the waiting station hears a reply up to this much later
// than its own clock alone would place it (wire::kMaxPropagation, each way).
inline constexpr SampleTime kRoundTrip = 2 * wire::kMaxPropagation;

// Where the waiting station looks for the reply's start: `end` is its own transmission's end on its
// own clock, `deaf_after` what it announced. The replier read that end within the guard either way
// and starts within `slack` of its not_before, and the path adds its round trip (0 to kRoundTrip),
// so the start, as heard, lies in [end + deaf_after, end + deaf_after + 2 G + slack + kRoundTrip].
// The slack is the protocol's answer envelope; session's tests give less
// (session::CallSettings::reply_slack).
constexpr ReplyWindow replyWindow(SampleTime end, SampleTime deaf_after,
                                  SampleTime slack = wire::kMaxAnswerLateness) {
    return {.earliest = end + deaf_after,
            .latest = end + deaf_after + 2 * wire::kReplyGuard + slack + kRoundTrip};
}

// How many starts the protocol's reply window holds (its latest less its earliest, plus one): what
// a receiver searching it for a reply's first frame covers.
constexpr SampleTime replyWindowStarts(SampleTime slack = wire::kMaxAnswerLateness) {
    const ReplyWindow window = replyWindow(0, 0, slack);
    return window.latest - window.earliest + 1;
}

// When a station that may have answered as late as `window` allows hears again: an answer of
// `answer_samples` started at the window's latest, then its sender's deaf-after and the guard. The
// bound a waiter keeps after a window it could not read.
constexpr SampleTime afterLatestAnswer(const ReplyWindow& window, SampleTime answer_samples,
                                       SampleTime deaf_after) {
    return replyNotBefore(window.latest + answer_samples, deaf_after);
}

}  // namespace ultra::link
