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

// The supported path's round trip. Only the waiting station adds it to the latest start.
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

// The two ends of a turn hand-over as the granter and the grantee announced them.
struct GrantTiming {
    SampleTime granter_deaf_after;
    SampleTime grantee_deaf_after;
    SampleTime burst;   // the grantee's longest first burst, anchored
    SampleTime answer;  // the longest answer to it
    SampleTime grant;   // a Grant's own length
};

// What one unanswered burst of the grantee reserves past its end: the granter's latest answer, and
// until that station hears again.
constexpr SampleTime grantAnswerSpan(const GrantTiming& t) {
    return afterLatestAnswer(replyWindow(0, t.grantee_deaf_after), t.answer, t.granter_deaf_after);
}

// The span S of a grant (link.md, Turn hand-over), from its end on the air: the grantee's first
// burst and one retry, each started at the latest its rules allow, with the answer due to each.
constexpr SampleTime grantSpan(const GrantTiming& t) {
    return replyNotBefore(0, t.granter_deaf_after) +
           2 * (wire::kMaxAnswerLateness + t.burst + grantAnswerSpan(t));
}

// How much longer a span counted on the peer's clock can last on this station's, both clocks up to
// kMaxClockPpm off: S x 2p / (10^6 - p), rounded up.
inline constexpr SampleTime kMaxClockPpm = 200;
constexpr SampleTime clockStretch(SampleTime span) {
    constexpr SampleTime kSlowest = 1'000'000 - kMaxClockPpm;
    return (span * 2 * kMaxClockPpm + kSlowest - 1) / kSlowest;
}

// When the granter may key again after a grant ending at `end` on its own clock that nobody took:
// the grantee read that end within the guard and counted the span on its own clock, both paths lie
// between, and the grantee is deaf past its last key-down.
constexpr SampleTime grantFence(SampleTime end, const GrantTiming& t) {
    const SampleTime span = grantSpan(t);
    return replyNotBefore(end + kRoundTrip + span + clockStretch(span) + wire::kReplyGuard,
                          t.grantee_deaf_after);
}

// The span of a grant's next attempt, as the grantee counts it when it did not hear that Grant: the
// granter keys it only if it read nothing of the turn, and listens either way.
struct NextSpan {
    SampleTime from;   // the granter has keyed it and hears again
    SampleTime until;  // its span's end, at the earliest
};

// `end`: the attempt heard. The granter keys the next once everything up to its fence is decided,
// which a chirp found in the noise can hold up by the burst it might begin.
constexpr NextSpan nextGrantSpan(SampleTime end, const GrantTiming& t) {
    const SampleTime decided = grantFence(end, t) + t.burst + wire::kMaxAnswerLateness;
    return {.from = replyNotBefore(decided + t.grant + wire::kMaxPropagation, t.granter_deaf_after),
            .until = end + grantSpan(t) + t.grant + grantSpan(t)};
}

}  // namespace ultra::link
