#pragma once

// When a reply may start on the air: the protocol's two constants every station keys by, the
// CONNECT exchange's (session) and every burst's ACK and the burst after it (link) alike.

#include "base/sample_time.hpp"

namespace ultra::wire {

// The guard G on a reply's start: the receiver's error on a frame's end, and the clock offset.
inline constexpr SampleTime kReplyGuard = 480;

// The longest one-way propagation delay τ of an HF path, long path included: the Earth's
// circumference (40,030 km) lengthened by the ionospheric hops' geometry (a group path through the
// virtual height, Breit-Tuve: a 4,000 km hop at 350 km is 3.8 % longer than its ground arc), at
// the speed of light: 40,030 km x 1.038 / c = 138.6 ms, 139 ms. A reply is heard 2τ after the
// waiting station's own transmission ends, on top of the replier's own timing; only the waiter's
// window carries it (the replier times from what it heard, τ included).
inline constexpr SampleTime kMaxPropagation = 6672;

// The protocol's answer envelope: every station starts a reply's chirp on the air no later than
// this after the reply's not_before, so every caller waits this long past it. A station's own
// lateness - capture latency, the receiver's decision lag, its decode bound, its control and output
// periods, key-up (PTT command and T/R, or the VOX lead-in) and output latency - is its own to keep
// within it (engine::answerLateness); the caller cannot know the peer's. 1.5 s: the slowest
// supported station (500 ms CAT, 200 ms card buffers each way) needs about 1.2 s; one such wait
// per failed attempt, against a 17 s exchange.
inline constexpr SampleTime kMaxAnswerLateness = 72000;

}  // namespace ultra::wire
