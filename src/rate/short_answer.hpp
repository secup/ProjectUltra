#pragma once

// The data rung a short call's answer names (docs/design/rate.md, The short call's rung). The
// caller's coded control frame (frame 3, the ShortConnect) is the answerer's one reading of the
// channel before the first burst: its soft bits' information per coded bit reads every rung of
// its own modulation through the measured curves (a coded bit carries the same energy on every
// spread frame, phy's one spreading factor). The pick is the controller's rule, most expected
// goodput, taken on that reading's lower confidence bound; the controller climbs from there on the
// call's own DATA readings.

#include <cstddef>

#include "base/rung.hpp"
#include "rate/robust_rate.hpp"

namespace ultra::rate {

// The caller's coded control frame as read: its modulation, rx's FrameEvidence::bit_information,
// and its code's air bits (the reading's sample size).
struct CallReading {
    Modulation modulation;
    double bit_information;
    std::size_t air_bits;
};

// The one-sided 95 % lower bound: the standard normal's 0.95 quantile.
inline constexpr double kLowerBoundZ = 1.6448536269514722;

// The frame's bit information at its lower bound, never below 0. Each coded bit's information lies
// in [0, 1], so its variance is at most 1/4 and the mean of N bits errs by at most 1 / (2 sqrt(N))
// in standard deviation: no fitted constant (224 bits: 0.055 below the reading; 336: 0.045).
double lowerBitInformation(const CallReading& call);

// Among the robust rungs of the call's modulation, the one of most expected goodput
// (full_rate times decodeOdds) at lowerBitInformation; the most robust of them when none does
// better. Always one of those rungs, never kNoRung: the modulation must carry a robust rung.
RungCode shortAnswerRung(const CallReading& call, const FullRate& full_rate);

}  // namespace ultra::rate
