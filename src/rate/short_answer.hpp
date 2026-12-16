#pragma once

// The data rung a short call's answer names (docs/design/rate.md, The short call's rung). The
// caller's coded control frame (frame 3, the ShortConnect) is the answerer's one reading of the
// channel before the first burst: its soft bits' information per coded bit reads every rung of
// its own modulation through the measured curves (a coded bit carries the same energy on every
// spread frame, phy's one spreading factor). The pick is the controller's rule, most expected
// goodput, taken on that reading less a proposed margin; the controller climbs from there on the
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

// The margin's scale, the standard normal's 0.95 quantile. A proposed margin, not a confidence
// bound: it would be a one-sided 95 % bound only for independent bits, and a frame's are not (the
// spread demodulator's channel track spans slots, so a fade moves many bits at once). Its coverage
// of the first DATA burst is measured in the short call's study (rate.md).
inline constexpr double kMarginZ = 1.6448536269514722;

// The frame's bit information less the proposed margin, never below 0: kMarginZ times
// 1 / (2 sqrt(N)), the most a mean of N independent values in [0, 1] errs by in standard
// deviation (224 bits: 0.055 below the reading; 336: 0.045).
double lowerBitInformation(const CallReading& call);

// Among the robust rungs of the call's modulation, the one of most expected goodput
// (full_rate times decodeOdds) at lowerBitInformation; the most robust of them when none does
// better. Always one of those rungs, never kNoRung: the modulation must carry a robust rung.
RungCode shortAnswerRung(const CallReading& call, const FullRate& full_rate);

}  // namespace ultra::rate
