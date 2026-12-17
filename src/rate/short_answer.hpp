#pragma once

// The data rung a short call's answer names (docs/design/rate.md, The short call's rung). The
// caller's coded control frame (frame 3, the ShortConnect) is the answerer's one reading of the
// channel before the first burst: its soft bits' information per coded bit reads every rung of
// its own modulation through the measured curves (a coded bit carries the same energy on every
// spread frame, phy's one spreading factor). The pick is the controller's rule, most expected
// goodput, taken on that reading less a proposed margin; the controller climbs from there on the
// call's own DATA readings.

#include <cstddef>
#include <span>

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
RungCode shortAnswerRung(const CallReading& call, const LadderRate& full_rate);

// A code the short call's next frame may take (wire's ControlCode table, as numbers: rate sees
// neither wire nor fec).
struct CodeOption {
    std::size_t info_bits;
    std::size_t air_bits;
};

// What a signature's bit information must exceed a code's rate by for that code to be named: the
// turbo code's finite-length gap, 0.18 (both short-call control codes decode 99 % at bit
// information 0.18 above their rate on calibrated BPSK LLRs: 160/224 at 0.895, 160/336 at 0.65),
// plus the 196-bit reading's spread, 1.645 / (2 sqrt(196)) = 0.06 (docs/design/rate.md, The short
// call's codes). The code pick's one parameter, apart from kMarginZ (the answer's rung): the short
// call's study fits each alone.
inline constexpr double kShortCodeGap = 0.24;

// The code a station names for its peer's next short-call frame (an answer names frame 3's; a
// caller, in frame 3, names frame 4's), read from the frame it just heard (the signature): the
// index of the shortest option whose rate plus kShortCodeGap the reading's bit information
// reaches; the most robust option (the lowest rate) when none does. Every spread air bit carries
// the same energy, so the signature's reading is the next frame's.
std::size_t shortControlCode(const CallReading& heard, std::span<const CodeOption> options);

}  // namespace ultra::rate
