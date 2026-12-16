#include "rate/short_answer.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

#include "rate/decode_odds.hpp"

namespace ultra::rate {

double lowerBitInformation(const CallReading& call) {
    assert(call.air_bits > 0);
    const double spread = 0.5 / std::sqrt(static_cast<double>(call.air_bits));
    return std::max(call.bit_information - kMarginZ * spread, 0.0);
}

RungCode shortAnswerRung(const CallReading& call, const FullRate& full_rate) {
    const double lower = lowerBitInformation(call);
    RungCode best = kNoRung;
    double best_goodput = -1.0;        // every goodput is >= 0: the first rung is taken
    for (const Rung& rung : kRungs) {  // slowest first: a tie keeps the more robust
        if (rung.modulation != call.modulation || !robustCurves(rung.code)) continue;
        const FrameReading reading{.rung = rung.code,
                                   .bit_information = lower,
                                   .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                                   .decoded = false};
        const double goodput = full_rate(rung.code) * decodeOdds(reading, rung.code);
        if (goodput > best_goodput) {
            best = rung.code;
            best_goodput = goodput;
        }
    }
    assert(best != kNoRung);
    return best;
}

std::size_t shortControlCode(const CallReading& heard, std::span<const CodeOption> options) {
    assert(!options.empty());
    const double lower = lowerBitInformation(heard);
    const auto rate = [](const CodeOption& option) {
        return static_cast<double>(option.info_bits) / static_cast<double>(option.air_bits);
    };
    std::size_t robust = 0;
    std::size_t chosen = options.size();  // none assured yet
    for (std::size_t i = 0; i < options.size(); ++i) {
        if (rate(options[i]) < rate(options[robust])) robust = i;
        const bool assured = lower >= rate(options[i]) + kShortCodeGap;
        if (assured && (chosen == options.size() || options[i].air_bits < options[chosen].air_bits))
            chosen = i;
    }
    return chosen == options.size() ? robust : chosen;
}

}  // namespace ultra::rate
