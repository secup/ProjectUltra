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
    return std::max(call.bit_information - kLowerBoundZ * spread, 0.0);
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

}  // namespace ultra::rate
