#include "engine/answer_turn.hpp"

#include <algorithm>

#include "wire/reply_timing.hpp"

namespace ultra::engine {

SampleTime keyLead(const audio::KeyingTiming& keying) {
    if (keying.method == audio::KeyingMethod::Vox) return 0;
    return std::max<SampleTime>(0,
                                keying.command_latency + keying.tx_delay - keying.output_latency);
}

SampleTime soonestFrameStart(const audio::KeyingTiming& keying, SampleTime from) {
    const SampleTime lead_in =
        keying.method == audio::KeyingMethod::Vox ? keying.vox_attack + kVoxLeadInMargin : 0;
    return from + keyLead(keying) + lead_in + keying.output_latency;
}

void dropLateAcks(std::deque<AckJob>& acks, const audio::KeyingTiming& keying, SampleTime from) {
    const SampleTime soonest = soonestFrameStart(keying, from);
    while (!acks.empty() && soonest > acks.front().not_before + wire::kMaxAnswerLateness)
        acks.pop_front();
}

}  // namespace ultra::engine
