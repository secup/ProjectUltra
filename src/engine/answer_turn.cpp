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

SampleTime firstPlayableStart(Threading threading, SampleTime take_until, SampleTime period) {
    return take_until - (threading == Threading::Threads ? 2 : 1) * period;
}

bool keysBy(const audio::KeyingTiming& keying, SampleTime not_before, SampleTime end) {
    const SampleTime lead_in =
        keying.method == audio::KeyingMethod::Vox ? keying.vox_attack + kVoxLeadInMargin : 0;
    const SampleTime wanted = not_before - keying.output_latency - lead_in;
    return end + keyLead(keying) > wanted;
}

void dropLateAcks(std::deque<AckJob>& acks, const audio::KeyingTiming& keying, SampleTime from) {
    const SampleTime soonest = soonestFrameStart(keying, from);
    while (!acks.empty() && soonest > acks.front().not_before + wire::kMaxAnswerLateness)
        acks.pop_front();
}

AnswerStep nextAnswer(std::deque<AckJob>& acks, const audio::KeyingTiming& keying,
                      SampleTime first_playable, SampleTime take_until, bool ready) {
    dropLateAcks(acks, keying, first_playable);
    if (acks.empty()) return AnswerStep::None;
    if (!ready || !keysBy(keying, acks.front().not_before, take_until)) return AnswerStep::Wait;
    return AnswerStep::Key;
}

}  // namespace ultra::engine
