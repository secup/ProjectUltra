#pragma once

// An answer past its turn (docs/design/link.md, ACK timing): an ACK not yet handed to Playout
// whose frames could no longer reach the air within the protocol's answer envelope is dropped.
// The sender stopped listening for it; keyed that late it would land on the sender's next burst.

#include <deque>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "engine/data_receiver.hpp"

namespace ultra::engine {

inline constexpr SampleTime kVoxLeadInMargin = 480;  // 10 ms beyond the attack

// How far the audio follows the key: under PTT the command and the T/R relay must reach the radio
// first (the card's output latency already delays the audio); VOX keys on the audio itself.
SampleTime keyLead(const audio::KeyingTiming& keying);

// The soonest a key-down handed over in the period from card position `from` can put its frames
// on the air: Playout keys at a period's start, the audio follows by the key lead, the VOX
// lead-in comes before the frames, and the output latency carries them to the radio.
SampleTime soonestFrameStart(const audio::KeyingTiming& keying, SampleTime from);

// Drops every ACK at the head of `acks` that could no longer start within its turn when handed
// over from `from`, whether or not Playout is free: a busy transmitter only makes it later. One
// still in time stays, and those behind it.
void dropLateAcks(std::deque<AckJob>& acks, const audio::KeyingTiming& keying, SampleTime from);

}  // namespace ultra::engine
