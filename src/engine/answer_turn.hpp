#pragma once

// An answer past its turn (docs/design/link.md, ACK timing): an ACK not yet handed to Playout
// whose frames could no longer reach the air within the protocol's answer envelope is dropped:
// past it the answer has lost its guarantee of landing in the sender's window. This screen is
// before the handoff; one handed over in time that a lagging control thread or callback would
// key late is caught by Playout at its actual start (KeyDown::latest_start), and never keyed.

#include <cstdint>
#include <deque>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "engine/data_receiver.hpp"
#include "engine/station_core.hpp"

namespace ultra::engine {

inline constexpr SampleTime kVoxLeadInMargin = 480;  // 10 ms beyond the attack

// How far the audio follows the key: under PTT the command and the T/R relay must reach the radio
// first (the card's output latency already delays the audio); VOX keys on the audio itself.
SampleTime keyLead(const audio::KeyingTiming& keying);

// The soonest a key-down handed over in the period from card position `from` can put its frames
// on the air: Playout keys at a period's start, the audio follows by the key lead, the VOX
// lead-in comes before the frames, and the output latency carries them to the radio.
SampleTime soonestFrameStart(const audio::KeyingTiming& keying, SampleTime from);

// The first card position a key-down handed over now can play from: Inline's control step runs
// before its period's playout, so that period's start; Threads' looks ahead two periods past the
// card cursor its step read, and the callback at that cursor may take it.
SampleTime firstPlayableStart(Threading threading, SampleTime take_until, SampleTime period);

// Whether Playout, which keys in the last period that still lets the frames start on time, keys a
// job due at `not_before` by the period ending at `end`.
bool keysBy(const audio::KeyingTiming& keying, SampleTime not_before, SampleTime end);

// Drops every ACK at the head of `acks` that could no longer start within its turn when handed
// over from `from`, whether or not Playout is free: a busy transmitter only makes it later. One
// still in time stays, and those behind it.
void dropLateAcks(std::deque<AckJob>& acks, const audio::KeyingTiming& keying, SampleTime from);

// A control step's horizon: a key-down handed over may key in a period ending by `take_until`.
struct AnswerClock {
    Threading threading = Threading::Inline;
    SampleTime take_until = 0;
    SampleTime period = 0;
};

// The answerer's next step. The late heads go first, whether Playout is free or not; then `Wait`
// (Playout busy, or the head not due by the horizon), `Key` the head, or `None` to answer. A
// release just before the first playable period keeps PTT low through it (Playout): the heads
// are judged again from the period after, the first the head could key in.
enum class AnswerStep : std::uint8_t { None, Wait, Key };
AnswerStep nextAnswer(std::deque<AckJob>& acks, const audio::KeyingTiming& keying,
                      const audio::Playout& playout, const AnswerClock& clock);

}  // namespace ultra::engine
