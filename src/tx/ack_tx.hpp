#pragma once

// The tone ACK as the air carries it: the one place that says which code carries it and how long
// it lasts, so link, rx and the engine never recompute either (docs/design/phy.md, Tone ACK).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "tx/peak_control.hpp"
#include "wire/ack_word.hpp"

namespace ultra::tx {

// Both stations use the same code and end time. Link measures from the start of the rendered
// audio. The receiver measures from the first sync sample, after the lead-in.
struct AckShape {
    fec::CodeSpec code;
    SampleTime rendered_samples;
    SampleTime sync_to_end;
};

// The rung of the burst being acknowledged selects one shape on the call's band, whose tones last
// twice as long at 500 Hz. The command in the ACK applies to the next burst. kNoRung takes the full
// ACK.
const AckShape& ackShapeFor(Band band, RungCode acknowledged);

// The half-length coded word, with the full sync. Only measured rungs may use it.
const AckShape& shortAckShape(Band band);

// Where the sync's first sample lies in renderAck's audio: peak control's lead-in comes first, so
// an ACK keyed at its not_before puts nothing on the air before it, and its sync that much later.
inline constexpr std::size_t kAckLeadSamples = kPeakControlTailSamples;

// Move both bounds of link's audio window to the sync window the receiver searches.
constexpr SampleTime ackSyncOfAudioStart(SampleTime audio_start) {
    return audio_start + static_cast<SampleTime>(kAckLeadSamples);
}

// The ACK's audio on `band`, whose `shape` it is: `word` sealed under `key` (wire::ackKey for the
// call), coded, then the sync and its tone symbols. Their constant envelope sets a unity clip
// ratio. Peak control removes the analytic overshoot at the tone boundaries and scales the result
// to the requested peak.
std::vector<float> renderAck(Band band, const wire::AckWord& word, std::uint32_t key,
                             const AckShape& shape, double peak);

}  // namespace ultra::tx
