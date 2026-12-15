#pragma once

// The tone ACK as the air carries it: the one place that says which code carries it and how long
// it lasts, so link, rx and the engine never recompute either (docs/design/phy.md, Tone ACK).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/ack_shape.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "tx/peak_control.hpp"
#include "wire/ack_word.hpp"

namespace ultra::tx {

// The ACK block's code: wire's sealed word (56 bits), turbo-coded to phy's 240 air bits (rate
// 7/30). rx's AckReceiver takes the same spec.
inline constexpr fec::CodeSpec kAckCode{.info_bits = wire::kAckBlockBytes * 8,
                                        .air_bits = phy::ackAirBits(AckShape::Full)};

// Where the sync's first sample lies in renderAck's audio: peak control's lead-in comes first, so
// an ACK keyed at its not_before puts nothing on the air before it, and its sync that much later.
inline constexpr std::size_t kAckLeadSamples = kPeakControlTailSamples;

// Two start samples (Codex on #131): link bounds when the rendered AUDIO starts
// (link::replyWindow); rx's AckReceiver reports where the SYNC starts (timed on the whole word when
// a word clears noise's level, else on the sync's tones: rx.md), searching starts to a quarter
// symbol past its window. So rx's window is link's with both ends moved by the lead, and the ACK's
// end on the air is its detected sync plus what follows it, never the sync plus the whole rendered
// length.
constexpr SampleTime ackSyncOfAudioStart(SampleTime audio_start) {
    return audio_start + static_cast<SampleTime>(kAckLeadSamples);
}

// The ACK's audio: `word` sealed under `key` (wire::ackKey for the call), coded, then the sync and
// its 16-FSK symbols peak-controlled as a robust 16-FSK frame is (one rule per modulation: the
// tones' analytic envelope overshoots by up to 29 % at symbol boundaries, which a real PA turns
// into splatter). Its analytic envelope's peak is `peak`.
std::vector<float> renderAck(const wire::AckWord& word, std::uint32_t key, double peak);

// Samples renderAck puts on the air: the lead-in, the sync and symbols, the tail. The ACK
// sender's own key-down and the burst sender's wait after a missed ACK (link) use it.
SampleTime renderedAckSamples();

// The ACK's end on the air (its tail's last sample) from its sync's detected start: the sync,
// the symbols and the tail, 74,752 samples on.
SampleTime ackEndOfSync(SampleTime sync_start);

}  // namespace ultra::tx
