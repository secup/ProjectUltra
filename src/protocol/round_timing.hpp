#pragma once

// round_timing - how long one half-duplex DATA round takes, term by term (ARCHITECTURE_PLAN L6).
//
// A round is: the sender keys a burst; the receiver hears it to its end, decodes, holds its
// response, and keys one tone ACK; the sender hears that ACK to its end. The sender's
// retransmission timeout (RTO) is that round plus a guard. Every term is a named quantity read
// from one place:
//   burst       ultra::airtime (exact to the sample, CTest Airtime) inside its keying;
//   rx_response the receiver's group-timeout envelope after the burst ends;
//   decode      the receiver's decode lag behind live audio;
//   ack         the returning tone ACK at the symbol length the round prices;
//   guard       the audio chain and scheduling slack.
//
// The tone ACK and the RTO are coupled: the receiver picks the longest ACK symbol that still ends
// before the sender's resend (toneAckSymbolMsCapSinceAnchor). So the ACK term is the ACK budget the
// sender grants, not a guess at what the receiver sends.
//
// T1 (2026-12-10): the module and its comparison test. T2 (identity): the wideband consumers read
// the legacy forms at the end of this header.

#include "ultra/airtime.hpp"

#include <cstdint>

namespace ultra::protocol::round_timing {

// The receiver's group-timeout envelope after a burst's end: it answers a group whose tail it never
// heard (a lost last frame or descriptor) once the frames it expected have had their airtime again,
// half of it, plus a fixed 3 s (StreamingDecoder's accumulateBurstFrames budget: remaining x 1.5 +
// 3000 ms from the first frame's decode, which lands remaining / 2 + 3000 ms after the burst's end).
// A clean group is answered at its end (~0 ms, rig-measured over 124 groups); the envelope is the
// worst case the sender must wait out.
inline constexpr uint32_t kReceiverResponseFixedMs = 3000;
uint32_t receiverResponseMs(uint64_t remaining_data_samples);

// The receiver's decode lag behind live audio: half the longest frame (a frame decodes after it
// ends, and the turbo decode of one frame runs up to about half its airtime), at least 700 ms, plus
// 700 ms of audio-chain round trip (two ~340 ms soundcard buffer chains).
inline constexpr uint32_t kDecodeLagFloorMs = 700;
inline constexpr uint32_t kAudioChainRoundTripMs = 700;
uint32_t decodeLagMs(uint64_t longest_frame_samples);

// The scheduling slack the wideband round has carried since the burst transport (1500 ms).
inline constexpr uint32_t kRoundTripGuardMs = 1500;

// The tone ACK the round prices, from its symbol length.
uint32_t toneAckMs(uint32_t ack_symbol_ms);

struct DataRound {
    uint64_t burst_samples = 0;  // the waveform, before the keying
    uint32_t burst_ms = 0;       // keyed: lead-in, waveform, tail (and a VOX hang)
    uint32_t rx_response_ms = 0;
    uint32_t decode_ms = 0;
    uint32_t ack_ms = 0;
    uint32_t guard_ms = 0;
    uint32_t rto_ms = 0;  // the sum: from the sender's key-up to its resend
};

// One DATA round of `burst`, keyed as `keying`, its ACK priced at `ack_symbol_ms`.
DataRound dataRound(const airtime::BurstShape& burst, const airtime::Keying& keying,
                    uint32_t ack_symbol_ms);

// The same round for a burst already built: its waveform's actual sample count, its frames after
// the first, and its longest frame (what the encoder returned, not a model of it).
DataRound dataRoundForSamples(uint64_t waveform_samples, uint64_t remaining_data_samples,
                              uint64_t longest_frame_samples, const airtime::Keying& keying,
                              uint32_t ack_symbol_ms);

// ---------------------------------------------------------------------------------------------
// T2 (2026-12-10, identity): the wideband rounds exactly as connection_policy priced them before
// round_timing, every term named. The consumers read these; each RTO is bit-identical to the old
// formula (CTest RoundTiming holds a frozen copy of it). The legacy_* terms are what T2b replaces
// with the measured response tail and a derived guard; they stay until the measurement covers the
// low-SNR rounds (long ACK symbols) where the old slack is what the ACK ends inside.
// Inline: connection_policy's header-only consumers call them.

// The two ms-domain terms, on already-rounded durations (the samples forms above round first).
inline uint32_t receiverResponseFromMs(uint32_t remaining_data_ms) {
    return remaining_data_ms / 2u + kReceiverResponseFixedMs;
}
inline uint32_t decodeLagFromMs(uint32_t longest_frame_ms) {
    return (longest_frame_ms / 2u > kDecodeLagFloorMs ? longest_frame_ms / 2u : kDecodeLagFloorMs) +
           kAudioChainRoundTripMs;
}

struct LegacyWideRound {
    uint32_t burst_ms = 0;        // keyed burst as the caller's wire model prices it
    uint32_t rx_response_ms = 0;  // the receiver's group-timeout envelope (window form: 0)
    uint32_t decode_ms = 0;
    // The returning ACK priced as a control frame (the burst form: QPSK R1/4 1-CW; the window form:
    // at the data rung). The tone ACK it stands for lasts 34 x symbol_ms (0.4-6.8 s).
    uint32_t legacy_control_ack_ms = 0;
    // The window form's SACK-coalesce hold (max(configured, modelled)); 0 on the burst form.
    uint32_t legacy_sack_hold_ms = 0;
    uint32_t guard_ms = 0;
    // A second full anchor (1.2 s) reserved for a multi-frame burst the encoder sends warm, and
    // the floor of the window form: slack the long tone ACKs have been ending inside.
    uint32_t legacy_anchor_slack_ms = 0;
    uint32_t legacy_floor_ms = 0;
    uint32_t rto_ms = 0;
};

// The burst-transport round (unifiedBurstAckTimeoutFromPhysicalGeometryMs).
inline LegacyWideRound wideBurstRoundAsPricedToday(uint32_t keyed_burst_ms,
                                                   uint32_t remaining_data_ms,
                                                   uint32_t longest_frame_ms,
                                                   uint32_t legacy_control_ack_ms,
                                                   uint32_t legacy_anchor_slack_ms) {
    LegacyWideRound r;
    r.burst_ms = keyed_burst_ms;
    r.rx_response_ms = receiverResponseFromMs(remaining_data_ms);
    r.decode_ms = decodeLagFromMs(longest_frame_ms);
    r.legacy_control_ack_ms = legacy_control_ack_ms;
    r.guard_ms = kRoundTripGuardMs;
    r.legacy_anchor_slack_ms = legacy_anchor_slack_ms;
    const uint64_t total = static_cast<uint64_t>(r.burst_ms) + r.rx_response_ms + r.decode_ms +
                           r.legacy_control_ack_ms + r.guard_ms + r.legacy_anchor_slack_ms;
    r.rto_ms = static_cast<uint32_t>(total < 0xFFFFFFFFull ? total : 0xFFFFFFFFull);
    return r;
}

// The windowed round (computeWideOFDMAckTimeoutMs): no response envelope or guard, a SACK hold,
// and a floor.
inline LegacyWideRound wideWindowRoundAsPricedToday(uint32_t burst_ms,
                                                    uint32_t legacy_control_ack_ms,
                                                    uint32_t legacy_sack_hold_ms,
                                                    uint32_t longest_frame_ms,
                                                    uint32_t legacy_floor_ms) {
    LegacyWideRound r;
    r.burst_ms = burst_ms;
    r.decode_ms = decodeLagFromMs(longest_frame_ms);
    r.legacy_control_ack_ms = legacy_control_ack_ms;
    r.legacy_sack_hold_ms = legacy_sack_hold_ms;
    r.legacy_floor_ms = legacy_floor_ms;
    const uint32_t sum = r.burst_ms + r.legacy_control_ack_ms + r.legacy_sack_hold_ms + r.decode_ms;
    r.rto_ms = sum > legacy_floor_ms ? sum : legacy_floor_ms;
    return r;
}

}  // namespace ultra::protocol::round_timing
