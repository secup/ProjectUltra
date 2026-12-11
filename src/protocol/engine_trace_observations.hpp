#pragma once
// What a receiver knew when it composed each tone ACK, read from an engine trace (L7 slice 7, step
// D1; docs/L7_SHADOW_MODE_DESIGN.md). One LinkObservation per OutToneAck, paired with the word that
// ACK carried: the input a shadow rate decider gets, beside the decision production made on it.
//
// Offline only: nothing in the product reads this. The SNR fields are TODAY's readings (legacy
// scales) mapped onto the design's two quantities as far as the traces allow:
//   channel SNR    MC-DPSK: the frame's physical reading (ChannelQuality.physical_db).
//                  OFDM: the LTS meter's per-frame reading is not recorded -> channel_valid false
//                  (MISSING_INPUT until the one-scale SNR rework adds a FrameSnr record).
//   decoding SNR   MC-DPSK: the reading when it was data-aided (routed only for a decoded frame).
//                  OFDM: the frame's decision-directed EVM SNR (FrameEvms).
// Doppler: the coherence estimator's (ChannelCoherence), not the Wiener per-frame estimate (not
// exported yet). Selectivity: not recorded -> UNDETERMINED.

#include "protocol/engine_trace.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/types.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace ultra {
namespace protocol {
namespace trace {

enum class ChannelSnrSource : uint8_t { None, McDpskPhysical, OfdmLts };
enum class DecodingSnrSource : uint8_t { None, McDpskDataAided, OfdmEvm };
enum class SnrCensor : uint8_t { None, AtCeiling };

struct FrameSnr {
    bool channel_valid = false;
    float channel_db = 0.0f;
    ChannelSnrSource channel_src = ChannelSnrSource::None;
    SnrCensor channel_censor = SnrCensor::None;
    bool decoded = false;  // its CRC passed
    bool decoding_valid = false;
    float decoding_db = 0.0f;
    DecodingSnrSource decoding_src = DecodingSnrSource::None;
};

struct Impairments {
    bool fading_valid = false;
    float fading_index = 0.0f;  // the latest MC-DPSK reading's (the OFDM path records none)
    bool coherence_valid = false;
    float coherence_score = 0.0f;
    bool doppler_valid = false;
    float doppler_hz = 0.0f;
    bool selectivity_valid = false;  // never, in today's traces
};

enum class ObservationEvent : uint8_t {
    OfdmGroup,        // a BurstGroup: its frames, mask and geometry
    AnchoredNoGroup,  // an anchored burst whose group never decoded (k = 0 of unknown M)
    McDpskFrames,     // the MC-DPSK frames since the previous ACK
    Other,            // an ACK with no receive event before it (a repeat, a timer)
};

struct LinkObservation {
    uint64_t t_ms = 0;
    ObservationEvent event = ObservationEvent::Other;
    // The session's data mode at the time (OutDataModeChanged / OutWaveformCrossing /
    // DescriptorModeChange / RxWaveform, as the trace announced them).
    WaveformMode waveform = WaveformMode::MC_DPSK;
    Modulation mod = Modulation::AUTO;
    CodeRate rate = CodeRate::AUTO;
    int cw = 0;
    // The group (OfdmGroup) or the frames (McDpskFrames).
    uint16_t group_seq = 0;
    uint8_t frames_m = 0;      // group size (0: unknown)
    uint8_t delivered_k = 0;
    uint16_t mask = 0;
    bool all_ok = false;
    bool geometry_proven = false;
    bool payload_seen = false;  // AnchoredNoGroup
    bool upper_rung_margin = false;  // MC-DPSK: McDpskMargin
    std::vector<FrameSnr> frames;
    // The OFDM group's raw per-frame inputs, as the rate authority consumes them (not printed):
    // EVM SNR (dB, NaN unmeasured), per-carrier readings, within-frame lag-1 autocovariance.
    std::vector<float> frame_evm_db;
    std::vector<FrameCarrierReadings> frame_carriers;
    std::vector<float> frame_tcv;
    bool channel_measured = false;  // BurstChannelMeasured before this ACK
    bool crossed_to_ofdm = false;   // a waveform crossing to wideband OFDM before this ACK (the
                                    // follow restarts the OFDM rate state, as at connect)
    Impairments imp;
    bool rx_level_valid = false;
    int rx_level_verdict = 0;
    bool content_complete = false;  // a whole file/message was delivered before this ACK
    // What production sent (ack_group: the ACK's own group number; group_seq above is the
    // burst's, the descriptor's sequence).
    uint16_t ack_group = 0;
    uint8_t ack_word = 0;
    bool ack_nack = false;
    uint8_t ack_advisory = 0;
    bool ack_complete = false;
};

std::vector<LinkObservation> extractObservations(const std::vector<Record>& records);

// One line per observation for goldens and reports (fixed formatting, LF only).
std::string describeObservation(const LinkObservation& o);

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
