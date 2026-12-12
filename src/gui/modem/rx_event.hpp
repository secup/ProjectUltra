#pragma once

// The receiver's output (ARCHITECTURE_PLAN Layer 5 slice 5, INV-RX-EVENT-001): every decode outcome
// the session acts on is one RxEvent, and each event carries the evidence its consumer reads. Until
// 2026-12-11 the protocol binding read a burst group's evidence (channel SNRs, EVMs, carriers,
// temporal CVs, level verdict, broadband SNR) off the engine DURING the group callback, through
// accessors valid only inside it (groupDecoder()): the reason the receiver had two delivery paths
// and the protocol had to run on the decode threads. An event that carries its evidence can be
// queued; slice 5b drains the stream on one protocol thread.
//
// Slice 5a (this header's first form): ModemEngine::setRxEventSink receives the stream on the thread
// that produced each event, in the order the per-kind callbacks fired before; the per-kind setters
// (setRawDataCallback, setBurstGroupCallback, ...) are views of the same stream.

#include "ultra/snr_reading.hpp"
#include "phy/core/snr_scale.hpp"
#include "ultra/types.hpp"
#include "protocol/frame_v2.hpp"

#include <cstdint>
#include <limits>
#include <variant>
#include <vector>

namespace ultra {
namespace gui {
namespace rx_event {

// A frame decoded and delivered (deliverFrame): its bytes, its own SNR reading (with its fading
// evidence, INV-FADING-EVIDENCE-001), the waveform it decoded on, and the session decoder's Doppler
// verdict at delivery (the channel-quality feed's coherence input).
struct Frame {
    // The station clock (StationClock::ms, the fed audio) when the decoder put the outcome out: the
    // frame's time on the modem clock, captured on the decode thread (INV-RX-THREAD-001), so a
    // delivery that waits behind others keeps it. The fading class pools frames by it.
    int64_t rx_ms = 0;
    Bytes data;
    bool physical_turn_complete = false;
    SnrReading reading;
    bool decoded_mcdpsk = false;
    Modulation mcdpsk_mod = Modulation::AUTO;
    float doppler_score = 0.0f;
    float doppler_hz = 0.0f;
    bool doppler_valid = false;
};

// A present frame that failed, on a connected session's decoder (never the dual-listen listener's):
// no bytes, its own fading evidence and channel reading, for the class decision's unbiased pool
// (survivors alone are the frames the channel let through; the binding feeds it to the session's
// channel class, INV-FADING-VERDICT-001). "Present" is the
// decoder's own proof (StreamingDecoder::setFrameFailedCallback): an OFDM lone frame with decoded
// codewords or an LTS pair above its noise law (frame_evidence); an MC-DPSK frame the rate
// controller counts lost (mcdpsk_mod its rung; AUTO when it failed at every constellation, and then
// no evidence: the waveform's reading is at the session's rung). fading.measured is false where the
// frame's demodulation measured nothing; an MC-DPSK failure carries no channel reading and no
// codeword counts. Burst members ride Group (every member's evidence, frame_mask the decoded ones).
struct FrameFailed {
    int64_t rx_ms = 0;  // as Frame::rx_ms
    FadingEvidence fading;
    snr_scale::ChannelSnr channel;
    bool decoded_mcdpsk = false;
    Modulation mcdpsk_mod = Modulation::AUTO;
    int codewords_ok = 0;
    int codewords_failed = 0;
    bool frame_evidence = false;
    float sync_correlation = 0.0f;
};

// A burst group delivered as a unit, with the delivering decoder's per-member evidence (every member
// the receiver demodulated, decoded or not: frame_mask says which decoded).
struct Group {
    int64_t rx_ms = 0;  // as Frame::rx_ms: the group's delivery (its members arrive together)
    uint16_t group_seq = 0;
    std::vector<Bytes> frames;
    bool all_ok = false;
    float quality = 0.0f;
    uint16_t frame_mask = 0;
    uint8_t group_size = 0;
    bool geometry_proven = false;
    // The delivering decoder's latched fading index, NaN when it measured none.
    float fading_index = std::numeric_limits<float>::quiet_NaN();
    // The session decoder's last OFDM broadband reading when it has one (the OFDM channel has been
    // measured), else its stats' SNR and source.
    bool ofdm_measured = false;
    float snr_db = 0.0f;
    SNRSource snr_source = SNRSource::NONE;
    std::vector<snr_scale::ChannelSnr> channel;
    std::vector<float> evm_snr;
    std::vector<FrameCarrierReadings> carriers;
    std::vector<float> temporal_cv;
    std::vector<FadingEvidence> fading;
    // The receiver's level verdict and its sequence number (software ALC).
    int level_verdict = 0;
    uint32_t level_verdict_seq = 0;
};

// A dual-listen listener decoded a frame: the peer is on the listener's waveform.
struct WaveformObserved { protocol::WaveformMode mode = protocol::WaveformMode::MC_DPSK; };
// An OFDM data sync accepted (warm-sync / burst-cadence bookkeeping).
struct DataSyncAccepted { float sync_correlation = 0.0f; };
// An anchored burst produced no group.
struct AnchoredNoGroup { bool payload_seen = false; };
struct BurstOutcomeUnknown {};
// MC-DPSK rate evidence: a frame lost at every constellation (-1) or at one, a burst whose
// end-of-turn frame was lost, the up-step margin, the peer's geometry.
struct McDpskFrameLost { int modulation = 0; };
struct McDpskBurstTailLost { int frames_delivered = 0; };
struct McDpskMargin { bool upper_rung_margin = false; };
struct McDpskGeometry { int cw_count = 0; };
// A burst descriptor announced another mode, and the peer's window anchor.
struct DescriptorModeChange {
    Modulation mod = Modulation::QPSK;
    CodeRate rate = CodeRate::R1_2;
    int cw_per_frame = 0;
};
struct BurstWindowAnchor {
    uint8_t epoch = 0;
    uint16_t base_low = 0;
};

using RxEvent = std::variant<Frame, FrameFailed, Group, WaveformObserved, DataSyncAccepted,
                             AnchoredNoGroup, BurstOutcomeUnknown, McDpskFrameLost,
                             McDpskBurstTailLost, McDpskMargin, McDpskGeometry,
                             DescriptorModeChange, BurstWindowAnchor>;

}  // namespace rx_event
}  // namespace gui
}  // namespace ultra
