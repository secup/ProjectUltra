#pragma once

// StreamingEncoder - Unified TX encoder for all waveform types
//
// Mirrors StreamingDecoder to ensure TX/RX use identical configurations.
// This is critical for debugging issues like channel interleaving mismatches.
//
// Key features:
//   1. Same waveform configuration as StreamingDecoder
//   2. Same carrier/pilot allocation
//   3. Same interleaver parameters (bits_per_symbol, total_bits)
//   4. Centralized encoding logic (one TX path for every front end)
//
// Usage:
//   StreamingEncoder encoder;
//   encoder.setMode(WaveformMode::OFDM_CHIRP);
//   encoder.setDataMode(Modulation::DQPSK, CodeRate::R1_4);
//
//   // Encode and transmit
//   auto samples = encoder.encodeFrame(frame_data);
//   audio_output(samples);

#include "ultra/peak_control.hpp"
#include "waveform/waveform_interface.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/papr_reduction.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"
#include "waveform/tone_burst_ack/tone_burst_payload.hpp"
#include <atomic>
#include <vector>
#include <memory>
#include <utility>

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;

// Encoder configuration for debugging/verification
struct EncoderConfig {
    protocol::WaveformMode mode = protocol::WaveformMode::MC_DPSK;
    Modulation modulation = Modulation::DQPSK;
    CodeRate code_rate = CodeRate::R1_4;
    int num_carriers = 59;          // Total carriers (OFDM)
    int data_carriers = 53;         // Data carriers after pilot allocation
    int bits_per_symbol = 106;      // data_carriers * bits_per_carrier (DQPSK=2)
    bool use_pilots = true;
    int pilot_spacing = 10;
};

// Per-encode ownership for the DATA group's group-start anchor.  Keeping this
// on the transmit request (rather than only in an encoder-global one-shot) is
// essential when a front end CCA-defers more than one burst: each queued burst
// must retain its own resend/mode-switch anchor semantics until it is encoded.
struct BurstAnchorOptions {
    bool force_full_group_start = false;
    // Force the BURST_HEADER descriptor itself to use its robust full chirp and
    // recool delivery-earned descriptor skipping, without necessarily forcing a
    // second full chirp at the following DATA group start.  Kept separate from
    // force_full_group_start so an exact, progress-bearing partial-SACK repair can
    // re-establish the receiver's acquisition state at one anchor cost.
    bool force_full_descriptor = false;
    // The peer's last ACK reported a steady channel (Connection::kAnchorFlagSteadyDelivery): a
    // steady 500 Hz burst may omit its descriptor.
    bool steady_delivery = false;
};

class StreamingEncoder {
public:
    StreamingEncoder();
    ~StreamingEncoder();

    // ========================================================================
    // MODE CONTROL (mirrors StreamingDecoder)
    // ========================================================================

    // Set waveform mode (MC_DPSK, OFDM_CHIRP, OFDM_NARROW)
    void setMode(protocol::WaveformMode mode);

    // Set data mode (modulation and code rate)
    void setDataMode(Modulation mod, CodeRate rate);

    // Set OFDM config (for custom carrier/pilot settings)
    void setOFDMConfig(const ModemConfig& config);

    // Set the full MC-DPSK PHY preset
    void setMCDPSKConfig(const MultiCarrierDPSKConfig& config);

    // Switch control waveform to narrowband MC-DPSK (for narrowband sessions)
    void setNarrowbandControl(bool narrowband);

    // ========================================================================
    // ENCODING
    // ========================================================================

    // Encode frame data -> audio samples (preamble + modulated data)
    // Uses full preamble (chirp sync); light_preamble emits an LTS-only (NO chirp) descriptor
    // (a warm group; the receiver acquires it by its frame structure).
    std::vector<float> encodeFrame(const Bytes& frame_data, bool light_preamble = false);

    // Encode frame with light preamble (for connected mode, faster turnaround)
    // Only works if waveform supports data preamble
    std::vector<float> encodeFrameLight(const Bytes& frame_data);

    // Force/mark the next OFDM frame encode as the full chirp+LTS anchor.
    // Used once when entering connected OFDM so the receiver can establish an
    // OFDM-specific timing anchor before switching to LTS-only warm sync.
    void forceNextFrameFullPreamble() { force_full_preamble_once_ = true; }
    // The next MC-DPSK CONNECT / CONNECT_ACK / CONNECT_NAK goes out as the M-FSK handshake frame
    // (handshake_mfsk.hpp) when the profile allows it; one-shot, cleared by encodeFrame.
    void setHandshakeMfskOnce(bool on) { handshake_mfsk_once_ = on; }
    // The next MC-DPSK handshake frame goes out as the FAST frame (handshake_mfsk.hpp):
    // one R1/2 codeword on the DBPSK control carriers. One-shot; the M-FSK frame takes precedence.
    void setHandshakeFastOnce(bool on) { handshake_fast_once_ = on; }
    bool lastFrameWasHandshakeFast() const { return last_frame_handshake_fast_; }
    // Whether the last encodeFrame call sent the M-FSK handshake frame (diagnostics, tests).
    bool lastFrameWasHandshakeMfsk() const { return last_frame_handshake_mfsk_; }
    // Samples the last encoded burst's leading MC-DPSK dual chirp occupies (0: none), read once by
    // the transmit chain to put the chirp at the burst's peak after its filter
    // (INV-MCDPSK-CHIRP-PEAK-001). Reading it clears it.
    size_t takeMcDpskChirpSpan() { return std::exchange(last_mcdpsk_chirp_span_, size_t{0}); }
    // The spans of the last encoded OFDM frame or burst that hold a sync chirp (a full chirp+LTS
    // preamble's chirp: a session's first groups, a resend's or a switch's anchor, a lone frame), in
    // its returned samples. Peak control references its clip level to the OFDM symbols alone and the
    // chirps go out at the burst's peak (INV-TX-CLIP-REFERENCE-001). Reading them clears them.
    std::vector<peak_control::SampleRange> takeOfdmChirpSpans() {
        return std::exchange(last_ofdm_chirp_spans_, {});
    }
    // The LTS pairs of the same output (each OFDM frame's two training symbols, a group-start
    // marker's with sign -1): peak control leaves each pair an exact repeat, so the receiver's LTS
    // meter reads the channel's noise and not the clip's (INV-TX-LTS-REPEAT-001). Reading clears.
    std::vector<peak_control::RepeatPair> takeOfdmLtsRepeats() {
        return std::exchange(last_ofdm_lts_repeats_, {});
    }
    // The (modulation, code rate) the last encodeFrame call sent at: the data mode, or the control
    // profile for a control frame (ModemEngine keys a single frame's peak-control headroom on it).
    Modulation lastFrameModulation() const { return last_frame_mod_; }
    CodeRate lastFrameCodeRate() const { return last_frame_rate_; }

    // Encode multiple frames as a single burst with one LTS preamble
    // Each frame gets its own training symbols for per-block channel estimation
    // Returns: [LTS] + [train+data_0] + [train+data_1] + ... + [train+data_N]
    std::vector<float> encodeBurstLight(
        const std::vector<Bytes>& frame_data_list,
        BurstAnchorOptions anchor_options = {});

    // The MC-DPSK dual-chirp preamble alone, no frame after it: the reference signal of the AWGN
    // calibration convention (in-band RMS 0.3048) and of the tools that measure a chirp. Was
    // encodePing() while a bare chirp was the PING (removed 2026-12-10); nothing keys it on the air.
    std::vector<float> encodeChirpPreamble();

    // §15: encode a tone-burst ACK (narrowband 4-FSK in the 2400-2700 Hz
    // subband): an 850 ms-baseline tone burst, against 1500 ms for a 1-CW
    // OFDM frame (≥10 dB lower SNR floor, ~5× faster at high SNR). Per
    // §15.5 the symbol_ms picks a duration on the
    // SNR-adaptive staircase: 12 ms (≥18 dB SNR) through 200 ms
    // (< -5 dB SNR). The payload carries group_seq, per-frame mask,
    // rate hint, ACK/NACK type, all wrapped in CRC-12 + (15,11) Hamming.
    //
    // This produces RAW audio (no chirp preamble, no LTS, no OFDM
    // structure — the Costas pattern at the start is its own sync).
    // Caller is responsible for queueing the samples on the audio
    // output ring at the right time after the burst-data turnaround.
    // Tone-burst ACK band plan (tone_burst_constants.hpp ToneAckBand), from the negotiated waveform.
    void setToneAckBand(ultra::waveform::tone_burst_ack::ToneAckBand band) { tone_ack_band_ = band; }
    ultra::waveform::tone_burst_ack::ToneAckBand toneAckBand() const { return tone_ack_band_; }
    std::vector<float> encodeToneBurstAck(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
        uint32_t symbol_ms =
            ultra::waveform::tone_burst_ack::kBaselineSymbolMs,
        uint16_t crc_domain = ultra::waveform::tone_burst_ack::kDataAckCrcDomain);
    // The same ACK with `lead_fill_samples` of VOX trigger fill before it (INV-TX-RELEASE-001): the
    // first symbol's tones run on, phase-continuous, back into the lead-in, so a VOX that keys on the
    // fill and eats its start leaves the Costas header whole (a 12 ms-symbol ACK's whole header is
    // 48 ms: a 50 ms VOX attack took all of it). The fill is returned apart, for postProcessTx.
    std::vector<float> encodeToneBurstAckWithLeadFill(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload, uint32_t symbol_ms,
        size_t lead_fill_samples, std::vector<float>& lead_fill,
        uint16_t crc_domain = ultra::waveform::tone_burst_ack::kDataAckCrcDomain);

    // ========================================================================
    // CONFIGURATION ACCESS (for verification with decoder)
    // ========================================================================

    Modulation getModulation() const { return modulation_; }
    CodeRate getCodeRate() const { return code_rate_; }

    // Get current configuration (for debugging/comparison with decoder)
    EncoderConfig getConfig() const;

    // Get the waveform (for advanced use)
    IWaveform* getWaveform() { return waveform_.get(); }

    // ========================================================================
    // CARRIER / FRAME GEOMETRY CONTROL
    // ========================================================================

    void setCarrierMask(uint64_t active_mask);

    void setCarrierLdpcInterleaver(bool enable);

    void setFixedFrameCodewords(int cw_count) {
        fixed_frame_codewords_ = v2::sanitizeFixedFrameCodewords(cw_count);
    }
    int getFixedFrameCodewords() const { return fixed_frame_codewords_; }
    // Compact MC-DPSK DATA frames inside a session: one turbo codeword
    // of fixed_frame_codewords_ x 648 air bits per DATA frame (protocol/mcdpsk_frame.hpp).
    void setMcDpskCompactFrames(bool on) { mc_dpsk_compact_frames_.store(on); }
    // Compact OFDM DATA frames (protocol/ofdm_data_frame.hpp, INV-OFDM-FRAME-001): only inside a
    // session, whose addresses seed the frame CRC (ModemEngine::setMcDpskSessionAddresses).
    void setOfdmCompactFrames(bool on) { ofdm_compact_frames_.store(on); }

    // Frames per physical burst group.
    void setBurstGroupSize(int size);
    int getBurstGroupSize() const { return burst_group_size_; }

    // Self-describing burst (§14.17/§14.19): when enabled, encodeBurstLight emits
    // a full-anchor 1-CW BURST_HEADER descriptor at the head of an interleaved
    // group so the receiver decodes the group from the sender's declared params
    // (group size, cw/frame, mod/rate, interleave flags) — not from local config.
    // Identity is non-addressing; the RX consumes the descriptor by payload.
    // §14.27: group sequence stamped into the BURST_HEADER descriptor so the RX
    // can ACK the right group (whole-burst stop-and-wait). Set per burst by the
    // transmit path; defaults 0 (single-shot).
    void setBurstGroupSeq(uint16_t group_seq) { burst_group_seq_ = group_seq; }
    void setBurstDescriptorEnabled(bool enable) { emit_burst_descriptor_ = enable; }
    void setBurstDescriptorIdentity(const std::string& src, const std::string& dst) {
        burst_descriptor_src_ = src;
        burst_descriptor_dst_ = dst;
    }


    void setPaprReductionEnabled(bool enable);

private:
    // ========================================================================
    // INTERNAL HELPERS
    // ========================================================================

    // Create/recreate waveform based on current mode
    void createWaveform();

    // Encode frame bytes to coded air bytes (control: LDPC; OFDM DATA: one turbo codeword)
    Bytes encodeFrameBytes(const Bytes& frame_data);
    // The code rate for a DATA frame sent on its own (no burst descriptor): the lowest rate on the
    // session's pilot grid that holds its payload, else the session rate (INV-LONE-RATE-001).
    CodeRate loneDataFrameRate(const Bytes& tx_data) const;
    Bytes encodeStandaloneFrameBytes(const Bytes& frame_data);

    // Calculate data carriers from OFDM config
    int calculateDataCarriers() const;

    void applyPaprReductionIfNeeded(std::vector<float>& samples,
                                    bool is_ofdm,
                                    bool is_control_frame,
                                    const char* label);
    Samples connectedDataPreambleForFrame();
public:
    // True when the last encodeBurstLight() output STARTS with a chirp-less frame (a LIGHT
    // descriptor): the caller then fills the key-up lead-in with settling symbols.
    bool lastBurstStartsChirpless() const { return last_burst_starts_chirpless_; }
    // A frame as a receiver rebuilds it from what this encoder puts on the air now (its identity in
    // the TX ledger, ModemEngine::journalTxFrame): a compact MC-DPSK DATA frame's rebuilt v2 form
    // (mcdpsk_frame::wireFrame: the session's codeword count in total_cw), any other frame itself.
    Bytes wireIdentity(const Bytes& frame_data) const;
    // The caller's frames of the last encodeBurstLight() call as they went on the air (the
    // PHYSICAL_BURST_END stamp included), each as wireIdentity() gives it. The encoder's own frames
    // (the burst descriptor) are not in it.
    const std::vector<Bytes>& lastBurstWireFrames() const { return last_burst_wire_frames_; }
    // `samples` of settling fill (the LAST samples of whole settling symbols, so the fill
    // ends on a symbol boundary right before the burst), raised-cosine ramped at its start.
    std::vector<float> settlingLeadInFill(size_t samples);
private:
    bool last_burst_starts_chirpless_ = false;

    // ========================================================================
    // STATE (mirrors StreamingDecoder)
    // ========================================================================

    // Waveform
    std::unique_ptr<IWaveform> waveform_;
    std::unique_ptr<IWaveform> control_waveform_;  // MC-DPSK for control frames
    protocol::WaveformMode mode_ = protocol::WaveformMode::MC_DPSK;

    // Modulation/coding
    Modulation modulation_ = Modulation::DQPSK;
    CodeRate code_rate_ = CodeRate::R1_4;

    // OFDM config
    ModemConfig ofdm_config_;
    int mc_dpsk_carriers_ = 8;
    MultiCarrierDPSKConfig mc_dpsk_config_ = mc_dpsk_presets::level8();
    bool narrowband_control_ = false;  // Use narrowband MC-DPSK for control/handshake
    // The control bandwidth asked for (setNarrowbandControl, any thread): -1 none pending, else 0/1.
    // Applied - the control waveform, and the MC-DPSK main waveform, rebuilt - only at the start of
    // an encode, on the thread about to read them. A rebuild on the asking thread freed the waveform
    // a PONG was being encoded with on the decode thread (audit 2026-12-08, test_encoder_rebuild_race).
    std::atomic<int> pending_narrowband_control_{-1};
    void applyPendingNarrowbandControl();

    uint64_t carrier_mask_ = UINT64_MAX;
    // Enabled only after both peers negotiate PHY_MASK_V1. A local-only
    // CarrierLDPC permutation is a different wire image and is not decodable
    // by a peer that did not negotiate it.
    bool use_carrier_ldpc_interleaver_ = false;
    ultra::waveform::tone_burst_ack::ToneAckBand tone_ack_band_ =
        ultra::waveform::tone_burst_ack::ToneAckBand::Wideband;
    int fixed_frame_codewords_ = v2::kDefaultFixedFrameCodewords;
    std::atomic<bool> mc_dpsk_compact_frames_{false};
    std::atomic<bool> ofdm_compact_frames_{false};
    // The physical position the next OFDM DATA frame is encoded with: its index among the DATA
    // frames of its physical turn, and their count (encodeBurstLight sets it per frame; a frame
    // encoded on its own is a turn of one).
    int next_physical_index_ = 0;
    int next_physical_count_ = 1;
    int burst_group_size_ = 8;
    // The last burst descriptor was warm (not forced to a chirp): this one may go chirp-less.
    bool previous_descriptor_warm_ = false;
    // The geometry the last EMITTED burst descriptor declared (a descriptor-less 500 Hz burst may
    // only follow at the same mod/rate/cw/group size, sync/acquisition_mode.hpp).
    int last_desc_mod_ = -1;
    int last_desc_rate_ = -1;
    int last_desc_cw_ = -1;
    int last_desc_group_ = -1;
    bool emit_burst_descriptor_ = false;   // §14.17 self-describing BURST_HEADER head
    uint16_t burst_group_seq_ = 0;         // §14.27 group seq stamped into descriptor
    std::string burst_descriptor_src_;
    std::string burst_descriptor_dst_;
    // DIAGNOSTIC ONLY (ULTRA_GENIE_DATA_AIDED, default off; see genie_tx_capture.hpp).
    // Offset of the current encode call's output within the stream the caller is
    // assembling, so the data-aided genie can stamp each captured TX symbol with its
    // absolute transmit-stream sample position. 0 for a standalone frame; set only by
    // encodeBurstLight around the in-burst descriptor. Never read unless the genie is
    // enabled, and never affects the emitted samples.
    long long genie_stream_base_ = 0;
    bool force_full_preamble_once_ = false;
    bool handshake_mfsk_once_ = false;
    bool last_frame_handshake_mfsk_ = false;
    bool handshake_fast_once_ = false;
    bool last_frame_handshake_fast_ = false;
    size_t last_mcdpsk_chirp_span_ = 0;
    std::vector<peak_control::SampleRange> last_ofdm_chirp_spans_;  // takeOfdmChirpSpans()
    std::vector<peak_control::RepeatPair> last_ofdm_lts_repeats_;   // takeOfdmLtsRepeats()
    // The chirp part of an OFDM full preamble (everything ahead of its two-symbol LTS); 0 when the
    // waveform has no separate data preamble.
    size_t ofdmChirpLength(const Samples& full_preamble);
    // Records the LTS pair that ends a preamble at `preamble_end` in the output (an OFDM waveform
    // with a data preamble only; every OFDM preamble ends with its two LTS symbols).
    void noteOfdmLtsPair(std::vector<peak_control::RepeatPair>& out, size_t preamble_end,
                         size_t preamble_len, bool group_start_marker);
    std::vector<Bytes> last_burst_wire_frames_;  // lastBurstWireFrames()
    Modulation last_frame_mod_ = Modulation::AUTO;
    CodeRate last_frame_rate_ = CodeRate::R1_4;
    bool papr_reduction_enabled_ = phy::kPaprReductionDefaultEnabled;
    float papr_reduction_threshold_db_ = phy::kOfdmPaprReductionDefaultThresholdDb;
    phy::PaprReductionMeasurement last_papr_reduction_;

    // Logging
    std::string log_prefix_ = "StreamingEncoder";
};

} // namespace gui
} // namespace ultra
