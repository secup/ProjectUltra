#pragma once

// StreamingDecoder - Unified RX decoder for all waveform types
//
// Clean sliding-window receiver design:
//   1. Circular buffer (bounded) vs growing vector (unbounded)
//   2. Sliding window search vs periodic full search
//   3. Correct IWaveform call sequence: reset(), detectSync(), setFrequencyOffset(), process()
//   4. Thread-safe with condition variable for blocking wait
//   5. Sync-quality estimation from chirp correlation strength
//
// Thread model:
//   - Audio thread: feedAudio() - fast, just copies samples to buffer
//   - Decode thread: processBuffer() - does heavy work (chirp detection, LDPC)
//
// Usage:
//   StreamingDecoder decoder;
//   decoder.setMode(WaveformMode::MC_DPSK, false);  // Disconnected
//
//   // Audio thread:
//   decoder.feedAudio(samples, count);
//
//   // Decode thread:
//   while (running) {
//       decoder.processBuffer();  // Blocks until data available
//       while (decoder.hasFrame()) {
//           auto result = decoder.getFrame();
//           // Handle result
//       }
//   }
//
//   // Shutdown:
//   decoder.stop();  // Wakes decode thread to exit

#include "audio/spectral_carrier_sense.hpp"  // the receiver's learned noise floor (lock gap reading)
#include "ultra/log_prefix.hpp"
#include "ultra/station_clock.hpp"
#include "waveform/waveform_interface.hpp"
#include "waveform/tone_burst_ack/tone_burst_ack_monitor.hpp"
#include "ofdm/cfo_step_hypothesis.hpp"  // cfo_step::Hypothesis (INV-CFO-007)
#include "ofdm/frame_cfo.hpp"  // frame_cfo::Reading (INV-CFO-FRAME-001)
#include "ofdm/doppler_coherence_estimator.hpp"
#include "waveform/waveform_factory.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"  // compact MC-DPSK frame decode result
#include "psk/multi_carrier_dpsk.hpp"   // MultiCarrierDPSKDemodulator::ContinuationState
#include "fec/soft_combine.hpp"
#include "data_frame_combiner.hpp"   // INV-MCDPSK-DATA-COMBINE-001, INV-OFDM-HARQ-001
#include "protocol/connection_policy_arq.hpp"  // the OFDM ARQ window (the OFDM combiner's capacity)
#include "sync/sync_controller.hpp"   // SyncController — sync/z state owner (refactor §7)
#include "sync/sync_ring_buffer.hpp"  // SyncRingBuffer — the shared audio ring (refactor §7 C3)
#include "sync/cfo_tracker.hpp"       // CFOTracker — the tracked-CFO state (refactor §7 C-CFO)
#include "sync/sco_tracker.hpp"       // ScoTracker — session clock-drift model for member slicing
#include "frame_decoder.hpp"          // FrameDecoder — soft-bits→frame FEC decode (refactor §7 C-FDec)
#include "hypothesis_ledger.hpp"      // per-hypothesis attempts / wins / time (INV-RX-HYPOTHESIS-001)
#include "streaming_frame_policy.hpp"  // commandedGeometryEnabled / cadence constant
#include "protocol/waveform_selection.hpp"  // kRungIdx* canonical rung indices
#include "protocol/connection_policy_channel.hpp"      // the fading index's decorrelation time
#include "protocol/connection_policy_connect_snr.hpp"  // ... and its pooling horizon
#include <array>
#include "ultra/snr_reading.hpp"
#include <vector>
#include <deque>
#include <queue>
#include <mutex>
#include <atomic>
#include <thread>
#include <memory>
#include <functional>
#include <limits>
#include <chrono>
#include <optional>
#include <utility>

namespace ultra {
class MCDPSKWaveform;
namespace gui {
class MonitorSeedBook;  // monitor_seed_book.hpp (monitor mode only)

// Forward declarations
namespace v2 = protocol::v2;

// Decoder state machine for continuous correlation
// Real receivers run correlation continuously, not in batches
enum class DecoderState {
    SEARCHING,              // Running correlation on incoming samples
    SYNC_FOUND,             // Chirp detected, collecting frame samples
    DECODING,               // Have enough samples, decoding in progress
    BURST_ACCUMULATING,     // Burst marker detected, waiting for all 4 frames
    MCDPSK_BURST_CONTINUING, // Data-only MC-DPSK frames after one chirp/training
};

// Result of decoding a frame
struct DecodeResult {
    bool success = false;           // True if frame decoded successfully
    Bytes frame_data;               // Decoded frame payload
    v2::FrameType frame_type = v2::FrameType::PROBE;
    // True only when the decoder has physical proof that this classic frame
    // closes the peer's current transmission (a standalone frame at the
    // accepted full anchor, or a CRC-protected physical-burst-end marker).
    // This is deliberately distinct from decode success: the protocol uses it
    // to emit a causally safe reverse ACK without mistaking an arbitrary/timer
    // callback for a half-duplex turn boundary.
    bool physical_turn_complete = false;
    // A compact OFDM DATA frame's place in its physical turn (protocol/ofdm_data_frame.hpp,
    // INV-OFDM-FRAME-001): index of this frame among the turn's DATA frames, and their count.
    // count 0 = not known (a v2-layout frame, MC-DPSK, a control frame).
    int physical_index = -1;
    int physical_count = 0;
    // A failed one-codeword (turbo) data frame whose own LTS pair proves a real, aligned
    // peer frame (LTS-pair chi above its noise law). LDPC frames show the same thing via
    // codewords_ok > 0; a turbo frame is all-or-nothing, so without this every fade
    // would read as a sync loss and force a full chirp re-anchor.
    bool frame_evidence = false;
    float snr_db = 0.0f;            // Consumer-facing routed value; see snr_source.
    SNRSource snr_source = SNRSource::NONE;
    // A decoded frame: the link's CFO as this receiver holds it after the frame (an OFDM frame's
    // after its own reading, INV-CFO-FRAME-001: the control-first, lone and member paths alike; an
    // MC-DPSK frame's the chirp / step value it was demodulated at). The engine keeps a peer frame's
    // as the peer's CFO (the dual-listen listener's seed). Until 2026-12-12 a lone OFDM frame
    // reported the value it was demodulated at, before its own reading moved the tracker.
    float cfo_hz = 0.0f;
    int codewords_ok = 0;           // Number of successful LDPC decodes
    int codewords_failed = 0;       // Number of failed LDPC decodes
    bool decoded_mcdpsk = false;    // Demodulated as MC-DPSK (by either dual-listen decoder)
    Modulation decoded_mcdpsk_mod = Modulation::AUTO;  // the MC-DPSK rung it decoded at
    bool has_idle_in_band_snr_db = false;
    float idle_in_band_snr_db = 0.0f;       // Receiver passband/in-band idle SNR.
    bool has_ofdm_broadband_snr_db = false;
    float ofdm_broadband_snr_db = 0.0f;     // Historical field name; OFDM in-band SNR.
    bool has_evm_snr_db = false;
    float evm_snr_db = 0.0f;                 // Radio-agnostic decision-directed EVM SNR (Stage 1).
    size_t evm_carrier_count = 0;             // Fresh post-EQ decisions behind evm_snr_db.
    // The same frame's carriers as measured (ofdm/effective_snr.hpp: the rate selector's
    // per-rung effective SNR); empty when unmeasured.
    FrameCarrierReadings frame_carriers;
    // This frame's physical channel SNR (training-span power vs its burst-time noise), when the
    // waveform measured one: per-reading physical evidence for the waveform-follow pick.
    bool has_physical_snr_db = false;
    float physical_snr_db = 0.0f;
    // The frame's CHANNEL SNR on the one scale (INV-SNR-SCALE-001, phy/core/snr_scale.hpp): the same
    // number whichever waveform carried the frame - its span's reading less that span's level under
    // the transmitter's peak, on the dial's scale: the in-frame reading (16-FSK data-aided, OFDM LTS
    // meter) unless multipath self-noise shows against the span's power ratio, then the power ratio
    // (snr_scale::preferInFrame); a DPSK frame's power ratio.
    // A reading outside its estimator's certified range is a bound (status at_most / at_least).
    snr_scale::ChannelSnr channel_snr;
    // OFDM: the LTS span's power over the receiver's noise floor (span SNR, dB; NaN: not read), the
    // power-ratio reading channel_snr weighs against the LTS meter (snr_scale::preferInFrame).
    float ofdm_lts_power_span_db = std::numeric_limits<float>::quiet_NaN();
    // #58 BUG-CONNECT-SNR-VARIANCE: both MC-DPSK in-band estimates, surfaced so
    // consumers/tests can compare spreads. training = ~170 ms preamble snapshot
    // (ONE fade state); data_aided = whole-frame differential estimate
    // (fade-averaged). snr_db routes data_aided when this frame decoded OK.
    bool has_mcdpsk_training_snr_db = false;
    float mcdpsk_training_snr_db = 0.0f;
    // The frame was the M-FSK handshake frame (handshake_mfsk.hpp): its reply goes out the same way.
    bool handshake_mfsk = false;
    // The frame was the FAST handshake frame (one R1/2 codeword on DBPSK): its reply goes out the same way.
    bool handshake_fast = false;
    bool has_mcdpsk_data_aided_snr_db = false;
    float mcdpsk_data_aided_snr_db = 0.0f;
    // True when snr_db carries the data-aided (fade-averaged differential-EVM)
    // estimate rather than the training snapshot (the connect pool admits only the former).
    bool mcdpsk_snr_routed_data_aided = false;
    // The rung an OFDM_BROADBAND snr_db was read at (the waveform's at demodulation): its level
    // under the channel depends on it (frameSnrReading, ultra/snr_reading.hpp).
    Modulation snr_mod = Modulation::AUTO;
    CodeRate snr_rate = CodeRate::AUTO;
    float ofdm_internal_snr_db = 0.0f;      // Demodulator internal LLR/channel-quality scale.
    float sync_quality_db = 0.0f;           // Chirp correlation confidence; not physical SNR.
    float lts_fading_index = 0.0f;  // Per-carrier LTS/pilot fading index
    // This frame's own fading measurement (INV-FADING-EVIDENCE-001), handed to the protocol on its
    // SnrReading; populateDecodeMetrics fills it.
    FadingEvidence frame_fading;
    float lts_timing_offset_samples = 0.0f;  // LTS phase-slope timing diagnostic.
    float pilot_frequency_cv = 0.0f;  // Data-pilot corroboration of static selectivity.
    float pilot_temporal_cv = 0.0f;
    float pilot_temporal_autocov = -1.0f;  // normalized lag-1 autocov of |H| (500 Hz steadiness)
    float pilot_symbol_mean_cv = 0.0f;
    float sync_correlation = 0.0f;  // Light/full preamble sync correlation
    float lts_residual_cfo_hz = 0.0f;  // Residual CFO reported by OFDM waveform
    float doppler_coherence_score = 0.0f;  // |H|^2 autocorr @~1s lag; high=Good slow fading
    float doppler_hz = 0.0f;               // RMS Doppler spread (Hz), regression-derived
    bool doppler_coherence_valid = false;  // enough pooled data for a trustworthy verdict

    // Decoder iterations per codeword of an OFDM fixed-frame decode (a burst group's quality reads
    // their maximum).
    std::vector<int> cw_iterations;
};

// The SNR reading a decoded frame carries to the protocol (INV-SNR-READING-001): its routed value,
// tagged with the waveform it was read on.
inline SnrReading frameSnrReading(const DecodeResult& r) {
    SnrReading out;
    out.db = r.snr_db;
    out.source = r.snr_source;
    out.data_aided = r.mcdpsk_snr_routed_data_aided;
    if (r.snr_source == SNRSource::OFDM_BROADBAND) {
        out.level = ReadingLevel::Ofdm;
        out.mod = r.snr_mod;
        out.rate = r.snr_rate;
    } else if (r.snr_source == SNRSource::MCDPSK_IN_BAND) {
        out.level = mcDpskReadingLevel(r.decoded_mcdpsk_mod, protocol::v2::isDataFrame(r.frame_type));
        out.mod = r.decoded_mcdpsk_mod;
    }
    if (r.has_physical_snr_db && std::isfinite(r.physical_snr_db)) out.physical_db = r.physical_snr_db;
    out.channel = r.channel_snr;
    return out;
}

// One sample of the decoder's physical-SNR ring, tagged with the level of what it measured. A
// physical reading is the power of its own span over the noise, so frames sent at different levels
// read one channel at different values: on a peak-limited transmitter a DQPSK DATA frame (data clip)
// reads ~4 dB above the 16-FSK-F frames before it (INV-SNR-READING-001). Unknown: a chirp's reading,
// or a frame whose waveform is not known.
struct PhysicalSnrSample {
    float db = 0.0f;
    ReadingLevel level = ReadingLevel::Unknown;
    Modulation mod = Modulation::AUTO;
};

// The level a decoded MC-DPSK frame's physical reading was taken at: the level its SNR reading
// carries (frameSnrReading), Unknown when the frame's rung is not known.
inline PhysicalSnrSample mcDpskPhysicalSampleOf(const DecodeResult& r, float db) {
    PhysicalSnrSample s;
    s.db = db;
    if (r.decoded_mcdpsk_mod != Modulation::AUTO) {
        s.level = mcDpskReadingLevel(r.decoded_mcdpsk_mod, protocol::v2::isDataFrame(r.frame_type));
        s.mod = r.decoded_mcdpsk_mod;
    }
    return s;
}

// Decoder statistics for GUI display
struct DecoderStats {
    uint64_t frames_decoded = 0;
    uint64_t frames_failed = 0;
    uint64_t buffer_overflows = 0;
    uint64_t overflow_samples_dropped = 0;
    uint64_t overflow_state_resets = 0;
    uint64_t current_unsearched_samples = 0;
    uint64_t peak_unsearched_samples = 0;
    float backlog_ms = 0.0f;
    float peak_backlog_ms = 0.0f;
    float buffer_fill_percent = 0.0f;
    float avg_decode_time_ms = 0.0f;
};

// Callbacks for frame delivery
using FrameDecodedCallback = std::function<void(const DecodeResult&)>;
using DataSyncAcceptedCallback = std::function<void(float sync_correlation)>;
// §14.27 one-way burst transport: a decoded burst is delivered as a UNIT. frames
// carries the serialized DATA frames of the group in order; all_ok is true only if
// every logical frame of the group decoded. Only emitted when burst-transport RX is
// enabled.
// quality (§14.36): decode headroom of the group in [0,1] (0 = failed) — drives
// the receiver's BER-driven rate recommendation. Worst-codeword iteration headroom.
// frame_mask: bit i = logical frame i of the group decoded OK, a true per-frame SACK:
// the sender resends only the 0-bit frames + refills the burst. 16 bits end-to-end
// (matches the tone-burst wire mask kPayloadFrameMaskBits).
// No cross-frame interleave is applied: each frame decodes on its own.
// geometry_proven is true only when group_size came from a decoded BURST_HEADER
// descriptor or from a CRC-valid PHYSICAL_BURST_END DATA frame. A configured/stale
// fallback size is carried for accounting but is not transmitter-owned evidence.
using BurstGroupCallback =
    std::function<void(uint16_t group_seq, const std::vector<Bytes>& frames, bool all_ok,
                       float quality, uint16_t frame_mask,
                       uint8_t group_size, bool geometry_proven)>;
// DESC-SWITCH (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md
// §5.1): fired when a consumed BURST_HEADER descriptor
// declares a mod/rate that DIFFERS from the decoder's current data mode (the demod
// itself already self-reconfigures via the deferred pending_descriptor_* channel).
// Lets the protocol layer follow the announced mode (window/timers/chunk capacity)
// without a MODE_CHANGE exchange.
using DescriptorModeChangeCallback =
    std::function<void(Modulation mod, CodeRate rate, int cw_per_frame)>;
// A consumed BURST_HEADER carried the sender's window anchor (INV-DESC-WINDOW-001): its ARQ
// move epoch and tx base mod 8192. Fired before the group's frames are decoded, outside the
// decoder's locks, on the same decoder-thread -> protocol path as the mode-change callback.
using BurstWindowAnchorCallback = std::function<void(uint8_t epoch, uint16_t base_low)>;

// StreamingDecoder - Unified RX decoder for all waveform types
class StreamingDecoder {
public:
    // Robust-Low MC-DPSK (2048 sps DBPSK) can produce 30s+ multi-CW data
    // frames; the streaming ring must hold the full frame plus scheduler slack.
    // Source of truth lives in SyncRingBuffer; aliased here for the public ctor
    // default arg + external refs (e.g. test_streaming_config).
    static constexpr size_t kDefaultBufferSamples = sync::SyncRingBuffer::kDefaultBufferSamples;
    static constexpr size_t kMinimumBufferSamples = sync::SyncRingBuffer::kMinimumBufferSamples;

    explicit StreamingDecoder(size_t buffer_capacity_samples = kDefaultBufferSamples);
    ~StreamingDecoder();

    // ========================================================================
    // AUDIO THREAD INTERFACE
    // ========================================================================

    // Feed audio samples into the decoder
    // Called from audio callback - must be fast (<1ms)
    // Samples are copied to internal circular buffer
    void feedAudio(const float* samples, size_t count);
    void feedAudio(const std::vector<float>& samples) { feedAudio(samples.data(), samples.size()); }

    // ========================================================================
    // DECODE THREAD INTERFACE
    // ========================================================================

    // Process buffered audio, detect chirps, decode frames
    // Blocks until data available (or timeout/shutdown)
    // Call this in a loop from decode thread
    void processBuffer();

    // Check if any decoded frames are available
    bool hasFrame() const;

    // Get the next decoded frame (removes from queue)
    // Returns empty result if no frames available
    DecodeResult getFrame();

    // ========================================================================
    // MODE CONTROL
    // ========================================================================

    // Set the waveform mode and connection state
    // Disconnected: always decode as MC-DPSK (CONNECT, the handshake)
    // Connected: decode using negotiated waveform
    void setMode(protocol::WaveformMode mode, bool connected);

    // Set the full MC-DPSK PHY preset
    void setMCDPSKConfig(const MultiCarrierDPSKConfig& config);

    // Set OFDM config (recreates waveform with the given config)
    // Use this for NVIS mode (1024 FFT, 59 carriers) or custom OFDM settings
    void setOFDMConfig(const ModemConfig& config);

    // Atomically apply OFDM connected-mode settings to avoid transient
    // mode/config mismatches during handshake transitions.
    void setConnectedOFDMMode(protocol::WaveformMode mode,
                              const ModemConfig& config,
                              Modulation mod,
                              CodeRate rate);

    // Set data mode (modulation and code rate) for the waveform
    // Called when connection is established with negotiated settings
    void setDataMode(Modulation mod, CodeRate rate);

    // §14.36 live GUI display: the decoder's rate/modulation as of its last completed pass,
    // including any mid-transfer descriptor-driven switch (applyDataModeUnlocked). Any thread:
    // they read the owner's published pair (publishDataModeLocked), never current_modulation_ /
    // code_rate_, which the decode thread writes - a monitor rung trial and its restore inside one
    // pass are never seen, and the pair never tears (BUG-DECODER-MOD-GETTER-UNLOCKED).
    CodeRate getCodeRate() const { return publishedDataMode().rate; }
    Modulation getModulation() const { return publishedDataMode().mod; }
    // Both from one load: a reader that needs the pair (the RX panel) calls this, not the two above.
    std::pair<Modulation, CodeRate> getDataMode() const {
        const DataModePair p = publishedDataMode();
        return {p.mod, p.rate};
    }

    // Set FEC codec type (for dynamic codec switching based on SNR)
    // Recreates the codec if type changes

    void setCarrierMask(uint64_t active_mask);
    void setCarrierLdpcInterleaver(bool enable);

    void setFixedFrameCodewords(int cw_count) {
        fixed_frame_codewords_ = v2::sanitizeFixedFrameCodewords(cw_count);
    }
    int getFixedFrameCodewords() const { return fixed_frame_codewords_; }

    // INV-DESC-RUNG-PRIOR-001: the OFDM rung this receiver's last tone ACK commanded (receiver
    // authority), with the codeword count the sender's rule gives it on this channel; nullopt
    // when that ACK commanded no OFDM rung. Handed over on every ACK (any thread). A connected
    // OFDM frame that arrives without its burst descriptor, while this names a rung other than
    // the one in use, is demodulated at it first and at the rung in use second, each judged by
    // its CRC; a decoded DATA frame settles the burst's rung (adopted, or the prior set aside
    // until the next ACK). Naming the rung in use - no switch commanded - changes nothing.
    struct RungProfile {
        Modulation mod = Modulation::QPSK;
        CodeRate rate = CodeRate::R1_4;
        int cw = 0;
    };
    void setCommandedRungPrior(const std::optional<RungProfile>& prior);

    // Tone-burst ACK band plan (tone_burst_constants.hpp ToneAckBand): narrowband sessions keep
    // their ACKs inside the 500 Hz channel. Any thread; the monitor picks it up on its next feed.
    void setToneAckBand(ultra::waveform::tone_burst_ack::ToneAckBand band) {
        tone_ack_band_.store(band, std::memory_order_relaxed);
    }
    // The CRC domain the tone monitor verifies in (wire/tone_ack.hpp: 0 = data ACKs; a call's
    // domain while its initiator waits for a tone CONNECT_ACK, INV-HANDSHAKE-TONE-ACK-001). Any
    // thread; applied on the next feed, like the band.
    void setToneAckCrcDomain(uint16_t domain) {
        tone_ack_crc_domain_.store(domain, std::memory_order_relaxed);
    }
    // The tone CONNECT_ACK's carrier-offset prior (INV-HANDSHAKE-TONE-ACK-001): the reverse link's
    // dial offset as the call's tone CONNECT_ACK read it and that reading's bound, searched
    // while the tracker holds no value of its own (it never does before the session). NaN: none
    // (the +-100 Hz acquisition range). Any thread; applied on the next feed, like the band. The
    // prior is published with release after its bound, so a feed that acquires a prior reads the
    // bound stored with it (relaxed, an ARM core could pair it with the previous bound).
    void setToneAckHandshakePrior(float offset_hz, float halfwidth_hz) {
        tone_ack_handshake_halfwidth_hz_.store(halfwidth_hz, std::memory_order_relaxed);
        tone_ack_handshake_prior_hz_.store(offset_hz, std::memory_order_release);
    }

    // Posted (a requested copy under the ring mutex), applied by the owner at its boundary - the
    // engine re-applies its stored settings to a decoder whose thread is running
    // (applyStoredDecoderSettings, BUG-LISTENER-SETTINGS-CROSS-THREAD).
    void setSoftCombineBuffer(fec::SoftCombineBuffer* buffer);

    // Burst group size (frames per physical group) when no descriptor declares it.
    void setBurstGroupSize(int size);
    void applyPendingBurstGroupSizeLocked();
    // BURST_HEADER consume path — the wire descriptor group size always wins
    // immediately; the config setter above is the descriptor-missed FALLBACK,
    // ignored while a descriptor-declared group is mid-collection (a policy
    // overwrite mid-group creates phantom frames / scrambles deinterleaving).
    void setBurstGroupSizeFromDescriptor(int size);
    int getBurstGroupSize() const { return burst_group_size_; }

    // Last received burst descriptor (§14.17), for GUI display of the burst type.
    // The burst z-state lives in the SyncController (refactor §7.6); these forward.
    bool hasBurstDescriptor() const { return sync_controller_.have_burst_descriptor_; }
    v2::ControlFrame::BurstHeaderInfo lastBurstDescriptor() const {
        return sync_controller_.last_burst_descriptor_;
    }

    bool isConnected() const { return connected_; }

    // The bandwidth of the chirp the last accepted lock was on (valid after sync detection while
    // disconnected): every lock decides it, both ways (BUG-STICKY-NARROWBAND-DETECTION).
    BandwidthMode getDetectedBandwidth() const {
        return detected_bandwidth_.load(std::memory_order_acquire);
    }
    // The call is over (a session's end, a handshake that never became one): no chirp heard yet,
    // and an idle decoder listens on the wideband MC-DPSK waveform again (the narrowband chirp is
    // its dual-listen). Any thread.
    void endCallBandwidth();

    // Get current configuration (for comparison with encoder)
    // Returns: mode, modulation, code_rate, carriers
    struct DecoderConfig {
        protocol::WaveformMode mode = protocol::WaveformMode::MC_DPSK;
        Modulation modulation = Modulation::DQPSK;
        CodeRate code_rate = CodeRate::R1_4;
        int num_carriers = 59;
        int data_carriers = 53;
        int bits_per_symbol = 106;
        bool use_pilots = true;
        int pilot_spacing = 10;
    };
    DecoderConfig getConfig() const;

    // ========================================================================
    // CALLBACKS
    // ========================================================================

    void setFrameCallback(FrameDecodedCallback callback) { frame_callback_ = callback; }
    // A present frame that failed (INV-RX-EVENT-001), on a connected session: the decoder's own
    // presence proof held and the CRC did not. OFDM: a lone frame with decoded codewords or an LTS
    // pair above its noise law (frame_evidence); MC-DPSK: every frame the rate controller counts lost
    // (noteMcDpskFrameLost). The result carries the frame's own evidence where the frame's
    // demodulation measured it (frame_fading.measured), else none. Burst members are not reported
    // here: a group carries every member's evidence (getLastGroupFadingEvidenceFrames). Installed
    // once, before the decoder's thread runs.
    void setFrameFailedCallback(FrameDecodedCallback callback) {
        frame_failed_callback_ = std::move(callback);
    }
    void setBurstGroupCallback(BurstGroupCallback callback) { burst_group_callback_ = callback; }
    void setBurstWindowAnchorCallback(BurstWindowAnchorCallback callback) {
        burst_window_anchor_callback_ = std::move(callback);
    }
    // DESC-SWITCH: mode-hop descriptor notification (see the typedef above).
    void setDescriptorModeChangeCallback(DescriptorModeChangeCallback callback) {
        descriptor_mode_change_callback_ = std::move(callback);
    }
    // Enable §14.27 burst-transport RX: finalizeBurstGroup emits the group as a
    // unit via the burst-group callback and suppresses per-frame queue delivery
    // (so the file group does not also double-process through the SR-ARQ path).
    void setBurstTransportRxEnabled(bool enabled);  // posted, as setSoftCombineBuffer
    void setDataSyncAcceptedCallback(DataSyncAcceptedCallback callback) { data_sync_accepted_callback_ = callback; }
    // Session end: drop the held M-FSK handshake copies and the decoded-frame reference (applied by
    // the decode thread at its next handshake attempt; INV-HANDSHAKE-COMBINE-001). Any thread.
    void requestHandshakeMfskClear() {
        handshake_mfsk_clear_requested_.store(true, std::memory_order_release);
        mc_data_combiner_clear_requested_.store(true, std::memory_order_release);
        ofdm_data_combiner_clear_requested_.store(true, std::memory_order_release);
    }
    // DISCONNECTING is still a connected coherent-OFDM receive phase, but only
    // hardened control frames are legal.  The protocol/GUI thread writes this;
    // the decode thread reads it while sizing and routing an acquired frame.
    void setControlOnlyReceive(bool enabled) {
        control_only_receive_.store(enabled, std::memory_order_release);
    }
    bool controlOnlyReceiveForTesting() const {
        return control_only_receive_.load(std::memory_order_acquire);
    }
    void setLogPrefix(const std::string& prefix) {
        log_prefix_ = prefix;
        sync_controller_.setLogPrefix(prefix);  // the controller emits the warm-sync logs
    }

    void armAnchoredBurstBackstopForTesting(size_t arm_abs);
    bool anchoredBurstBackstopArmedForTesting() const;
    size_t anchoredBurstBackstopArmAbsForTesting() const;
    uint64_t burstDataStartAbsForTesting() const { return burst_data_start_abs_; }
    // Guard-(A) observability: how many times a burst group-start frame arrived
    // TRUNCATED (the sizing requirement grew between the readiness check and the
    // decode) and was deferred instead of arming the group from a short slice.
    uint32_t truncatedBurstHoldsForTesting() const { return truncated_burst_holds_; }
    bool truncationHoldActiveForTesting() const {
        return truncation_hold_sync_pos_ != 0 || truncation_hold_frame_len_ != 0;
    }
    // Descriptors the plain decode lost and the known-bit decode recovered (INV-DESC-KNOWN-001),
    // and every descriptor consumed. Decode thread.
    uint32_t descriptorKnownBitRescuesForTesting() const { return descriptor_known_bit_rescues_; }
    void setDescriptorKnownBitsForTesting(bool on) { descriptor_known_bits_enabled_ = on; }
    uint32_t descriptorsConsumedForTesting() const { return descriptors_consumed_; }
    // CFO-step re-demodulations of CRC-failed OFDM frames, and the steps a CRC pass proved
    // (INV-CFO-007, lts_cfo::stepHypothesis). Decode thread.
    uint32_t cfoStepRedecodesForTesting() const { return cfo_step_redecodes_; }
    uint32_t ofdmAnchorLocksDroppedForTesting() const { return ofdm_anchor_locks_dropped_; }
    uint32_t cfoStepsAdoptedForTesting() const { return cfo_steps_adopted_; }
    // Descriptorless groups a decoded member's position proved (INV-OFDM-FRAME-001).
    uint32_t burstPositionProofsForTesting() const { return burst_position_proofs_; }
    // INV-DESC-RUNG-PRIOR-001: frames demodulated at the commanded rung first, frames moved to
    // the rung in use after that, and commanded rungs adopted on a decoded frame. Decode thread.
    uint32_t rungTrialsForTesting() const { return rung_trials_; }
    uint32_t rungFallbacksForTesting() const { return rung_fallbacks_; }
    uint32_t rungAdoptionsForTesting() const { return rung_adoptions_; }
    DecoderState stateForTesting() const { return state_; }
    // The waveform the decode thread searches with, and the replaced ones parked for it to free
    // (retired_waveforms_, deferred reclamation).
    const IWaveform* waveformForTesting() const { return waveform_.get(); }
    size_t retiredWaveformsForTesting() const { return retired_waveforms_.size(); }
    int pendingTotalCodewordsForTesting() const { return pending_total_cw_; }
    size_t waveformFrameSamplesForTesting(int cw_count) const {
        return waveform_
            ? static_cast<size_t>(waveform_->getMinSamplesForCWCount(cw_count))
            : 0u;
    }
    void expireBurstTimeoutForTesting() {
        burst_start_fed_ = audioClockSamples() - 3600 * 48000;  // an hour of audio ago
    }
    void finalizeGroupEvmForTesting(const std::vector<DecodeResult>& metrics,
                                    bool geometry_proven,
                                    int expected_physical_frames) {
        burst_metric_templates_ = metrics;
        finalizeGroupEvmSnr(geometry_proven, expected_physical_frames);
    }

    // ========================================================================
    // STATUS
    // ========================================================================

    // Get last measured CFO
    float getLastCFO() const { return cfo_tracker_.tracked(); }

    // Set known CFO (for testing or when CFO is known from other source)
    // The handshake's measured CFO: tracked value AND the session reference a burst that
    // proves nothing falls back to (BUG-CFO-REVOKE-TO-ZERO).
    void setKnownCFO(float cfo_hz) {
        cfo_tracker_.store(cfo_hz);
        cfo_tracker_.setSessionReference(cfo_hz);
    }
    // The session CFO state, to put back (a monitor's direction receiver after the other station's
    // transmission: sync::CFOTracker::State).
    sync::CFOTracker::State cfoTrackerState() const { return cfo_tracker_.state(); }
    void restoreCfoTrackerState(const sync::CFOTracker::State& state) {
        cfo_tracker_.restore(state);
    }

    // Outcome-side CFO contract probe: a CRC/LDPC-valid connected control-first
    // OFDM frame must restore this certificate after a 0/N group revoked it.
    bool warmCFOCertifiedForTesting() const { return cfo_tracker_.pilotSeeded(); }
    // A session whose CFO a decoded group CERTIFIED at cfo_hz (setKnownCFO, then the certificate
    // a delivered group gives): the LTS stage then never corrects it (lts_cfo_update.hpp). Tools
    // hold it while the channel's CFO differs to measure a CFO step (measure_ack_fer
    // --certified-cfo-hz).
    void holdCertifiedCFOForTesting(float cfo_hz) {
        setKnownCFO(cfo_hz);
        cfo_tracker_.certifyWarm();
    }
    float sessionReferenceCFOForTesting() const { return cfo_tracker_.sessionReferenceCfoHz(); }
    // The multipath CFO phantom bound of the chirp the current waveform syncs on
    // (sync::chirpPhantomBoundHz, INV-CFO-PHANTOM-001: 4.9 Hz wideband, 1.40 Hz for the 500 Hz OFDM
    // chirp's 500 ms sweep, 0.69 Hz for the narrowband MC-DPSK chirp's 1 s sweep).
    float chirpPhantomBoundHz() const;

    // Expect the next connected OFDM frame to carry full chirp+LTS preamble.
    // This bootstraps OFDM-specific timing after an MC-DPSK handshake.
    void expectFullOFDMAnchorOnce();
    // The next expected full anchor is a CHIRP, as a 500 Hz descriptor announces for a resend or a
    // switch (SyncController::announced_chirp_anchor_): the group-start search waits for the chirp
    // instead of running the structure detector. For tools that send standalone chirp-anchored
    // frames (measure_ack_fer data4_full) - production sets it from the decoded descriptor.
    void announceChirpAnchorOnce();
    void clearFullOFDMAnchorExpectation();
    bool expectsFullOFDMAnchorForTesting() const;

    // The connection layer has entered the negotiated OFDM mode, but the peer
    // has not yet proved that it received our CONNECT_ACK.  During this short
    // responder-side half-open interval a repeated CONNECT still rides the
    // fixed MC-DPSK control PHY.  Keep one bounded cross-mode recovery candidate
    // for a true expected dual-chirp anchor; clear it as soon as an authoritative
    // post-handshake frame arrives.
    void setHandshakeConfirmationPending(bool pending);

    // §14.36: setConnectedOFDMMode / descriptor rate changes are DEFERRED to the
    // safe top-of-processBuffer boundary (they rebuild waveform_ and must not race
    // the RX decode thread). Production flushes them on the next processBuffer()
    // cycle. Tests that assert config state synchronously (no audio thread running)
    // call this to apply pending changes immediately — single-threaded only.
    void applyPendingConfigForTesting();

    // Get last measured fading index (from per-carrier magnitude variance)
    // 0-1 range, > 0.4 indicates significant fading
    float getLastFadingIndex() const { return last_fading_index_.load(); }
    // Whether this decoder measured a fading index since its reset (an OFDM LTS, or the
    // handshake's shared-chirp view). A decoder that never ran one - dual-listen's MC-DPSK
    // decoder in a fallback spell - reports 0.0 that means "unmeasured", not "AWGN".
    bool hasLastFadingIndex() const { return last_fading_index_valid_.load(); }
    // MEASUREMENT ONLY (tools and tests; no decision reads it): the frequency and temporal terms of
    // the last MC-DPSK fading index this decoder read from its waveform (the index is their sum,
    // MultiCarrierDPSKDemodulator::getFadingIndex). false until an MC-DPSK frame was measured.
    bool getLastFadingComponents(float& frequency, float& temporal) const {
        if (!last_fading_components_valid_.load(std::memory_order_acquire)) return false;
        frequency = last_fading_frequency_.load(std::memory_order_relaxed);
        temporal = last_fading_temporal_.load(std::memory_order_relaxed);
        return true;
    }

    // Channel coherence-TIME (Doppler) discriminator: separates Good (slow fading, high
    // score) from Moderate (fast, low score) where fading_index is blind. Trust the score
    // only when getLastDopplerCoherenceValid() is true (enough pooled data); else fall back
    // to fading_index. See docs/CHANNEL_DISCRIMINATOR_DESIGN_2026_06_15.md.
    float getLastDopplerCoherenceScore() const { return last_doppler_coherence_score_.load(); }
    float getLastMeasuredDopplerHz() const { return last_doppler_hz_.load(); }
    bool getLastDopplerCoherenceValid() const { return last_doppler_coherence_valid_.load(); }

    // Get last residual-derived OFDM in-band SNR estimate. Returns false
    // until an OFDM LTS/pilot residual has landed.
    bool hasLastOFDMBroadbandSNREstimate() const {
        return last_ofdm_broadband_snr_db_valid_.load();
    }

    // The station's clock (ultra/station_clock.hpp): ModemEngine hands every decoder its own, so the
    // evidence stamps below are on the time its StationCore and carrier sense read. Unset (a decoder
    // used alone): the decoder counts the audio it is fed.
    void setStationClock(const StationClock* clock) { station_clock_ = clock; }
    int64_t clockMs() const { return station_clock_ ? station_clock_->ms() : own_clock_.ms(); }

    // Decoder-evidence RX activity (see last_rx_signal_ms_), in clock ms.
    bool rxSignalActiveWithin(int64_t within_ms) const {
        return (clockMs() - last_rx_signal_ms_.load()) <= within_ms;
    }
    // Raw stamp accessor — consumers comparing against an ARM time (repeat
    // cancel must count only evidence NEWER than the arm, not the decode of the
    // very group whose ack armed it).
    int64_t lastRxSignalMs() const { return last_rx_signal_ms_.load(); }
    void stampRxSignal() const { last_rx_signal_ms_.store(clockMs()); }
    // SUBSTANTIVE evidence — proof a peer transmission is genuinely
    // arriving (accepted sync, consumed descriptor, codewords decoding), as
    // opposed to the broad stamp above, which fires on every decode ATTEMPT
    // including false-lock rejects on idle noise. The ack-repeat cancel must
    // use THIS one: otherwise the repeat (armed to save a one-way-faded ack) is
    // canceled by the decoder rejecting noise candidates in a silent gap —
    // "inbound transmission in progress" with nothing on the air. The broad
    // stamp stays for listen-before-ACK, where conservative deferral is right.
    int64_t lastRxSubstantiveMs() const { return last_rx_substantive_ms_.load(); }
    // Clock ms when the anchored-burst backstop last fired. Its re-confirm ACK is
    // emitted synchronously from that callback, so a tone ACK produced within
    // kBackstopAckProvenanceMs of this stamp is timer-driven (INV-TONE-ACK-005).
    int64_t lastAnchoredBackstopMs() const { return last_anchored_backstop_ms_.load(); }
    void stampAnchoredBackstop() const { last_anchored_backstop_ms_.store(clockMs()); }
    bool hasLastPhysicalSnr() const { return last_physical_snr_valid_.load(); }
    // MC-DPSK rate change: the constellation the last decoded MC-DPSK frame used.
    // reset() calls so far (any thread). Not the overflow's discards, which keep what was decoded:
    // the receiver's dispatcher drops an outcome captured before a reset (INV-RX-THREAD-001).
    uint32_t explicitResets() const { return explicit_resets_.load(std::memory_order_acquire); }
    Modulation lastMcDpskRxModulation() const {
        return static_cast<Modulation>(last_mc_dpsk_rx_modulation_.load(std::memory_order_relaxed));
    }
    float lastPhysicalSnrDb() const { return last_physical_snr_db_.load(); }
    // Handoff §5: distribution over the recent physical readings.
    // Returns readings-count; mean is linear-domain (fade-averaged), spread
    // is the dB standard deviation of the samples. Every sample, whatever its level.
    size_t physicalSnrStats(float& mean_db, float& spread_db) const {
        return physicalSnrStatsWhere(mean_db, spread_db,
                                     [](const PhysicalSnrSample&) { return true; });
    }
    // The same over the samples taken at one level and modulation: the physical readings a
    // reading of that waveform is comparable with (the SNR-SANITY test).
    size_t physicalSnrStatsAt(ReadingLevel level, Modulation mod, float& mean_db,
                              float& spread_db) const {
        return physicalSnrStatsWhere(mean_db, spread_db, [&](const PhysicalSnrSample& s) {
            return s.level == level && s.mod == mod;
        });
    }
    // A declared channel change (a waveform-follow crossing into MC-DPSK): the distribution
    // restarts, as reset() does for a new QSO.
    void resetPhysicalSnrEvidence() {
        last_physical_snr_valid_.store(false);
        last_physical_snr_db_.store(0.0f);
        std::lock_guard<std::mutex> lk(physical_ring_mutex_);
        physical_ring_count_ = 0;
    }
    void notePhysicalSnrSample(const PhysicalSnrSample& sample) const {
        std::lock_guard<std::mutex> lk(physical_ring_mutex_);
        physical_ring_[physical_ring_count_ % kPhysicalSnrRing] = sample;
        ++physical_ring_count_;
    }
    // The latest group start on the sample clock, whichever path found it (an accepted full anchor,
    // a descriptor-framed group start, a late join): the listen-before-ACK deadline's reference.
    void noteGroupStartAbs(uint64_t abs) {
        uint64_t prev = last_anchor_abs_.load(std::memory_order_relaxed);
        while (abs > prev &&
               !last_anchor_abs_.compare_exchange_weak(prev, abs, std::memory_order_relaxed)) {
        }
    }
    // A delivered group's anchor from its own geometry (finalizeBurstGroup): it replaces any stamp
    // inside the group (a per-member late-join stamp names a later member, so the anchor read
    // younger than it was and the ACK-length cap too long); a stamp past the group's end belongs to
    // a newer group and stays.
    void noteDeliveredGroupAnchorAbs(uint64_t anchor_abs, uint64_t group_end_abs) {
        uint64_t prev = last_anchor_abs_.load(std::memory_order_relaxed);
        while (prev <= group_end_abs &&
               !last_anchor_abs_.compare_exchange_weak(prev, anchor_abs,
                                                       std::memory_order_relaxed)) {
        }
    }
    // Audio time since the latest group start (noteGroupStartAbs), -1 when none since the last
    // reset: the listen-before-ACK deadline (deferredToneAckCannotEndBeforeResend).
    int64_t msSinceLastAnchor() {
        const uint64_t anchor = last_anchor_abs_.load(std::memory_order_relaxed);
        if (anchor == 0) return -1;
        uint64_t fed;
        {
            std::lock_guard<std::mutex> lk(sync_controller_.ring_.buffer_mutex_);
            fed = sync_controller_.ring_.total_fed_;
        }
        return fed > anchor ? static_cast<int64_t>((fed - anchor) / 48) : 0;
    }
    // The peer's physical turn ended on ANOTHER decoder: dual-listen's decoder on the other waveform
    // delivered the turn's last frame. A provisional air gate (armed on a chirp anchor, a ceiling of
    // the longest OFDM turn) then guards nothing: a half-duplex peer's turn is over, and it sends no
    // more until it hears the ACK or its timeout. Kept, the OFDM listener's gate - armed on the
    // MC-DPSK burst's own dual chirp - held every MC-DPSK end-of-turn ACK up to its 5.5 s budget
    // (TNC ITU Good 8 dB seed 511: one-frame DQPSK rounds of 14.8 s, ~6 s of which were this hold;
    // BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK). An exact (descriptor/marker) end is left alone. Any thread.
    void notePeerTurnCompletedElsewhere() {
        if (burst_air_end_provisional_.exchange(false, std::memory_order_relaxed)) {
            provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
            provisional_burst_anchor_full_chirp_.store(false, std::memory_order_relaxed);
            burst_air_end_abs_.store(0, std::memory_order_relaxed);
            peer_turn_completed_elsewhere_.store(true, std::memory_order_release);
        }
    }
    uint64_t burstAirSamplesRemaining() {
        const uint64_t end = burst_air_end_abs_.load(std::memory_order_relaxed);
        if (end == 0) return 0;
        uint64_t fed;
        {
            std::lock_guard<std::mutex> lk(sync_controller_.ring_.buffer_mutex_);
            fed = sync_controller_.ring_.total_fed_;
        }
        return end > fed ? end - fed : 0;
    }
    void setRealTimeAudio(bool v) { sync_controller_.real_time_audio_ = v; }
    // The receiver's learned noise floor across the band (the engine's carrier sense, which outlives
    // this decoder's threads): the lock gap reading (readLockGap) reads each bin over its own noise and
    // leaves out the bins outside the receive filter (BUG-PING-SSB-FILTER-TRAINING-UNSEEN), with the
    // floor learned before the frame's first chirp (noiseFloorBeforeLocked). Null: every bin as
    // received. Set before the decoder runs; read on the thread that feeds the audio.
    void setNoiseFloorSource(const audio::SpectralCarrierSense* source) {
        noise_floor_source_ = source;
        if (source) {
            own_noise_floor_.reset();
        } else if (!own_noise_floor_) {
            own_noise_floor_ = std::make_unique<audio::SpectralCarrierSense>();
        }
    }
    void setAnchoredBurstNoGroupCallback(std::function<void(bool payload_seen)> cb) {
        anchored_burst_no_group_callback_ = std::move(cb);
    }
    // Compact MC-DPSK DATA frames (protocol/mcdpsk_frame.hpp): the session's addresses (24-bit
    // callsign hashes; the frame CRC is seeded from them). Any thread.
    void setMcDpskSessionAddresses(uint32_t local_hash, uint32_t peer_hash) {
        mc_compact_local_hash_.store(local_hash);
        mc_compact_peer_hash_.store(peer_hash);
    }
    // ---------------------------------------------------------------------------------------
    // Monitor mode only (a listen-only station following sessions it holds no addresses for;
    // monitor_station.hpp). Every setting defaults to the station's behaviour, unchanged.
    // ---------------------------------------------------------------------------------------
    // INV-MONITOR-SEED-001: compact OFDM DATA frames without the session's addresses are decoded
    // against the book's direction seeds, and a frame none verifies is handed to the book as a
    // seed candidate (and treated as failed). Null (every station): never consulted.
    // Compact MC-DPSK frames this decoder decoded by the monitor's seed search (no session
    // addresses, a seed book): 0 on every station's receiver (CTest MonitorJoin pins it).
    uint64_t mcDpskSeedSearchDecodes() const { return mc_seed_search_decodes_.load(); }
    void setMonitorSeedBook(std::shared_ptr<MonitorSeedBook> book) {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        monitor_seed_book_ = std::move(book);
    }
    // The CFO prior an OFDM frame's LTS stage starts from (lts_cfo_update.hpp). A receiver that
    // never heard its sender's chirp (a monitor that tuned in mid-QSO) has no CFO reference: the
    // only bound on its sender's offset is the LTS pair's own unambiguous range, +-1/(2 T_sym). So
    // while the tracker holds no session reference and no certificate, the prior is uniform over
    // that range (WithoutReference). A receiver that hears several transmitters on purpose (the
    // monitor's scout) keeps no certified CFO between frames (Always). Station: the dual-chirp
    // phantom prior, as always.
    enum class MonitorCfoPrior : uint8_t { Station, WithoutReference, Always };
    void setMonitorCfoPrior(MonitorCfoPrior prior) {
        monitor_cfo_prior_.store(prior, std::memory_order_relaxed);
    }
    // BUG-MONITOR-FOREIGN-DESCRIPTOR: a burst descriptor carries no identity, so a monitor
    // direction receiver also takes the OTHER station's group; once a frame from that station has
    // been decoded elsewhere, the group it declared here is dropped as the overflow path drops a
    // stale one (state back to searching, descriptor geometry and held members cleared). True when
    // a group was dropped. Monitor thread, between processBuffer calls.
    bool abandonBurstGroupForMonitor(const char* why);
    // BUG-MONITOR-LONE-FRAME-NO-PICK: a monitor receiver that never heard the connect pick (it
    // missed the CONNECT_ACK, or joined mid-QSO) demodulates at a rung the sender may not use, and
    // a lone DATA frame declares no rung (no descriptor). With the ladder on, a connected OFDM
    // frame outside any declared group that fails at the rung in use, while its LTS pair proves a
    // frame is there, is demodulated at each enabled rung of the session's ladder (each rung's
    // deterministic codeword count, the receiver's own counterfactual rule) and decoded there; the
    // CRC decides. Its slice waits for the longest such frame. Off (every station): unchanged.
    void setMonitorRungLadder(bool on) { monitor_rung_ladder_.store(on, std::memory_order_relaxed); }
    // Lone frames the ladder was run on, demodulations and turbo decodes it spent, frames it
    // recovered (monitor statistics).
    struct MonitorLadderStats {
        uint64_t frames = 0;
        uint64_t demodulations = 0;
        uint64_t decodes = 0;
        uint64_t recovered = 0;
    };
    MonitorLadderStats monitorLadderStats() const {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        return monitor_ladder_stats_;
    }
    // What each of this decoder's hypothesis families tried, kept and cost (INV-RX-HYPOTHESIS-001).
    // Any thread.
    HypothesisTotals hypothesisTotals() const { return hypotheses_.totals(); }
    // Tests: one turbo frame decode of `soft` (with the OFDM combiner), read as the reception at
    // stream position `pos`: member `member` of a `group_size`-frame burst group whose first heard
    // frame (member 0) is there, or a lone frame (member -1).
    v2::CodewordStatus decodeTurboFrameForTesting(const std::vector<float>& soft, CodeRate rate,
                                                  int cw_count, uint64_t pos, int member,
                                                  int group_size);
    size_t ofdmCombinerHeldForTesting() const { return ofdm_data_combiner_.heldCopies(); }

    // MC-DPSK rate change: a connected MC-DPSK data frame this decoder could not decode, with the
    // constellation its burst was at (static_cast<int>(Modulation)), or -1 when the burst's first
    // frame failed at every constellation. Decode thread; same class as the frame callback.
    // Dual-listen chirp hint (BUG-CONNECTED-OFDM-IGNORES-CHIRP). A connected MC-DPSK decoder that
    // locks a dual chirp reports how many samples ago the frame's training began; the engine hands
    // it to the OFDM primary (noteExternalChirpAnchor), whose structure-only group search does not
    // look for chirps. Decode thread, after this decoder's buffer mutex is released (the receiver
    // takes its own: INV-RX-LOCK-ORDER-001).
    void setChirpLockCallback(std::function<void(size_t samples_ago)> cb) {
        chirp_lock_callback_ = std::move(cb);
    }
    // A dual chirp whose training began samples_ago samples before this decoder's newest sample
    // (same audio stream, the other slot's clock): the next search pass runs this decoder's own
    // chirp+LTS detector on the window around it. Any thread.
    void noteExternalChirpAnchor(size_t samples_ago);
    // Test seam: forget the search floor (as reset() does), so a test can pin that a hint into a
    // delivered group is dropped on the group's span alone.
    void clearSearchFloorForTesting() {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.search_floor_abs_ = 0;
        sync_controller_.ring_.search_floor_abs_valid_ = false;
    }
    // The light-LTS acceptance thresholds this decoder applies to a connected light search
    // (runSyncDetectors -> SyncController::detectConnectedLightSync). `warm_window`: the warm
    // cadence plan's narrow window (SearchWindowResult::used_warm_narrow_window), whose candidate
    // span is `candidate_span_samples`. Public for CTest StreamingSignalPolicy.
    // Owner thread (reads the reject streak, applying a posted clear).
    ::ultra::sync::signal_policy::LightSyncThresholds connectedLightSyncThresholds(
        bool warm_window, size_t candidate_span_samples);
    // This decoder is the dual-listen listener (ModemEngine::configureListener; the flip in
    // setWaveformMode): its MC-DPSK locks include faded OFDM anchors, so a lost first frame
    // continues as a burst only on MC-DPSK evidence (continueMcDpskCompactBurstAfterLostFirstFrame).
    // Any thread.
    void setDualListenListener(bool listener) {
        dual_listen_listener_.store(listener, std::memory_order_relaxed);
    }
    void setMcDpskFrameLostCallback(std::function<void(int modulation)> cb) {
        mc_dpsk_frame_lost_callback_ = std::move(cb);
    }
    // A connected MC-DPSK burst ended (its window ran out, its next slot read as noise, its audio
    // stopped) after delivering frames, none of them the turn's end (PHYSICAL_BURST_END): the
    // frame that carried the end was lost. The receiver's ARQ acknowledges a burst only on that
    // frame, so without this the frames it did decode wait for the sender's timeout and resend
    // (BUG-MCDPSK-TAIL-LOST-NO-ACK). Decode thread, after the burst's last delivered frame.
    void setMcDpskBurstTailLostCallback(std::function<void(int frames_delivered)> cb) {
        mc_dpsk_burst_tail_lost_callback_ = std::move(cb);
    }
    // MC-DPSK rate change: for each burst whose first compact frame decoded at a rung with a rung
    // above it, whether that frame still decodes with 4x the in-band noise (the upper rung halves
    // the phase decision distance: 6.02 dB). The receiver probes up only on this evidence.
    void setMcDpskMarginCallback(std::function<void(bool upper_rung_margin)> cb) {
        mc_dpsk_margin_callback_ = std::move(cb);
    }
    // A connected MC-DPSK burst's first frame decoded at another frame size (codewords) than the
    // session's: the peer changed geometry (e.g. fell back to the follow's down target). Decode
    // thread, before the frame is delivered.
    void setMcDpskGeometryCallback(std::function<void(int cw_count)> cb) {
        mc_dpsk_geometry_callback_ = std::move(cb);
    }
    // A marker-armed candidate was abandoned without trustworthy group geometry.
    // This is state-only provenance: consumers may cancel a pending experiment,
    // but must not synthesize an ACK, delivery outcome, or rate observation.
    void setBurstOutcomeUnknownCallback(std::function<void()> cb) {
        burst_outcome_unknown_callback_ = std::move(cb);
    }
    void stampRxSubstantive() const {
        const int64_t now = clockMs();
        last_rx_substantive_ms_.store(now);
        last_rx_signal_ms_.store(now);  // substantive implies signal
    }
    float getLastOFDMBroadbandSNREstimate() const {
        return last_ofdm_broadband_snr_db_.load();
    }

    // Radio-agnostic decision-directed EVM SNR (dB) — captured at decode time (same as
    // the broadband value) so it survives the per-burst demod reset. Nothing consumes it
    // yet — Stage 1 parallel source for tests/logging/Stage 2.
    bool hasLastEvmSnr() const {
        return last_evm_snr_db_valid_.load();
    }
    float getLastEvmSnrDb() const {
        return last_evm_snr_db_.load();
    }
    const std::vector<float>& getLastGroupEvmSnrFrames() const {
        return last_group_evm_snr_frames_;  // decode-thread/group-callback scope
    }
    const std::vector<FrameCarrierReadings>& getLastGroupFrameCarriers() const {
        return last_group_frame_carriers_;  // decode-thread/group-callback scope
    }
    // The group's frames' channel SNRs (DecodeResult::channel_snr, INV-SNR-SCALE-001; not_measured
    // where a frame measured none). Decode-thread / group-callback scope.
    const std::vector<snr_scale::ChannelSnr>& getLastGroupChannelSnrFrames() const {
        return last_group_channel_snr_frames_;
    }
    // The group's frames' own fading evidence (DecodeResult::frame_fading, INV-FADING-EVIDENCE-001:
    // unmeasured where a frame measured none). A burst member reaches the protocol through the group
    // callback, never deliverFrame, so this is its evidence's only path. Decode-thread / group-callback scope.
    const std::vector<FadingEvidence>& getLastGroupFadingEvidenceFrames() const {
        return last_group_fading_evidence_frames_;
    }
    // The group's frames' within-frame channel motion (normalized lag-1 autocovariance of each
    // carrier's pilot |H|, OFDMDemodulator getLastPilotTemporalAutocov; -1 where unmeasured).
    const std::vector<float>& getLastGroupTemporalCvFrames() const {
        return last_group_temporal_cv_frames_;  // decode-thread/group-callback scope
    }
    const std::vector<size_t>& getLastGroupEvmCarrierCounts() const {
        return last_group_evm_carrier_counts_;  // decode-thread/group-callback scope
    }

    // THE receiver's noise floor (INV-NOISE-FLOOR-001): the in-band noise power the station's carrier
    // sense learned (setNoiseFloorSource; a decoder used alone learns its own from the audio it is
    // fed) - every receive bin, censored against the signals its tests detect, learned through
    // sessions and across decoder resets. The idle SNR is the peer's measured chirp power over it.
    struct IdleNoise {
        bool valid = false;          // the floor is learned (in_band_power, noise_rms)
        double in_band_power = 0.0;  // through the in-band filter (ultra/in_band.hpp)
        float noise_rms = 0.0f;
        bool snr_valid = false;      // a peer's power is measured too
        float snr_db = 0.0f;         // the idle in-band SNR
    };
    IdleNoise idleNoise() const;

    // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET): latest per-burst RX level verdict
    // (protocol::connection_policy::RxLevelVerdict as int: 0=OK, 1=LOW, 2=CLIPPED)
    // and its measurement sequence number (bumps once per fresh per-group
    // measurement; consumers dedup on it). Lock-free.
    int getRxLevelVerdict() const { return rx_level_verdict_.load(std::memory_order_relaxed); }
    uint32_t getRxLevelVerdictSeq() const {
        return rx_level_verdict_seq_.load(std::memory_order_relaxed);
    }

    // Get decoder statistics
    DecoderStats getStats() const;

    // Seed the passive warm-sync timing state (derived only from successfully decoded OFDM
    // frames; contiguous frames: the cadence is the last frame's own span, no separate gap).
    void seedExpectedFrameArrivalAfterSamples(size_t delay_samples,
                                              float confidence = 0.50f);

    // Get number of samples in buffer
    size_t samplesInBuffer() const;
    size_t bufferCapacitySamples() const { return sync_controller_.ring_.buffer_capacity_samples_; }

    // Check if waveform is synchronized
    bool isSynced() const;

    // Get constellation symbols for display
    std::vector<std::complex<float>> getConstellationSymbols() const;
    Modulation getConstellationModulation() const;

    // ========================================================================
    // LIFECYCLE
    // ========================================================================

    // Reset decoder state (clear buffer, reset waveform).
    // reset_doppler_coherence=false preserves the slow Doppler-coherence estimator's snapshot
    // pool across the reset — used by ModemEngine::clearRxBuffer inside a session (before
    // 2026-12-10 at every half-duplex turnaround); wiping the disc there starves it below its
    // 8-snapshot minimum so it never validates on a real transfer (task #55).
    void reset(bool reset_doppler_coherence = true);

    // Signal shutdown - wakes processBuffer() to return
    void stop();

    // Clear shutdown flag (call after stop() + join() to reuse decoder)
    // Needed when switching from async decode thread to synchronous mode
    void clearShutdown() { shutdown_.store(false); }

    // ========================================================================
    // TONE-BURST ACK MONITOR (§15)
    // ========================================================================
    //
    // Detector running in parallel with the OFDM decode path. Fed the same
    // audio chunks as the OFDM buffer (call before the buffer mutex_ guard so
    // OFDM decode timing is unaffected); it detects only while armed
    // (armToneBurstMonitor). When a tone-burst ACK is detected, the installed
    // callback fires synchronously on the audio thread.
    //
    // The front end installs a hook into Connection::onToneBurstAck: the
    // tone-burst path is the authoritative ACK source.
    using ToneBurstAckCallback =
        ultra::waveform::tone_burst_ack::ToneBurstAckCallback;
    using ToneBurstAckAcceptancePredicate =
        ultra::waveform::tone_burst_ack::ToneBurstAckAcceptancePredicate;
    using ToneBurstAckDetection =
        ultra::waveform::tone_burst_ack::ToneBurstAckDetection;

    // Replace the tone-burst detection callback. Default callback emits an
    // INFO log line summarizing the detection.
    // The three monitor hooks are installed by the feeding thread at its next feedAudio, like an
    // arm: the dual-listen role flip (ModemEngine::setWaveformMode -> applyStoredDecoderSettings)
    // re-installs them on a decoder that is being fed, and the monitor calls them inside its feed.
    // Any thread.
    void setToneBurstAckCallback(ToneBurstAckCallback cb);
    void setToneBurstAckAcceptancePredicate(
        ToneBurstAckAcceptancePredicate predicate) {
        std::lock_guard<std::mutex> lock(tone_arm_mutex_);
        tone_pred_next_ = std::move(predicate);
        tone_pred_pending_ = true;
    }
    void setToneBurstAckInFlightSpanProvider(std::function<size_t()> provider) {
        std::lock_guard<std::mutex> lock(tone_arm_mutex_);
        tone_span_next_ = std::move(provider);
        tone_span_pending_ = true;
    }

    // For tests + diagnostics: how many tone-burst ACKs the monitor has
    // decoded since construction or last reset.
    uint64_t toneBurstAcksDetected() const {
        return tone_monitor_detections_.load(std::memory_order_acquire);
    }

    // Arm the tone-burst monitor for an expected ACK arrival window. The
    // Connection layer calls this right after queueing a data burst on the
    // TX path; the monitor then runs detection at a tight cadence until
    // either a successful decode fires or the window elapses. Outside the
    // armed window, detection idles and the audio thread carries zero
    // monitor CPU cost (no polling jitter).
    // Any thread. The monitor belongs to the feeding thread (it buffers and detects inside
    // feedAudio): an arm or re-arm is posted with its deadline on the monitor's stream, measured from
    // the samples fed when it was called, and applied by feedAudio at entry, before the append - an
    // arm from the protocol's thread wrote armed_ and the deadline while the feeder expired the window
    // and moved its scan position (TSan, ResetFeedRaceToneAck: a fresh arm could be lost).
    // Composition before the next feed: arm keeps the later deadline (as ToneBurstAckMonitor::arm);
    // rearm replaces the window.
    void armToneBurstMonitor(uint32_t window_ms) { postToneMonitorArm(window_ms, /*rearm=*/false); }
    void rearmToneBurstMonitor(uint32_t window_ms) { postToneMonitorArm(window_ms, /*rearm=*/true); }

private:
    // ========================================================================
    // INTERNAL HELPERS
    // ========================================================================

    // §14.36: setDataMode body without acquiring buffer_mutex_. Callable from
    // contexts that already hold it (the BURST_HEADER intercept inside
    // processBuffer) so the receiver can switch rate from the descriptor's
    // declaration mid-transfer for per-block rate adaptation.
    void applyDataModeUnlocked(Modulation mod, CodeRate rate);

    // §14.36 crash-safe descriptor-driven rate switch: the descriptor intercept
    // sets these (under the local buffer_mutex_ scope it already holds) instead
    // of calling applyDataModeUnlocked() directly. The actual reconfigure (which
    // replaces modulator_/demodulator_/chirp_sync_ unique_ptrs) runs at the TOP
    // of the NEXT processBuffer call — a clean boundary where no decode state
    // is mid-flight. Without this defer, the configure() ran inside processBuffer
    // and the rest of the loop would continue with internal state that the configure()
    // had just replaced (SIGSEGV in HilbertTransform::process).
    bool pending_descriptor_rate_change_ = false;
    Modulation pending_descriptor_mod_ = Modulation::DQPSK;
    CodeRate pending_descriptor_rate_ = CodeRate::R1_4;
    // Who posted the pending change: a burst descriptor read off the air (the decode thread's
    // intercept: what the sender is sending now) or a session request (setDataMode). A later
    // connected-mode request (setConnectedOFDMMode) supersedes a session request - requests apply in
    // the order they were made - and never an air descriptor (BUG-CONNECTED-DATAMODE-OVERTAKEN).
    bool pending_descriptor_from_air_ = false;
    void applyPendingDescriptorDataMode();  // called at top of processBuffer
    // setMCDPSKConfig rebuilds the MC-DPSK waveform; like every waveform swap it
    // is deferred to the top of processBuffer (decode thread, buffer mutex held): a swap from the
    // protocol/GUI thread would free the waveform under a running chirp search (SIGSEGV in
    // ChirpSync::detectChirpTemplateFFT when MC-DPSK changes constellation mid-session).
    void applyPendingMCDPSKConfig();
    MultiCarrierDPSKConfig pending_mc_dpsk_config_;
    bool pending_mc_dpsk_config_set_ = false;

    // End the active burst descriptor: clear the descriptor latch and the
    // descriptor-owned group-size lock. This synchronous form is DECODE-THREAD-ONLY.
    void clearActiveBurstDescriptorGeometry();

    // feedAudio(), reset(), and setMode() may run while the decode thread is
    // inside a waveform method. They clear the logical descriptor latch under
    // ring_.buffer_mutex_ but defer mutation of the live waveform/interleaver
    // until the safe top-of-processBuffer boundary.
    void deferActiveBurstDescriptorGeometryResetLocked();
    void applyPendingActiveBurstDescriptorGeometryReset();
    std::atomic<bool> pending_active_burst_geometry_reset_{false};

    // setConnectedOFDMMode also replaces waveform_ (constructs a new
    // OFDMChirpWaveform). Same race as above — if it runs while RX is
    // mid-searchForSync (which releases buffer_mutex_ for the work), the
    // destructor of the old waveform_ invalidates state the RX thread is still
    // using -> SIGSEGV in HilbertTransform::process. Deferred to the same safe boundary.
    bool pending_connected_ofdm_change_ = false;
    protocol::WaveformMode pending_connected_ofdm_mode_ = protocol::WaveformMode::OFDM_CHIRP;
    ModemConfig pending_connected_ofdm_config_;
    Modulation pending_connected_ofdm_mod_ = Modulation::DQPSK;
    CodeRate pending_connected_ofdm_rate_ = CodeRate::R1_4;
    void applyPendingConnectedOFDMMode();  // called at top of processBuffer

    // Search for sync in recent samples
    void searchForSync();

    // searchForSync's stages (streaming_sync_acquisition.cpp), in pipeline order. They share one
    // SyncSearchAttempt; a stage that can end the pass returns whether it did (except
    // acquireSyncSearchWindow: whether a window is ready).
    struct SyncSearchAttempt;
    void fireAnchoredBurstBackstopIfDue();
    void planSyncSearch(SyncSearchAttempt& ctx, size_t preamble);
    bool takeDeferredFutureSyncWindow(SyncSearchAttempt& ctx);
    void takeExternalChirpHintWindow(SyncSearchAttempt& ctx);
    bool acquireSyncSearchWindow(SyncSearchAttempt& ctx);
    void runSyncDetectors(SyncSearchAttempt& ctx);
    void tryOtherBandwidthDualListenSync(SyncSearchAttempt& ctx);
    void tryNarrowbandDualListenSync(SyncSearchAttempt& ctx);
    void tryWidebandDualListenSync(SyncSearchAttempt& ctx);
    // The decoder's waveform is the 500 Hz MC-DPSK profile (mc_dpsk_presets::narrowband()'s chirp).
    bool waveformIsNarrowbandMcDpsk() const { return isNarrowbandMcDpsk(waveform_.get()); }
    static bool isNarrowbandMcDpsk(const IWaveform* wf);
    // A fresh wideband MC-DPSK waveform at the session profile and constellation (setMode's).
    std::unique_ptr<IWaveform> makeWidebandMcDpskWaveform() const;
    // endCallBandwidth with the ring's buffer mutex held.
    void endCallBandwidthLocked();
    bool deferSyncBeyondLiveAudio(SyncSearchAttempt& ctx);
    void acceptDetectedSync(SyncSearchAttempt& ctx);
    void measureBurstNoiseReference(const SyncSearchAttempt& ctx);
    void noteChirpSpanPowerSample(const SyncSearchAttempt& ctx);
    void commitSyncLocked(SyncSearchAttempt& ctx);
    bool rejectReplayedSyncLocked();
    void armHalfOpenConnectFallbackLocked(const SyncSearchAttempt& ctx, size_t abs_training_pos);
    float syncCfoForAcceptedSync(SyncSearchAttempt& ctx);
    void noteSyncSearchMiss(const SyncSearchAttempt& ctx);

    // A repeated fixed-profile CONNECT has the same dual-chirp timing anchor as
    // connected OFDM, but its 4-CW MC-DPSK body is much longer than the first
    // OFDM decode attempt.  Poll the retained raw ring asynchronously and make
    // one MC-DPSK attempt after the complete body is resident.  Returns true
    // only when a CONNECT was delivered (the caller must end this decode tick).
    struct PendingHandshakeMCDPSKConnect;
    bool tryDecodePendingHandshakeMCDPSKConnect();
    bool resetFalseOFDMStateAfterRecoveredConnect(
        const PendingHandshakeMCDPSKConnect& candidate,
        size_t frame_end_abs);

    // Check if we have enough samples to decode
    void checkIfReadyToDecode();

    // How many samples a frame at sync_position_ needs in the ring before it is decoded, which is
    // also the length its decode slices: ONE computation for the readiness gate
    // (checkIfReadyToDecode) and the slice (selectFrameSampleRequirement), so the two cannot
    // disagree (streaming_ofdm_decode.cpp; FrameSampleRequirement in streaming_decode_internal.hpp).
    struct FrameSampleRequirement;
    FrameSampleRequirement frameSampleRequirement(bool is_ofdm, bool at_readiness);
    // The frame's audio in the ring (buffer_mutex_ held): the samples from sync_position_ to the
    // write position, and a copy of the first n of them (n <= samplesFromSyncLocked()).
    size_t samplesFromSyncLocked() const;
    void copyFromSyncLocked(size_t n, std::vector<float>& out) const;

    // Decode the current frame
    void decodeCurrentFrame();

    // decodeCurrentFrame's stages (streaming_ofdm_decode.cpp), in pipeline order. They share one
    // FrameDecodeAttempt; a stage that can finish the frame's decode returns whether it did (except
    // demodulateDataFrame: whether the frame's soft bits are ready).
    struct FrameDecodeAttempt;
    struct ControlPeekProfile;
    struct BurstDescriptorRx;
    bool resetDuringDecode(const FrameDecodeAttempt& ctx) const;
    void resumeSearchWithoutWaveform();
    bool sliceFrameFromRing(FrameDecodeAttempt& ctx);
    void selectFrameSampleRequirement(FrameDecodeAttempt& ctx);
    void copyFrameFromRing(FrameDecodeAttempt& ctx);
    bool holdTruncatedBurstFrame(FrameDecodeAttempt& ctx);
    void advancePastFalseOFDMLock(const FrameDecodeAttempt& ctx);
    void prepareLockWindow(FrameDecodeAttempt& ctx);
    streaming_frame_policy::LockGapReading readLockGap(const FrameDecodeAttempt& ctx);
    bool runControlFirstOfdmPeek(FrameDecodeAttempt& ctx);
    bool acceptControlFirstCodeword(FrameDecodeAttempt& ctx,
                                    const std::vector<float>& control_soft_bits,
                                    const ControlPeekProfile& profile,
                                    float proven_step_cfo_hz =
                                        std::numeric_limits<float>::quiet_NaN(),
                                    const char* proven_step_reading = "LTS");
    bool retryControlFirstAtCfoStep(FrameDecodeAttempt& ctx, const ControlPeekProfile& profile,
                                    const cfo_step::Hypothesis& step);
    std::pair<bool, Bytes> decodeControlFirstCodeword(const FrameDecodeAttempt& ctx,
                                                      const std::vector<float>& control_soft_bits);
    void certifyControlFrameCfo();
    // INV-CFO-FRAME-001: the frame just demodulated feeds the tracker its frame_cfo::read reading;
    // `decoded` (CRC pass) certifies a reading that certifies.
    frame_cfo::Reading takeFrameCfo(bool decoded);
    void settleDecodedFrameCfo(FrameDecodeAttempt& ctx);
    void consumeBurstDescriptor(FrameDecodeAttempt& ctx, const v2::HeaderInfo& hdr,
                                const Bytes& data_r14, const ControlPeekProfile& profile);
    void applyBurstDescriptor(const FrameDecodeAttempt& ctx, const v2::HeaderInfo& hdr,
                              const Bytes& data_r14, BurstDescriptorRx& desc);
    void handOffDescriptorWarmSync(const FrameDecodeAttempt& ctx, const BurstDescriptorRx& desc);
    void deliverControlFirstFrame(FrameDecodeAttempt& ctx, const v2::HeaderInfo& hdr,
                                  const Bytes& data_r14, const ControlPeekProfile& profile);
    void handleUnarmedBurstGroupMember(const FrameDecodeAttempt& ctx);
    bool demodulateDataFrame(FrameDecodeAttempt& ctx);
    void retryBurstMarkerFrameTiming(FrameDecodeAttempt& ctx);
    bool decodeMcDpskFirstFrameStages(FrameDecodeAttempt& ctx);
    bool connectedLockIsOfdmAnchor(FrameDecodeAttempt& ctx);
    uint32_t ofdm_anchor_locks_dropped_ = 0;  // connectedLockIsOfdmAnchor verdicts (decode thread)
    bool rejectUnusableSoftBits(FrameDecodeAttempt& ctx);
    bool rejectFalseLockOnWeakLlrs(FrameDecodeAttempt& ctx);
    bool decodeFastHandshakeStage(FrameDecodeAttempt& ctx);
    bool armMarkedGroupHead(FrameDecodeAttempt& ctx);
    void armBurstAccumulation(FrameDecodeAttempt& ctx);
    void feedBackOfdmPilotCfo();
    bool peekMcDpskFirstCodeword(FrameDecodeAttempt& ctx);
    bool escalateConnectedOfdmPeek(FrameDecodeAttempt& ctx);
    void settleMcDpskChirpCfoStep(FrameDecodeAttempt& ctx);
    void recoverOfdmSmallControlFrame(FrameDecodeAttempt& ctx);
    bool consumeRecoveredBurstDescriptor(FrameDecodeAttempt& ctx);
    void recoverFrameAtCfoStep(FrameDecodeAttempt& ctx);
    // CFO step (INV-CFO-007): the frame just demodulated, if it fails, is demodulated once more at
    // its finest reading of a CFO its prior cannot explain - its pilots' common-phase slope when that
    // is as fine as its LTS pair and agrees with the pair's step, else the pair's step
    // (cfo_step::finest); a CRC pass there proves the step. slope_alone: a lone data frame whose
    // pair offers no step may ask its slope alone. A re-demodulation at a slope reading holds the
    // LTS stage (cfo_prior_held_for_redemod_).
    cfo_step::Hypothesis frameCfoStepHypothesis(bool slope_alone) const;
    // BUG-FAILED-FRAME-CFO-LATCH: the tracker as a lone OFDM frame found it (taken at its first pilot
    // feedback), put back when the frame fails its CRC.
    void refeedFramePilotCfo(const FrameDecodeAttempt& ctx);
    void noteFrameCfoWalkStart(const FrameDecodeAttempt& ctx);
    void undoFailedFrameCfoWalk(const FrameDecodeAttempt& ctx);
    void adoptCrcProvenCfoStep(float step_cfo_hz, float held_cfo_hz, const char* frame_kind,
                               const char* reading_kind = "LTS");
    void recordDecodeTimeAndMetrics(FrameDecodeAttempt& ctx);
    void noteDecodedFrameFadingIndex(const FrameDecodeAttempt& ctx);
    bool deliverDecodedFrame(FrameDecodeAttempt& ctx);
    // Every frame the decoder hands out leaves through here (2026-12-12, ARCHITECTURE_PLAN Layer 5
    // slice 6): a decoded frame - lone OFDM, control-first, MC-DPSK first or continuation, the
    // half-open fallback, a burst member outside burst transport - or a lone OFDM frame with
    // decoded codewords. Decoded codewords are substantive peer-TX evidence (stampRxSubstantive: the
    // deferred tone ACK's new-inbound gate, INV-TONE-ACK-005); the queue keeps the result; the frame
    // callback delivers a decoded one. Until then each path did these itself, and the control-first
    // path never stamped. The caller does its path's own steps (air gate, stats, constellation
    // snapshot) first.
    void publishFrame(const DecodeResult& result);
    size_t samplesConsumedByFrame(const FrameDecodeAttempt& ctx);
    void updateFrameArrivalAfterDecode(const FrameDecodeAttempt& ctx, size_t next_search_abs);
    void advancePastDecodedFrame(const FrameDecodeAttempt& ctx);

    // INV-DESC-RUNG-PRIOR-001 (streaming_ofdm_decode.cpp, "descriptorless rung hypotheses").
    // The commanded rung when it is in doubt: handed over, not set aside by a decode of this
    // ACK's burst, and not the rung in use. Caller holds the ring mutex.
    std::optional<RungProfile> commandedRungInDoubtLocked() const;
    // Starts a frame's trial at the commanded rung (after its control-first peek); true when the
    // frame waits for the audio the commanded rung's longer frame needs.
    bool beginRungTrial(FrameDecodeAttempt& ctx);
    // A full-frame slice demodulated at the trial's current rung covers that rung's frame only.
    void narrowSliceToRungTrial(FrameDecodeAttempt& ctx);
    // The frame moves to the rung in use: profile, codeword count, slice, demodulation. False when
    // that demodulation finished the frame (the decoder is SEARCHING).
    bool fallBackFromRungTrial(FrameDecodeAttempt& ctx, const char* why);
    // After the decode at the trial's rung: a DATA frame decoded at the commanded rung adopts it;
    // a failure moves the frame to the rung in use (decoded there); a DATA frame decoded at the
    // rung in use sets the prior aside for this burst. False when the frame is finished.
    bool resolveRungTrial(FrameDecodeAttempt& ctx);
    void adoptCommandedRung();
    void settleRungPrior(const char* why, Modulation mod, CodeRate rate);
    // Ends the frame's trial at the rung in use (restored when the frame was still at the
    // commanded one). The Locked form runs with the ring mutex held.
    void endRungTrial();
    void endRungTrialLocked();
    // A session data-mode change replaced the decode profile: the trial ends without a restore.
    void dropRungTrialLocked();
    void setDecodeProfileLocked(Modulation mod, CodeRate rate);
    // The codeword count of a DATA frame decoded now: the trial's rung while a frame is at the
    // commanded one, else the session's (fixed_frame_codewords_).
    int dataFrameCodewords() const;
    // The span a full-frame slice must hold while a trial runs: both rungs' frames until the
    // frame moved to the rung in use (0 without a trial).
    size_t rungTrialSpanSamples() const;
    // The trial's first demodulation rides a pilot grid the frame may not have: its pilot CFO
    // waits for the CRC (a demodulation measures CFO only on the pilots the frame carries).
    bool rungTrialHoldsCfoFeedback() const;
    // The structure search's extra template: the commanded rung's pilot grid while it is in
    // doubt (0 = none). Caller holds the ring mutex (top of processBuffer).
    void syncStructurePriorGridLocked();

    int expectedOFDMCodewordsForSamples(size_t sample_count) const;
    size_t getOFDMControlFrameSamplesForCurrentMode() const;
    bool processWaveformForCodewords(SampleSpan samples, int expected_codewords);

    // Chirp correlation confidence score, dB-scaled but not physical SNR.
    float chirpSyncQualityDb(float correlation);
    // The carrier-offset acquisition range of the chirp the current waveform syncs on
    // (sync/cfo_acquisition.hpp: +-100 Hz wideband, +-50 Hz narrowband).
    float cfoAcquisitionRangeHz() const;
    // How far before its floor a connected chirp search starts: the chirp the current waveform syncs
    // on, at its acquisition range (sync::chirpCfoPeakLeadSamples, INV-CHIRP-003).
    size_t chirpCfoPeakLeadSamples() const;
    // Reverse-link tone-ACK carrier offset (INV-CFO-007, sender side). An ACK carries no chirp, so
    // after the link's frequency moved a sender's tracker keeps the old value until the peer sends
    // a chirp frame, and the ACK search (+-4.8 Hz around it, or one hypothesis once certified)
    // misses every ACK. A CRC-proven ACK decoded beyond the tracked value's phantom bound sets
    // this prior (its offset, +- one hypothesis step) until the tracker catches up; an armed
    // window that expired undetected searches the whole acquisition range next time. Audio
    // thread only (feedAudio and the monitor callback it runs). NaN = none.
    float tone_ack_offset_hz_ = std::numeric_limits<float>::quiet_NaN();
    float tone_ack_offset_halfwidth_hz_ = 0.0f;

    // Decode soft bits into frame data
    DecodeResult decodeFrame(const std::vector<float>& soft_bits, float snr, float cfo);

    // decodeFrame's stages (streaming_ofdm_decode.cpp).
    DecodeResult decodeMcDpskFrameWithUntrackedFallback(const std::vector<float>& soft_bits,
                                                        CodeRate rate, size_t bytes_per_cw,
                                                        float snr, float cfo);
    bool tryOfdmControlFastPath(const std::vector<float>& soft_bits, CodeRate rate,
                                DecodeResult& result);
    bool probeOfdmFirstCodeword(const std::vector<float>& soft_bits, bool known_fixed_cw,
                                size_t bytes_per_cw, DecodeResult& result);
    v2::CodewordStatus decodeOfdmTurboFrame(const std::vector<float>& soft_bits, CodeRate rate,
                                            int cw_count);
    void retryLoneDataFrameAtLowerRates(const std::vector<float>& soft_bits, CodeRate& rate,
                                        int decode_cw_count, v2::CodewordStatus& cw_status);
    bool salvageOneCodewordControlFrame(const std::vector<float>& soft_bits, CodeRate sr,
                                        DecodeResult& result);

    // Cache latest non-empty constellation snapshot so GUI can render
    // even when control-path profile switching temporarily clears waveform state.
    void captureConstellationSnapshot();

    // MC-DPSK specific decode (simple sequential, no frame interleaving). The wrapper records
    // the constellation of every frame that decodes (lastMcDpskRxModulation). `demod` is the
    // waveform that demodulated soft_bits (the 16-FSK handshake attempt re-reads its last frame):
    // waveform_ when null; the half-open fallback passes its own (waveform_ is OFDM there).
    DecodeResult decodeMCDPSKFrame(const std::vector<float>& soft_bits,
                                    CodeRate rate, size_t bytes_per_cw,
                                    float snr, float cfo, MCDPSKWaveform* demod = nullptr);
    bool mcDpskMfskLookaheadWanted(const std::vector<float>& frame_buffer) const;
    // A connected MC-DPSK session's frame was a real burst: its dual chirp cleared the
    // noise-referenced detector (about one false lock per hour of noise) at a spacing inside the
    // acquisition range, and nothing else in a session carries a chirp (tone ACKs have
    // none). Below ~-7 dB the data-energy test cannot tell: its noise reference is the 80 ms
    // inter-chirp gap, whose spread needs a ~20 % power excess (at AWGN -8 dB every failed DBPSK
    // probe would read as "no frame", so the receiver would keep commanding it).
    bool mcDpskBurstProvenByChirp() const {
        return connected_ && mode_ == protocol::WaveformMode::MC_DPSK &&
               streaming_frame_policy::chirpSignatureReal(sync_correlation_, sync_chirp_cfo_hz_,
                                                          cfoAcquisitionRangeHz());
    }
    // A burst's first frame failed at the DPSK rungs with data energy: the next pass waits for a
    // 16-FSK frame's span (mcDpskControlPeekSamples) and tries every rung again.
    bool mc_mfsk_lookahead_pending_ = false;
    // Consecutive connected MC-DPSK burst starts whose first frame decoded at no rung (reset by a
    // decoded first frame): the 16-FSK look-ahead is armed from the second (mcDpskMfskLookaheadWanted).
    // An OFDM anchor's lock is dropped before the stages (connectedLockIsOfdmAnchor) and does not
    // count; on a dual-listen listener a lock counts only if its MC-DPSK training showed
    // (lockIsMcDpskFrameForThisRole: an anchor faded past its LTS pair fails the stages too).
    int mc_first_frame_failures_in_row_ = 0;
    // A connected MC-DPSK lock's training showed on the DPSK carriers (the anchor test's evidence
    // at its first stage, connectedLockIsOfdmAnchor), for the lock at mc_lock_training_judged_abs_.
    // Decode thread.
    bool mc_lock_training_visible_ = false;
    const audio::SpectralCarrierSense* noise_floor_source_ = nullptr;  // setNoiseFloorSource
    // The floor as each chunk arrived, keyed by the chunk's first absolute sample (the floor learned
    // from the audio before it: the engine feeds its decoders before its carrier sense). The carrier
    // sense learns a weak transmission into its floor (a CONNECT's DPSK carriers ~0 dB per bin pass
    // its per-bin noise test; 3.5 s of one is 41 of its 48 history blocks), so a frame's reading
    // takes the floor from before the frame. Under ring_.buffer_mutex_; bounded by the ring.
    std::deque<std::pair<size_t, std::shared_ptr<const audio::NoiseFloorShape>>> noise_floor_history_;
    std::shared_ptr<const audio::NoiseFloorShape> noiseFloorBeforeLocked(size_t abs) const;
    size_t mc_lock_training_judged_abs_ = SIZE_MAX;
    // Whether a failed lock at frame_sync_abs was an MC-DPSK frame, as far as this decoder's role
    // can tell: always on a primary (its session's waveform); on a dual-listen listener only when the
    // lock's MC-DPSK training showed (every OFDM anchor carries the same chirp, and one faded past
    // its LTS pair passes the anchor test). Gates the lost-first-frame continuation and the 16-FSK
    // look-ahead's failure count (BUG-LISTENER-CONTINUES-FADED-ANCHOR).
    bool lockIsMcDpskFrameForThisRole(size_t frame_sync_abs) const;
    // INV-HANDSHAKE-COMBINE-001: the observations of failed M-FSK handshake decodes, demodulated
    // jointly with a new failed copy (handshake retries are bit-identical). Returns the combination
    // that decoded (empty when none did); stores the new copy otherwise.
    std::vector<float> combineHandshakeMfskCopies(
        const std::vector<float>& current_soft,
        const MultiCarrierDPSKDemodulator::MfskObservation& current);
    struct HandshakeMfskCopy {
        MultiCarrierDPSKDemodulator::MfskObservation observation;
        uint64_t stream_pos = 0;  // the frame's position on the monotonic sample clock
    };
    std::vector<HandshakeMfskCopy> handshake_mfsk_copies_;
    // The last M-FSK handshake frame decoded: its codeword tones and confident LLRs. A later copy
    // whose PARITY tones match it far beyond chance is that frame again (a retry), decoded at once.
    void noteHandshakeMfskDecoded(const Bytes& frame_bytes);
    std::vector<int> handshake_mfsk_reference_tones_;
    // A FAST handshake frame the disconnected first-codeword peek decoded (handshake_mfsk.hpp): the
    // frame decode that follows returns it instead of waiting for a 2-CW frame.
    Bytes mc_handshake_fast_frame_;
    // The fixed-CONNECT wait is at its first stage: one DBPSK codeword, for the FAST handshake frame.
    bool mc_handshake_fast_stage_ = false;
    std::vector<float> handshake_mfsk_reference_soft_;
    uint64_t handshake_mfsk_reference_pos_ = 0;
    // Session end (setMode to disconnected, any thread): the decode thread drops the held copies and
    // the reference at its next handshake attempt, so nothing crosses into another session.
    std::atomic<bool> handshake_mfsk_clear_requested_{false};
    void clearHandshakeMfskStateIfRequested();
    // Samples ever fed, never reset (reset() restarts total_fed_), under
    // ring_.buffer_mutex_; and the position of the frame being decoded on that clock (decode thread).
    uint64_t lifetime_fed_ = 0;
    uint64_t current_frame_stream_pos_ = 0;

    DecodeResult decodeMCDPSKFrameImpl(const std::vector<float>& soft_bits,
                                        CodeRate rate, size_t bytes_per_cw,
                                        float snr, float cfo, MCDPSKWaveform* demod);
    // decodeMCDPSKFrameImpl's stages (streaming_mcdpsk_decode.cpp); `demod` as decodeMCDPSKFrame's.
    DecodeResult decodeFixedConnectFrame(const std::vector<float>& soft_bits, float snr, float cfo,
                                         MCDPSKWaveform* demod = nullptr);
    DecodeResult decodeHandshakeMfskFrame(const DecodeResult& fixed, float snr, float cfo,
                                          MCDPSKWaveform* demod = nullptr);
    void logMcDpskHeaderCrcFailure(const Bytes& data0);
    // MC-DPSK rate change: true when the first codeword LDPC-decodes to a frame header (plain
    // magic, or a whitened control frame's).
    bool mcDpskCw0IsFrameHeader(const std::vector<float>& soft_bits, CodeRate rate);
    // MC-DPSK rate change: a connected burst's first frame whose first codeword fails at the
    // configured constellation is re-demodulated at the other data constellations; on a frame
    // header the waveform stays there (the rest of the burst shares it), soft_bits are replaced and
    // the result is true. Otherwise the configured demodulation is restored (soft_bits with it).
    // With no header at the held CFO and a CFO-step hypothesis (mcDpskCfoStepHypothesisHz), every
    // rung is tried once more at the hypothesis; a header there sets *step_cfo_used (the step is
    // adopted only when the frame then decodes, decodeCurrentFrame). A header found at another rung
    // or the step sets the McOtherRung bit of *credit_on_crc (the ledger credits it on the CRC).
    bool decodeMcDpskFrameAtOtherRung(const std::vector<float>& frame_buffer, float decode_cfo,
                                      std::vector<float>& soft_bits,
                                      float* step_cfo_used = nullptr,
                                      uint32_t* credit_on_crc = nullptr);
    // INV-CFO-007, BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND: the burst's own dual-chirp reading when
    // the tracker did not take it (the connected 1 Hz clamp, or a step held for its second reading)
    // and the frame runs at another CFO: the one hypothesis a frame that FAILED here is demodulated
    // at once more; NaN otherwise. Only a CRC pass at it moves the CFO (adoptCrcProvenCfoStep).
    float mcDpskCfoStepHypothesisHz(float decode_cfo) const;
    // A compact burst continuation frame that failed at the burst's CFO, demodulated again from the
    // same continuation state at mc_burst_step_cfo_hz_. True (and the step adopted, the burst
    // continuing at it) when it decodes; otherwise the state after the first attempt is restored.
    bool retryMcDpskContinuationAtCfoStep(
        const std::vector<float>& window, int codewords,
        const MultiCarrierDPSKDemodulator::ContinuationState& before,
        protocol::mcdpsk_frame::DecodeResult& decoded);
    // After decodeMcDpskFrameAtOtherRung found nothing: true when the frame's data section carried
    // a frame (energy above the burst's own inter-chirp noise, or a chirp that proves the burst) -
    // a lost DATA frame, not a bare chirp or a sync on noise. Reported once per reception.
    bool mcDpskFirstFrameLostWithData(const std::vector<float>& frame_buffer,
                                      const std::vector<float>& soft_bits, size_t frame_sync_abs);
    // BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST: a compact burst whose FIRST frame was lost (a real
    // frame, not a header) continues at its fixed positions like one that lost a middle frame
    // (INV-MCDPSK-FRAME-001). False when the session's window holds a single frame, and on a
    // dual-listen listener (it never opened the burst: an OFDM frame's dual chirp is the same chirp).
    // resume_pos/abs: where the chirp search resumes if no slot decodes (a failed decode proves
    // nothing about the audio after its training, BUG-MCDPSK-FAILED-SPAN-SKIP).
    bool continueMcDpskCompactBurstAfterLostFirstFrame(size_t frame_sync_abs, float decode_cfo,
                                                       size_t resume_pos, size_t resume_abs);
    size_t mc_first_frame_loss_reported_abs_ = SIZE_MAX;  // the reception last reported lost
    // The last lost first frame's own data span read >= kLostFirstFrameStrongSnr in-band (0 dB, above
    // every MC-DPSK rung's threshold; true over digital silence): it did not fail for lack of signal.
    bool mc_lost_first_frame_strong_ = true;
    static constexpr double kLostFirstFrameStrongSnr = 1.0;  // linear, 0 dB
    // Compact MC-DPSK DATA frames: active in a connected MC-DPSK session with both addresses set,
    // or on a monitor's scout (a seed book, no addresses: BUG-MONITOR-MCDPSK-NO-JOIN).
    bool mcDpskCompactActive() const;
    bool mcDpskSessionAddressed() const {
        return mc_compact_local_hash_.load() != 0 && mc_compact_peer_hash_.load() != 0;
    }
    // A seed candidate one compact MC-DPSK frame gave a monitor scout (mcdpsk_frame::decodeSeedSearch).
    struct McDpskSeedCandidate {
        uint32_t mcdpsk_seed = 0;
        Bytes info;
        int codewords = 0;
        Modulation modulation = Modulation::AUTO;
    };
    // One compact MC-DPSK frame: with the session's addresses as a station decodes it; on a monitor
    // scout against its book's seeds, a converged frame none verifies going to `candidates` (the
    // first frame's hypotheses, judged together) or straight to the book (null: a burst's later
    // frame). A candidate is a failed decode.
    protocol::mcdpsk_frame::DecodeResult decodeMcDpskCompactFrame(
        std::span<const float> soft, int codewords, Modulation mod,
        std::vector<McDpskSeedCandidate>* candidates);
    // A first frame's candidates (every rung x codeword-count hypothesis of one chirp): reported
    // only when they agree on one seed - one chirp carries one frame (BUG-MONITOR-MCDPSK-NO-JOIN
    // refinement 2: a 16-FSK-F frame read at the 16-FSK hypotheses converges deterministically).
    // Returns the agreed candidate's rung and codeword count (nullopt: none, or they disagree).
    std::optional<std::pair<Modulation, int>> reportMcDpskSeedCandidates(
        std::vector<McDpskSeedCandidate>& candidates);
    // A monitor scout's first frame gave a reported seed candidate (decode thread): the frame is
    // final - no later stage re-solves it - and its burst continues at the candidate's rung and
    // geometry, as after a lost first frame (the candidate is a failed decode).
    bool mc_monitor_candidate_frame_ = false;
    size_t mc_solve_skip_counted_sync_ = 0;  // sync_position_ + 1 of the chirp a skip was counted for
    std::atomic<uint64_t> mc_seed_search_decodes_{0};
    int mcDpskCompactCodewords() const;
    // The frame sizes (codewords) a compact first frame is tried at: the session's, then the other
    // MC-DPSK ladder geometries' (BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD).
    std::vector<int> mcDpskCompactCodewordHypotheses() const;
    // The connected MC-DPSK first-frame look-ahead: one whole compact frame at the slowest
    // constellation when compact frames are active, else the waveform's control-frame span.
    size_t mcDpskControlPeekSamples() const;
    // The same without staging: the longest first frame the peer may send.
    size_t mcDpskFullFirstFrameSamples() const;
    // BUG-MCDPSK-CONTROL-WAITS-DATA-SPAN / BUG-MCDPSK-FIRST-FRAME-LOOKAHEAD-LATENCY: a connected
    // compact MC-DPSK sync is decoded in stages of growing length, each shorter than the slice
    // above: one control frame at the configured rung (getMinSamplesForCWCount(1)), then one
    // compact data frame at the configured rung and geometry - the frame this receiver commands.
    // A frame that does not decode at a stage waits for the next; the last is the slice above.
    // Empty when staging does not apply.
    std::vector<size_t> mcDpskFirstFrameStages(size_t longest) const;
    // The stage the current sync is at (an index into mcDpskFirstFrameStages); valid while
    // mc_stage_sync_pos_ == sync_position_ + 1, else 0.
    size_t mcDpskStageIndex() const {
        return mc_stage_sync_pos_ == sync_position_ + 1 ? mc_stage_index_ : 0;
    }
    size_t mc_stage_sync_pos_ = 0;
    size_t mc_stage_index_ = 0;
    // A burst's first frame as a compact DATA frame, at the configured constellation then the
    // others; on success the waveform stays at the one that decoded. nullopt: not a compact frame
    // (the configured demodulation is restored for the v2 path).
    std::optional<DecodeResult> decodeMcDpskCompactFirstFrame(const std::vector<float>& frame_buffer,
                                                              float decode_cfo,
                                                              std::vector<float>& soft_bits);
    DecodeResult makeMcDpskCompactResult(Bytes v2_frame, float snr_db, float cfo_hz);
    // A decoded first frame's payload physical SNR over its own data symbols only (`codewords` at
    // the waveform's decoded rung), never the whole decode window (BUG-MCDPSK-FIRST-FRAME-PAYLOAD-SPAN).
    void measureMcDpskFirstFramePayload(const std::vector<float>& frame_buffer, int codewords);
    // INV-MCDPSK-DATA-COMBINE-001: failed compact DATA frames, matched by content and combined with
    // later copies of the same frame (and resends of decoded frames recognised). Decode thread only;
    // a session end clears it at the next use (mc_data_combiner_clear_requested_, any thread).
    DataFrameCombiner mc_data_combiner_;
    std::atomic<bool> mc_data_combiner_clear_requested_{false};
    DataFrameCombiner::Geometry mcDpskCombinerGeometry() const;
    // INV-OFDM-HARQ-001: the same for compact OFDM DATA frames, each copy placed by where the
    // receiver sliced it (its position in its turn); a session end clears it as the above. It holds
    // the widest OFDM ARQ window's frames, four copies each.
    static constexpr size_t kOfdmCombinerCopies =
        4 * protocol::connection_policy::kCoherentWideOFDMWindowFrames;
    DataFrameCombiner ofdm_data_combiner_{kOfdmCombinerCopies};
    std::atomic<bool> ofdm_data_combiner_clear_requested_{false};
    DataFrameCombiner::Geometry ofdmCombinerGeometry(CodeRate rate, int cw_count) const;
    // The current turbo decode's reception: its place on the stream clock (a burst member: its
    // group's first heard frame's place plus one frame length per member from it, so every decode
    // of one member is at one place) and its place in its turn (a member: index of the group's
    // size; a lone frame: 0 of 1).
    uint64_t turboReceptionStreamPos() const;
    DataFrameCombiner::Position turboReceptionPosition() const;
    size_t ofdmFrameSamples() const;
    // A compact DATA frame failed alone (its air LLRs at the waveform's current rung, the frame's
    // position on the monotonic sample clock): the v2 frame when combining recovers it.
    std::optional<Bytes> recoverMcDpskDataFrame(const std::vector<float>& soft, uint64_t stream_pos);
    // The monotonic sample-clock position of an absolute ring position (lifetime_fed_ - behind).
    uint64_t streamPosOfAbs(uint64_t frame_abs);
    // THE DECODER'S AUDIO CLOCK: samples ever fed (lifetime_fed_), and a span of it in ms. Every
    // decode gate that waits for audio - a burst group's timeout, a late-joined group's member
    // silence, the chase-combining same-reception window - runs on it. Live it advances with wall
    // time; replay (ultra_replay, 15-25x real time) makes those gates exact instead of rarely firing
    // (BUG-DECODER-WALL-CLOCK-GATES). Two waits stay on wall time because they are about the CPU
    // and the feed, not the audio: the burst drain's yield budget and mcBurstAudioStalled.
    int64_t audioClockSamples();
    static int64_t audioClockMs(int64_t samples) { return samples * 1000 / 48000; }
    void deliverMcDpskCompactFirstFrame(DecodeResult result, size_t frame_sync_abs,
                                        uint32_t gen_at_start);
    void continueMCDPSKCompactBurst();
    void finishMCDPSKCompactBurst();
    // Compact bursts publish their air end (the burst's latest possible end - frames left in the
    // sender's window - while it continues, 0 at its end) for the GUI's listen-before-ACK gates.
    void publishMcDpskCompactAirEnd(bool burst_continues, uint64_t frame_end_abs,
                                    size_t frame_samples, int frames_left);

    // The frame's measurements into result: its SNR readings (routed, physical, channel), CFO,
    // fading and Doppler statistics.
    // channel_evidence_ok: the caller's REAL decode verdict for this frame, used ONLY to
    // admit channel-statistics evidence (the Doppler-coherence snapshot). Needed because the
    // BURST path calls this with a freshly default-constructed metrics TEMPLATE whose
    // .success is false by construction (the LDPC verdict does not exist yet), which starved
    // the coherence estimator to zero snapshots on the only path that carries file data.
    // Defaults false so unchanged call sites keep exactly today's behaviour.
    // frame_decoded: the frame's CRC passed (the burst path's pre-decode verdict, whose template
    // .success is false by construction): with the LTS meter, the only proof that the frame's span
    // holds it, which an OFDM power-ratio channel SNR needs (BUG-OFDM-POWER-RATIO-UNPROVEN-SPAN).
    void populateDecodeMetrics(DecodeResult& result, bool is_ofdm,
                               float residual_cfo_hz,
                               bool channel_evidence_ok = false,
                               bool frame_decoded = false) const;
    // populateDecodeMetrics' stages (streaming_decode_metrics.cpp).
    void populateOfdmDecodeMetrics(DecodeResult& result, bool channel_evidence_ok,
                                   bool frame_decoded) const;
    void noteDopplerCoherenceSnapshot(DecodeResult& result, bool channel_evidence_ok) const;
    // The session fading index (INV-OFDM-FADING-INDEX-001, ofdm/fading_index.hpp) after the
    // waveform's last LTS joined it if it is evidence (a real LTS pair, or `decoded`); NaN while the
    // pooled readings cannot resolve the class boundary. MC-DPSK: the waveform's own index.
    // frame (optional): the measured LTS's (MC-DPSK frame's) own evidence, INV-FADING-EVIDENCE-001.
    float sessionFadingIndex(bool decoded, FadingEvidence* frame = nullptr) const;
    void populateMcDpskDecodeMetrics(DecodeResult& result, float residual_cfo_hz) const;
    void excludeImplausibleUsableSnr(DecodeResult& result) const;
    void resetFrameArrivalTrackingLocked();
    void noteFrameArrivalSuccess(size_t frame_start_abs, size_t frame_end_abs);
    void noteFrameArrivalSuccessLocked(size_t frame_start_abs, size_t frame_end_abs);
    void noteFrameArrivalSyncMissLocked();

    // Ring/absolute sample helpers moved to SyncRingBuffer (sync_controller_.ring_.*); call only
    // while sync_controller_.ring_.buffer_mutex_ is held.

    // Burst accumulation
    enum class BurstFrameResult {
        SUCCESS,    // Soft bits appended; may be demodulated data or an erasure block
        PHYSICAL_TAIL, // CRC-valid DATA says this is the exact final physical member
        WAITING,    // Not enough samples yet — caller should return and wait
        FAILED,     // Unrecoverable alignment/state failure — abort group
    };
    struct BurstPhysicalDiag {
        size_t abs_start_sample = 0;
        float rms = 0.0f;
        float mean_abs_llr = 0.0f;
        float near_zero_fraction = 1.0f;
        float residual_cfo_hz = 0.0f;
        float accepted_cfo_hz = 0.0f;
        float fading_index = 0.0f;
        float lts_signal_power = 0.0f;
        float lts_channel_magnitude = 0.0f;
        float timing_offset_samples = 0.0f;
        bool erasure = false;
        bool process_ok = false;
    };
    void accumulateBurstFrames();
    BurstFrameResult tryDemodulateNextBurstFrame();
    // exact_physical_group_size is used only when a CRC-protected DATA tail proves
    // the wire ended before stale fallback geometry. Zero keeps descriptor/configured
    // geometry (including late-join head-erasure reconstruction).
    void finalizeBurstGroup(int exact_physical_group_size = 0);
    // The stages of accumulateBurstFrames, tryDemodulateNextBurstFrame and finalizeBurstGroup
    // (streaming_burst_interleave.cpp).
    int burstGroupTimeoutMs(int collection_limit) const;
    bool finalizeLateJoinGroupOnMemberSilence();
    void timeOutBurstGroup(int burst_group_size);
    void abortBurstGroupOnHardFailure(int burst_group_size);
    void finalizeBurstGroupAtPhysicalTail(int burst_group_size);
    void pushBurstMetricTemplate(float residual_cfo_hz, bool channel_evidence_ok = false,
                                 bool frame_decoded = false);
    size_t copyBurstBlockFromRing(std::vector<float>& block);
    float measureBurstBlockRms(const std::vector<float>& block, int burst_group_size);
    void foldBurstBlockLevel(const std::vector<float>& block);
    bool predecodeBurstMember();
    std::optional<bool> retryBurstMemberAtCfoStep(const std::vector<float>& block,
                                                  const cfo_step::Hypothesis& step,
                                                  float held_cfo_hz);
    void noteDeliveredGroupSpan(int exact_physical_group_size);
    void insertLateJoinHeadErasures(int burst_group_size);
    DecodeResult unheardMemberTemplate();
    DecodeResult decodeBurstLogicalFrame(int i, const std::vector<float>& soft, bool predecode_ok);
    void logBurstLogicalFrameDiag(int i, const std::vector<float>& soft, const DecodeResult& result,
                                  int burst_group_size);
    void deliverBurstGroupAsUnit(int burst_group_size, bool geometry_proven, bool all_ok,
                                 float quality, int logical_ok, int group_max_iters,
                                 uint16_t frame_mask, const std::vector<Bytes>& burst_group_frames);
    void logBurstGroupEndDiag(int logical_ok, int logical_fail, int physical_erasures,
                              int physical_process_fail, float min_physical_llr);
    // INV-OFDM-FRAME-001: a decoded compact member's place in its physical turn. In a group armed
    // without its descriptor it proves N (and the geometry it decoded with); see the .cpp.
    void noteBurstMemberPosition(int accumulated_index, const DecodeResult& result);
    // A zero-LLR erasure the width of one physical frame of the active group.
    std::vector<float> makeActiveBurstErasure() const;
    // LATE-JOIN (docs/DESC_ARMED_ACCUMULATION_DESIGN_2026_07_05.md):
    // arm accumulation from a mid-group member sync when the group HEAD died (the
    // BUG-BURST-HEADNULL-DROP recovery). Returns false when a full data frame is not
    // yet in the ring (the caller drops the member; the next member retries).
    bool lateJoinBurstAccumulation(size_t frame_sync_abs);
    // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET): derive the per-burst RX level
    // verdict (OK/LOW/CLIPPED) from the group's kept-data-frame RMS/peak vs the
    // idle chain-noise floor. Called at the top of finalizeBurstGroup (fresh
    // measurement per completed group) — the burst-group callback chain then
    // carries it to the Connection BEFORE this group's tone-burst ACK is emitted.
    void computeBurstLevelVerdict();
    void discardBurstGroupAccumulators();
    void beginBurstDiagnosticsGroup(size_t abs_start_sample,
                                    const std::vector<float>& soft_bits,
                                    float rms,
                                    float residual_cfo_hz,
                                    float accepted_cfo_hz);
    void appendBurstPhysicalDiagnostics(size_t abs_start_sample,
                                        const std::vector<float>& soft_bits,
                                        float rms,
                                        float residual_cfo_hz,
                                        float accepted_cfo_hz,
                                        bool erasure,
                                        bool process_ok);
    void logBurstDiagnosticsAbort(const char* reason, size_t collected_frames);
    void clearBurstDiagnostics();
    // next_slot_proven: the frame that opens the continuation proved the next slot holds a frame
    // (mc_burst_next_slot_proven_).
    void startMCDPSKBurstContinuation(size_t next_pos, size_t next_abs,
                                      float snr_db, float cfo_hz, bool next_slot_proven);
    void finishMCDPSKBurstContinuation(size_t search_pos, size_t search_abs);

    // ========================================================================
    // STATE
    // ========================================================================

    // The circular audio ring + its cursors/floor/noise + buffer_mutex_/data_cv_ are owned by
    // SyncRingBuffer, which lives INSIDE sync_controller_. Reached as
    // sync_controller_.ring_.* — the controller owns the buffer it searches.

    // Continuous correlation state machine (like real receivers)
    DecoderState state_ = DecoderState::SEARCHING;
    size_t sync_position_ = 0;        // Buffer position where sync was found
    // A dual-chirp detector may prove the chirps before the following training
    // samples have reached the live ring. Preserve the exact searched audio and
    // replay that deterministic detector window after the announced training
    // position arrives. This avoids both losing the candidate and ever parking
    // sync_position_ beyond total_fed_. Protected by ring_.buffer_mutex_.
    struct DeferredFutureSyncSearch {
        bool valid = false;
        uint32_t generation = 0;
        size_t wait_until_abs = 0;
        size_t search_start_abs = 0;
        std::vector<float> search_buffer;
        bool used_warm_timed_window = false;
        bool used_warm_narrow_window = false;
        size_t warm_narrow_end_abs = 0;
        size_t warm_narrow_candidate_span_samples = 0;
    } deferred_future_sync_;

    // The dual-listen chirp hint (setChirpLockCallback / noteExternalChirpAnchor), guarded by
    // ring_.buffer_mutex_: the absolute (this decoder's clock) training start of a chirp the other
    // decoder locked.
    std::function<void(size_t samples_ago)> chirp_lock_callback_;
    // A chirp lock's hint for the other decoder, set under the ring lock by commitSyncLocked and sent
    // by searchForSync once the lock is released (decode thread only).
    std::optional<size_t> pending_chirp_hint_samples_ago_;
    std::atomic<bool> dual_listen_listener_{false};  // setDualListenListener
    bool external_anchor_valid_ = false;
    size_t external_anchor_abs_ = 0;
    // The air span [lo, hi) of the last burst group this decoder delivered, from one full anchor
    // ahead of its first member (the descriptor's dual chirp) to the end of its last: a chirp hint
    // inside it points at audio already decoded. Guarded by ring_.buffer_mutex_.
    size_t delivered_group_lo_abs_ = 0;
    size_t delivered_group_hi_abs_ = 0;

    // BUG-HALFOPEN-CONNECT: CONNECT and the first connected OFDM burst share the
    // full dual-chirp timing anchor.  If CONNECT_ACK was lost, an OFDM-only
    // responder otherwise accepts the repeated CONNECT chirp as OFDM, fails its
    // body as a synthetic 0/N group, and never reaches Connection's duplicate-
    // CONNECT ACK replay.  Protected by ring_.buffer_mutex_; the pending flag is
    // also written by the protocol/GUI thread.
    static constexpr size_t kPhysicalSnrRing = 8;

    struct HalfOpenMeasurementSnapshot {
        // A repeated MC-DPSK CONNECT can spend several seconds in the false
        // OFDM path before its complete body is resident.  Failed OFDM member
        // attempts still update physical-SNR/display atomics. Preserve the
        // state at the START of the responder's half-open interval (before even
        // weak OFDM fallbacks can run) and restore it only when a later anchor
        // is proven to be CONNECT. A genuine first OFDM frame confirms the
        // handshake and discards this snapshot without restoring it.
        bool valid = false;
        std::array<PhysicalSnrSample, kPhysicalSnrRing> physical_ring{};
        size_t physical_ring_count = 0;
        bool ofdm_snr_valid = false;
        float ofdm_snr_db = 0.0f;
        bool evm_snr_valid = false;
        float evm_snr_db = 0.0f;
        float fading_index = 0.0f;
        bool fading_index_valid = false;
    } half_open_measurement_snapshot_;

    struct PendingHandshakeMCDPSKConnect {
        bool valid = false;
        uint32_t generation = 0;
        size_t training_abs = 0;
        size_t required_samples = 0;
        float cfo_hz = 0.0f;
        float correlation = 0.0f;
        MultiCarrierDPSKConfig config;
        HalfOpenMeasurementSnapshot measurements;
    } pending_handshake_mcdpsk_connect_;
    std::atomic<bool> handshake_confirmation_pending_{false};
    float sync_cfo_ = 0.0f;           // CFO from sync detection
    float sync_snr_ = 0.0f;           // Chirp sync-quality score
    float sync_correlation_ = 0.0f;   // LTS/light-sync confidence for current frame
    // In-band RMS of the current frame's silent inter-chirp gap — the frame's
    // own BURST-TIME noise reference (the MC-DPSK data-energy tests).
    // 0 = unavailable (LTS/warm sync, single chirp). Set at sync-found,
    // consumed by the same frame's decode on the same thread.
    float sync_noise_ref_rms_ = 0.0f;
    size_t sync_noise_ref_samples_ = 0;  // samples behind sync_noise_ref_rms_ (its chi-square dof)
    // PHYSICAL in-band channel SNR from the last chirp-synced MC-DPSK frame:
    // 10log10((P_train - P_noise)/P_noise), training-span power vs the
    // burst-time inter-chirp noise ref. A pure POWER ratio — no phase model —
    // so it reads the CHANNEL's SNR where the coherence-weighted
    // mcdpsk_in_band estimator reads the demod-usable EFFECTIVE SNR (CFO/
    // clock/jitter wander lands in its residual: rig WGN@10 reads ~9.3 phys
    // vs ~6.5 effective; sim reads both ~10). Display/telemetry: BOTH numbers;
    // rate selection stays on effective (#74 — the demod lives there).
    mutable std::atomic<float> last_physical_snr_db_{0.0f};
    mutable std::atomic<bool> last_physical_snr_valid_{false};
    // Handoff §5: fading channel SNR is a DISTRIBUTION, not a number — each
    // per-frame physical reading samples one fade state. Keep a short ring
    // and report mean ± spread: mean in the LINEAR power domain (the honest
    // fade average — dB-averaging under-reads by the Jensen penalty), spread
    // as the dB standard deviation. ~8 readings ≈ 15-40 s of frames ≈ several
    // coherence times on Good.
    mutable std::mutex physical_ring_mutex_;
    mutable std::array<PhysicalSnrSample, kPhysicalSnrRing> physical_ring_{};
    mutable size_t physical_ring_count_ = 0;
    template <typename Keep>
    size_t physicalSnrStatsWhere(float& mean_db, float& spread_db, Keep keep) const {
        std::lock_guard<std::mutex> lk(physical_ring_mutex_);
        const size_t held = std::min(physical_ring_count_, kPhysicalSnrRing);
        double lin_sum = 0.0, db_sum = 0.0;
        size_t n = 0;
        for (size_t i = 0; i < held; ++i) {
            if (!keep(physical_ring_[i])) continue;
            lin_sum += std::pow(10.0, physical_ring_[i].db / 10.0);
            db_sum += physical_ring_[i].db;
            ++n;
        }
        if (n == 0) { mean_db = 0.0f; spread_db = 0.0f; return 0; }
        mean_db = static_cast<float>(10.0 * std::log10(lin_sum / n));
        const double db_mean = db_sum / n;
        double var = 0.0;
        for (size_t i = 0; i < held; ++i) {
            if (!keep(physical_ring_[i])) continue;
            const double d = physical_ring_[i].db - db_mean;
            var += d * d;
        }
        spread_db = static_cast<float>(std::sqrt(var / n));
        return n;
    }
    float sync_chirp_cfo_hz_ = 0.0f;      // CFO the dual chirp's spacing implies (before the tracker)
    // The dual chirp's reading when the tracker did not take it (clamped or held, INV-CFO-007);
    // NaN when taken or not a chirp. The MC-DPSK frame's CFO-step hypothesis.
    float sync_cfo_step_hypothesis_hz_ = std::numeric_limits<float>::quiet_NaN();
    size_t last_decoded_sync_pos_ = SIZE_MAX;  // Last successfully decoded sync position (to prevent duplicates)
    bool sync_from_warm_timed_window_ = false;
    bool sync_from_full_anchor_fallback_ = false;
    // The current sync came from the structure detector (the connected group-start search).
    bool sync_from_structure_anchor_ = false;
    // The warm-sync phase (derived, SyncController::derivePhase) and the frame-arrival state
    // (last_frame_*) live in sync_controller_.

    // The owner of OFDM sync + burst-z state: the audio ring, the warm-sync phase and
    // frame-arrival prediction, and the burst descriptor.
    sync::SyncController sync_controller_;
    // The tracked RX carrier-frequency offset. The chirp/LTS/pilot estimators feed it; acquisition
    // reads it as the known CFO and the per-frame demod feedback stores the pilot-corrected value
    // back (the feedback invariant).
    sync::CFOTracker cfo_tracker_;
    // The FEC decode stage: owns the decode primitive (the LDPC codec).
    FrameDecoder frame_decoder_;

    // Reset generation counter - incremented on reset(), checked after slow operations
    // to detect if state was reset mid-operation (e.g., during correlation)
    std::atomic<uint32_t> reset_generation_{0};
    std::atomic<uint32_t> explicit_resets_{0};  // reset() calls only (explicitResets)

    // Audio-activity instrumentation: independent of chirp-search, observes
    // RMS transitions in the incoming sample stream. Each high-RMS arrival is
    // logged so post-run analysis can compare audio events to sync events.
    std::atomic<int> last_mc_dpsk_rx_modulation_{static_cast<int>(Modulation::DBPSK)};
    std::atomic<bool> audio_activity_{false};
    std::atomic<uint64_t> audio_activity_events_{0};

    // Active waveform for demodulation (handles its own sync internally)
    std::unique_ptr<IWaveform> waveform_;

    // BUG-DISCONNECT-WAVEFORM-SWAP-SIGSEGV. setMode() runs on the
    // protocol/GUI thread and replaces waveform_ while the RX decode thread may be
    // executing INSIDE that object — detectFullAnchorFallback (sync_controller.cpp:793)
    // calls waveform->detectDataSync() through a raw IWaveform* and does NOT hold
    // ring_.buffer_mutex_, so the mutex setMode takes protects the ring buffer, not this
    // pointer. Destroying it there is a use-after-free that null-derefs in
    // HilbertTransform::process.
    //
    // Retired objects park here instead of being freed at the swap, and are released at
    // the top of processBuffer() on the DECODE thread, where no waveform call can be in
    // flight. Swap semantics are unchanged — only the free is postponed. Bounded: at most
    // one entry per off-thread swap (setMode, setOFDMConfig, endCallBandwidth), cleared on the
    // next decode iteration.
    std::vector<std::unique_ptr<IWaveform>> retired_waveforms_;
    // A waveform reset requested off the decode thread (reset() from the protocol/host thread),
    // applied by the decode thread at the top of processBuffer (BUG-DECODER-RESET-MID-DECODE).
    // Guarded by the ring's buffer_mutex_, like the other pending changes.
    bool waveform_reset_pending_ = false;
    std::atomic<std::thread::id> decode_thread_id_{};
    protocol::WaveformMode mode_ = protocol::WaveformMode::MC_DPSK;
    bool connected_ = false;
    // OWNERSHIP (docs/DECODER_OWNERSHIP_DESIGN_2026_12_08.md, BUG-MODEM-RESET-RACES-DECODE): mode_,
    // connected_ and waveform_ above are the APPLIED state - the decode thread's, read and written by
    // it (its writes of waveform_ under the ring mutex M, so requestedWaveformLocked can read it).
    // A caller on another thread (or the decode thread inside a pass, from a callback) writes the
    // REQUESTED state below under M; the owner applies it at the top of processBuffer
    // (applyPendingModeLocked). Several requests before one boundary compose: the latest mode,
    // connected and waveform win (a superseded pending waveform is retired under M); setMode's
    // decode-state effects are clears, accumulated as flags.
    protocol::WaveformMode req_mode_ = protocol::WaveformMode::MC_DPSK;
    bool req_connected_ = false;
    std::unique_ptr<IWaveform> pending_waveform_;
    bool pending_mode_apply_ = false;
    bool pending_mode_connected_changed_ = false;
    bool pending_mode_ending_session_ = false;
    bool pending_mode_disconnected_ = false;
    bool pending_waveform_options_ = false;  // carrier mask / LDPC interleaver onto waveform_
    // reset()'s decode-owned half (sync/stage/burst/group state; the Doppler-coherence pool when a
    // session reset asked for it), posted like setMode's clears and applied at the boundary. The
    // ring, the atomics, the stats and the feed-side state are reset at the call, as before.
    bool pending_decode_reset_ = false;
    bool pending_decode_reset_doppler_ = false;
    void resetDecodeOwnedLocked(bool reset_doppler_coherence);
    // reset() off the feeding thread clears the tone-ACK offset (feeder-owned): applied at feedAudio.
    std::atomic<bool> tone_ack_offset_reset_requested_{false};
    // The generation this pass started at (taken at the boundary, after the applies): every
    // reset_generation_ check in the pass compares to it, so a reset anywhere after the boundary
    // is seen (a mid-pass snapshot missed one between the boundary and the snapshot). Owner-only.
    uint32_t pass_generation_ = 0;
    // Where the search restarts, computed at the call (setMode: live audio; reset: the new epoch's
    // start; latest wins, an overflow moves it forward) and re-applied at the boundary: positions the
    // pass wrote meanwhile from its stale state do not survive. Under M.
    bool pending_cursor_ = false;
    size_t pending_cursor_abs_ = 0;
    bool pending_floor_valid_ = false;
    // The feed's overflow path asks for a clean resync of the decode state (its own thread under M
    // must not touch the decode-owned buffers); the owner applies it at the boundary. Under M.
    bool pending_overflow_decode_reset_ = false;
    void applyPendingCursorLocked();
    // The atomics a pass may re-store from stale state (air end, turn end, provisional anchor,
    // last anchor) and the frame-arrival prediction, cleared again at the boundary.
    void clearEpochPositionsLocked(bool clear_last_anchor);
    // The owner is inside a pass (between the top-of-pass apply and processBuffer's return): a
    // setter it runs from a callback posts instead of applying. Owner-only.
    bool in_pass_ = false;
    // Under M: may this call apply at once (the owner outside a pass, or no decode thread yet)?
    bool ownerContextLocked() const;
    void applyPendingModeLocked();
    void installRequestedWaveformLocked(std::unique_ptr<IWaveform> wf);
    // The waveform the session asked for: the pending one if any, else the applied one. Under M.
    const IWaveform* requestedWaveformLocked() const {
        return pending_waveform_ ? pending_waveform_.get() : waveform_.get();
    }

    // Dual-listen while disconnected: the chirp of the other bandwidth, searched when the decoder's
    // own waveform found nothing. narrow_waveform_ while that waveform is wideband (the usual idle
    // state), wide_listen_waveform_ while it is the 500 Hz profile a narrowband call switched it to
    // (BUG-STICKY-NARROWBAND-DETECTION: it searched no wideband chirp, deaf to wideband callers).
    // Lazy-initialized on first use, decode thread only.
    std::unique_ptr<IWaveform> narrow_waveform_;
    bool narrow_waveform_initialized_ = false;
    std::unique_ptr<IWaveform> wide_listen_waveform_;
    // Written by the decode thread at each accepted lock and by a session's end on the protocol
    // thread; read by the engine (the call's bandwidth).
    std::atomic<BandwidthMode> detected_bandwidth_{BandwidthMode::WIDE};
    int mc_dpsk_carriers_ = 8;  // MC-DPSK carrier count (default 8)
    MultiCarrierDPSKConfig mc_dpsk_config_ = mc_dpsk_presets::level8();
    int ofdm_carriers_ = 30;    // OFDM carrier count (default 30 for standard mode)
    int ofdm_data_carriers_ = 30;  // Data carriers after pilot allocation
    // The decode profile: the decode thread's (INV-DECODER-OWNER-001) - it moves inside a pass
    // (rung trials, the monitor rung ladder). Other threads read published_data_mode_.
    Modulation current_modulation_ = Modulation::DQPSK;  // Current data modulation
    CodeRate code_rate_ = CodeRate::R1_4;  // Code rate for FEC decode
    // (modulation << 8 | rate): one word, so a reader never pairs one profile's modulation with
    // another's rate. Stored by the owner only (publishDataModeLocked) - at the end of each
    // processBuffer pass and after an apply made in owner context.
    static constexpr uint16_t packDataMode(Modulation mod, CodeRate rate) {
        return static_cast<uint16_t>((static_cast<uint16_t>(mod) << 8) |
                                     static_cast<uint16_t>(rate));
    }
    std::atomic<uint16_t> published_data_mode_{packDataMode(Modulation::DQPSK, CodeRate::R1_4)};
    struct DataModePair {
        Modulation mod;
        CodeRate rate;
    };
    DataModePair publishedDataMode() const {
        const uint16_t w = published_data_mode_.load(std::memory_order_acquire);
        return {static_cast<Modulation>(w >> 8), static_cast<CodeRate>(w & 0xFF)};
    }
    void publishDataModeLocked() {
        published_data_mode_.store(packDataMode(current_modulation_, code_rate_),
                                   std::memory_order_release);
    }

    // The FEC codec lives in frame_decoder_ (.codec_).
    uint64_t carrier_mask_ = UINT64_MAX;
    bool use_carrier_ldpc_interleaver_ = false;  // applied: the decode pass reads it
    // Requested (ring mutex). The owner's own call (the descriptor intercept, mid-pass) writes both.
    bool req_use_carrier_ldpc_interleaver_ = false;
    // Written by the engine's thread (setFixedFrameCodewords), read by the decode thread to size
    // every fixed and compact frame (ThreadSanitizer: a plain int raced, EngineConcurrency).
    std::atomic<int> fixed_frame_codewords_{v2::kDefaultFixedFrameCodewords};

    // INV-DESC-RUNG-PRIOR-001. The commanded rung (setCommandedRungPrior), the count of priors
    // handed over (one per ACK: each may start a burst at either rung) and the count whose burst a
    // decoded frame already settled. Guarded by the ring's buffer_mutex_.
    std::optional<RungProfile> rung_prior_;
    uint64_t rung_prior_epoch_ = 0;
    uint64_t rung_prior_settled_epoch_ = 0;
    // One frame's trial (decode thread): it starts at the commanded rung and may move once to the
    // rung in use. current_modulation_ / code_rate_ / the waveform follow the rung it is at.
    struct RungTrial {
        bool active = false;
        bool fell_back = false;   // the frame moved to the rung in use
        size_t frame_key = 0;     // sync_position_ + 1 of the frame it belongs to
        RungProfile commanded;
        RungProfile in_use;
        size_t commanded_samples = 0;
        size_t in_use_samples = 0;
        bool same_grid = true;    // both rungs ride one pilot grid
    };
    RungTrial rung_trial_;
    // A rung adopted from a decoded frame, until the session's own data-mode change for it
    // arrives (applyPendingConnectedOFDMMode keeps the decoder's state for it). Ring mutex.
    bool rung_adopted_pending_ = false;
    RungProfile rung_adopted_;
    CodeRate last_decoded_data_rate_ = CodeRate::R1_4;  // decodeFrame: the rate a DATA frame decoded at
    uint32_t rung_trials_ = 0;
    uint32_t rung_fallbacks_ = 0;
    uint32_t rung_adoptions_ = 0;

    // Burst descriptor / z-state (§14.17) lives in sync_controller_:
    // have_burst_descriptor_ / last_burst_descriptor_.
    // §14.27: group_seq of the in-flight burst (from the descriptor frame header seq).
    uint16_t last_burst_group_seq_ = 0;
    // Monotonic RX-side counter of DELIVERED burst groups, for logging only. The
    // unified-seq path ignores the descriptor's group_seq (connection.cpp does
    // `(void)group_seq`), so last_burst_group_seq_ stays 0 for the whole transfer and
    // every group logs as "group_seq=0" — which reads as a WEDGED transfer during a
    // live debug. This ordinal makes consecutive
    // groups distinguishable without changing any behaviour.
    uint32_t burst_group_ordinal_ = 0;
    // Burst-transport RX group-as-unit delivery defaults ON — burst is THE OFDM-wideband
    // file path, so every StreamingDecoder owner (GUI ModemEngine, raw ultra_tnc/
    // measure_ack_fer) gets it without a separate enable call.
    bool burst_transport_rx_ = true;
    bool req_burst_transport_rx_ = true;  // requested (ring mutex); applied in applyPendingModeLocked

    // Unread since 2026-12-12: compact OFDM frames combine in ofdm_data_combiner_ (INV-OFDM-HARQ-001)
    // and no session sends a v2-layout DATA frame. REMOVAL_BACKLOG R31 deletes the wiring.
    fec::SoftCombineBuffer* harq_buffer_ = nullptr;  // Non-owning; Connection owns lifecycle.
    fec::SoftCombineBuffer* req_harq_buffer_ = nullptr;  // requested (ring mutex), as above
    // The stream position of the burst group being collected (its first heard frame) and that
    // frame's member index: with a member's index, the reception a member decode reads
    // (turboReceptionStreamPos). The first heard frame was decoded alone before the group armed,
    // so its member decode is the same reception as that lone decode.
    uint64_t burst_group_stream_pos_ = 0;
    int burst_group_first_member_ = 0;

    // Decoded frame queue
    std::queue<DecodeResult> frame_queue_;
    mutable std::mutex queue_mutex_;

    // Callbacks
    FrameDecodedCallback frame_callback_;
    FrameDecodedCallback frame_failed_callback_;  // setFrameFailedCallback
    BurstGroupCallback burst_group_callback_;
    BurstWindowAnchorCallback burst_window_anchor_callback_;
    DescriptorModeChangeCallback descriptor_mode_change_callback_;  // DESC-SWITCH
    DataSyncAcceptedCallback data_sync_accepted_callback_;

    // Statistics
    DecoderStats stats_;
    mutable std::mutex stats_mutex_;

    // Status (atomic for lock-free read from GUI)
    mutable std::atomic<bool> last_ofdm_broadband_snr_db_valid_{false};
    mutable std::atomic<bool> last_evm_snr_db_valid_{false};
    mutable std::atomic<float> last_evm_snr_db_{0.0f};
    // RX-SIGNAL ACTIVITY: steady-clock ms of the last decoder EVIDENCE of an
    // incoming transmission (sync detection / per-frame metrics). Independent of the
    // carrier sense (an energy test until 2026-12-06 that erred both ways on hardware:
    // burst body learned as floor -> idle DURING bursts; AGC dips -> busy on ambient):
    // the DECODER syncs before a self-TX collision would happen.
    // Level-independent processing-gain evidence; consumers ask
    // rxSignalActiveWithin(~1600ms) — one frame interval plus slack.
    const StationClock* station_clock_ = nullptr;
    StationClock own_clock_;  // advanced by feedAudio while no station clock is set
    mutable std::atomic<int64_t> last_rx_signal_ms_{-1000000};
    mutable std::atomic<int64_t> last_rx_substantive_ms_{-1000000};  // substantive evidence
    mutable std::atomic<int64_t> last_anchored_backstop_ms_{-1000000};
    // The current lock came from the connected full-anchor search the
    // receiver ARMED (a sender resend was expected). The pre-LDPC false-lock
    // LLR gate must hold this lock instead of bouncing to re-search: rejecting
    // a genuine armed anchor on faded first-frame LLRs forfeits the whole
    // group AND its ack.
    bool last_sync_expected_full_anchor_ = false;
    // ANCHORED-BURST ACK BACKSTOP: an ACCEPTED expected full anchor whose
    // burst produces NO group (descriptor unreadable in a deep fade) leaves the
    // sender ack-starved — no group boundary, no endGroupReceiveAndAck, pure
    // RTO dead-air, no crater verdict, rung pins. Arm at the accept; disarm on
    // BURST_HEADER consume (the standard group/ack path owns it from there);
    // fire ONCE when the sample clock passes the max group window with nothing
    // framed — the Connection then emits a re-confirm ack + crater verdict.
    bool anchored_burst_backstop_armed_ = false;
    size_t anchored_burst_backstop_arm_abs_ = 0;
    // Payload decoded through the classic fallback while the descriptor/group
    // callback was missing. The timer still owes a cumulative async SACK if the
    // physical tail is lost, but this evidence forbids fabricating a 0/N crater.
    bool anchored_burst_payload_seen_ = false;
    std::function<void(bool payload_seen)> anchored_burst_no_group_callback_;
    std::function<void(int modulation)> mc_dpsk_frame_lost_callback_;
    std::function<void(int frames_delivered)> mc_dpsk_burst_tail_lost_callback_;
    std::function<void(bool upper_rung_margin)> mc_dpsk_margin_callback_;
    std::function<void(int cw_count)> mc_dpsk_geometry_callback_;
    uint64_t mc_margin_rng_state_ = 0x6D617267696E5F31ull;
    bool mcDpskUpperRungMarginTest(const std::vector<float>& frame_buffer, float decode_cfo);
    std::atomic<uint32_t> mc_compact_local_hash_{0};
    std::atomic<uint32_t> mc_compact_peer_hash_{0};
    // Monitor mode only (setMonitorSeedBook, setMonitorCfoPrior).
    mutable std::mutex monitor_mutex_;
    std::shared_ptr<MonitorSeedBook> monitor_seed_book_;
    std::atomic<MonitorCfoPrior> monitor_cfo_prior_{MonitorCfoPrior::Station};
    v2::CodewordStatus decodeOfdmTurboFrameSeedSearch(MonitorSeedBook& book,
                                                      const std::vector<float>& soft_bits,
                                                      CodeRate rate, int cw_count);
    bool monitorUninformedCfoPrior() const;
    // The monitor's rung ladder (setMonitorRungLadder).
    std::atomic<bool> monitor_rung_ladder_{false};
    MonitorLadderStats monitor_ladder_stats_;  // under monitor_mutex_
    HypothesisLedger hypotheses_;  // written on the decode thread (INV-RX-HYPOTHESIS-001)
    bool monitor_candidate_this_frame_ = false;  // decode thread: a seed candidate was reported
    std::vector<int> structure_ladder_grids_;     // decode thread: the grids the waveform was given
    const IWaveform* structure_ladder_waveform_ = nullptr;  // ... and the waveform given them
    struct MonitorRungGroup {          // one demodulation: a constellation, pilot grid, frame length
        Modulation mod = Modulation::QPSK;
        int spacing = 0;
        int cw = 0;
        std::vector<CodeRate> rates;   // decoded from that demodulation, highest first
    };
    std::vector<MonitorRungGroup> monitorRungGroups() const;
    size_t monitorLadderSpanSamples() const;
    bool monitorLadderMayRun() const;
    bool recoverLoneFrameAtMonitorRungs(FrameDecodeAttempt& ctx);
    // Compact burst continuation (every MC-DPSK burst continuation): fixed-length frames, decoded
    // past a failure up to the sender's window; trailing failures hand the search back their first
    // position (the next burst's chirp may sit there).
    int mc_burst_compact_window_ = 0;
    // The slot a burst continuation reads next holds a frame by proof: the frame before it decoded
    // CRC-valid with MORE_FRAG and without PHYSICAL_BURST_END, which the sender stamps on the last
    // DATA frame of every MC-DPSK turn (shouldStampPhysicalBurstEnd, physicalTurnEndWireCopy). The
    // in-band burst-tail test does not run on such a slot: it compares the window with a noise
    // reference taken from the 60 ms centre of one inter-chirp gap (7.6 % spread), so a -5 dB frame
    // read as noise whenever that reference read ~7 % high, and a static crash in the gap ended a
    // burst at any SNR (BUG-MCDPSK-FALSE-TAIL). The test still decides after a lost frame, which may
    // have been the turn's last.
    bool mc_burst_next_slot_proven_ = false;
    // A connected MC-DPSK receiver awaiting a fixed CONNECT frame demodulates it at the handshake's
    // control profile (DBPSK R1/4, streaming_control_profile::profileForMCDPSK), whatever its
    // session constellation: the sender pins CONNECT/CONNECT_ACK there (#72), and a responder whose
    // CONNECT_ACK was lost must still hear the initiator's repeats to replay it
    // (BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK). True while the waveform is on that profile for the
    // pending candidate; decodeCurrentFrame restores the waveform's own constellation from before
    // the swap (a first-frame retry may have moved it off current_modulation_) when it is consumed,
    // or current_modulation_ if a session data-mode change landed meanwhile.
    bool mc_handshake_profile_frame_ = false;
    Modulation mc_handshake_saved_waveform_mod_ = Modulation::DBPSK;
    Modulation mc_handshake_saved_session_mod_ = Modulation::DBPSK;
    void restoreMcDpskSessionProfile();
    size_t mc_burst_compact_fail_pos_ = SIZE_MAX;
    size_t mc_burst_compact_fail_abs_ = 0;
    void noteMcDpskFrameLost(int modulation) {
        if (!connected_ || mode_ != protocol::WaveformMode::MC_DPSK) return;
        if (mc_dpsk_frame_lost_callback_) mc_dpsk_frame_lost_callback_(modulation);
        reportFailedMcDpskFrame(modulation);
    }
    // The lost frame as a failed-frame report (setFrameFailedCallback), its evidence read from the
    // waveform's demodulation of it at `modulation`; -1 (the frame failed at every constellation:
    // its rung is unknown, the waveform's reading is at the session's) carries none.
    void reportFailedMcDpskFrame(int modulation);
    // The waveform's fading terms from its last MC-DPSK demodulation (INV-FADING-EVIDENCE-001), the
    // reading populateDecodeMetrics puts on a decoded frame.
    void readMcDpskFrameFading(FadingEvidence& out) const;
    std::function<void()> burst_outcome_unknown_callback_;
    mutable std::atomic<float> last_ofdm_broadband_snr_db_{0.0f};
    // A decoder used alone (no setNoiseFloorSource) learns its own floor from its feed (idleNoise);
    // the lock gap reading still reads only the source (null: every bin as received).
    std::unique_ptr<audio::SpectralCarrierSense> own_noise_floor_;
    std::atomic<double> idle_signal_ref_power_{0.0};  // the peer's measured chirp power; 0 = none
    std::atomic<uint64_t> last_anchor_abs_{0};     // last accepted full anchor (training start)
    // Software-ALC RX level verdict (protocol::connection_policy::RxLevelVerdict as
    // int) + a monotonically increasing measurement sequence so consumers can tell a
    // FRESH per-burst measurement from a stale re-read (e.g. a timed-out group's
    // callback re-feeding the previous verdict must not extend a LOW streak).
    std::atomic<int> rx_level_verdict_{0};
    std::atomic<uint32_t> rx_level_verdict_seq_{0};
    std::atomic<float> last_fading_index_{0.0f};
    std::atomic<bool> last_fading_index_valid_{false};
    // getLastFadingComponents (measurement only), latched by sessionFadingIndex's MC-DPSK read.
    mutable std::atomic<float> last_fading_frequency_{0.0f};
    mutable std::atomic<float> last_fading_temporal_{0.0f};
    mutable std::atomic<bool> last_fading_components_valid_{false};
    // NaN = the frame measured no fading (an OFDM session index whose pool does not resolve the
    // class boundary, INV-OFDM-FADING-INDEX-001): the consumers get NaN ("unmeasured") and keep their
    // last measurement; the stored value stays for the unguarded displays.
    void noteFadingIndex(float fading_index) {
        if (!std::isfinite(fading_index)) {
            last_fading_index_valid_.store(false, std::memory_order_relaxed);
            return;
        }
        last_fading_index_.store(fading_index, std::memory_order_relaxed);
        last_fading_index_valid_.store(true, std::memory_order_relaxed);
    }
    mutable std::atomic<float> last_doppler_coherence_score_{0.0f};
    mutable std::atomic<float> last_doppler_hz_{0.0f};
    mutable std::atomic<bool> last_doppler_coherence_valid_{false};
    // Good/Moderate discriminator, HOSTED HERE (persists across the per-group OFDM demodulator
    // recreation that burst transport performs). Fed one per-frame |H|^2 snapshot from the
    // OFDM LTS channel magnitude in populateDecodeMetrics. See the design doc.
    mutable DopplerCoherenceEstimator doppler_coherence_;
    // The session fading index (INV-OFDM-FADING-INDEX-001): the static carrier power profile and the
    // pool of recent readings, hosted here like doppler_coherence_ (it survives the demodulator's
    // rebuilds and ModemEngine::clearRxBuffer; a connection/mode reset clears it). Frames enter the
    // profile one ITU Good coherence time after they arrive (decorrelated from the frame measured);
    // readings are pooled over the horizon a pooled channel reading stays current for the protocol
    // (kConnectWireSnrFreshTcMultiple coherence times); the pool must resolve kFadingAwgnMax.
    static ofdm::fading_index::SessionIndex::Config fadingIndexConfig() {
        const double tc_s = static_cast<double>(protocol::connection_policy::coherenceTimeMsForDoppler(
                                protocol::connection_policy::kGoodHFDesignDopplerHz)) / 1000.0;
        return {tc_s,
                tc_s * static_cast<double>(protocol::connection_policy::kConnectWireSnrFreshTcMultiple),
                static_cast<double>(protocol::kFadingAwgnMax)};
    }
    mutable ofdm::fading_index::SessionIndex fading_profile_{fadingIndexConfig()};
    // A connection/mode reset (any thread) asks; the decode thread clears the profile at its next use.
    mutable std::atomic<bool> fading_profile_reset_requested_{false};
    mutable uint64_t fading_serial_ = 0;          // the last LTS asked about
    mutable bool fading_serial_added_ = false;    // that LTS has joined the profile
    mutable ofdm::fading_index::Reading fading_serial_reading_;  // that LTS's reading, as it joined
    mutable bool fading_serial_profiled_ = false;  // ... read against a decorrelated static profile
    // The frame being decoded on the lifetime sample clock (copyFrameFromRing /
    // copyBurstBlockFromRing, decode thread): the fading profile's time base.
    uint64_t fading_stream_pos_ = 0;
    uint64_t overflow_events_ = 0;

    // Constellation cache (protected by buffer_mutex_)
    // The GUI's constellation view: captured on the decode thread (captureConstellationSnapshot),
    // which owns the waveform; the render thread reads only this, never the waveform, whose
    // demodulator the decode thread may rebuild mid-decode without the buffer lock (render-thread
    // SIGSEGV in OFDMDemodulator::getConstellationSymbols otherwise).
    mutable std::vector<std::complex<float>> constellation_cache_;
    mutable std::chrono::steady_clock::time_point constellation_cache_time_{};
    Modulation constellation_mod_cache_ = Modulation::QPSK;
    bool constellation_mod_cache_valid_ = false;
    static constexpr int CONSTELLATION_CACHE_HOLD_MS = 1500;

    // Lifecycle
    std::atomic<bool> shutdown_{false};
    bool new_data_available_ = false;  // Flag to wake decode thread immediately

    // Logging
    LogPrefix log_prefix_{"StreamingDecoder"};  // any thread reads it (BUG-LISTENER-SETTINGS-CROSS-THREAD)

    // Burst accumulation state (valid only in BURST_ACCUMULATING)
    // BUG-BURST-HEADNULL-DROP observability: sync-accepted frames consumed by the
    // mid-burst re-search with no decode attempt (group head nulled -> accumulation
    // never armed). Monotonic since construction; [HEADNULL] log per event.
    uint32_t headnull_resync_drop_count_ = 0;
    // LATE-JOIN state (lateJoinBurstAccumulation): the group was armed from a
    // mid-group member (head died) — finalize tail-anchors with leading erasures;
    // the member clock drives the group-end inference in accumulateBurstFrames.
    bool late_join_head_missing_ = false;
    int64_t late_join_last_frame_fed_ = 0;  // the last member's catch on the audio clock
    enum class BurstArmProvenance : uint8_t {
        NONE,
        DESCRIPTOR,
        UNPROVEN_MARKER,
        DESCRIPTOR_LATE_JOIN,
    };
    // The last turbo data frame decode's physical position (compact frames; -1/0 = none).
    int last_turbo_position_index_ = -1;
    int last_turbo_position_count_ = 0;
    uint32_t descriptor_known_bit_rescues_ = 0;
    uint32_t descriptors_consumed_ = 0;
    uint32_t cfo_step_redecodes_ = 0;
    // recoverFrameAtCfoStep at a pilot-slope hypothesis: the LTS stage starts from a held prior.
    bool cfo_prior_held_for_redemod_ = false;
    // The tracker before the pilot feedback of the frame synced at cfo_walk_frame_abs_ (SIZE_MAX:
    // none). Kept across the frame's CW0 peek and full decode; cleared at its outcome and at sync.
    sync::CFOTracker::State cfo_before_frame_walk_{};
    size_t cfo_walk_frame_abs_ = std::numeric_limits<size_t>::max();
    uint32_t cfo_steps_adopted_ = 0;
    // The pinned second descriptor decode (INV-DESC-KNOWN-001). Always on; a test switches it
    // off to measure what the rescue recovers.
    bool descriptor_known_bits_enabled_ = true;
    BurstArmProvenance burst_arm_provenance_ = BurstArmProvenance::NONE;
    // A descriptorless group (UNPROVEN_MARKER) proven by a decoded compact
    // member's position (noteBurstMemberPosition): its N is burst_position_count_. Reset at every
    // arm.
    bool burst_position_proven_ = false;
    int burst_position_count_ = 0;
    uint32_t burst_position_proofs_ = 0;
    size_t burst_substantive_members_ = 0;
    uint64_t burst_unproven_start_abs_ = 0;
    // A sign-only negated-LTS decision can classify a standalone repair/noise as a
    // group head. Process-valid soft grids at a guessed stride are not
    // transmitter-owned geometry; only a decoded descriptor or CRC-valid physical
    // tail may authorize a group outcome/reverse transmission.
    bool abandonUnprovenGeometryGroup(const char* reason);
    // The logical position of the burst member being decoded (-1 = none).
    int burst_logical_index_ = -1;

    // ========================================================================

    // Connection lifecycle phase that cannot be represented by connected_: while
    // true, robust OFDM control decode stays enabled but DATA/fixed-CW fallback is
    // forbidden.  See setControlOnlyReceive().
    std::atomic<bool> control_only_receive_{false};

    uint32_t truncated_burst_holds_ = 0;    // guard (A) fired (episodes, not retries)
    // sync_position_ + 1 of the current hold episode (0 = none), so a multi-retry
    // deferral counts and logs ONCE.
    size_t truncation_hold_sync_pos_ = 0;
    // frame_len at the last hold of this episode. The deferral is bounded by
    // PROGRESS, not by a timer: hold only while the missing audio is still arriving.
    // Once a hold makes no progress the peer has stopped transmitting and the frame
    // will never complete — proceed with the truncated decode (plain
    // behaviour) so the group still ARMS and still emits its no-progress tone-ACK.
    // Silently dropping it instead would convert a ~9 s fast-NACK cycle into a full
    // ARQ RTO (BUG-ANCHOR-WAIT-NO-ACK-STALL).
    size_t truncation_hold_frame_len_ = 0;
    std::vector<std::vector<float>> burst_soft_buffer_;  // collected soft bits per frame
    std::vector<DecodeResult> burst_metric_templates_;   // per-physical-frame LTS metrics
    // EARLY-FRAME-DECODE (turnaround lever): each physical frame IS one logical
    // frame, so LDPC-decode each frame
    // as it ARRIVES, in the inter-frame idle, so finalize only decodes the last
    // frame before the ACK emits (~(N-1) frames of LDPC off the decode tail; also
    // smooths RX CPU — no LDPC burst at group end). FAIL-SAFE INVARIANT: the cache
    // is consulted ONLY when burst_predecoded_.size() == burst_soft_buffer_.size()
    // AND the entry is marked valid AND no
    // late-join head insertion happened — any mismatch falls back to the full
    // group-end decode (a missed invalidation degrades to old behavior, never a
    // wrong decode). Cleared at every burst_soft_buffer_ clear site.
    struct PredecodedFrame {
        bool valid = false;
        DecodeResult result;
    };
    std::vector<PredecodedFrame> burst_predecoded_;
    // Per-physical-frame finalized EVM observations for the last group. Missing
    // provenance is retained as NaN at its physical position; the group scalar
    // is published only with complete, geometry-proven coverage.
    std::vector<float> last_group_evm_snr_frames_;
    // The same frames' carriers (DecodeResult::frame_carriers; empty where unmeasured).
    std::vector<FrameCarrierReadings> last_group_frame_carriers_;
    std::vector<float> last_group_temporal_cv_frames_;
    std::vector<snr_scale::ChannelSnr> last_group_channel_snr_frames_;
    std::vector<FadingEvidence> last_group_fading_evidence_frames_;
    std::vector<size_t> last_group_evm_carrier_counts_;
    void finalizeGroupEvmSnr(bool geometry_proven, int expected_physical_frames);
    // GEOMETRIC ACK GATE: absolute sample at which the burst currently
    // being received stops ARRIVING. An accepted expected full anchor first
    // publishes a conservative provisional ceiling; descriptor/marker-backed
    // group geometry replaces it with the exact end. The ack paths defer until
    // the ring's fed counter passes it — the receiver never keys an ack into the
    // tail of the burst it is acking, whatever the carrier sense reads (a fade
    // can take a burst under it). 0 = no burst in flight.
    std::atomic<uint64_t> burst_air_end_abs_{0};
    std::atomic<bool> burst_air_end_provisional_{false};
    std::atomic<uint64_t> provisional_burst_anchor_abs_{0};
    // True only when the provisional anchor came from an actual dual-chirp lock.
    // A connected DATA-sync fallback may conservatively arm the same air gate,
    // but its own sample position is not proof that the DATA is a singleton.
    std::atomic<bool> provisional_burst_anchor_full_chirp_{false};
    // The end of the peer's turn as a decoded member's CRC-protected position states it
    // (INV-OFDM-FRAME-001: its index and count, at its own stride). A half-duplex peer starts no
    // group before its own turn ends, so an anchor accepted before this sample is a member of that
    // turn: the provisional ceiling it arms stops here (INV-ACK-TURN-001,
    // BUG-REACQUIRE-REARMS-AIR-CEILING). An anchor at or after it is a new turn and forgets it.
    // 0 = no turn end known. Rewound with the ring (reset) and at every mode change.
    std::atomic<uint64_t> position_turn_end_abs_{0};
    void armProvisionalBurstAirGate(uint64_t anchor_abs, bool proven_full_chirp);
    void clearProvisionalBurstAirGate();
    void boundProvisionalBurstAirGateToFrame(uint64_t anchor_abs, uint64_t frame_end_abs);
    // Set by notePeerTurnCompletedElsewhere (any thread) when it dropped a live provisional gate;
    // the decode thread disarms the backstop that gate's anchor armed (its flags are thread-owned).
    std::atomic<bool> peer_turn_completed_elsewhere_{false};
    // Absolute sample where the group's DATA frames begin (just past the
    // consumed BURST_HEADER). The air-end derives from this + N x the group's
    // ACTUAL per-frame sample count (burst_min_block_), never the header frame's
    // own length: that would declare a long low-rate burst as a fraction of its
    // air, open the gate immediately and key every repeat/hole ack into the
    // sender's resend.
    uint64_t burst_data_start_abs_ = 0;
    void refreshBurstAirEnd();
    std::vector<BurstPhysicalDiag> burst_physical_diag_;
    uint64_t burst_diag_next_group_index_ = 0;
    uint64_t burst_diag_group_index_ = 0;
    size_t burst_diag_group_start_abs_ = 0;
    size_t burst_next_pos_ = 0;          // buffer position for next continuation frame
    size_t burst_min_block_ = 0;         // samples per frame (cached from first frame)
    // BUG-SCO-NOT-TRACKED-IN-BURST: members are sliced at the fixed stride PLUS the session
    // clock-drift model's correction for their nominal distance from the group anchor
    // (sync/sco_tracker.hpp). sco_applied_ is the correction already inside burst_next_pos_.
    sync::ScoTracker sco_tracker_;
    double sco_slice_dt_ = 0.0;
    long sco_applied_ = 0;
    void scoBeginGroup(double first_member_dt, double anchor_offset, bool anchor_reliable);
    size_t scoAdvanceSlice(size_t pos);
    float burst_snr_ = 0.0f;             // Chirp sync-quality score
    float burst_cfo_ = 0.0f;             // CFO (updated per frame from pilot tracking)
    float burst_anchor_rms_ = 0.0f;      // group anchor (chirp-dominated, low-PAPR) sample
                                         // RMS — the relative-erasure-gate reference; tracks
                                         // the per-group RX operating level so the gate is
                                         // not pinned to an absolute sim-reference amplitude
    // Software-ALC per-burst RX level accumulation (BUG-QAM16-RIG-LEVEL-BUDGET):
    // broadband sum-of-squares + peak over the group's KEPT data frames (frames
    // 2..N; the erasure-gated and the hot chirp-anchored frame-1 are excluded so
    // the measurement is the pure data-segment operating level). Reset at group
    // start (streaming_ofdm_decode.cpp burst-marker branch), folded into a
    // verdict by computeBurstLevelVerdict().
    double burst_level_sum_sq_ = 0.0;
    size_t burst_level_sample_count_ = 0;
    float burst_level_peak_ = 0.0f;
    int rx_level_last_logged_verdict_ = -1;  // LEVEL ADVISORY log: once per change
    int64_t burst_start_fed_ = 0;  // the group timeout's reference on the audio clock
    int burst_group_size_ = 8;
    // TRUE from BURST_HEADER consume until the group finalizes/aborts (cleared at
    // every burst_soft_buffer_ clear site). Not keyed on buffer-non-empty: the
    // descriptor-switch adopt fires ~2 ms after header consume, BEFORE any frame is
    // collected, so a buffer test would let the policy overwrite the group size.
    bool descriptor_group_size_locked_ = false;
    // setBurstGroupSize's request (any thread, under M), applied by the owner at its boundary
    // (applyPendingBurstGroupSizeLocked; BUG-BURST-GROUP-SIZE-CROSS-THREAD).
    int req_burst_group_size_ = 8;
    bool pending_burst_group_size_ = false;
    static constexpr int BURST_TIMEOUT_MS_BASE = 8000;  // 4 frames × ~0.7s + margin

    // MC-DPSK continuous burst state. The first frame is decoded through the
    // ordinary chirp/training path; continuation frames are data-only and rely on
    // the waveform's preserved differential phase cursor.
    size_t mc_burst_next_pos_ = 0;
    size_t mc_burst_next_abs_ = 0;
    float mc_burst_snr_ = 0.0f;
    float mc_burst_cfo_ = 0.0f;
    // The burst's CFO-step hypothesis (mcDpskCfoStepHypothesisHz at the burst's start): each
    // continuation frame that fails at mc_burst_cfo_ is demodulated once more at it. NaN when none
    // or once a frame proved it.
    float mc_burst_step_cfo_hz_ = std::numeric_limits<float>::quiet_NaN();
    // INV-RX-HYPOTHESIS-002: the MC-DPSK first frame's hypotheses already decided for the frame at
    // mc_step_tried_sync_abs_ (its stream position), one bit each (mcDpskTriedForFrame):
    //   bits 0..7   the compact frame at the CFO-step hypothesis, per rung (index in
    //               kMcDpskRungModulations);
    //   bits 8..15  the frame header at the held CFO, per rung other than the configured one, once
    //               the slice held that rung's first codeword;
    //   bits 16..23 the compact frame at the held CFO, per rung other than the configured one, once
    //               the slice held that rung's frame at every geometry hypothesis;
    //   bit 31      the frame header at the CFO-step hypothesis (every rung).
    // Each is demodulated once per frame, whatever the slice stage: the same hypothesis on the same
    // audio gives the same answer, and a later stage only lengthens the slice.
    size_t mc_step_tried_sync_abs_ = SIZE_MAX;
    uint32_t mc_step_tried_rungs_ = 0;
    static constexpr uint32_t kMcTriedHeldHeaderShift = 8;
    static constexpr uint32_t kMcTriedHeldCompactShift = 16;
    // The tried set of the frame being decoded (cleared on a new frame).
    uint32_t& mcDpskTriedForFrame();
    int mc_burst_frames_decoded_ = 0;
    // The compact burst in progress: frames delivered to the protocol, and whether one of them
    // ended the turn (finishMCDPSKCompactBurst reports a burst whose end was lost).
    int mc_burst_frames_delivered_ = 0;
    bool mc_burst_turn_end_delivered_ = false;
    // A finished burst's lost-tail report, released at its latest air end (decode thread).
    int mc_tail_report_frames_ = 0;
    uint64_t mc_tail_report_at_abs_ = 0;
    uint32_t mc_tail_report_generation_ = 0;
    void maybeReleaseMcDpskTailReport();
    std::chrono::steady_clock::time_point mc_burst_wait_start_time_;
    // The audio fed when mc_burst_wait_start_time_ was last stamped. The continuation's "no more
    // audio" timeout runs from the last time the feed ADVANCED, not from when the wait began: a
    // feed running slower than real time (a decode backlog, ASAN CI) is late audio, not absent
    // audio, and ended the burst before its last frame arrived (StreamingMCDPSK listener-gate
    // check, turn_end=0 under ASAN). A stopped feed (end of a file, a stalled device) still ends it.
    size_t mc_burst_wait_fed_ = 0;
    // True when the feed has not advanced for the airtime of `samples_needed` + 1 s of wall time
    // (restarts the clock whenever it has). Decode thread.
    bool mcBurstAudioStalled(size_t samples_needed);
    static constexpr int MC_DPSK_MAX_BURST_FRAMES = 8;  // >= connection_policy::kMCDPSKMaxBurstFrames

    // Pending frame state for multi-codeword frames
    // After reading header, if more codewords needed, wait for more samples
    int pending_total_cw_ = 0;                // Total codewords expected (0 = unknown)
    // When sync was found - restamped whenever the feed advances (sync_wait_fed_), so the frame
    // wait times out on audio that STOPPED arriving, not on audio fed slower than real time (a
    // decode backlog; ASAN CI starved both decoders of a StreamingMCDPSK check past the timeout).
    std::chrono::steady_clock::time_point sync_start_time_;
    size_t sync_wait_fed_ = 0;
    size_t sync_fed_at_sync_ = 0;  // the feed when sync was found: the wait's audio-time bound
    size_t structure_wait_logged_sync_pos_ = 0;  // ring pos + 1 of the last "no member wait" log
    static constexpr int FRAME_TIMEOUT_MS = 5000;  // Give up after 5 seconds

    // Constants - Buffer sizes
    // Need enough for chirp (~1.2s) + frame (~1s) + search margin.
    // Smaller constructor-supplied rings reduce RAM but raise overflow risk
    // under sustained decode backlog; the default ring holds 50 s
    // (SyncRingBuffer::kDefaultBufferSamples).
    static constexpr size_t CHIRP_SAMPLES = 57600;          // ~1.2 second (dual chirp)
    static constexpr size_t CORRELATION_STEP = 4800;        // 100ms at 48kHz (faster search)
    static constexpr size_t CORR_INVARIANT_GUARD = 9600;    // 200ms guard to detect pointer drift
    static constexpr size_t OVERFLOW_RECOVERY_KEEP = 120000; // Keep ~2.5s newest audio when overloaded

    // Constants - acquisition thresholds (no receive decision reads an absolute level,
    // INV-RX-LEVEL-001).
    static constexpr float CORR_DETECT_THRESHOLD = 0.15f;   // At/above = detected

    // Tone-burst ACK monitor, configured for production in the constructor body (armed-only,
    // 100 ms armed cadence, buffer sized for the slowest staircase rung).
    ultra::waveform::tone_burst_ack::ToneBurstAckMonitor tone_burst_monitor_;
    // The monitor's arm requests (armToneBurstMonitor) and what other threads read of it. The
    // mutex guards only the request; nothing is called while holding it.
    std::mutex tone_arm_mutex_;
    bool tone_arm_pending_ = false;
    bool tone_rearm_pending_ = false;
    uint64_t tone_arm_deadline_ = 0;               // on the monitor's stream (samples fed)
    std::atomic<uint64_t> tone_monitor_fed_{0};    // samples fed to the monitor (feeder writes)
    std::atomic<bool> tone_monitor_armed_{false};  // armed, or an arm posted (decode-thread reads)
    std::atomic<uint64_t> tone_monitor_detections_{0};
    bool tone_cb_pending_ = false;
    ultra::waveform::tone_burst_ack::ToneBurstAckCallback tone_cb_next_;
    bool tone_pred_pending_ = false;
    ultra::waveform::tone_burst_ack::ToneBurstAckAcceptancePredicate tone_pred_next_;
    bool tone_span_pending_ = false;
    std::function<size_t()> tone_span_next_;
    void postToneMonitorArm(uint32_t window_ms, bool rearm);
    void applyPendingToneMonitorArm();
    void publishToneMonitorState();
    bool toneMonitorArmed() const { return tone_monitor_armed_.load(std::memory_order_acquire); }
    std::atomic<ultra::waveform::tone_burst_ack::ToneAckBand> tone_ack_band_{
        ultra::waveform::tone_burst_ack::ToneAckBand::Wideband};
    std::atomic<uint16_t> tone_ack_crc_domain_{ultra::waveform::tone_burst_ack::kDataAckCrcDomain};
    std::atomic<float> tone_ack_handshake_prior_hz_{std::numeric_limits<float>::quiet_NaN()};
    std::atomic<float> tone_ack_handshake_halfwidth_hz_{0.0f};
};

} // namespace gui
} // namespace ultra
