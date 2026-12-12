#pragma once

// ModemEngine - Main modem interface class
// Handles TX/RX audio processing with OFDM and DPSK modulation

#include "ultra/peak_control.hpp"
#include "modem_types.hpp"
#include "ultra/types.hpp"
#include "ultra/log_prefix.hpp"
#include "dsp/impulse_blanker.hpp"
#include <algorithm>
#include "ultra/dsp.hpp"  // FIRFilter
#include "psk/multi_carrier_dpsk.hpp"  // MultiCarrierDPSK for fading channels
#include "fec/soft_combine.hpp"
#include "protocol/frame_v2.hpp"  // v2::FrameType
#include "protocol/waveform_selection.hpp"
#include "audio/spectral_carrier_sense.hpp"  // carrier sense with processing gain (INV-CS-SPECTRAL-001)
#include "streaming_decoder.hpp"  // StreamingDecoder - primary decoder
#include "rx_decoder_pair.hpp"     // primary + dual-listen listener (docs/DUAL_LISTEN_DESIGN_2026_11_11.md)
#include "streaming_encoder.hpp"  // StreamingEncoder - unified TX encoder
#include "callback_slot.hpp"  // engine callbacks the decode threads call (INV-DECODER-CALLBACKS-001)
#include "rx_event.hpp"       // the receiver's output stream (INV-RX-EVENT-001)
#include <array>
#include <memory>
#include <optional>
#include <utility>
#include <vector>
#include <cmath>
#include <mutex>
#include <functional>
#include <string>
#include <atomic>
#include <limits>
#include <thread>
#include <deque>
#include <condition_variable>
#include <chrono>

namespace ultra {
namespace gui {

// The MC-DPSK data modulation a preset carries (its bits per symbol).
inline Modulation mcDpskModulationForConfig(const MultiCarrierDPSKConfig& config) {
    if (config.isMfsk()) return Modulation::MFSK16;
    if (config.bits_per_symbol == 1) return Modulation::DBPSK;
    if (config.bits_per_symbol == 3) return Modulation::D8PSK;
    return Modulation::DQPSK;
}

// A decoded frame's SNR metrics into the engine stats, before the frame is delivered (the
// protocol reads them in the delivery callback). One definition (modem_dual_listen.cpp).
void copyDecodeSnrMetrics(LoopbackStats& stats, const DecodeResult& result);

// Real modem engine using OFDM modulator/demodulator and LDPC codec
class ModemEngine {
public:
    ModemEngine();
    explicit ModemEngine(const MultiCarrierDPSKConfig& mc_dpsk_config);
    ~ModemEngine();

    // Set a name/prefix for logging (e.g., "OUR" or "SIM")
    void setLogPrefix(const std::string& prefix);
    // Set the LIVE local callsign used by the RX address filter (deliverFrame). Distinct from
    // the logging prefix: this tracks runtime callsign changes (e.g. a VARA host MYCALL) so
    // inbound frames addressed to the operator's current callsign are not dropped.
    void setLocalCallsign(const std::string& call);
    void setSoftCombineBuffer(fec::SoftCombineBuffer* buffer);

    // ========================================================================
    // CONFIGURATION
    // ========================================================================
    const ModemConfig& getConfig() const { return config_; }

    void setFilterConfig(const FilterConfig& config);
    void setPaprReductionEnabled(bool enabled);

    // ========================================================================
    // TX: Convert data to audio samples
    // ========================================================================
    std::vector<float> transmit(const std::string& text);
    std::vector<float> transmit(const Bytes& data);
    // This station's IDENT (INV-STATION-ID-001) rendered on the session waveform, for the head of
    // the next transmission (a data burst or a tone ACK): no reply-arrival seed (the transmission
    // it heads owns that) and the DISCONNECT-ACK one-shot left as it was.
    std::vector<float> renderStationIdent(const Bytes& ident);

    // Transmit multiple frames as a single waveform burst.
    // Used for connected OFDM and MC-DPSK DATA windows.
    std::vector<float> transmitBurst(
        const std::vector<Bytes>& frame_data_list,
        uint16_t group_seq = 0,
        BurstAnchorOptions anchor_options = {});

    // A call of this station's own starts (Connection::connect, before its first CONNECT): the
    // call's CONNECT count (first CONNECT DBPSK, every retry M-FSK), the call's bandwidth (the
    // operator's; a previous caller's does not carry over, BUG-STICKY-NARROWBAND-DETECTION) and the
    // reverse link's tone reading begin afresh. A presence probe (PING) did this until 2026-12-10.
    void beginOutboundCall();

    // Encode a tone-burst ACK to raw audio samples (4-FSK
    // in the 2400-2700 Hz subband). Delegates to StreamingEncoder::
    // encodeToneBurstAck. The caller queues the returned samples
    // on the audio output ring just like any other transmit*() result.
    std::vector<float> transmitToneBurstAck(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
        uint32_t symbol_ms =
            ultra::waveform::tone_burst_ack::kBaselineSymbolMs,
        uint16_t crc_domain = ultra::waveform::tone_burst_ack::kDataAckCrcDomain);

    // Test signal generation
    std::vector<float> generateTestTone(float duration_sec = 1.0f);
    std::vector<float> transmitTestPattern(int pattern = 0);

    // ========================================================================
    // RX: Audio input (thread-safe, non-blocking)
    // ========================================================================
    // Feed audio samples - call from any thread (audio callback, simulator, etc.)
    // Samples are buffered internally and processed by background threads.
    // Decoded frames trigger the RawDataCallback automatically.
    void feedAudio(const float* samples, size_t count);
    void feedAudio(const std::vector<float>& samples);

    // Synchronous mode: caller drives decode instead of internal thread.
    // Use for simulation where feed+decode must be lockstep (no overflows).
    void setSynchronousMode(bool enabled);
    // Ends the receiver for good (INV-RX-SHUTDOWN-001): queued deliveries dropped, one in flight
    // finished, every receive thread joined, nothing delivered or started afterwards. Idempotent. The
    // owner of the receiver's callback targets calls it before they die (~StationCore); a call from a
    // delivery itself cannot join its own thread and leaves the dispatcher to ~ModemEngine.
    void stopReceiving();
    bool isSynchronousMode() const { return synchronous_mode_.load(); }

    // Process RX buffer synchronously (call after feedAudio in sync mode).
    // Does one round of search/decode, same as the internal decode thread would.
    void processRxBuffer();

    // Inject test signal from file (for debugging/testing)
    size_t injectSignalFromFile(const std::string& filepath);

    // ========================================================================
    // STATUS & CALLBACKS
    // ========================================================================
    LoopbackStats getStats() const;
    DecoderStats getDecoderStats() const;
    // Both receive decoders' hypothesis ledgers summed (INV-RX-HYPOTHESIS-001). Any thread.
    HypothesisTotals hypothesisTotals() const;
    // The summed ledger to the log, one "[HYP]" line per family that ran (cumulative since start);
    // at every session end.
    void logHypothesisLedger(const char* why) const;
    bool isSynced() const;
    // The PRIMARY decoder's fading index (displays). A delivered frame carries its own decoder's
    // (SnrReading::fading_index), a delivered group its deliverer's (getGroupFadingIndex).
    float getFadingIndex() const;  // Fading index from per-carrier variance (0-1)
    // Whether the primary decoder ever measured one (StreamingDecoder::hasLastFadingIndex).
    bool hasFadingIndex() const;
    // The fading index of the decoder that delivered the group (groupDecoder(), the same scope as the
    // four below); NaN when it has measured none.
    float getGroupFadingIndex() const;
    // Doppler coherence (Good/Moderate discriminator) from the OFDM demodulator.
    float getDopplerCoherenceScore() const;
    // EVM rate selector: every data frame's EVM SNR of the group just delivered to the
    // group callback (NaN where unmeasured). Decode-thread / group-callback scope: inside the
    // callback these four read the decoder that DELIVERED the group (groupDecoder()). A listener's
    // group reaches the callback after its delivery flipped the pair (noteListenerDelivery -> the
    // follow's crossing, synchronous), so the primary was that decoder; reading the deliverer holds
    // whatever the order.
    std::vector<float> getLastGroupEvmSnrFrames() const;
    std::vector<FrameCarrierReadings> getLastGroupFrameCarriers() const;
    // The group's frames' channel SNRs (INV-SNR-SCALE-001), the same scope.
    std::vector<snr_scale::ChannelSnr> getLastGroupChannelSnrFrames() const;
    // The group decoder's members' own fading evidence (INV-FADING-EVIDENCE-001), group-callback scope.
    std::vector<FadingEvidence> getLastGroupFadingEvidenceFrames() const;
    // The group's frames' within-frame pilot magnitude variation (-1 where unmeasured).
    std::vector<float> getLastGroupTemporalCvFrames() const;
    bool getDopplerCoherenceValid() const;
    // RMS Doppler (Hz) from the same estimator — SECONDARY/approximate readout (fixed
    // nominal cadence), 0 when not estimable. Rides the coherence feed into the protocol
    // for the retx trough-pacing deferral only (docs/RETX_PACING_DESIGN_2026_07_03.md).
    float getDopplerCoherenceDopplerHz() const;
    // Decoder-evidence RX activity (sync/frame metrics within `within_ms`).
    bool rxSignalActive(int64_t within_ms = 1600) const;
    int64_t lastRxSignalMs() const;
    int64_t lastRxSubstantiveMs() const;  // accepted-decode evidence only
    // A lone frame's evidence from its DecodeResult (rx_event::FrameEvidence; the caller sets the
    // decoder, the capture time and the Doppler verdict).
    static rx_event::FrameEvidence frameEvidenceOf(const DecodeResult& result);
    int64_t lastAnchoredBackstopMs() const;  // INV-TONE-ACK-005 provenance
    // The channel SNR (INV-SNR-SCALE-001) of the last frame this station delivered - addressed to
    // it or broadcast, any sender - and when (station clock ms; -1: none yet). The idle meter
    // (StationCore::operatorChannelSnr); a session's meter reads the session's pool.
    struct HeardChannelSnr {
        snr_scale::ChannelSnr channel;
        int64_t at_ms = -1;
    };
    HeardChannelSnr lastHeardChannelSnr() const;
    // Two-SNR model: last PHYSICAL in-band channel SNR (power ratio vs the
    // burst-time noise ref) measured at the connect sequence. BETA — see
    // BUG-PHYSICAL-SNR-RIG-REF. Valid=false until first data-bearing frame.
    bool hasLastPhysicalSnr() const;
    float lastPhysicalSnrDb() const;
    // The decoder's physical ring (mean, spread, samples): a CTest readout since the connect
    // pick's physical cap was deleted (2026-12-11, R27); SNR-SANITY reads the ring itself.
    size_t physicalSnrStats(float& mean_db, float& spread_db) const;
    // MC-DPSK rate change: the constellation the last decoded MC-DPSK frame used.
    Modulation lastMcDpskRxModulation() const;
    // Live OFDM in-band (broadband) SNR from the decoder's lock-free last-estimate
    // atomics — updated per logical frame on BOTH delivery paths (incl. burst-as-unit,
    // which bypasses the stats-queue drain). The honest feed for the §15.5 ACK
    // staircase (BUG-ACK-STAIRCASE-FADE-BIN layer 2).
    bool hasLastOFDMBroadbandSNR() const;
    float getLastOFDMBroadbandSNR() const;
    // Radio-agnostic decision-directed EVM usable-SNR from the decoder's
    // lock-free last-estimate atomics — measures the equalized-constellation scatter,
    // constant-free and non-inflating. The honest usable-dB feed for the RX-AUTHORITY
    // EVM demote.
    bool hasLastEvmSnr() const;
    float getLastEvmSnrDb() const;
    // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET): latest per-burst RX level verdict
    // (connection_policy::RxLevelVerdict as int: 0=OK, 1=LOW, 2=CLIPPED) + its
    // measurement seq (fresh-vs-stale dedup). Lock-free decoder atomics.
    int getRxLevelVerdict() const;
    uint32_t getRxLevelVerdictSeq() const;

    // Set known CFO for light preamble mode (for testing or external CFO source)
    void setKnownCFO(float cfo_hz);
    // The peer CFO setConnected seeds the session's decoders with (the last delivered frame's).
    float peerCfoHzForTesting() const { return peer_cfo_hz_.load(); }
    // The frames the last transmit() / transmitBurst() wrote to the TX ledger (phy/frame.tx), in
    // their on-air identity (StreamingEncoder::wireIdentity); CTest TxLedgerHash.
    std::vector<Bytes> lastTxLedgerForTesting() const {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);
        return last_tx_ledger_;
    }
    // The waveform and constellation the last transmit() keyed its frame on (CTest ResetFeedRaceCrossing).
    std::pair<protocol::WaveformMode, Modulation> lastTxPlanForTesting() const {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);
        return {last_tx_waveform_, last_tx_modulation_};
    }
    bool peerCfoKnownForTesting() const { return peer_cfo_known_.load(); }
    // Real-time audio (the default): a decoder that falls behind live sheds the oldest unsearched
    // audio (SyncController LOAD-SHED, BUG-DECODE-BACKLOG). A test whose verdict is not the
    // machine's speed turns it off: the session's decoder slots now, any receive decoder built
    // later (a sanitizer build on a slow runner decodes slower than real time; CTest
    // ResetFeedRaceGroupSize).
    void setRealTimeAudioForTesting(bool on);
    // The receiver's session CFO knowledge: each decoder slot's CFO tracker (a dual-listen flip
    // swaps roles, not objects; a sender's offset is the link's, whatever waveform it uses) and
    // the peer CFO. A station never needs it: its receiver hears only its peer. A monitor's
    // direction receiver hears both ends of a session; MonitorStation puts this state back after
    // the other end's transmission (docs/MONITOR_MODE_DESIGN_2026_12_07.md).
    struct SessionCfoState {
        std::array<std::optional<sync::CFOTracker::State>, 2> decoders;
        float peer_cfo_hz = 0.0f;
        bool peer_cfo_known = false;
    };
    SessionCfoState sessionCfoState() const;
    void restoreSessionCfoState(const SessionCfoState& state);
    std::vector<std::complex<float>> getConstellationSymbols() const;
    Modulation getConstellationModulation() const;

    // The second argument is decoder-owned physical-turn provenance.  Keep a
    // one-argument overload for tools/tests that only consume decoded bytes;
    // those clients cannot accidentally manufacture completion evidence.
    // The three-argument form also gets the frame's own SNR reading (INV-SNR-READING-001): the
    // protocol reads a frame's SNR from it, never from getStats(), whose live overlay belongs to the
    // primary decoder.
    // The receiver's output stream (INV-RX-EVENT-001, rx_event.hpp): every decode outcome the session
    // acts on, as one event that carries its evidence, in the order the decoders produced them (the
    // per-kind callbacks below are views of this stream: each event reaches the sink first, then its
    // kind's callback). While decode threads run, the events are delivered on ONE thread, the
    // receiver's dispatcher (the protocol's thread for every receive outcome, INV-RX-THREAD-001); in
    // synchronous mode, inline on the thread that drives processRxBuffer. The protocol binding
    // consumes it. Any thread.
    using RxEventSink = std::function<void(const rx_event::RxEvent&)>;
    void setRxEventSink(RxEventSink sink) { rx_event_sink_.set(std::move(sink)); }

    using FrameDataCallback =
        std::function<void(const Bytes&, bool physical_turn_complete, const SnrReading&)>;
    using RawDataCallback = std::function<void(const Bytes&, bool physical_turn_complete)>;
    using LegacyRawDataCallback = std::function<void(const Bytes&)>;
    void setRawDataCallback(FrameDataCallback callback) {
        raw_data_callback_.set(std::move(callback));
    }
    void setRawDataCallback(RawDataCallback callback) {
        raw_data_callback_.set(
            [callback = std::move(callback)](const Bytes& data, bool turn, const SnrReading&) {
                if (callback) callback(data, turn);
            });
    }
    void setRawDataCallback(LegacyRawDataCallback callback) {
        raw_data_callback_.set(
            [callback = std::move(callback)](const Bytes& data, bool, const SnrReading&) {
                if (callback) callback(data);
            });
    }

    // §14.27 one-way burst transport: a decoded interleaved burst delivered as a
    // unit (group_seq, ordered DATA frames, all-logical-frames-decoded flag).
    using BurstGroupCallback =
        std::function<void(uint16_t group_seq, const std::vector<Bytes>& frames, bool all_ok,
                           float quality, uint16_t frame_mask,
                           uint8_t group_size, bool geometry_proven)>;
    void setBurstGroupCallback(BurstGroupCallback callback) {
        burst_group_callback_.set(std::move(callback));
    }
    // DESC-SWITCH: delegate the decoder's
    // mode-hop BURST_HEADER notification (streaming_decoder.hpp typedef) to the
    // protocol layer — wired by wireModemToProtocol like the tone-burst ACK path.
    // The listen-before-ACK gate: an incoming burst may be on either waveform (dual-listen).
    // Audio time since the session decoder's last accepted group anchor; -1 when none or when the
    // session does not run wideband OFDM (only OFDM groups record one).
    int64_t msSinceLastGroupAnchor() const {
        if (waveform_mode_ != protocol::WaveformMode::OFDM_CHIRP || !streaming_decoder_) return -1;
        return streaming_decoder_->msSinceLastAnchor();
    }
    uint64_t burstAirSamplesRemaining() const {
        uint64_t remaining = streaming_decoder_ ? streaming_decoder_->burstAirSamplesRemaining() : 0;
        if (StreamingDecoder* listener = streaming_decoder_.listener()) {
            remaining = std::max(remaining, listener->burstAirSamplesRemaining());
        }
        return remaining;
    }
    // Decoder callbacks the protocol installs. Each decoder's own callbacks were installed once,
    // when it was created (installDecoderCallbacks, INV-DECODER-CALLBACKS-001); they call these at
    // call time, and a decoder that is not the primary (dual-listen's listener) never reports its
    // failures (docs/DUAL_LISTEN_DESIGN_2026_11_11.md). Any thread, at any time.
    void setAnchoredBurstNoGroupCallback(
        std::function<void(bool payload_seen)> callback) {
        anchored_no_group_cb_.set(std::move(callback));
    }
    // Compact MC-DPSK DATA frames (protocol/mcdpsk_frame.hpp) need the session's addresses: the
    // decoder seeds the CRC with them and rebuilds the v2 frame; the encoder uses compact frames
    // only inside a session.
    void setMcDpskSessionAddresses(uint32_t local_hash, uint32_t peer_hash) {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-ENCODER-CROSS-THREAD
        mcdpsk_local_hash_ = local_hash;
        mcdpsk_peer_hash_ = peer_hash;
        forEachRxDecoder([&](StreamingDecoder* d) { d->setMcDpskSessionAddresses(local_hash, peer_hash); });
        if (streaming_encoder_) {
            streaming_encoder_->setMcDpskCompactFrames(local_hash != 0 && peer_hash != 0);
            // Compact OFDM DATA frames too (protocol/ofdm_data_frame.hpp, INV-OFDM-FRAME-001).
            streaming_encoder_->setOfdmCompactFrames(local_hash != 0 && peer_hash != 0);
        }
    }
    void setMcDpskMarginCallback(std::function<void(bool upper_rung_margin)> callback) {
        mcdpsk_margin_cb_.set(std::move(callback));
    }
    // The primary MC-DPSK decoder heard the peer at another frame size than the session's.
    void setMcDpskGeometryCallback(std::function<void(int cw_count)> callback) {
        mcdpsk_geometry_cb_.set(std::move(callback));
    }
    void setMcDpskFrameLostCallback(std::function<void(int modulation)> callback) {
        mcdpsk_frame_lost_cb_.set(std::move(callback));
    }
    // A connected MC-DPSK burst delivered frames and lost the one that ends the turn
    // (StreamingDecoder::setMcDpskBurstTailLostCallback, BUG-MCDPSK-TAIL-LOST-NO-ACK).
    void setMcDpskBurstTailLostCallback(std::function<void(int frames_delivered)> callback) {
        mcdpsk_burst_tail_lost_cb_.set(std::move(callback));
    }
    void setBurstOutcomeUnknownCallback(std::function<void()> callback) {
        burst_outcome_unknown_cb_.set(std::move(callback));
    }
    void setDescriptorModeChangeCallback(DescriptorModeChangeCallback callback) {
        descriptor_mode_change_cb_.set(std::move(callback));
    }
    // A burst descriptor named the peer's window anchor (INV-DESC-WINDOW-001). From every
    // decoder: the session has one ARQ, and a listener that hears the peer's first OFDM burst
    // after an up-crossing hears the new era's anchor.
    void setBurstWindowAnchorCallback(BurstWindowAnchorCallback callback) {
        burst_window_anchor_cb_.set(std::move(callback));
    }
    void setBurstTransportRxEnabled(bool enabled) {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-TX-PLAN-FIELDS-CROSS-THREAD
        burst_transport_rx_enabled_ = enabled;
        forEachRxDecoder([&](StreamingDecoder* d) { d->setBurstTransportRxEnabled(enabled); });
    }
    // INV-DESC-RUNG-PRIOR-001: the OFDM rung (and its codeword count) the tone ACK this station is
    // keying commands, or nullopt; every decoder tries it first on a frame whose descriptor was
    // lost. Logged as "RX rung prior: ..." (the replay reads it from the station's log).
    void setRxRungPrior(const std::optional<StreamingDecoder::RungProfile>& prior);
    // Dual-listen: a decoder that is not the primary decoded a frame or group; the engine reports
    // the waveform it arrived on BEFORE delivering it, so the protocol can follow the peer to it.
    using RxWaveformObservedCallback = std::function<void(protocol::WaveformMode mode)>;
    void setRxWaveformObservedCallback(RxWaveformObservedCallback callback) {
        rx_waveform_observed_cb_.set(std::move(callback));
    }

    // Every delivered frame: whether it was demodulated as MC-DPSK, reported just before delivery so
    // the protocol answers a control frame on the waveform it arrived on.
    using RxFrameWaveformCallback = std::function<void(bool mcdpsk, Modulation mcdpsk_mod)>;
    void setRxFrameWaveformCallback(RxFrameWaveformCallback callback) {
        rx_frame_waveform_cb_.set(std::move(callback));
    }

    using DataSyncAcceptedCallback = std::function<void(float sync_correlation)>;
    void setDataSyncAcceptedCallback(DataSyncAcceptedCallback callback) {
        data_sync_accepted_callback_.set(std::move(callback));
    }

    using StatusCallback = std::function<void(const std::string&)>;
    void setStatusCallback(StatusCallback callback) { status_callback_.set(std::move(callback)); }

    // A read-only tap on every decoded frame (before delivery), for tools that print the
    // measurements (SNR, CFO, EVM). It does not change what is decoded or delivered.
    using DecodeObserver = std::function<void(const DecodeResult&)>;
    void setDecodeObserver(DecodeObserver observer) { decode_observer_.set(std::move(observer)); }

    // THE IDLE RECEIVER BESIDE A SESSION: a third decoder running the idle receiver (disconnected
    // MC-DPSK, both bandwidths) beside the session's, for the frames of an idle station that a session
    // still has to hear. It runs while either reason holds; any thread; deactivating only stops
    // feeding it, so it is safe from its own callback.
    //
    // The close grace (INV-CLOSE-GRACE-CALL-001). After the peer's DISCONNECT the station stays in the
    // session for a grace, answering a repeated DISCONNECT on the session's waveform (control-only
    // receive). A CONNECT addressed to this station heard there proves its sender is idle - a peer
    // still owed the DISCONNECT ACK repeats its DISCONNECT, it does not call - so the station must hear
    // calls too. The idle receiver decodes the CONNECT (CRC-verified: the peer's repeated DISCONNECT
    // cannot pass for one); the gate ends the grace, and the CONNECT is delivered as an idle station's
    // decoders deliver one (the call's bandwidth from its chirp).
    void setCloseGraceReceive(bool active);
    bool closeGraceReceiveActive() const {
        return idle_rx_close_grace_.load(std::memory_order_acquire);
    }
    // A half-open 500 Hz responder (INV-HANDSHAKE-HALFOPEN-001): its CONNECT_ACK is unconfirmed, and
    // the caller that missed it repeats its CONNECT. On wideband the session's decoders read that
    // retry (OFDM and MC-DPSK share the chirp); a 500 Hz session's 500 ms anchor chirp is not the
    // 500 Hz handshake's 1 s one, so they never find it. The idle receiver delivers a CONNECT it
    // decodes, as the session's decoders would; the connection replays its cached CONNECT_ACK.
    void setHalfOpenReceive(bool active);
    bool halfOpenReceiveActive() const {
        return idle_rx_half_open_.load(std::memory_order_acquire);
    }
    // The grace's owner ends it for a CONNECT addressed to this station (its destination hash): true
    // when this station is idle now (deliver the CONNECT).
    void setCloseGraceCallGate(std::function<bool(uint32_t dst_hash)> gate) {
        close_grace_call_gate_.set(std::move(gate));
    }

    // Tone-burst ACK detection callback. Delegates to the
    // StreamingDecoder's tone-burst ACK monitor. The owner of ModemEngine (typically the GUI / ProtocolEngine)
    // installs this to bridge tone-burst detections to the protocol layer
    // (Connection::onToneBurstAck).
    using ToneBurstAckCallback =
        ultra::waveform::tone_burst_ack::ToneBurstAckCallback;
    using ToneBurstAckAcceptancePredicate =
        ultra::waveform::tone_burst_ack::ToneBurstAckAcceptancePredicate;
    // ACKs are the same tones on either waveform: whichever decoder's monitor is armed reports.
    void setToneBurstAckCallback(ToneBurstAckCallback callback) {
        tone_ack_cb_ = std::move(callback);
        forEachRxDecoder([&](StreamingDecoder* d) { d->setToneBurstAckCallback(tone_ack_cb_); });
    }
    void setToneBurstAckAcceptancePredicate(
        ToneBurstAckAcceptancePredicate predicate) {
        tone_ack_predicate_ = std::move(predicate);
        forEachRxDecoder(
            [&](StreamingDecoder* d) { d->setToneBurstAckAcceptancePredicate(tone_ack_predicate_); });
    }
    // Frames in flight (the tone-ACK candidate floor follows it, tone_ack_false_alarm.hpp).
    void setToneBurstAckInFlightSpanProvider(std::function<size_t()> provider) {
        tone_ack_span_provider_ = std::move(provider);
        forEachRxDecoder([&](StreamingDecoder* d) {
            d->setToneBurstAckInFlightSpanProvider(tone_ack_span_provider_);
        });
    }

    // Arm the receiver's tone-burst ACK monitor for an
    // expected ACK arrival. Connection calls this right after queueing a
    // data burst; the monitor runs detection at a tight cadence until a
    // successful decode fires or the window elapses.
    // A tone CONNECT_ACK decoded (INV-HANDSHAKE-TONE-ACK-001), called before the protocol enters the
    // session on it: its CRC-verified carrier hypothesis is the reverse link's dial offset to within
    // half a hypothesis step; the session's tone ACKs are searched there until a chirp from the peer
    // establishes the decoders' CFO tracker.
    void noteConnectAckToneHeard(float tone_offset_hz, uint32_t symbol_ms);

    void armToneBurstAckMonitor(uint32_t window_ms) {
        if (streaming_decoder_) {
            streaming_decoder_->armToneBurstMonitor(window_ms);
        }
    }

    void rearmToneBurstAckMonitor(uint32_t window_ms) {
        if (streaming_decoder_) {
            streaming_decoder_->rearmToneBurstMonitor(window_ms);
        }
    }

    // The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001). An initiator waiting for one: every receive
    // decoder verifies tone bursts in the call's CRC domain on the band the call is on, and the
    // monitor is armed for window_ms; domain 0 ends the wait (data-ACK domain, the session's band).
    void expectConnectAckTone(uint16_t crc_domain, uint32_t window_ms, bool narrowband);
    // The responder's tone CONNECT_ACK, on the band of the CONNECT it heard.
    std::vector<float> transmitConnectAckTone(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload, uint32_t symbol_ms,
        uint16_t crc_domain, bool narrowband);
    // The airtime of the handshake reply this station would key instead (the frame mirrors the
    // peer's last handshake frame: the FAST single codeword is about two thirds of the robust one).
    bool peerHandshakeFast() const { return peer_handshake_fast_.load(std::memory_order_relaxed); }

    // Whether the last detected chirp was narrowband.
    bool isNarrowbandDetected() const;

    // The OPERATOR's bandwidth (the 500 Hz selection, a forced OFDM_NARROW, the TNC's BW500):
    // narrowband control frames on every call. A call's own bandwidth is the engine's to follow
    // (BUG-STICKY-NARROWBAND-DETECTION): the chirp of each handshake frame heard while not
    // connected decides the call's, until the call ends (endCall). Control frames go narrowband
    // when either asks.
    void setNarrowbandControl(bool narrowband);
    // The call is over (its session ended, or a handshake that never became one): the next call
    // decides its own bandwidth. setConnected(false), reset() and our own call's start end it too.
    void endCall();
    bool narrowbandCall() const { return call_narrowband_.load(std::memory_order_acquire); }

    void reset();
    // Drop the received audio the decoders hold and restart them on fresh audio (a file cancel's
    // drain, the monitor handing the receiver back). Never at a transmission: a keyed station's
    // receiver gets zeros and keeps its state (AudioEngine::setRxKeyed, BUG-GUI-RADIO-TX-CAPTURE-GAP).
    void clearRxBuffer();

    // Carrier sense (listen-before-talk): one sensor in every mode, SpectralCarrierSense
    // (INV-CS-SPECTRAL-001) - each 23 Hz bin over its own floor at thresholds from the noise statistics.
    //  - channelIdleForTx: no hit of its block test for the hang (250 ms) or the guard. Hears tone ACKs
    //    to ~-10 dB in-band, 16-FSK to -8, chirps to -6, broadband to -2 (the energy test it replaced,
    //    consulted only in OFDM sessions, needed ~+5 dB; MC-DPSK sessions had no carrier sense).
    //  - channelActiveForTx: its single-frame test hit within two hops - a signal on the air now, let
    //    go ~65 ms after the audio ends. A tone ACK for a group this station has just decoded asks only
    //    this: that transmission has ended, and the block test still reads its tail for a block span
    //    plus the hang (~0.36 s). Decoder evidence is ignored there for the same reason.
    bool channelIdleForTx(std::chrono::milliseconds guard = std::chrono::milliseconds(0)) const {
        return spectral_carrier_sense_.idleFor(static_cast<uint32_t>(guard.count()), clock_.samples());
    }
    bool channelBusyForTx() const {
        return !channelIdleForTx();
    }
    bool channelActiveForTx() const { return spectral_carrier_sense_.active(clock_.samples()); }
    // THE station's time (ultra/station_clock.hpp): the receive audio fed so far. StationCore, the
    // protocol and the carrier sense read it; feedAudio alone advances it.
    const StationClock& clock() const { return clock_; }
    // The last block decision: the largest bin over its floor, and its threshold (logs).
    float channelPeakRatio() const { return spectral_carrier_sense_.lastPeakRatio(); }
    float channelThreshold() const { return spectral_carrier_sense_.lastThreshold(); }

    // ========================================================================
    // WAVEFORM & MODE CONTROL
    // ========================================================================
    void setWaveformMode(protocol::WaveformMode mode);
    protocol::WaveformMode getWaveformMode() const { return waveform_mode_; }

    void setConnected(bool connected);
    bool isConnected() const { return connected_; }

    // Teardown keeps the negotiated OFDM receiver live for ACK/control frames but
    // forbids speculative fallback into the connected DATA geometry.
    void setControlOnlyReceive(bool enabled) {
        if (streaming_decoder_) {
            streaming_decoder_->setControlOnlyReceive(enabled);
        }
    }

    // The next connected frame goes out on MC-DPSK at the dual-listen listener's geometry
    // (ROBUST_MID: 16-FSK-F, 8 carriers, 1024 samples/symbol), whatever the session runs.
    void transmitNextOnRobustWaveform(Modulation mod) {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-TX-PLAN-FIELDS-CROSS-THREAD
        robust_waveform_once_ = true;
        robust_waveform_modulation_ = mod;
    }
    // The next connected frame, if it is a turn token on wideband OFDM, goes behind the light
    // preamble: its peer is warm (Connection::setLightControlOnceCallback).
    void transmitNextLight() {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-TX-PLAN-FIELDS-CROSS-THREAD
        light_control_once_ = true;
    }
    // The peer's transmit release (INV-TX-RELEASE-001, from its CONNECT / CONNECT_ACK): its radio
    // stays keyed - deaf - this long after its audio ends. No transmission starts its audio inside
    // it: the TX lead-in grows to cover what is left (postProcessTx).
    void setPeerTxReleaseMs(uint32_t ms) { peer_tx_release_ms_.store(ms, std::memory_order_relaxed); }
    uint32_t peerTxReleaseRemainingMs() const;
    // Our own radio keys by VOX: OFDM transmissions carry settling symbols in the lead-in so the
    // VOX's key-up delay eats those, not the frame (voxTriggerFill).
    void setOwnVoxKeying(bool on) { own_vox_keying_.store(on, std::memory_order_relaxed); }

    void setConnectWaveform(protocol::WaveformMode mode);

    void setHandshakeComplete(bool complete);

    void setDataMode(Modulation mod, CodeRate rate);

    // Join a connection already running on `mode` at (mod, rate), without a handshake: the
    // state a station reaches after CONNECT_ACK and MODE_CHANGE, including the codeword count
    // the connection negotiates for that rung (connection_policy::recommendCWCount). MC-DPSK
    // data always rides the engine's MC-DPSK preset modulation. The GUI's --monitor mode and
    // `ultra ptx`/`ultra prx` use it, so they send and decode what a connected station does.
    void joinConnectedSession(protocol::WaveformMode mode, Modulation mod, CodeRate rate);
    // Waveform follow: a connected session crosses between MC-DPSK and wideband OFDM. The
    // waveform switches first (a switch to MC-DPSK must not be overtaken by a queued OFDM
    // reconfiguration), then the data mode and frame geometry follow on the new waveform.
    // mc_dpsk_num_carriers/samples_per_symbol: the MC-DPSK profile (0 for OFDM).
    void crossConnectedWaveform(protocol::WaveformMode mode, Modulation mod, CodeRate rate,
                                int cw_count, int mc_dpsk_num_carriers,
                                int mc_dpsk_samples_per_symbol);
    Modulation getDataModulation() const { return data_modulation_; }
    CodeRate getDataCodeRate() const { return data_code_rate_; }

    // MC-DPSK configuration
    int getMCDPSKCarriers() const { return mc_dpsk_config_.num_carriers; }
    // The MC-DPSK geometry this engine renders and decodes (CTest SnrTruth locates its spans).
    const MultiCarrierDPSKConfig& mcDpskConfig() const { return mc_dpsk_config_; }

    // §14.36 live decoder state for the GUI's RX panel. Reflects the descriptor-
    // driven rate switch from adaptive bursts (not just the negotiated rate).
    CodeRate getDecoderCodeRate() const {
        return streaming_decoder_ ? streaming_decoder_->getCodeRate() : CodeRate::AUTO;
    }
    Modulation getDecoderModulation() const {
        return streaming_decoder_ ? streaming_decoder_->getModulation() : Modulation::DQPSK;
    }
    // The pair from one published word (BUG-DECODER-MOD-GETTER-UNLOCKED): any thread.
    std::pair<Modulation, CodeRate> getDecoderDataMode() const {
        return streaming_decoder_ ? streaming_decoder_->getDataMode()
                                  : std::pair<Modulation, CodeRate>{Modulation::DQPSK, CodeRate::AUTO};
    }
    void setMCDPSKConfig(const MultiCarrierDPSKConfig& config);
    void setMCDPSKProfile(int num_carriers, int samples_per_symbol, int bits_per_symbol) {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-TX-PLAN-FIELDS-CROSS-THREAD
        if (mc_dpsk_config_.num_carriers == num_carriers &&
            mc_dpsk_config_.samples_per_symbol == samples_per_symbol &&
            mc_dpsk_config_.bits_per_symbol == bits_per_symbol) {
            return;
        }
        mc_dpsk_config_.num_carriers = num_carriers;
        mc_dpsk_config_.samples_per_symbol = samples_per_symbol;
        mc_dpsk_config_.bits_per_symbol = bits_per_symbol;
        setMCDPSKConfig(mc_dpsk_config_);
    }


    // Force fixed-frame codeword count on encoder + decoder. Used by
    // the GUI's monitor-mode override so the decoder doesn't default
    // to 1-CW control-frame demod on incoming OFDM data frames.
    // Codewords per fixed OFDM data frame the encoder sends (a session's negotiated count).
    int getFixedFrameCodewords() const {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-ENCODER-CROSS-THREAD
        return streaming_encoder_ ? streaming_encoder_->getFixedFrameCodewords()
                                  : protocol::v2::kDefaultFixedFrameCodewords;
    }
    void setFixedFrameCodewords(int cw_count) {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-ENCODER-CROSS-THREAD
        if (streaming_encoder_) streaming_encoder_->setFixedFrameCodewords(cw_count);
        if (streaming_decoder_) streaming_decoder_->setFixedFrameCodewords(cw_count);
    }
    void expectFullOFDMAnchorOnce() {
        if (streaming_decoder_) streaming_decoder_->expectFullOFDMAnchorOnce();
    }
    void clearFullOFDMAnchorExpectation() {
        if (streaming_decoder_) streaming_decoder_->clearFullOFDMAnchorExpectation();
    }
    void setCarrierLdpcInterleaver(bool enable) {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-ENCODER-CROSS-THREAD
        carrier_ldpc_interleaver_ = enable;
        carrier_ldpc_interleaver_set_ = true;
        if (streaming_encoder_) streaming_encoder_->setCarrierLdpcInterleaver(enable);
        forEachRxDecoder([&](StreamingDecoder* d) { d->setCarrierLdpcInterleaver(enable); });
    }

    // Pass-throughs so the headless ultra_tnc can drive the modem through ModemEngine
    // (rather than owning a raw StreamingEncoder/StreamingDecoder) — thin forwarders that
    // mirror the wrappers above, giving both frontends one shared modem object.
    void setOFDMConfig(const ModemConfig& config) {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-ENCODER-CROSS-THREAD
        if (streaming_encoder_) streaming_encoder_->setOFDMConfig(config);
        if (streaming_decoder_) streaming_decoder_->setOFDMConfig(config);
    }
    void setConnectedOFDMMode(protocol::WaveformMode mode, const ModemConfig& config,
                              Modulation mod, CodeRate rate) {
        if (streaming_decoder_)
            streaming_decoder_->setConnectedOFDMMode(mode, config, mod, rate);
    }
    void seedExpectedFrameArrivalAfterSamples(size_t delay_samples,
                                              float confidence = 0.50f) {
        if (streaming_decoder_)
            streaming_decoder_->seedExpectedFrameArrivalAfterSamples(delay_samples, confidence);
    }
    BandwidthMode getDetectedBandwidth() const {
        return streaming_decoder_ ? streaming_decoder_->getDetectedBandwidth()
                                  : BandwidthMode::WIDE;
    }
    void forceNextFrameFullPreamble() {
        std::lock_guard<std::recursive_mutex> tx_lock(tx_mutex_);  // BUG-ENCODER-CROSS-THREAD
        if (streaming_encoder_) streaming_encoder_->forceNextFrameFullPreamble();
    }


    // Monitor mode only (monitor_station.hpp; every station leaves these at their defaults): the
    // decoders' seed book (INV-MONITOR-SEED-001), CFO prior and foreign-group drop
    // (StreamingDecoder::setMonitorSeedBook, setMonitorCfoPrior, abandonBurstGroupForMonitor).
    // Compact MC-DPSK frames this engine's receivers decoded by the monitor's seed search: 0 on
    // every station (StreamingDecoder::mcDpskSeedSearchDecodes; CTest MonitorStation_addresses).
    uint64_t mcDpskSeedSearchDecodes() {
        uint64_t n = 0;
        forEachRxDecoder([&](StreamingDecoder* d) { n += d->mcDpskSeedSearchDecodes(); });
        return n;
    }
    void setMonitorSeedBook(std::shared_ptr<MonitorSeedBook> book) {
        monitor_seed_book_ = book;
        forEachRxDecoder([&](StreamingDecoder* d) { d->setMonitorSeedBook(book); });
    }
    void setMonitorCfoPrior(StreamingDecoder::MonitorCfoPrior prior) {
        monitor_cfo_prior_ = prior;
        forEachRxDecoder([&](StreamingDecoder* d) { d->setMonitorCfoPrior(prior); });
    }
    bool abandonBurstGroupForMonitor(const char* why) {
        bool dropped = false;
        forEachRxDecoder([&](StreamingDecoder* d) { dropped = d->abandonBurstGroupForMonitor(why) || dropped; });
        return dropped;
    }
    void setMonitorRungLadder(bool on) {
        monitor_rung_ladder_ = on;
        forEachRxDecoder([&](StreamingDecoder* d) { d->setMonitorRungLadder(on); });
    }
    StreamingDecoder::MonitorLadderStats monitorLadderStats() {
        StreamingDecoder::MonitorLadderStats sum;
        forEachRxDecoder([&](StreamingDecoder* d) {
            const auto s = d->monitorLadderStats();
            sum.frames += s.frames;
            sum.demodulations += s.demodulations;
            sum.decodes += s.decodes;
            sum.recovered += s.recovered;
        });
        return sum;
    }

private:
    ModemConfig config_;
    // The OFDM geometry follows the waveform (applyOfdmGeometryFor): OFDM_NARROW runs the
    // narrowband preset, every other mode the configured wideband geometry kept here.
    ModemConfig wideband_config_;
    bool narrow_geometry_ = false;
    void applyOfdmGeometryFor(protocol::WaveformMode mode);
    CallbackSlot<DecodeObserver> decode_observer_;
    LogPrefix log_prefix_{"MODEM"};  // a callsign change rewrites it while the decode threads log
    // Live local callsign for the RX address filter (deliverFrame). Empty => no filter (a listener,
    // a tool); the log label is never an address (BUG-LOG-LABEL-ADDRESS-FILTER).
    // The live callsign the RX address filter matches (deliverFrame, on a decode thread); the GUI
    // or the TNC host changes it at runtime (BUG-FILTER-CALLSIGN-CROSS-THREAD).
    AtomicLabel filter_callsign_{""};

    // Waveform mode state
    // Written by a crossing (on a sender, from the tone-ACK path on the decode thread) and by mode
    // changes; read by carrier sense, the display and the TX path on other threads (ThreadSanitizer,
    // EngineConcurrency).
    std::atomic<protocol::WaveformMode> waveform_mode_{protocol::WaveformMode::OFDM_CHIRP};
    protocol::WaveformMode connect_waveform_ = protocol::WaveformMode::MC_DPSK;

    protocol::WaveformMode disconnect_waveform_ = protocol::WaveformMode::MC_DPSK;  // Saved for ACK
    // Written under tx_mutex_ (setConnected / setHandshakeComplete); atomic because the decode thread
    // reads them outside it (a handshake frame's delivery, modem_dual_listen.cpp) and the GUI polls
    // isConnected() (BUG-ENGINE-SESSION-FLAGS-CROSS-THREAD).
    std::atomic<bool> connected_{false};
    std::atomic<bool> handshake_complete_{false};
    bool use_connected_waveform_once_ = false;
    bool seed_reply_arrival_ = true;  // false only while renderStationIdent renders an IDENT
    bool robust_waveform_once_ = false;
    bool light_control_once_ = false;
    Modulation robust_waveform_modulation_ = Modulation::MFSK16_FAST;

    // Data frame modulation (negotiated after probing)
    Modulation data_modulation_ = Modulation::DBPSK;
    CodeRate data_code_rate_ = CodeRate::R1_4;

    // TX chain - StreamingEncoder (unified encoding for all waveform types)
    std::unique_ptr<StreamingEncoder> streaming_encoder_;
    // The encoder has no thread of its own: whichever thread transmits or changes the session uses
    // it - the main loop's protocol tick keys queued frames outside the protocol's mutex while a
    // decode or feeding thread delivers a frame that changes the session (setConnected /
    // setWaveformMode / setDataMode rebuild the encoder's waveform) or keys a burst. Every
    // ModemEngine function that touches the encoder (or the TX config it reads) holds this;
    // recursive, as they call each other. Nothing holding it calls the protocol, and no thread
    // takes it while holding a decoder's ring mutex (BUG-ENCODER-CROSS-THREAD).
    mutable std::recursive_mutex tx_mutex_;
    protocol::WaveformMode last_tx_waveform_ = protocol::WaveformMode::MC_DPSK;  // under tx_mutex_
    Modulation last_tx_modulation_ = Modulation::DBPSK;                         // under tx_mutex_
    std::atomic<bool> rx_real_time_audio_{true};  // setRealTimeAudioForTesting
    mutable std::vector<Bytes> last_tx_ledger_;  // lastTxLedgerForTesting(), under tx_mutex_

    // RX chain: streaming_decoder_ (its own waveform and codec); no separate demodulator here.

    // Multi-Carrier DPSK config (actual modulation done by IWaveform via StreamingDecoder)
    MultiCarrierDPSKConfig mc_dpsk_config_;

    // ========================================================================
    // StreamingDecoder (primary RX path)
    // ========================================================================
    // StreamingDecoder handles BOTH connected and disconnected modes:
    // - Circular buffer with bounded size
    // - Sliding window chirp detection
    // - Correct IWaveform call sequence (fixes BUG-002)
    // - Thread-safe with condition variable
    // `->` and the boolean test address the PRIMARY (the session's current waveform); with
    // dual-listen the pair also holds a listener on the other waveform (rx_decoder_pair.hpp).
    RxDecoderPair streaming_decoder_;
    // The decoder whose group the burst-group callback is delivering on THIS thread (each decoder
    // slot decodes on its own thread, so a member would race), with the engine it belongs to: two
    // engines on one thread (a synchronous test pair) can nest one's delivery inside the other's.
    // Set and restored around the callback; groupDecoder(): it when this engine's, else the primary.
    static inline thread_local const ModemEngine* t_group_engine_ = nullptr;
    static inline thread_local StreamingDecoder* t_group_decoder_ = nullptr;
    StreamingDecoder* groupDecoder() const {
        return (t_group_engine_ == this && t_group_decoder_) ? t_group_decoder_ : streaming_decoder_.primary();
    }
    // Dual-listen (waveform follow): the second decoder slot runs the other waveform while
    // a wideband session is connected (modem_dual_listen.cpp). The protocol's decoder callbacks:
    // each decoder's own lambdas, installed once at its creation, read these at call time
    // (CallbackSlot, INV-DECODER-CALLBACKS-001). The settings below are stored so a decoder created
    // or re-roled later gets the same settings as the first.
    CallbackSlot<std::function<void(bool)>> anchored_no_group_cb_;
    CallbackSlot<std::function<void(bool)>> mcdpsk_margin_cb_;
    CallbackSlot<std::function<void(int)>> mcdpsk_geometry_cb_;
    CallbackSlot<std::function<void(int)>> mcdpsk_frame_lost_cb_;
    CallbackSlot<std::function<void(int)>> mcdpsk_burst_tail_lost_cb_;
    CallbackSlot<std::function<void()>> burst_outcome_unknown_cb_;
    CallbackSlot<DescriptorModeChangeCallback> descriptor_mode_change_cb_;
    CallbackSlot<BurstWindowAnchorCallback> burst_window_anchor_cb_;
    ToneBurstAckCallback tone_ack_cb_;
    ToneBurstAckAcceptancePredicate tone_ack_predicate_;
    std::function<size_t()> tone_ack_span_provider_;
    fec::SoftCombineBuffer* soft_combine_buffer_ = nullptr;
    // Atomic: set by the session's CONNECTED action, read on the decode threads (framePeerEvidence).
    std::atomic<uint32_t> mcdpsk_local_hash_{0};
    std::atomic<uint32_t> mcdpsk_peer_hash_{0};
    std::shared_ptr<MonitorSeedBook> monitor_seed_book_;  // monitor only
    StreamingDecoder::MonitorCfoPrior monitor_cfo_prior_ = StreamingDecoder::MonitorCfoPrior::Station;
    bool monitor_rung_ladder_ = false;
    bool carrier_ldpc_interleaver_ = false;
    bool carrier_ldpc_interleaver_set_ = false;
    CallbackSlot<RxWaveformObservedCallback> rx_waveform_observed_cb_;
    CallbackSlot<RxFrameWaveformCallback> rx_frame_waveform_cb_;

    template <typename Fn>
    void forEachRxDecoder(Fn&& fn) {
        for (int slot = 0; slot < 2; ++slot) {
            if (StreamingDecoder* d = streaming_decoder_.slot(slot)) fn(d);
        }
    }
    // A receive decoder of a slot (the primary at construction, the dual-listen listener at the
    // first wideband session), with its callbacks installed before any thread runs it; they are
    // never reassigned (INV-DECODER-CALLBACKS-001, H1).
    std::unique_ptr<StreamingDecoder> makeRxDecoder();
    void installDecoderCallbacks(StreamingDecoder* decoder);

    // INV-RX-THREAD-001 (Layer 5 slice 5b): a decode thread CAPTURES an outcome - with everything it
    // needs from the decoder that produced it, read now - and posts it; the dispatcher DELIVERS it:
    // the decoder-role rules (a listener's failures are not this session's evidence, its DATA moves
    // the session first), the session-state writes a frame makes (the peer's CFO, the call's
    // bandwidth, the handshake framing), the address filter, the event. Role and session state are
    // read when the outcome is delivered, on the one thread that also runs the protocol's reaction to
    // the outcomes before it, so a crossing or a session's end is seen in order.
    struct PendingRx {
        enum class Kind { Frame, FrameFailed, Group, Event, IdleFrame };
        Kind kind = Kind::Event;
        StreamingDecoder* source = nullptr;
        bool source_primary = false;  // the source was the primary decoder at capture
        // The source's explicit resets (StreamingDecoder::explicitResets) at capture: an outcome of
        // audio the receiver has since been told to discard (a reset during an earlier outcome's
        // delivery) is not delivered, as it never was when delivery ran inside the decode pass.
        uint32_t source_resets = 0;
        bool primary_only = false;  // Kind::Event: a failure report (the primary's only)
        DecodeResult result;        // Frame, FrameFailed, IdleFrame
        rx_event::RxEvent event;    // Group, Event
        // Frame / IdleFrame: what deliverFrame and the frame's handshake writes read off the source.
        BandwidthMode detected_bandwidth = BandwidthMode::WIDE;
        bool source_fading_valid = false;
        float source_fading = 0.0f;
        uint64_t rx_sample = 0;  // the station clock at capture (the frame.rx journal's rx_sample)
        float doppler_score = 0.0f;
        float doppler_hz = 0.0f;
        bool doppler_valid = false;
        // The decode stamps as of capture, from the source and from the primary then: answered by
        // lastRxSubstantiveMs / lastAnchoredBackstopMs during the delivery (RxDispatchStamps).
        int64_t emit_ms = 0;
        int64_t source_substantive_ms = 0, primary_substantive_ms = 0;
        int64_t source_backstop_ms = 0, primary_backstop_ms = 0;
    };
    // The decode-time stamps a delivery answers with: the decode that produced an ACK is the one
    // being delivered, not whatever the decoders heard while it waited (StationCore's deferred tone
    // ACK arms on lastRxSubstantiveMs; the backstop re-confirm reads its age, INV-TONE-ACK-005).
    struct RxDispatchStamps {
        const ModemEngine* engine = nullptr;
        int64_t emit_ms = 0;
        int64_t substantive_ms = 0;
        int64_t backstop_ms = 0;
    };
    static inline thread_local RxDispatchStamps* t_rx_dispatch_ = nullptr;
    PendingRx captureRx(PendingRx::Kind kind, StreamingDecoder* source) const;
    // A decoder's report as an event (primary_only: a failure report, which a listener's is not).
    void postRxEvent(StreamingDecoder* source, rx_event::RxEvent event, bool primary_only);
    void postRx(PendingRx&& item);
    void dispatchRx(PendingRx& item);
    void dispatchFrame(PendingRx& item);
    void dispatchIdleFrame(PendingRx& item);
    void rxDispatchLoop();
    void startRxDispatchThread();
    // drain: deliver what is queued first (a switch to synchronous mode); else drop it (destruction:
    // the consumers may be gone, and a delivery can key the transmitter).
    void stopRxDispatchThread(bool drain);
    std::mutex rx_dispatch_mutex_;
    std::condition_variable rx_dispatch_cv_;
    std::deque<PendingRx> rx_dispatch_queue_;
    std::thread rx_dispatch_thread_;
    bool rx_dispatch_running_ = false;  // rx_dispatch_mutex_
    bool rx_dispatch_stop_ = false;     // rx_dispatch_mutex_
    std::thread::id rx_dispatch_thread_id_;
    void applyStoredDecoderSettings(StreamingDecoder* decoder);
    void updateDualListen();
    void configureListener(StreamingDecoder* listener, protocol::WaveformMode waveform);
    void noteListenerDelivery(StreamingDecoder* decoder);
    void startRxListenerThread();
    // The waveform the listener runs (set when configured, swapped at a flip): read instead of the
    // decoder's mode, which a deferred reconfiguration applies only on its next processBuffer.
    std::atomic<protocol::WaveformMode> listener_waveform_{protocol::WaveformMode::OFDM_CHIRP};

    // ========================================================================
    // RX ARCHITECTURE
    // ========================================================================

    // RX/Decode thread (disabled in synchronous mode)
    // Atomic: the start guards read it on the dispatcher (a delivery can start the listener).
    std::atomic<bool> synchronous_mode_{false};
    // Set first thing in stopReceiving (~StationCore, ~ModemEngine): nothing is delivered or started
    // after it.
    std::atomic<bool> rx_shutdown_{false};
    std::thread rx_decode_thread_;
    std::atomic<bool> rx_decode_running_{false};
    // Dual-listen: the second decoder slot's own decode thread (bound to the object, not the role).
    std::thread rx_listener_thread_;
    std::atomic<bool> rx_listener_running_{false};
    // The idle receiver beside a session (setCloseGraceReceive, setHalfOpenReceive): its own decoder
    // and decode thread, created at its first use and kept for the engine's life; fed only while
    // one of its reasons holds.
    std::unique_ptr<StreamingDecoder> idle_rx_;
    std::atomic<bool> idle_rx_close_grace_{false};
    std::atomic<bool> idle_rx_half_open_{false};
    bool idleReceiverActive() const {
        return idle_rx_close_grace_.load(std::memory_order_acquire) ||
               idle_rx_half_open_.load(std::memory_order_acquire);
    }
    void setIdleReceiveReason(std::atomic<bool>& reason, bool active, const char* why);
    CallbackSlot<std::function<bool(uint32_t)>> close_grace_call_gate_;
    std::thread rx_idle_thread_;
    std::atomic<bool> rx_idle_running_{false};
    void configureIdleReceiver();
    void onIdleReceiverFrame(const DecodeResult& result);
    void deliverIdleReceiverFrame(const PendingRx& item);
    void processIdleReceiver();
    void startRxIdleThread();
    void stopRxIdleThread();

    void rxDecodeLoop();
    void rxDecodeLoopFor(StreamingDecoder* decoder, std::atomic<bool>& running);
    void drainDecodedFrames(StreamingDecoder* decoder);
    void stopRxListenerThread();
    void startRxDecodeThread();
    void stopRxDecodeThread();

    // RX decode helpers (implemented in modem_rx_decode.cpp)
    // Returns false when a valid frame is addressed to another station (including
    // our own reflected TX).  Callers must suppress protocol/UI/diagnostic receive
    // notifications for such frames.
    // `item` carries what was read off the decoder that decoded the frame when it was captured: its
    // fading reading rides the frame's SnrReading, its Doppler verdict the Frame event.
    bool deliverFrame(const DecodeResult& result, const PendingRx& item);
    // Whether a decoded frame speaks for this station's peer, so that its CFO, its chirp's bandwidth
    // and its handshake framing may set the peer's (H8): addressed to this station, and inside a
    // session sent by the session's peer. A stranger's frame (a CONNECT to another station, a third
    // station calling mid-session) overwrote the session's CFO reference, which seeds the listener at
    // every crossing, and its CONNECT_ACK reset this station's CONNECT retry count. Compact frames
    // (no v2 header) carry a CRC seeded by the session pair: the peer's. No local callsign (a tool
    // that hears every station, as deliverFrame): every frame.
    bool framePeerEvidence(const DecodeResult& result) const;
    // One phy "burst.frame" journal record per member of a delivered OFDM burst group (decoded or
    // not): its channel SNR and EVM SNR, and the station clock at delivery. The group bypasses
    // deliverFrame, so without it a session's OFDM data frames left no per-frame reading in the journal
    // (tools/rig_snr_truth.py compares them with the recordings).
    void journalBurstGroupFrames(const StreamingDecoder& decoder, uint16_t group_seq,
                                 uint16_t frame_mask, uint8_t group_size) const;
    void notifyFrameParsed(const Bytes& frame_data, protocol::v2::FrameType frame_type);
    void updateStats(std::function<void(LoopbackStats&)> updater);

    // Statistics
    LoopbackStats stats_;
    mutable std::mutex stats_mutex_;
    HeardChannelSnr heard_channel_;  // deliverFrame; stats_mutex_

    // Callbacks (called on the receiver's dispatcher, or inline in synchronous mode; CallbackSlot,
    // INV-DECODER-CALLBACKS-001)
    CallbackSlot<RxEventSink> rx_event_sink_;  // setRxEventSink
    // Emits one event: the sink, then its kind's callback (INV-RX-EVENT-001).
    void emitRxEvent(const rx_event::RxEvent& event);
    CallbackSlot<FrameDataCallback> raw_data_callback_;
    CallbackSlot<BurstGroupCallback> burst_group_callback_;
    bool burst_transport_rx_enabled_ = true;  // unconditional — burst is THE OFDM file path (no env gate)
    CallbackSlot<DataSyncAcceptedCallback> data_sync_accepted_callback_;
    CallbackSlot<StatusCallback> status_callback_;

    // TX audio filter (the receive path has no band filter), INV-TX-FILTER-001: the enabled design,
    // published by setFilterConfig and copied by each transmission under tx_filter_mutex_ (a short
    // lock, never held across an encode); null when off.
    std::mutex tx_filter_mutex_;
    std::shared_ptr<const FIRFilter> tx_filter_;

    // Half-duplex turnaround
    // Written by the decode threads (primary and listener) as they deliver frames, read on the TX path
    // (postProcessTx -> peerTxReleaseRemainingMs) by whichever thread keys a frame
    // (BUG-RX-COMPLETE-TIME-CROSS-THREAD).
    // In clock ms (kNever: no decode yet).
    std::atomic<int64_t> last_rx_complete_ms_{ultra::audio::SpectralCarrierSense::kNever};
    uint32_t turnaround_delay_ms_ = 200;
    std::atomic<uint32_t> peer_tx_release_ms_{0};
    std::atomic<bool> own_vox_keying_{false};
    std::vector<float> voxTriggerFill();

    // The carrier sense (see channelIdleForTx), fed every RX chunk; every mode.
    StationClock clock_;  // THE station's time: advanced by feedAudio only
    ultra::audio::SpectralCarrierSense spectral_carrier_sense_;
    uint64_t cca_samples_since_log_ = 0;
    // Impulse blanker on everything received (INV-RX-BLANKER-001); ULTRA_RX_BLANKER=0 turns it
    // off (A/B). Audio thread only.
    dsp::ImpulseBlanker rx_blanker_;
    std::vector<float> rx_blank_buf_;
    uint64_t rx_blank_samples_since_log_ = 0;
    uint64_t rx_blanked_at_last_log_ = 0;

    // Estimated CFO from peer (detected during connection, persists for connected mode). Atomic: a
    // decoded frame writes it on the decode thread, a tone CONNECT_ACK on the feed thread.
    std::atomic<float> peer_cfo_hz_{0.0f};
    // Whether peer_cfo_hz_ holds a measurement (a decoded frame's CFO). Not |cfo| > epsilon: a
    // peer at 0 Hz is measured too (BUG-PEER-CFO-ZERO-SENTINEL).
    std::atomic<bool> peer_cfo_known_{false};
    // The reverse link's dial offset from this call's tone CONNECT_ACK (noteConnectAckToneHeard): its
    // CRC-verified carrier hypothesis and half a hypothesis step. The session's tone ACKs are searched
    // there until the decoders' CFO tracker is established (a chirp from the peer). NaN: none this
    // call (the first CONNECT's window searches the whole acquisition range).
    std::atomic<float> reverse_tone_cfo_hz_{std::numeric_limits<float>::quiet_NaN()};
    std::atomic<float> reverse_tone_cfo_halfwidth_hz_{0.0f};
    // M-FSK handshake frames (handshake_mfsk.hpp). The first CONNECT of an attempt goes
    // out as DBPSK (the connect pick's readings are calibrated on it, and a strong link needs
    // nothing else); every retry goes out as M-FSK: a CONNECT that drew no CONNECT_ACK says the link
    // is weak, where M-FSK reaches ~6 dB further in the same airtime. A CONNECT_ACK / CONNECT_NAK
    // answers in the modulation of the CONNECT it answers. Counted per call (beginOutboundCall).
    std::atomic<int> handshake_connect_tx_count_{0};
    // Control-frame bandwidth (setNarrowbandControl / endCall): the operator's and the call's.
    // control_bandwidth_mutex_ orders the encoder rebuild between the receiver's dispatcher (a call's
    // chirp heard: dispatchFrame, INV-RX-THREAD-001) and the front end's thread (an operator setting,
    // a session end).
    std::atomic<bool> operator_narrowband_control_{false};
    std::atomic<bool> call_narrowband_{false};
    std::mutex control_bandwidth_mutex_;
    bool control_narrowband_applied_ = false;  // what the encoder has; under the mutex
    void setCallNarrowband(bool narrowband);
    void applyControlBandwidth(bool force);
    std::atomic<bool> peer_handshake_mfsk_{false};
    // The peer's last handshake frame was the FAST frame: the reply mirrors it.
    std::atomic<bool> peer_handshake_fast_{false};

    // Helper methods
    static std::shared_ptr<const FIRFilter> designTxFilter(const FilterConfig& config,
                                                           float sample_rate);

    // Post-process TX samples (lead-in, filter, scale, stats). lead_in_ms/tail_ms < 0 → use the
    // configurable defaults (ULTRA_TX_LEADIN_MS / ULTRA_TX_TAIL_MS, default 150/50). The ACK path
    // passes a shorter lead-in (ACKs are tiny + low PA-thermal) — see transmitToneBurstAck.
    // lead_in_fill (optional): settling fill written over the END of the lead-in (key-up
    // airtime unchanged); see StreamingEncoder::settlingLeadInFill.
    // not_reference: samples outside the waveform's own symbols (an OFDM burst's chirps, the
    // lead-in), left out of the clip's level reference (INV-TX-CLIP-REFERENCE-001).
    // lts_spans: the OFDM LTS pairs, left unclipped (INV-TX-LTS-UNCLIPPED-001).
    void applyPeakControl(std::vector<float>& samples,
                          const std::vector<peak_control::SampleRange>& not_reference = {},
                          const std::vector<peak_control::SampleRange>& lts_spans = {}) const;
    // The wideband coherent OFDM clip at the headroom of rung (mod, rate).
    void applyOfdmPeakControl(std::vector<float>& samples, Modulation mod, CodeRate rate,
                              const std::vector<peak_control::SampleRange>& not_reference = {},
                              const std::vector<peak_control::SampleRange>& lts_spans = {}) const;
    void applyControlPeakControl(std::vector<float>& samples) const;
    // INV-MCDPSK-CHIRP-PEAK-001: the final MC-DPSK burst's leading dual chirp (chirp_span samples
    // after the lead-in) at the peak of the rest of the burst, then the burst back at the transmit
    // peak. Runs after the TX filter and the clip, on the waveform the transmitter sees.
    void liftMcDpskChirpToBurstPeak(std::vector<float>& burst, size_t chirp_span,
                                    size_t lead_in_samples) const;
    // The same for an OFDM burst's or frame's sync chirps (encoder spans, already offset by the
    // lead-in): each at the peak of the rest of the burst, then the burst back at the transmit peak.
    // A chirp is constant-envelope: at the peak it carries the most energy the transmitter allows.
    void liftChirpSpansToBurstPeak(std::vector<float>& burst,
                                   const std::vector<peak_control::SampleRange>& chirps) const;
    // The OFDM chirp spans in the shaped audio and the clip's non-reference set (chirps + lead-in).
    static std::vector<peak_control::SampleRange> offsetSpans(
        const std::vector<peak_control::SampleRange>& spans, size_t offset);
    // lead_in_samples_out: where the signal starts in the returned burst (the chirp lift's origin).
    std::vector<float> postProcessTx(const std::vector<float>& samples,
                                     int lead_in_ms = -1, int tail_ms = -1,
                                     const std::vector<float>* lead_in_fill = nullptr,
                                     size_t* lead_in_samples_out = nullptr);

    // transmit()'s steps (modem_engine.cpp), in order. They share one TxFramePlan: the waveform,
    // constellation and rate the frame goes out on, its kind and its preamble.
    struct TxFramePlan;
    void selectTxWaveform(TxFramePlan& plan);
    void selectTxModulationAndRate(TxFramePlan& plan);
    static void classifyTxFrame(const Bytes& data, TxFramePlan& plan);
    void chooseTxPreamble(TxFramePlan& plan);
    void armHandshakeFrameEncoding(const Bytes& data, TxFramePlan& plan);
    std::vector<float> encodeTxFrame(const Bytes& data, TxFramePlan& plan);
    void recordTxFrame(const Bytes& data, const std::vector<float>& samples,
                       const TxFramePlan& plan) const;
    std::vector<float> shapeTxFrameAudio(const std::vector<float>& samples,
                                         const TxFramePlan& plan);
};

} // namespace gui
} // namespace ultra
