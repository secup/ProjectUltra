#pragma once

// ModemEngine - Main modem interface class
// Handles TX/RX audio processing with OFDM and DPSK modulation

#include "modem_types.hpp"
#include "ultra/types.hpp"
#include "ultra/ofdm.hpp"
#include "ultra/fec.hpp"  // Interleaver, ChannelInterleaver
#include "dsp/impulse_blanker.hpp"
#include <algorithm>
#include "fec/codec_factory.hpp"  // ICodec, CodecFactory
#include "ultra/dsp.hpp"  // FIRFilter
#include "psk/dpsk.hpp"   // DPSKModulator, DPSKDemodulator
#include "psk/multi_carrier_dpsk.hpp"  // MultiCarrierDPSK for fading channels
#include "sync/chirp_sync.hpp"  // ChirpSync for robust fading channel detection
#include "fec/soft_combine.hpp"
#include "protocol/frame_v2.hpp"  // v2::FrameType
#include "protocol/waveform_selection.hpp"  // WaveformRecommendation, recommendWaveformAndRate
#include "waveform/waveform_interface.hpp"  // IWaveform abstraction
#include "audio/channel_busy_detector.hpp"  // shared carrier-sense (listen-before-talk)
#include "streaming_decoder.hpp"  // StreamingDecoder - primary decoder
#include "rx_decoder_pair.hpp"     // primary + dual-listen listener (docs/DUAL_LISTEN_DESIGN_2026_11_11.md)
#include "streaming_encoder.hpp"  // StreamingEncoder - unified TX encoder
#include <memory>
#include <vector>
#include <queue>
#include <mutex>
#include <functional>
#include <string>
#include <atomic>
#include <thread>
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
    const std::string& getLogPrefix() const { return log_prefix_; }
    // Set the LIVE local callsign used by the RX address filter (deliverFrame). Distinct from
    // the logging prefix: this tracks runtime callsign changes (e.g. a VARA host MYCALL) so
    // inbound frames addressed to the operator's current callsign are not dropped.
    void setLocalCallsign(const std::string& call);
    void setSoftCombineBuffer(fec::SoftCombineBuffer* buffer);

    // ========================================================================
    // CONFIGURATION
    // ========================================================================
    void setConfig(const ModemConfig& config);
    const ModemConfig& getConfig() const { return config_; }
    // The MC-DPSK preset with the engine's chirp settings (what its decoder listens for).
    const MultiCarrierDPSKConfig& getMCDPSKConfig() const { return mc_dpsk_config_; }

    void setFilterConfig(const FilterConfig& config);
    const FilterConfig& getFilterConfig() const { return filter_config_; }
    void setFilterEnabled(bool enabled);
    bool isFilterEnabled() const { return filter_config_.enabled; }
    void setPaprReductionEnabled(bool enabled);
    bool isPaprReductionEnabled() const;

    // ========================================================================
    // TX: Convert data to audio samples
    // ========================================================================
    std::vector<float> transmit(const std::string& text);
    std::vector<float> transmit(const Bytes& data);

    // Transmit multiple frames as a single waveform burst.
    // Used for connected OFDM and MC-DPSK DATA windows.
    std::vector<float> transmitBurst(
        const std::vector<Bytes>& frame_data_list,
        uint16_t group_seq = 0,
        BurstAnchorOptions anchor_options = {});

    // Minimal ping/pong probe (fast presence check, ~1 sec vs ~16 sec CONNECT)
    // Returns: preamble + raw DPSK "ULTR" bytes (no LDPC encoding)
    std::vector<float> transmitPing();
    std::vector<float> transmitPong();  // Same as ping, context determines meaning
    // The chirp probe both send; transmitPing also tells the decoder this station keyed a PING.
    std::vector<float> transmitChirpProbe();

    // §15 step 4d-iii: encode a tone-burst ACK to raw audio samples (4-FSK
    // in the 2400-2700 Hz subband). Delegates to StreamingEncoder::
    // encodeToneBurstAck (step 4c). The caller queues the returned samples
    // on the audio output ring just like any other transmit*() result.
    std::vector<float> transmitToneBurstAck(
        const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
        uint32_t symbol_ms =
            ultra::waveform::tone_burst_ack::kBaselineSymbolMs);

    // Test signal generation
    std::vector<float> generateTestTone(float duration_sec = 1.0f);
    std::vector<float> transmitTestPattern(int pattern = 0);
    std::vector<float> transmitRawOFDM(int pattern = 0);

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
    bool isSynchronousMode() const { return synchronous_mode_; }

    // Process RX buffer synchronously (call after feedAudio in sync mode).
    // Does one round of search/decode, same as the internal decode thread would.
    void processRxBuffer();

    // Inject test signal from file (for debugging/testing)
    size_t injectSignalFromFile(const std::string& filepath);

    // Check if we have decoded data ready (for polling if not using callbacks)
    bool hasReceivedData() const;

    // Get received data (clears the buffer) - use callbacks instead when possible
    std::string getReceivedText();
    Bytes getReceivedData();

    // ========================================================================
    // STATUS & CALLBACKS
    // ========================================================================
    LoopbackStats getStats() const;
    DecoderStats getDecoderStats() const;
    bool isSynced() const;
    float getCurrentSNR() const;
    float getFadingIndex() const;  // Fading index from per-carrier variance (0-1)
    // Whether the primary decoder ever measured one (StreamingDecoder::hasLastFadingIndex).
    bool hasFadingIndex() const;
    bool isFading() const;         // True if fading_index > 0.65
    // Doppler coherence (Good/Moderate discriminator) from the OFDM demodulator.
    float getDopplerCoherenceScore() const;
    // ULTRA_RATE_EVM: every data frame's EVM SNR of the group just delivered to the
    // group callback (NaN where unmeasured). Decode-thread / group-callback scope.
    std::vector<float> getLastGroupEvmSnrFrames() const;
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
    int64_t lastAnchoredBackstopMs() const;  // INV-TONE-ACK-005 provenance
    // Two-SNR model: last PHYSICAL in-band channel SNR (power ratio vs the
    // burst-time noise ref) measured at the connect sequence. BETA — see
    // BUG-PHYSICAL-SNR-RIG-REF. Valid=false until first data-bearing frame.
    bool hasLastPhysicalSnr() const;
    float lastPhysicalSnrDb() const;
    size_t physicalSnrStats(float& mean_db, float& spread_db) const;
    // MC-DPSK rate change: the constellation the last decoded MC-DPSK frame used.
    Modulation lastMcDpskRxModulation() const;
    ChannelQuality getChannelQuality() const;
    // Live OFDM in-band (broadband) SNR from the decoder's lock-free last-estimate
    // atomics — updated per logical frame on BOTH delivery paths (incl. burst-as-unit,
    // which bypasses the stats-queue drain). The honest feed for the §15.5 ACK
    // staircase (BUG-ACK-STAIRCASE-FADE-BIN layer 2).
    bool hasLastOFDMBroadbandSNR() const;
    float getLastOFDMBroadbandSNR() const;
    // Radio-agnostic decision-directed EVM usable-SNR (Stage 2) from the decoder's
    // lock-free last-estimate atomics — measures the equalized-constellation scatter,
    // constant-free and non-inflating. The honest usable-dB feed for the RX-AUTHORITY
    // EVM demote authority (ULTRA_EVM_DEMOTE).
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
    float peerCfoHzForTesting() const { return peer_cfo_hz_; }
    bool peerCfoKnownForTesting() const { return peer_cfo_known_; }
    std::vector<std::complex<float>> getConstellationSymbols() const;
    Modulation getConstellationModulation() const;

    using DataCallback = std::function<void(const std::string&)>;
    void setDataCallback(DataCallback callback) { data_callback_ = callback; }

    // The second argument is decoder-owned physical-turn provenance.  Keep a
    // one-argument overload for tools/tests that only consume decoded bytes;
    // those clients cannot accidentally manufacture completion evidence.
    using RawDataCallback = std::function<void(const Bytes&, bool physical_turn_complete)>;
    using LegacyRawDataCallback = std::function<void(const Bytes&)>;
    void setRawDataCallback(RawDataCallback callback) {
        raw_data_callback_ = std::move(callback);
    }
    void setRawDataCallback(LegacyRawDataCallback callback) {
        raw_data_callback_ =
            [callback = std::move(callback)](const Bytes& data, bool) {
                if (callback) callback(data);
            };
    }

    // §14.27 one-way burst transport: a decoded interleaved burst delivered as a
    // unit (group_seq, ordered DATA frames, all-logical-frames-decoded flag).
    using BurstGroupCallback =
        std::function<void(uint16_t group_seq, const std::vector<Bytes>& frames, bool all_ok,
                           float quality, uint16_t frame_mask,
                           uint8_t group_size, bool geometry_proven)>;
    void setBurstGroupCallback(BurstGroupCallback callback) {
        burst_group_callback_ = std::move(callback);
    }
    // DESC-SWITCH Phase 1: delegate the decoder's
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
    const std::vector<float>& getLastGroupCarrierGammas() const {
        static const std::vector<float> kEmpty;
        return streaming_decoder_ ? streaming_decoder_->getLastGroupCarrierGammas()
                                  : kEmpty;
    }
    // Decoder callbacks the protocol installs. They are stored and wired on every decoder through
    // wireDecoderRoleCallbacks: a decoder that is not the primary (dual-listen's listener) never
    // reports its failures (docs/DUAL_LISTEN_DESIGN_2026_11_11.md).
    void setAnchoredBurstNoGroupCallback(
        std::function<void(bool payload_seen)> callback) {
        anchored_no_group_cb_ = std::move(callback);
        wireDecoderRoleCallbacks();
    }
    // Compact MC-DPSK DATA frames (protocol/mcdpsk_frame.hpp) need the session's addresses: the
    // decoder seeds the CRC with them and rebuilds the v2 frame; the encoder uses compact frames
    // only inside a session.
    void setMcDpskSessionAddresses(uint32_t local_hash, uint32_t peer_hash) {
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
        mcdpsk_margin_cb_ = std::move(callback);
        wireDecoderRoleCallbacks();
    }
    // The primary MC-DPSK decoder heard the peer at another frame size than the session's.
    void setMcDpskGeometryCallback(std::function<void(int cw_count)> callback) {
        mcdpsk_geometry_cb_ = std::move(callback);
        wireDecoderRoleCallbacks();
    }
    void setMcDpskFrameLostCallback(std::function<void(int modulation)> callback) {
        mcdpsk_frame_lost_cb_ = std::move(callback);
        wireDecoderRoleCallbacks();
    }
    void setBurstOutcomeUnknownCallback(std::function<void()> callback) {
        burst_outcome_unknown_cb_ = std::move(callback);
        wireDecoderRoleCallbacks();
    }
    void setDescriptorModeChangeCallback(DescriptorModeChangeCallback callback) {
        descriptor_mode_change_cb_ = std::move(callback);
        wireDecoderRoleCallbacks();
    }
    // A burst descriptor named the peer's window anchor (INV-DESC-WINDOW-001). From every
    // decoder: the session has one ARQ, and a listener that hears the peer's first OFDM burst
    // after an up-crossing hears the new era's anchor.
    void setBurstWindowAnchorCallback(BurstWindowAnchorCallback callback) {
        burst_window_anchor_cb_ = std::move(callback);
        wireDecoderRoleCallbacks();
    }
    void setBurstTransportRxEnabled(bool enabled) {
        burst_transport_rx_enabled_ = enabled;
        forEachRxDecoder([&](StreamingDecoder* d) { d->setBurstTransportRxEnabled(enabled); });
    }
    // Dual-listen: a decoder that is not the primary decoded a frame or group; the engine reports
    // the waveform it arrived on BEFORE delivering it, so the protocol can follow the peer to it.
    using RxWaveformObservedCallback = std::function<void(protocol::WaveformMode mode)>;
    void setRxWaveformObservedCallback(RxWaveformObservedCallback callback) {
        rx_waveform_observed_cb_ = std::move(callback);
    }

    // Every delivered frame: whether it was demodulated as MC-DPSK, reported just before delivery so
    // the protocol answers a control frame on the waveform it arrived on.
    using RxFrameWaveformCallback = std::function<void(bool mcdpsk, Modulation mcdpsk_mod)>;
    void setRxFrameWaveformCallback(RxFrameWaveformCallback callback) {
        rx_frame_waveform_cb_ = std::move(callback);
    }

    using DataSyncAcceptedCallback = std::function<void(float sync_correlation)>;
    void setDataSyncAcceptedCallback(DataSyncAcceptedCallback callback) {
        data_sync_accepted_callback_ = callback;
    }

    using StatusCallback = std::function<void(const std::string&)>;
    void setStatusCallback(StatusCallback callback) { status_callback_ = callback; }

    // Ping received callback - called when "ULTR" magic detected via DPSK
    // The measured_snr is estimated from preamble energy
    // Read-only taps on every decoded frame (before delivery) and every PING, for tools that
    // print the measurements (SNR, CFO, EVM). They do not change what is decoded or delivered.
    using DecodeObserver = std::function<void(const DecodeResult&)>;
    void setDecodeObserver(DecodeObserver observer) { decode_observer_ = std::move(observer); }
    using PingObserver = std::function<void(float snr_db, float cfo_hz)>;
    void setPingObserver(PingObserver observer) { ping_observer_ = std::move(observer); }

    using PingReceivedCallback = std::function<void(float measured_snr)>;
    void setPingReceivedCallback(PingReceivedCallback callback) { ping_received_callback_ = callback; }

    // §15 step 4d-i: Tone-burst ACK detection callback. Delegates to the
    // StreamingDecoder's always-on tone-burst ACK monitor (installed in
    // step 4b). The owner of ModemEngine (typically the GUI / ProtocolEngine)
    // installs this to bridge tone-burst detections to the protocol layer
    // — step 4d-ii will translate the detection into a synthetic GROUP_ACK
    // for Connection's ACK-arrived handler.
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

    // §15 step 4d-late: arm the receiver's tone-burst ACK monitor for an
    // expected ACK arrival. Connection calls this right after queueing a
    // data burst; the monitor runs detection at a tight cadence until a
    // successful decode fires or the window elapses.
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

    // Check if last detected chirp was narrowband (valid after ping callback)
    bool isNarrowbandDetected() const;

    // Switch encoder to narrowband control chirps (for initiator forcing OFDM_NARROW)
    void setNarrowbandControl(bool narrowband);

    void reset();
    // Clear RX audio buffer (use before TX to prevent echo). for_tx_echo=true marks the
    // pre-TX half-duplex echo-clear (fires before every ACK/burst); during a connected OFDM
    // transfer that path can preserve warm-sync state (ULTRA_WARM_TURNAROUND) instead of a
    // full decoder reset that wipes warm re-acquisition (the ~27% turnaround penalty, #67).
    void clearRxBuffer(bool for_tx_echo = false);

    // Carrier sense (listen-before-talk) lives in the shared ChannelBusyDetector
    // (src/audio/channel_busy_detector.cpp), reached by simulator/TNC stations via
    // AudioPort::isChannelIdleFor(). The old fixed-threshold ModemEngine energy
    // detector was an unwired dead stub and has been removed.

    // Half-duplex turnaround delay
    void setTurnaroundDelay(uint32_t delay_ms) { turnaround_delay_ms_ = delay_ms; }
    uint32_t getTurnaroundDelay() const { return turnaround_delay_ms_; }
    bool isTurnaroundActive() const;
    uint32_t getTurnaroundRemaining() const;

    // Carrier sense (listen-before-talk). Energy detection is only meaningful in
    // the OFDM regime: at MC-DPSK SNRs the peer sits at/below the noise floor and
    // is not energy-detectable, so CCA is skipped there (stop-and-wait turnaround
    // coordinates instead). Gating to OFDM also matches where the half-duplex
    // collision actually occurs (multi-frame OFDM bursts).
    bool carrierSenseActiveForTx() const {
        return protocol::isOFDMMode(waveform_mode_);
    }
    bool channelIdleForTx(std::chrono::milliseconds guard = std::chrono::milliseconds(0)) const {
        return !carrierSenseActiveForTx() || channel_busy_detector_.isIdleFor(guard);
    }
    bool channelBusyForTx() const {
        return !channelIdleForTx();
    }
    float channelRms() const { return channel_busy_detector_.currentRms(); }
    float channelQuietThreshold() const { return channel_busy_detector_.quietThreshold(); }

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

    void setUseConnectedWaveformOnce() { use_connected_waveform_once_ = true; }
    // The next connected frame goes out on MC-DPSK at the dual-listen listener's geometry
    // (ROBUST_MID: 16-FSK-F, 8 carriers, 1024 samples/symbol), whatever the session runs.
    void transmitNextOnRobustWaveform(Modulation mod) {
        robust_waveform_once_ = true;
        robust_waveform_modulation_ = mod;
    }
    // The next connected frame, if it is a turn token on wideband OFDM, goes behind the light
    // preamble: its peer is warm (Connection::setLightControlOnceCallback).
    void transmitNextLight() { light_control_once_ = true; }
    // The peer's transmit release (INV-TX-RELEASE-001, from its CONNECT / CONNECT_ACK): its radio
    // stays keyed - deaf - this long after its audio ends. No transmission starts its audio inside
    // it: the TX lead-in grows to cover what is left (postProcessTx).
    void setPeerTxReleaseMs(uint32_t ms) { peer_tx_release_ms_.store(ms, std::memory_order_relaxed); }
    uint32_t peerTxReleaseRemainingMs() const;
    // Our own radio keys by VOX: OFDM transmissions carry settling symbols in the lead-in so the
    // VOX's key-up delay eats those, not the frame (voxTriggerFill).
    void setOwnVoxKeying(bool on) { own_vox_keying_.store(on, std::memory_order_relaxed); }

    void setConnectWaveform(protocol::WaveformMode mode);
    protocol::WaveformMode getConnectWaveform() const { return connect_waveform_; }

    void setLastRxWaveform(protocol::WaveformMode mode) { last_rx_waveform_ = mode; }
    protocol::WaveformMode getLastRxWaveform() const { return last_rx_waveform_; }

    void setHandshakeComplete(bool complete);
    bool isHandshakeComplete() const { return handshake_complete_; }

    // #70: forward the handshake-stage gate (bare-chirp-expected) to the decoder so
    // the robust idle PING only fires a chirp-lock PONG when the local
    // station expects a BARE CHIRP next (idle/probing), never a data control frame
    // (connecting -> CONNECT_ACK).
    void setBareChirpExpected(bool v) {
        if (streaming_decoder_) streaming_decoder_->setBareChirpExpected(v);
    }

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

    // NOTE: For modulation/rate selection, use protocol::recommendDataMode()
    // from waveform_selection.hpp instead
    static protocol::WaveformMode recommendWaveformMode(float snr_db);

    // Waveform + rate recommendation based on SNR AND fading
    // This is the primary recommendation function - uses both metrics
    // Delegates to protocol::recommendWaveformAndRate() for the algorithm
    using WaveformRecommendation = protocol::WaveformRecommendation;
    static WaveformRecommendation recommendWaveformAndRate(float snr_db, float fading_index);

    void setDPSKMode(DPSKModulation mod, int samples_per_symbol = 384);
    DPSKModulation getDPSKModulation() const { return dpsk_config_.modulation; }
    const DPSKConfig& getDPSKConfig() const { return dpsk_config_; }

    // MC-DPSK configuration
    int getMCDPSKCarriers() const { return mc_dpsk_config_.num_carriers; }

    // §14.36 live decoder state for the GUI's RX panel. Reflects the descriptor-
    // driven rate switch from adaptive bursts (not just the negotiated rate).
    CodeRate getDecoderCodeRate() const {
        return streaming_decoder_ ? streaming_decoder_->getCodeRate() : CodeRate::AUTO;
    }
    Modulation getDecoderModulation() const {
        return streaming_decoder_ ? streaming_decoder_->getModulation() : Modulation::DQPSK;
    }
    float getMCDPSKThroughput() const { return mc_dpsk_config_.getRawBitRate() * 0.25f; } // R1/4 FEC
    void setMCDPSKConfig(const MultiCarrierDPSKConfig& config);
    void setMCDPSKProfile(int num_carriers, int samples_per_symbol, int bits_per_symbol) {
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
    void setMCDPSKCarriers(int num_carriers) {
        mc_dpsk_config_.num_carriers = num_carriers;
        setMCDPSKConfig(mc_dpsk_config_);
    }

    // Recommend MC-DPSK carrier count based on channel conditions
    // Returns 8 for fading/low SNR, up to 13 for stable/high SNR
    static int recommendMCDPSKCarriers(float snr_db, float fading_index);

    // Force fixed-frame codeword count on encoder + decoder. Used by
    // the GUI's monitor-mode override so the decoder doesn't default
    // to 1-CW control-frame demod on incoming OFDM data frames.
    // Codewords per fixed OFDM data frame the encoder sends (a session's negotiated count).
    int getFixedFrameCodewords() const {
        return streaming_encoder_ ? streaming_encoder_->getFixedFrameCodewords()
                                  : protocol::v2::kDefaultFixedFrameCodewords;
    }
    void setFixedFrameCodewords(int cw_count) {
        if (streaming_encoder_) streaming_encoder_->setFixedFrameCodewords(cw_count);
        if (streaming_decoder_) streaming_decoder_->setFixedFrameCodewords(cw_count);
    }
    void expectFullOFDMAnchorOnce() {
        if (streaming_decoder_) streaming_decoder_->expectFullOFDMAnchorOnce();
    }
    void clearFullOFDMAnchorExpectation() {
        if (streaming_decoder_) streaming_decoder_->clearFullOFDMAnchorExpectation();
    }
    void setFixedFrameHeaderDiscovery(bool enable) {
        if (streaming_decoder_) streaming_decoder_->setFixedFrameHeaderDiscovery(enable);
    }
    void setCarrierLdpcInterleaver(bool enable) {
        carrier_ldpc_interleaver_ = enable;
        carrier_ldpc_interleaver_set_ = true;
        if (streaming_encoder_) streaming_encoder_->setCarrierLdpcInterleaver(enable);
        forEachRxDecoder([&](StreamingDecoder* d) { d->setCarrierLdpcInterleaver(enable); });
    }

    // Pass-throughs so the headless ultra_tnc can drive the modem through ModemEngine
    // (rather than owning a raw StreamingEncoder/StreamingDecoder) — thin forwarders that
    // mirror the wrappers above, giving both frontends one shared modem object.
    void setOFDMConfig(const ModemConfig& config) {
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
        if (streaming_encoder_) streaming_encoder_->forceNextFrameFullPreamble();
    }

    // FEC codec control
    void setCodecType(fec::CodecType type);
    fec::CodecType getCodecType() const { return codec_type_; }
    static fec::CodecType recommendCodecType(float snr_db);
    static fec::CodecType getCodecForWaveform(protocol::WaveformMode mode);

private:
    ModemConfig config_;
    // The OFDM geometry follows the waveform (applyOfdmGeometryFor): OFDM_NARROW runs the
    // narrowband preset, every other mode the configured wideband geometry kept here.
    ModemConfig wideband_config_;
    bool narrow_geometry_ = false;
    void applyOfdmGeometryFor(protocol::WaveformMode mode);
    DecodeObserver decode_observer_;
    PingObserver ping_observer_;
    std::string log_prefix_ = "MODEM";
    // Live local callsign for the RX address filter (deliverFrame). Empty => fall back to the
    // log_prefix_-derived label (preserves existing GUI behavior where label == callsign).
    std::string filter_callsign_;

    // Waveform mode state
    // Written by a crossing (on a sender, from the tone-ACK path on the decode thread) and by mode
    // changes; read by carrier sense, the display and the TX path on other threads (ThreadSanitizer,
    // EngineConcurrency).
    std::atomic<protocol::WaveformMode> waveform_mode_{protocol::WaveformMode::OFDM_CHIRP};
    protocol::WaveformMode connect_waveform_ = protocol::WaveformMode::MC_DPSK;

    protocol::WaveformMode last_rx_waveform_ = protocol::WaveformMode::MC_DPSK;
    protocol::WaveformMode disconnect_waveform_ = protocol::WaveformMode::MC_DPSK;  // Saved for ACK
    bool connected_ = false;
    bool handshake_complete_ = false;
    bool use_connected_waveform_once_ = false;
    bool robust_waveform_once_ = false;
    bool light_control_once_ = false;
    Modulation robust_waveform_modulation_ = Modulation::MFSK16_FAST;

    // Data frame modulation (negotiated after probing)
    Modulation data_modulation_ = Modulation::DBPSK;
    CodeRate data_code_rate_ = CodeRate::R1_4;
    fec::CodecType codec_type_ = fec::CodecType::LDPC;  // FEC codec type

    // TX chain - StreamingEncoder (unified encoding for all waveform types)
    std::unique_ptr<StreamingEncoder> streaming_encoder_;

    // RX chain - OFDM
    fec::CodecPtr decoder_;  // ICodec for decoding (currently LDPC) - mostly unused, StreamingDecoder handles RX
    // NOTE: RX uses streaming_decoder_ (which has its own waveform) - no separate demodulator

    // DPSK config (used by StreamingDecoder, kept here for API compatibility)
    DPSKConfig dpsk_config_;

    // Multi-Carrier DPSK config (actual modulation done by IWaveform via StreamingDecoder)
    MultiCarrierDPSKConfig mc_dpsk_config_;

    // Chirp sync for robust presence detection on fading channels
    std::unique_ptr<sync::ChirpSync> chirp_sync_;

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
    // Dual-listen (ULTRA_WAVEFORM_FOLLOW=2): the second decoder slot runs the other waveform while
    // a wideband session is connected (modem_dual_listen.cpp). Stored here so a decoder created or
    // re-roled later gets the same callbacks and settings as the first.
    bool dual_listen_enabled_ = false;  // set in the constructor from the knob
    std::function<void(bool)> anchored_no_group_cb_;
    std::function<void(bool)> mcdpsk_margin_cb_;
    std::function<void(int)> mcdpsk_geometry_cb_;
    std::function<void(int)> mcdpsk_frame_lost_cb_;
    std::function<void()> burst_outcome_unknown_cb_;
    DescriptorModeChangeCallback descriptor_mode_change_cb_;
    BurstWindowAnchorCallback burst_window_anchor_cb_;
    ToneBurstAckCallback tone_ack_cb_;
    ToneBurstAckAcceptancePredicate tone_ack_predicate_;
    std::function<size_t()> tone_ack_span_provider_;
    fec::SoftCombineBuffer* soft_combine_buffer_ = nullptr;
    uint32_t mcdpsk_local_hash_ = 0;
    uint32_t mcdpsk_peer_hash_ = 0;
    bool carrier_ldpc_interleaver_ = false;
    bool carrier_ldpc_interleaver_set_ = false;
    RxWaveformObservedCallback rx_waveform_observed_cb_;
    RxFrameWaveformCallback rx_frame_waveform_cb_;

    template <typename Fn>
    void forEachRxDecoder(Fn&& fn) {
        for (int slot = 0; slot < 2; ++slot) {
            if (StreamingDecoder* d = streaming_decoder_.slot(slot)) fn(d);
        }
    }
    void wireDecoderCoreCallbacks(StreamingDecoder* decoder);
    void wireDecoderRoleCallbacks();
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
    bool synchronous_mode_ = false;
    std::thread rx_decode_thread_;
    std::atomic<bool> rx_decode_running_{false};
    std::condition_variable rx_decode_cv_;
    // Dual-listen: the second decoder slot's own decode thread (bound to the object, not the role).
    std::thread rx_listener_thread_;
    std::atomic<bool> rx_listener_running_{false};
    std::mutex rx_decode_mutex_;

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
    bool deliverFrame(const DecodeResult& result);
    void notifyFrameParsed(const Bytes& frame_data, protocol::v2::FrameType frame_type);
    void updateStats(std::function<void(LoopbackStats&)> updater);

    // Buffer limit
    static constexpr size_t MAX_PENDING_SAMPLES = 960000;
    std::queue<Bytes> rx_data_queue_;
    mutable std::mutex rx_mutex_;

    // Statistics
    LoopbackStats stats_;
    mutable std::mutex stats_mutex_;

    // Callbacks
    DataCallback data_callback_;
    RawDataCallback raw_data_callback_;
    BurstGroupCallback burst_group_callback_;
    bool burst_transport_rx_enabled_ = true;  // unconditional — burst is THE OFDM file path (no env gate)
    DataSyncAcceptedCallback data_sync_accepted_callback_;
    StatusCallback status_callback_;
    PingReceivedCallback ping_received_callback_;

    // Audio filters
    FilterConfig filter_config_;
    std::unique_ptr<FIRFilter> tx_filter_;
    std::unique_ptr<FIRFilter> rx_filter_;

    // Half-duplex turnaround
    std::chrono::steady_clock::time_point last_rx_complete_time_;
    uint32_t turnaround_delay_ms_ = 200;
    std::atomic<uint32_t> peer_tx_release_ms_{0};
    std::atomic<bool> own_vox_keying_{false};
    std::vector<float> voxTriggerFill();

    // Carrier sense (listen-before-talk): the shared adaptive detector, fed RX
    // audio in feedAudio(). Same component the simulator/TNC stations use.
    //
    // RATIOMETRIC, level-independent calibration (no absolute RMS constants, so
    // it works at any HF noise level / AF-gain setting):
    //   - MEDIAN floor (percentile 0.50): tracks the typical noise, robust to
    //     the bursty excursions of real HF and to a transient signal (minority
    //     of a long window).
    //   - busy threshold = floor x 2.0 (+6 dB): dimensionless; rides over noise
    //     peaks and trips on any occupant >= ~6 dB above the floor.
    //   - signal kept out of the floor by the detector's RATIOMETRIC admission
    //     gate (samples > floor x multiplier are not learned as "noise") — no
    //     absolute ceiling needed, so estimate_ceiling stays disabled (0).
    //   - bootstrap admits any startup level (ceiling 2.0 ~ full scale):
    //     assume-idle-at-startup / listen-before-talk, so the floor seeds to
    //     whatever the real noise is regardless of absolute level.
    // Validated on OTASim at multiple noise levels. Energy CCA is only consulted in OFDM mode
    // (carrierSenseActiveForTx()) — at MC-DPSK SNRs the peer is at/below the
    // noise floor and is not energy-detectable.
    ultra::audio::ChannelBusyDetector channel_busy_detector_{
        ultra::audio::ratiometricHfCarrierSenseConfig()};
    uint64_t cca_samples_since_log_ = 0;
    // Impulse blanker on everything received (INV-RX-BLANKER-001); ULTRA_RX_BLANKER=0 turns it
    // off (A/B). Audio thread only.
    dsp::ImpulseBlanker rx_blanker_;
    bool rx_blanker_enabled_ = true;
    std::vector<float> rx_blank_buf_;
    uint64_t rx_blank_samples_since_log_ = 0;
    uint64_t rx_blanked_at_last_log_ = 0;

    // Estimated CFO from peer (detected during connection, persists for connected mode)
    float peer_cfo_hz_ = 0.0f;
    // Whether peer_cfo_hz_ holds a measurement (a decoded frame's CFO). Not |cfo| > epsilon: a
    // peer at 0 Hz is measured too (BUG-PEER-CFO-ZERO-SENTINEL).
    bool peer_cfo_known_ = false;
    // M-FSK handshake frames (handshake_mfsk.hpp). The first CONNECT of an attempt goes
    // out as DBPSK (the connect pick's readings are calibrated on it, and a strong link needs
    // nothing else); every retry goes out as M-FSK: a CONNECT that drew no CONNECT_ACK says the link
    // is weak, where M-FSK reaches ~6 dB further in the same airtime. A CONNECT_ACK / CONNECT_NAK
    // answers in the modulation of the CONNECT it answers. Counted per PING cycle.
    std::atomic<int> handshake_connect_tx_count_{0};
    std::atomic<bool> peer_handshake_mfsk_{false};
    // The peer's last handshake frame was the FAST frame: the reply mirrors it.
    std::atomic<bool> peer_handshake_fast_{false};
    // The operator in-band SNR (selectOperatorSNRDisplay) when the last chirp probe (PING / PONG) was
    // heard: the margin an initiator's first CONNECT may spend on the FAST frame.
    std::atomic<float> last_probe_snr_db_{0.0f};
    std::atomic<bool> last_probe_snr_valid_{false};
    bool fastHandshakeForFirstConnect() const;

    // Helper methods
    void rebuildFilters();

    // Post-process TX samples (lead-in, filter, scale, stats). lead_in_ms/tail_ms < 0 → use the
    // configurable defaults (ULTRA_TX_LEADIN_MS / ULTRA_TX_TAIL_MS, default 150/50). The ACK path
    // passes a shorter lead-in (ACKs are tiny + low PA-thermal) — see transmitToneBurstAck.
    // lead_in_fill (optional): settling fill written over the END of the lead-in (key-up
    // airtime unchanged); see StreamingEncoder::settlingLeadInFill.
    void applyPeakControl(std::vector<float>& samples) const;
    // The wideband coherent OFDM clip at the headroom of rung (mod, rate).
    void applyOfdmPeakControl(std::vector<float>& samples, Modulation mod, CodeRate rate) const;
    void applyControlPeakControl(std::vector<float>& samples) const;
    // INV-MCDPSK-CHIRP-PEAK-001: the final MC-DPSK burst's leading dual chirp (chirp_span samples
    // after the lead-in) at the peak of the rest of the burst, then the burst back at the transmit
    // peak. Runs after the TX filter and the clip, on the waveform the transmitter sees.
    void liftMcDpskChirpToBurstPeak(std::vector<float>& burst, size_t chirp_span,
                                    size_t lead_in_samples) const;
    // lead_in_samples_out: where the signal starts in the returned burst (the chirp lift's origin).
    std::vector<float> postProcessTx(const std::vector<float>& samples,
                                     int lead_in_ms = -1, int tail_ms = -1,
                                     const std::vector<float>* lead_in_fill = nullptr,
                                     size_t* lead_in_samples_out = nullptr);
};

} // namespace gui
} // namespace ultra
