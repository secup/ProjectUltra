// ModemEngine - Main implementation
// Constructor, destructor, configuration, and TX functions

#include <chrono>
#include "modem_engine.hpp"
#include "handshake_mfsk.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "protocol/waveform_selection.hpp"
#include "ofdm/pilot_pattern.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/logging.hpp"
#include <cstring>
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <utility>

namespace ultra {
namespace gui {

ModemEngine::ModemEngine()
    : ModemEngine(mc_dpsk_presets::robust_mid()) {
}

ModemEngine::ModemEngine(const MultiCarrierDPSKConfig& mc_dpsk_config) {
    config_ = presets::balanced();

    // CRITICAL: Disable pilots for DQPSK mode - uses all 30 carriers for data
    // This doubles throughput (30 data carriers vs 15 with pilots)
    // DQPSK is differential and doesn't need pilots for channel estimation
    config_.use_pilots = false;

    decoder_ = fec::CodecFactory::create(fec::CodecType::LDPC, CodeRate::R1_4);
    // NOTE: TX uses streaming_encoder_, RX uses streaming_decoder_

    // DPSK config (used by StreamingDecoder, kept here for API compatibility)
    dpsk_config_ = dpsk_presets::medium();

    // Chirp sync for robust presence detection on fading channels
    // Dual chirp (up + down) enables CFO estimation via radar technique
    sync::ChirpConfig chirp_cfg;
    chirp_cfg.sample_rate = config_.sample_rate;
    chirp_cfg.f_start = 300.0f;     // Start frequency (Hz)
    chirp_cfg.f_end = 2700.0f;      // End frequency (Hz)
    chirp_cfg.duration_ms = 500.0f; // 500ms per chirp (up + down = 1.0s chirps + gaps)
    chirp_cfg.gap_ms = 100.0f;      // Gap between up and down chirps
    chirp_cfg.use_dual_chirp = true; // Enable dual chirp for CFO estimation
    chirp_cfg.tx_cfo_hz = config_.tx_cfo_hz;  // Pass TX CFO for simulation
    chirp_sync_ = std::make_unique<sync::ChirpSync>(chirp_cfg);

    // Multi-Carrier DPSK (for fading channels - frequency diversity)
    // Default cold-call PHY is Robust-Mid: 8 carriers, 46.875 baud, DBPSK.
    // Test presets can override samples_per_symbol and DBPSK at construction.
    // 8 carriers is more robust than 13 at low SNR with CFO (tested: 100% vs 40% at moderate fading)
    // IMPORTANT: Sync chirp config with modem's chirp_sync_ so TX and RX use same chirp
    mc_dpsk_config_ = mc_dpsk_config;
    mc_dpsk_config_.chirp_f_start = chirp_cfg.f_start;
    mc_dpsk_config_.chirp_f_end = chirp_cfg.f_end;
    mc_dpsk_config_.chirp_duration_ms = chirp_cfg.duration_ms;
    mc_dpsk_config_.use_dual_chirp = chirp_cfg.use_dual_chirp;
    // Note: Actual MC-DPSK modulation is done by IWaveform via StreamingDecoder

    // Initialize StreamingEncoder (unified TX path)
    streaming_encoder_ = std::make_unique<StreamingEncoder>();
    streaming_encoder_->setOFDMConfig(config_);
    streaming_encoder_->setMCDPSKConfig(mc_dpsk_config_);
    streaming_encoder_->setDataMode(mcDpskModulationForConfig(mc_dpsk_config_), CodeRate::R1_4);

    // Initialize audio filters
    rebuildFilters();

    // ========================================================================
    // Initialize StreamingDecoder (primary RX path)
    // ========================================================================
    streaming_decoder_.setSlot(0, std::make_unique<StreamingDecoder>());
    // Production engine = real-time audio: enable the search load-shed
    // (BUG-DECODE-BACKLOG). Batch decoders (tests/tools) construct
    // StreamingDecoder directly and never shed.
    streaming_decoder_->setRealTimeAudio(true);

    // The callbacks every decoder slot gets (modem_dual_listen.cpp): the frame, burst-group,
    // data-sync and PING paths into the engine.
    dual_listen_enabled_ = protocol::connection_policy::waveformFollowDualListen();
    wireDecoderCoreCallbacks(streaming_decoder_.slot(0));
    wireDecoderRoleCallbacks();

    // Sync StreamingDecoder with initial waveform mode
    // When disconnected, use MC_DPSK for PING detection (chirp-based sync)
    // When connected, use the negotiated waveform
    protocol::WaveformMode decoder_mode = connected_ ? waveform_mode_.load() : protocol::WaveformMode::MC_DPSK;
    if (connected_ || decoder_mode != protocol::WaveformMode::MC_DPSK) {
        streaming_decoder_->setMode(decoder_mode, connected_);
    } else {
        // StreamingDecoder ctor already initializes MC_DPSK disconnected defaults.
    }

    // Sync MC-DPSK carrier count with ModemEngine's config
    if (mc_dpsk_config_.num_carriers != 8 ||
        mc_dpsk_config_.samples_per_symbol != 512 ||
        mc_dpsk_config_.bits_per_symbol != 2) {
        streaming_decoder_->setMCDPSKConfig(mc_dpsk_config_);
        streaming_decoder_->setDataMode(mcDpskModulationForConfig(mc_dpsk_config_), CodeRate::R1_4);
    } else {
    }

    // Defer RX decode thread startup until audio is actually fed.
    // This reduces startup-time failure surface on low-end systems.
}

ModemEngine::~ModemEngine() {
    stopRxListenerThread();
    stopRxDecodeThread();
}

void ModemEngine::setLogPrefix(const std::string& prefix) {
    log_prefix_ = prefix;
    if (StreamingDecoder* d = streaming_decoder_.slot(0)) d->setLogPrefix(prefix);
    if (StreamingDecoder* d = streaming_decoder_.slot(1)) d->setLogPrefix(prefix + "/listen");
}

void ModemEngine::setLocalCallsign(const std::string& call) {
    // The RX address filter in deliverFrame() must match against the operator's LIVE
    // callsign, which can change after construction (e.g. a VARA host issuing MYCALL).
    // log_prefix_ is only a logging label seeded from the config callsign; relying on it
    // silently dropped inbound frames once the live callsign diverged from the label
    // (a TNC config callsign of ALPHA vs a Winlink MYCALL of VA2MVR — BUG-CALLSIGN-FILTER).
    filter_callsign_ = call;
}

void ModemEngine::setSoftCombineBuffer(fec::SoftCombineBuffer* buffer) {
    soft_combine_buffer_ = buffer;
    forEachRxDecoder([&](StreamingDecoder* d) { d->setSoftCombineBuffer(buffer); });
}

// ============================================================================
// CONFIGURATION
// ============================================================================

void ModemEngine::setConfig(const ModemConfig& config) {
    LOG_MODEM(INFO, "setConfig called: new code_rate=%d, modulation=%d",
              static_cast<int>(config.code_rate), static_cast<int>(config.modulation));
    config_ = config;
    // A config set from outside is the wideband geometry; OFDM_NARROW keeps its preset.
    narrow_geometry_ = false;
    applyOfdmGeometryFor(waveform_mode_);

    // BUG FIX: Don't change decoder rate here - it should stay at R1_4 for disconnected mode
    // The decoder rate should only change when setConnected(true) is called
    LOG_MODEM(INFO, "setConfig: decoder_rate=%d (decoder unchanged for disconnected)",
              static_cast<int>(decoder_->getRate()));

    // Propagate OFDM config to StreamingEncoder
    if (streaming_encoder_) {
        streaming_encoder_->setOFDMConfig(config_);
    }

    // Propagate OFDM config to StreamingDecoder for OFDM modes
    // This allows custom FFT/carrier settings (like NVIS mode with 1024 FFT)
    if (streaming_decoder_ && protocol::isOFDMMode(waveform_mode_)) {
        streaming_decoder_->setOFDMConfig(config_);
        LOG_MODEM(INFO, "setConfig: StreamingDecoder OFDM config updated (FFT=%d, carriers=%d)",
                  config_.fft_size, config_.num_carriers);
    }

    // Recreate chirp sync with new CFO setting (for simulation)
    sync::ChirpConfig chirp_cfg;
    chirp_cfg.sample_rate = config_.sample_rate;
    chirp_cfg.f_start = 300.0f;
    chirp_cfg.f_end = 2700.0f;
    chirp_cfg.duration_ms = 500.0f;  // 500ms per chirp (up + down = 1.0s chirps + gaps)
    chirp_cfg.gap_ms = 100.0f;       // Gap between up and down chirps
    chirp_cfg.use_dual_chirp = true; // Enable dual chirp for CFO estimation
    chirp_cfg.tx_cfo_hz = config_.tx_cfo_hz;
    chirp_sync_ = std::make_unique<sync::ChirpSync>(chirp_cfg);

    // Rebuild filters with new sample rate
    rebuildFilters();

    reset();
}

void ModemEngine::setFilterConfig(const FilterConfig& config) {
    filter_config_ = config;
    rebuildFilters();
}

void ModemEngine::setFilterEnabled(bool enabled) {
    filter_config_.enabled = enabled;
}

void ModemEngine::setPaprReductionEnabled(bool enabled) {
    if (streaming_encoder_) {
        streaming_encoder_->setPaprReductionEnabled(enabled);
    }
}

bool ModemEngine::isPaprReductionEnabled() const {
    return streaming_encoder_ && streaming_encoder_->getPaprReductionEnabled();
}

void ModemEngine::setMCDPSKConfig(const MultiCarrierDPSKConfig& config) {
    mc_dpsk_config_ = config;
    if (streaming_decoder_) {
        streaming_decoder_->setMCDPSKConfig(mc_dpsk_config_);
    }
    if (streaming_encoder_) {
        streaming_encoder_->setMCDPSKConfig(mc_dpsk_config_);
    }
    LOG_MODEM(INFO, "ModemEngine: MC-DPSK config carriers=%d sps=%d bits/sym=%d raw=%.1f bps",
              mc_dpsk_config_.num_carriers, mc_dpsk_config_.samples_per_symbol,
              mc_dpsk_config_.bits_per_symbol, mc_dpsk_config_.getRawBitRate());
}

void ModemEngine::rebuildFilters() {
    // Create bandpass filters for TX and RX
    // Use separate instances so they maintain independent state
    float sample_rate = static_cast<float>(config_.sample_rate);
    float low = filter_config_.lowFreq();
    float high = filter_config_.highFreq();
    int taps = filter_config_.taps;

    // Ensure valid frequency range
    low = std::max(50.0f, low);
    high = std::min(sample_rate / 2.0f - 50.0f, high);

    if (low < high) {
        auto filter = FIRFilter::bandpass(taps, low, high, sample_rate);
        tx_filter_ = std::make_unique<FIRFilter>(filter);
        rx_filter_ = std::make_unique<FIRFilter>(filter);
        LOG_MODEM(INFO, "Audio filters configured: %.0f-%.0f Hz, %d taps",
                  low, high, taps);
    } else {
        LOG_MODEM(WARN, "Invalid filter range: %.0f-%.0f Hz, filters disabled",
                  low, high);
        tx_filter_.reset();
        rx_filter_.reset();
    }
}

// ============================================================================
// TX: TRANSMIT
// ============================================================================

std::vector<float> ModemEngine::transmit(const std::string& text) {
    Bytes data(text.begin(), text.end());
    return transmit(data);
}

std::vector<float> ModemEngine::transmit(const Bytes& data) {
    if (data.empty()) {
        return {};
    }

    LOG_MODEM(INFO, "[%s] TX: Input %zu bytes, first 4: %02x %02x %02x %02x",
              log_prefix_.c_str(),
              data.size(),
              data.size() > 0 ? data[0] : 0,
              data.size() > 1 ? data[1] : 0,
              data.size() > 2 ? data[2] : 0,
              data.size() > 3 ? data[3] : 0);

    // ========================================================================
    // 1. Determine waveform mode (4-way decision)
    // ========================================================================
    protocol::WaveformMode tx_waveform_mode;
    if (use_connected_waveform_once_) {
        tx_waveform_mode = disconnect_waveform_;
        LOG_MODEM(INFO, "[%s] TX: use_connected_waveform_once_ -> disconnect_waveform_=%d",
                  log_prefix_.c_str(), static_cast<int>(tx_waveform_mode));
    } else if (!connected_) {
        tx_waveform_mode = connect_waveform_;
        LOG_MODEM(INFO, "[%s] TX: NOT connected -> connect_waveform_=%d",
                  log_prefix_.c_str(), static_cast<int>(tx_waveform_mode));
    } else if (!handshake_complete_) {
        tx_waveform_mode = last_rx_waveform_;
        LOG_MODEM(INFO, "[%s] TX: Handshake mode -> last_rx_waveform_=%d",
                  log_prefix_.c_str(), static_cast<int>(tx_waveform_mode));
    } else {
        tx_waveform_mode = waveform_mode_;
        LOG_MODEM(INFO, "[%s] TX: Connected+handshake -> waveform_mode_=%d",
                  log_prefix_.c_str(), static_cast<int>(tx_waveform_mode));
    }
    const bool robust_once = robust_waveform_once_ && connected_ && handshake_complete_ &&
                             !use_connected_waveform_once_;
    robust_waveform_once_ = false;
    if (robust_once) {
        tx_waveform_mode = protocol::WaveformMode::MC_DPSK;
        LOG_MODEM(INFO, "[%s] TX: robust once -> MC-DPSK (the listener's geometry)",
                  log_prefix_.c_str());
    }
    bool is_ofdm = protocol::isOFDMMode(tx_waveform_mode);

    // ========================================================================
    // 2. Determine modulation and code rate
    // ========================================================================
    Modulation tx_modulation = protocol::isOFDMMode(tx_waveform_mode)
        ? Modulation::DQPSK
        : mcDpskModulationForConfig(mc_dpsk_config_);
    CodeRate tx_code_rate = CodeRate::R1_4;

    if ((connected_ && handshake_complete_) || use_connected_waveform_once_) {
        tx_modulation = data_modulation_;
        tx_code_rate = data_code_rate_;
        LOG_MODEM(INFO, "[%s] TX: Using %s %s (%s)",
                  log_prefix_.c_str(),
                  modulationToString(tx_modulation),
                  codeRateToString(tx_code_rate),
                  connected_ ? "negotiated" : "disconnect ACK");
    }

    if (robust_once) {
        // The geometry and constellation a dual-listen MC-DPSK listener runs (configureListener).
        const auto rung = protocol::connection_policy::ladderRungForId(
            protocol::LadderRungId::ROBUST_MID);
        MultiCarrierDPSKConfig mc = mc_dpsk_config_;
        mc.num_carriers = 8;
        mc.samples_per_symbol = 1024;
        // The constellation the protocol named (the peer's MC-DPSK decoder: its listener's
        // ROBUST_MID, or its primary's rung right after an unconfirmed up-crossing).
        const Modulation mod = isMcDpskModulation(robust_waveform_modulation_)
                                   ? robust_waveform_modulation_
                                   : rung.modulation;
        mc.bits_per_symbol = (mod == Modulation::DBPSK || isMfskModulation(mod))
                                 ? 1
                                 : mod == Modulation::D8PSK ? 3 : 2;
        streaming_encoder_->setMCDPSKConfig(mc);
        tx_modulation = mod;
        tx_code_rate = rung.code_rate;
    }

    // Save one-shot flag before clearing (needed for light preamble decision below)
    bool is_disconnect_ack = use_connected_waveform_once_;
    if (use_connected_waveform_once_) {
        use_connected_waveform_once_ = false;
    }

    // ========================================================================
    // 3. Configure StreamingEncoder and encode
    // ========================================================================
    streaming_encoder_->setMode(tx_waveform_mode);
    streaming_encoder_->setDataMode(tx_modulation, tx_code_rate);

    const auto header = protocol::v2::parseHeader(data);
    const bool is_data_frame = header.valid && protocol::v2::isDataFrame(header.type);
    const bool is_disconnect_teardown_ack = header.valid &&
        header.type == protocol::v2::FrameType::ACK &&
        header.seq == protocol::v2::DISCONNECT_SEQ;
    // TURNOVER/TURN_REQUEST carry a full anchor like the other link-state tokens unless the
    // protocol marks the peer warm (light_control_once_, below): a full-anchored 20-byte turn
    // frame is 1.41 s on the air, a light one 0.21 s.
    const bool is_turn_negotiation = header.valid &&
        (header.type == protocol::v2::FrameType::TURNOVER ||
         header.type == protocol::v2::FrameType::TURN_REQUEST);

    const bool is_turn_control = header.valid &&
        (header.type == protocol::v2::FrameType::TURNOVER ||
         header.type == protocol::v2::FrameType::TURN_REQUEST ||
         header.type == protocol::v2::FrameType::FILE_CANCEL ||
         // §14.27: the GROUP_ACK is the one-way burst transport's whole-burst
         // coordination token. It crosses a half-duplex turnaround AFTER an ~11 s
         // data burst, so the initiator is NOT warm — a light preamble's short
         // 100 ms chirp only correlates ~0.88 and is rejected by the 0.90 data-sync
         // gate. Carry a full chirp+LTS anchor (corr ~0.93+, reliably accepted),
         // exactly like the other link-state transition tokens above.
         header.type == protocol::v2::FrameType::GROUP_ACK ||
         // DISCONNECT is the session-ending link-state transition — the most
         // important one to land. After a one-way burst transfer the receiver is
         // NOT warm, and a light-preamble DISCONNECT's short chirp is missed by
         // the receiver's coarse post-transfer chirp search, stranding it
         // connected forever (responder never tears down / exits). Send it with a
         // full chirp+LTS anchor so it is robustly acquired, like the GROUP_ACK.
         header.type == protocol::v2::FrameType::DISCONNECT ||
         // The sentinel ACK is the other half of the same close transaction.
         // The initiator has entered control-only cold acquisition after a full
         // DISCONNECT turn, so treating seq=0xFFFF like an ordinary warm/light
         // DATA ACK makes teardown depend on a fading-sensitive fallback. Give
         // both directions the same full-anchor acquisition contract.
         is_disconnect_teardown_ack ||
         // GROUP_NACK is the fast-resend coordination token (§14.30); like the
         // GROUP_ACK it crosses the turnaround to a non-warm sender, so full anchor.
         header.type == protocol::v2::FrameType::GROUP_NACK);
    const bool is_mode_change = header.valid &&
        header.type == protocol::v2::FrameType::MODE_CHANGE;
    if (is_ofdm && connected_ && handshake_complete_ && is_data_frame && streaming_decoder_) {
        streaming_decoder_->clearFullOFDMAnchorExpectation();
    }

    // A DATA frame emitted through transmit() is a separate half-duplex turn,
    // not an in-burst continuation. The peer may have just sent ACK/SACK
    // control and correctly armed a full-anchor expectation, so DATA repairs
    // must re-anchor with the full chirp. Short re-anchors are retained for
    // physically contiguous frames inside transmitBurst().
    //
    // Connected OFDM ACK/NACK control frames stay light for turnaround
    // efficiency. FILE_CANCEL, the turn tokens (TURNOVER/TURN_REQUEST), the
    // burst-coordination tokens (GROUP_ACK/NACK, DISCONNECT) and MODE_CHANGE carry a
    // full anchor: the coordination tokens cross to a peer that is genuinely cold, and
    // MODE_CHANGE changes the physical geometry the peer would need the anchor to
    // re-acquire.
    // A turn token to a warm peer (the protocol says so: a TURNOVER answering the request it just
    // decoded, a first-try TURN_REQUEST) rides the light preamble on wideband OFDM, 0.21 s instead
    // of 1.41 s. Narrowband keeps its chirp on every burst (no structure acquisition there).
    const bool light_turn_token = light_control_once_ && is_turn_negotiation &&
                                  tx_waveform_mode == protocol::WaveformMode::OFDM_CHIRP;
    light_control_once_ = false;
    bool use_light = ((connected_ && handshake_complete_) || is_disconnect_ack) &&
                     is_ofdm &&
                     !is_data_frame &&
                     (!is_turn_control || light_turn_token) &&
                     !is_mode_change;

    if (is_turn_negotiation) {
        LOG_MODEM(INFO, "[%s] TURN-TOKEN %s preamble=%s", log_prefix_.c_str(),
                  protocol::v2::frameTypeToString(header.type),
                  use_light ? "LIGHT" : "FULL");
    }
    if (!is_ofdm && header.valid && data.size() > protocol::v2::ControlFrame::SIZE &&
        (header.type == protocol::v2::FrameType::CONNECT ||
         header.type == protocol::v2::FrameType::CONNECT_ACK ||
         header.type == protocol::v2::FrameType::CONNECT_NAK)) {
        const int connect_tx_index = header.type == protocol::v2::FrameType::CONNECT
            ? handshake_connect_tx_count_.fetch_add(1, std::memory_order_relaxed)
            : -1;
        const bool mfsk = header.type == protocol::v2::FrameType::CONNECT
            ? connect_tx_index >= 1
            : peer_handshake_mfsk_.load(std::memory_order_relaxed);
        // FAST frame: an initiator's first CONNECT on a link with margin; a reply mirrors the peer.
        const bool fast = !mfsk &&
            (header.type == protocol::v2::FrameType::CONNECT
                 ? connect_tx_index == 0 && fastHandshakeForFirstConnect()
                 : peer_handshake_fast_.load(std::memory_order_relaxed));
        streaming_encoder_->setHandshakeMfskOnce(mfsk);
        streaming_encoder_->setHandshakeFastOnce(fast);
        if (mfsk) {
            LOG_MODEM(INFO, "[%s] TX %s as the M-FSK handshake frame (%s)", log_prefix_.c_str(),
                      protocol::v2::frameTypeToString(header.type),
                      header.type == protocol::v2::FrameType::CONNECT ? "a retry"
                                                                       : "answering an M-FSK CONNECT");
        }
    }
    auto samples = use_light ? streaming_encoder_->encodeFrameLight(data)
                             : streaming_encoder_->encodeFrame(data);
    const size_t mcdpsk_chirp_span = streaming_encoder_->takeMcDpskChirpSpan();

    if (samples.empty()) {
        LOG_MODEM(ERROR, "[%s] TX: StreamingEncoder returned empty samples", log_prefix_.c_str());
        return {};
    }

    LOG_MODEM(INFO, "[%s] TX: %zu bytes -> %zu samples (%s, %s, %s preamble)",
              log_prefix_.c_str(), data.size(), samples.size(),
              protocol::waveformModeToString(tx_waveform_mode),
              modulationToString(tx_modulation),
              use_light ? "light" : "full");
    char fields[256];
    std::snprintf(fields, sizeof(fields),
                  "{\"bytes\":%zu,\"samples\":%zu,\"waveform\":\"%s\","
                  "\"mod\":\"%s\",\"rate\":\"%s\"}",
                  data.size(), samples.size(),
                  protocol::waveformModeToString(tx_waveform_mode),
                  modulationToString(tx_modulation),
                  codeRateToString(tx_code_rate));
    ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
        "phy", "frame.tx", fields);

    if (std::getenv("ULTRA_TXLAT_DIAG")) {
        // Logs the SAMPLE COUNT so burst airtime is measured (n/48000) rather than modelled
        // from data_ms — the modelling error is what inflated the old turnaround figure.
        const auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        LOG_MODEM(WARN, "TXLAT audio_ready us=%lld n=%zu",
                  static_cast<long long>(now_us), samples.size());
    }
    // Our radio keys by VOX: it loses the first tens of ms of a transmission while the VOX keys,
    // which wrecks the sync of a short (light-preamble) frame. Fill the lead-in after the silent
    // relay floor with settling symbols - the VOX keys on them and the frame starts intact.
    const std::vector<float> vox_fill = is_ofdm ? voxTriggerFill() : std::vector<float>{};
    size_t lead_in_samples = 0;
    auto processed = postProcessTx(samples, -1, -1, vox_fill.empty() ? nullptr : &vox_fill,
                                   &lead_in_samples);
    // A 16-FSK frame (the M-FSK handshake frame, or a session frame at the 16-FSK rung) is constant-
    // envelope: the clip has no crest to trade, and its band limit rings at the frame's transitions
    // (measured: crest 2.28 -> 2.28 dB, peak 0.80 -> 0.97, so peak control would make the hardware
    // TX path scale the payload ~1.7 dB down for nothing).
    const bool constant_envelope = streaming_encoder_->lastFrameWasHandshakeMfsk() ||
                                   isMfskModulation(tx_modulation);
    if (!is_ofdm && !constant_envelope) applyControlPeakControl(processed);
    // BUG-OFDM-SINGLE-FRAME-LINEAR-TX: a wideband OFDM frame sent alone (a one-frame data round, a
    // TURN_REQUEST / TURNOVER / MODE_CHANGE / DISCONNECT) left linear while every burst was clipped:
    // on a peak-limited transmitter it rode ~6 dB (crest 8.3 -> 2.6 dB at QPSK R1/4) below the
    // bursts. TNC AWGN 6 dB: the peer read singletons at LTS signal ~350 against 730-820 for the
    // bursts and lost 9 of 11. It gets the clip of the rung it is encoded at (the control profile's
    // for a control frame), the same per-rung headroom as a burst.
    if (tx_waveform_mode == protocol::WaveformMode::OFDM_CHIRP ||
        (tx_waveform_mode == protocol::WaveformMode::OFDM_NARROW &&
         peak_control::narrowbandEnabled())) {
        applyOfdmPeakControl(processed, streaming_encoder_->lastFrameModulation(),
                             streaming_encoder_->lastFrameCodeRate());
    }
    liftMcDpskChirpToBurstPeak(processed, mcdpsk_chirp_span, lead_in_samples);
    if (is_ofdm && streaming_decoder_) {
        const size_t turn_samples =
            static_cast<size_t>(48000ULL * static_cast<uint64_t>(turnaround_delay_ms_) / 1000ULL);
        streaming_decoder_->seedExpectedFrameArrivalAfterSamples(processed.size() + turn_samples);
    }
    return processed;
}

// Peak control for MC-DPSK frames sent through transmit(): CONNECT, CONNECT_ACK, control frames and
// single frames. Their headroom is NOT the data bursts' h=0: the CONNECT is also the frame the
// connect-time pick measures its SNR on, and clip distortion biases that measurement. Measured
// (peak_control_measure --mcdpsk-snr, connect geometry, AWGN, 10 seeds): the data-aided SNR the pick
// reads stays within 0.2 dB of truth through 18 dB only at h >= 6 (h=4 reads 2.5 dB low at 14 dB, the
// Moderate OFDM floor; h=0 saturates at ~4 dB); h=6 buys +2.7 dB of power for a 0.1 dB higher decode
// floor (50 % point -3.2 vs -3.3 dB), net +2.6 dB for the handshake. So h = the largest clip whose
// reading stays unbiased through the highest connect decision threshold.
void ModemEngine::applyControlPeakControl(std::vector<float>& samples) const {
    using peak_control::kMcDpskControlHeadroomDb;
    if (!peak_control::enabled()) return;
    const auto& mc = mc_dpsk_config_;
    if (mc.num_carriers != 8 || mc.samples_per_symbol != 1024 || mc.freq_low != 500.0f ||
        mc.freq_high != 2500.0f) {
        return;
    }
    const auto r = peak_control::apply(samples, kMcDpskControlHeadroomDb, mc.sample_rate, 250.0f,
                                       2750.0f);
    if (r.applied) {
        LOG_MODEM(INFO, "[%s] Peak control MC-DPSK control frame: h=%.0f dB crest %.2f -> %.2f dB",
                  log_prefix_.c_str(), kMcDpskControlHeadroomDb, r.pre_crest_db, r.post_crest_db);
    }
}

// ============================================================================
// PING/PONG PROBE (minimal presence check)
// ============================================================================

std::vector<float> ModemEngine::transmitBurst(
    const std::vector<Bytes>& frame_data_list,
    uint16_t group_seq,
    BurstAnchorOptions anchor_options) {
    if (frame_data_list.empty()) return {};
    // §14.27: stamp the group sequence into the burst descriptor so the RX can
    // whole-burst-ACK the right group. 0 for legacy/single-shot callers.
    streaming_encoder_->setBurstGroupSeq(group_seq);

    // Burst mode is for connected OFDM and MC-DPSK DATA windows.
    streaming_encoder_->setMode(waveform_mode_);
    streaming_encoder_->setDataMode(data_modulation_, data_code_rate_);

    // The unified-sequence transport sizes each burst to the
    // half-duplex airtime BUDGET, which is often SMALLER than the configured burst
    // group size (e.g. 4 frames vs a group of 6). encodeBurstLight forms groups as
    // floor(frames / group_size), so a sub-group-size burst yields ZERO groups → it
    // emits NO BURST_HEADER → the RX never group-decodes (falls to the per-frame path,
    // where my group-boundary ack can't run). Each transmitBurst() IS exactly one
    // logical burst, so declare the group size = this burst's frame count: encodeBurst
    // then forms one self-describing group and stamps a BURST_HEADER(group=N). The RX
    // adapts its own group size from that descriptor.
    if (protocol::isOFDMMode(waveform_mode_) && !frame_data_list.empty()) {
        streaming_encoder_->setBurstGroupSize(
            static_cast<int>(frame_data_list.size()));
    }

    if (protocol::isOFDMMode(waveform_mode_) && connected_ && handshake_complete_ && streaming_decoder_) {
        const bool has_data_frame = std::any_of(
            frame_data_list.begin(), frame_data_list.end(),
            [](const Bytes& frame) {
                const auto header = protocol::v2::parseHeader(frame);
                return header.valid && protocol::v2::isDataFrame(header.type);
            });
        if (has_data_frame) {
            streaming_decoder_->clearFullOFDMAnchorExpectation();
        }
    }

    // Self-describing burst (design §14.17/§14.19): the BURST_HEADER descriptor is
    // emitted INSIDE encodeBurstLight — a full-anchor 1-CW control frame at the head
    // of the interleaved group — so the receiver configures its group decode from
    // the SENDER's declared params (fixing the cross-station 0/8). Proven on the
    // faithful harness incl. a deliberately mis-configured decoder
    // (measure_ack_fer --burst-descriptor 1: AWGN40 40/40, Good@20 recovers to
    // baseline) once the descriptor-consume profile-restore (§14.23) was added.
    // Every burst carries its descriptor.
    if (protocol::isOFDMMode(waveform_mode_)) {
        streaming_encoder_->setBurstDescriptorEnabled(true);
        streaming_encoder_->setBurstDescriptorIdentity(protocol::v2::kBurstDescriptorIdentity,
                                                       protocol::v2::kBurstDescriptorIdentity);
    } else {
        streaming_encoder_->setBurstDescriptorEnabled(false);
    }

    // Every transmitted codeword is short LDPC (Z=27, n=648). On OFDM the burst's
    // fixed CW count comes from the serialized DATA headers so the BURST_HEADER
    // descriptor announces the same geometry the frames carry.
    if (protocol::isOFDMMode(waveform_mode_)) {
        int declared_cw = 0;
        for (const auto& frame : frame_data_list) {
            const auto header = protocol::v2::parseHeader(frame);
            if (!header.valid || header.is_control ||
                header.total_cw < protocol::v2::kMinFixedFrameCodewords ||
                header.total_cw > protocol::v2::kMaxFixedFrameCodewords) {
                continue;
            }
            if (declared_cw != 0 && declared_cw != header.total_cw) {
                LOG_MODEM(ERROR,
                          "[%s] TX Burst: mixed fixed-CW headers in OFDM group "
                          "(%d then %u) — refusing an ambiguous descriptor",
                          log_prefix_.c_str(), declared_cw,
                          static_cast<unsigned>(header.total_cw));
                return {};
            }
            declared_cw = header.total_cw;
        }
        if (declared_cw != 0) {
            streaming_encoder_->setFixedFrameCodewords(declared_cw);
        }
    }

    // Wrap the encoder TX path so any uncaught exception (e.g. an interleaver
    // size mismatch) is surfaced as an ERROR log rather than propagating through
    // the audio thread and silently killing the process.
    std::vector<float> samples;
    size_t mcdpsk_chirp_span = 0;
    try {
        samples = streaming_encoder_->encodeBurstLight(frame_data_list,
                                                        anchor_options);
        mcdpsk_chirp_span = streaming_encoder_->takeMcDpskChirpSpan();
    } catch (const std::exception& e) {
        LOG_MODEM(ERROR, "[%s] TX Burst: encodeBurstLight THREW '%s' (frames=%zu, cw=%d, mod=%s, rate=%s) — TX aborted, no samples",
                  log_prefix_.c_str(), e.what(), frame_data_list.size(),
                  streaming_encoder_->getFixedFrameCodewords(),
                  modulationToString(data_modulation_),
                  codeRateToString(data_code_rate_));
        return {};
    } catch (...) {
        LOG_MODEM(ERROR, "[%s] TX Burst: encodeBurstLight threw UNKNOWN exception — TX aborted",
                  log_prefix_.c_str());
        return {};
    }

    if (samples.empty()) {
        LOG_MODEM(ERROR, "[%s] TX Burst: encodeBurstLight returned empty", log_prefix_.c_str());
        return {};
    }

    LOG_MODEM(INFO, "[%s] TX Burst: %zu frames -> %zu samples (%s, %s)",
              log_prefix_.c_str(), frame_data_list.size(), samples.size(),
              protocol::waveformModeToString(waveform_mode_),
              modulationToString(data_modulation_));

    if (std::getenv("ULTRA_TXLAT_DIAG")) {
        // Logs the SAMPLE COUNT so burst airtime is measured (n/48000) rather than modelled
        // from data_ms — the modelling error is what inflated the old turnaround figure.
        const auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        LOG_MODEM(WARN, "TXLAT audio_ready us=%lld n=%zu",
                  static_cast<long long>(now_us), samples.size());
    }
    // Chirp-less burst start: fill the key-up lead-in (after the silent T/R-relay floor) with
    // settling symbols so a real radio's ALC / the peer's AGC settle before the first LTS.
    std::vector<float> settling_fill;
    if (streaming_encoder_->lastBurstStartsChirpless() ||
        (own_vox_keying_.load(std::memory_order_relaxed) && protocol::isOFDMMode(waveform_mode_))) {
        const size_t lead = static_cast<size_t>(protocol::connection_policy::txGuardSamplesForMs(
            protocol::connection_policy::configuredTxLeadInMs()));
        const size_t floor = static_cast<size_t>(protocol::connection_policy::txGuardSamplesForMs(
            protocol::connection_policy::kTxRelaySilentFloorMs));
        if (lead > floor) {
            settling_fill = streaming_encoder_->settlingLeadInFill(lead - floor);
        }
    }
    size_t lead_in_samples = 0;
    auto processed = postProcessTx(samples, -1, -1,
                                   settling_fill.empty() ? nullptr : &settling_fill,
                                   &lead_in_samples);
    applyPeakControl(processed);
    liftMcDpskChirpToBurstPeak(processed, mcdpsk_chirp_span, lead_in_samples);
    if (protocol::isOFDMMode(waveform_mode_) && streaming_decoder_) {
        const size_t turn_samples =
            static_cast<size_t>(48000ULL * static_cast<uint64_t>(turnaround_delay_ms_) / 1000ULL);
        streaming_decoder_->seedExpectedFrameArrivalAfterSamples(processed.size() + turn_samples);

        // §14.27: in the one-way burst transport, after we send a group the reply
        // is a FULL chirp+LTS anchor GROUP_ACK that arrives after a long, variable
        // group decode — NOT a quick warm-sync light reply at a predictable offset.
        // The warm-sync narrow reply-prediction window (sized/placed for a light
        // LTS) mis-times it and the batched fallback chirp search runs after the
        // chirp has passed (strong rms, ~0.16 corr → rejected → group resent on
        // timeout). Arm full-anchor wide acquisition so the sender catches the
        // GROUP_ACK's chirp cleanly. This OVERRIDES the warm-sync narrow window
        // (use_full_ofdm_anchor_search disables use_light_search). Gated on the
        // burst transport so the normal QSO warm-sync turnaround is unchanged.
        if (burst_transport_rx_enabled_ && connected_ && handshake_complete_) {
            streaming_decoder_->expectFullOFDMAnchorOnce();
        }
    }
    return processed;
}

// Peak control (ULTRA_PEAK_CONTROL, docs/PEAK_CONTROL_DESIGN_2026_11_21.md): clip the whole key-down
// of a wideband coherent OFDM data burst at the headroom its rung's EVM threshold calls for. Runs on
// the final waveform (after the settling lead-in and the TX filter) so nothing regrows its peak
// before the transmitter's peak normalization. Narrowband (OFDM_NARROW) gets the same per-rung clip
// on its own band (default since 2026-12-02, ULTRA_NARROW_PEAK_CONTROL=0 off; BUG-NARROW-NO-PEAK-CONTROL:
// linear, it keyed at an 11.8-12.7 dB crest and lost every 8PSK/16QAM frame at AWGN 10 dB that the
// clip decoded).
void ModemEngine::applyPeakControl(std::vector<float>& samples) const {
    if (!peak_control::enabled()) return;
    // MC-DPSK data bursts on the session geometry the curve was measured on (8 carriers, 1024-sample
    // symbols, 500-2500 Hz); other MC-DPSK profiles (narrowband 4-carrier) stay linear.
    if (waveform_mode_ == protocol::WaveformMode::MC_DPSK) {
        const auto& mc = mc_dpsk_config_;
        if (mc.num_carriers != 8 || mc.samples_per_symbol != 1024 || mc.freq_low != 500.0f ||
            mc.freq_high != 2500.0f) {
            return;
        }
        // A 16-FSK burst is constant-envelope already (its training is scaled to the chirp's peak):
        // there is no crest to trade, only distortion to add.
        if (isMfskModulation(data_modulation_)) return;
        const bool dqpsk = mc.bits_per_symbol == 2;
        const auto choice = peak_control::chooseHeadroomOnCurve(
            peak_control::mcDpsk8x1024Curve(),
            peak_control::mcDpskToneBandThresholdDb(dqpsk, mc.num_carriers, mc.samples_per_symbol));
        if (choice.h_db < 0.0f) return;
        const auto r = peak_control::apply(samples, choice.h_db, mc.sample_rate, 250.0f, 2750.0f);
        if (r.applied) {
            LOG_MODEM(INFO, "[%s] Peak control MC-DPSK %s: h=%.0f dB crest %.2f -> %.2f dB (predicted %+.2f dB, D %.1f dB)",
                      log_prefix_.c_str(), dqpsk ? "DQPSK" : "DBPSK", choice.h_db, r.pre_crest_db,
                      r.post_crest_db, choice.gain_db, choice.sdr_db);
        }
        return;
    }
    if (waveform_mode_ == protocol::WaveformMode::OFDM_NARROW) {
        // The narrowband burst gets the wideband rung headroom on its own band (config_ is the
        // narrowband geometry here): the 21-carrier crest is the same Gaussian-like tail.
        if (peak_control::narrowbandEnabled()) {
            applyOfdmPeakControl(samples, data_modulation_, data_code_rate_);
        }
        return;
    }
    if (waveform_mode_ != protocol::WaveformMode::OFDM_CHIRP) return;
    applyOfdmPeakControl(samples, data_modulation_, data_code_rate_);
}

void ModemEngine::applyOfdmPeakControl(std::vector<float>& samples, Modulation mod,
                                       CodeRate rate) const {
    if (!peak_control::enabled() || !ofdm_link_adaptation::isCoherentModulation(mod)) return;
    const uint8_t rung = protocol::coherentRungIndexFor(mod, rate);
    if (rung == protocol::kRungIdxNone) return;
    const auto choice = peak_control::chooseHeadroom(protocol::evmDecodeThresholdDb(rung));
    if (choice.h_db < 0.0f) return;
    const float df = static_cast<float>(config_.sample_rate) / static_cast<float>(config_.fft_size);
    const float lo = ofdm_pilots::carrierFrequencyHzForLogical(config_, 0) - 3.0f * df;
    const float hi = ofdm_pilots::carrierFrequencyHzForLogical(config_, config_.num_carriers - 1) +
                     3.0f * df;
    const auto r = peak_control::apply(samples, choice.h_db, static_cast<float>(config_.sample_rate),
                                       lo, hi);
    if (r.applied) {
        LOG_MODEM(INFO, "[%s] Peak control %s %s: h=%.0f dB crest %.2f -> %.2f dB (predicted %+.2f dB, D %.1f dB)",
                  log_prefix_.c_str(), modulationToString(mod), codeRateToString(rate),
                  choice.h_db, r.pre_crest_db, r.post_crest_db, choice.gain_db, choice.sdr_db);
    }
}

// The FAST handshake frame for this initiator's first CONNECT (handshake_mfsk::fastHandshakeMode): mode 2
// always; mode 1 when the probe it heard read at least kFastHandshakeMinProbeSnrDb in band (the operator
// reading, selectOperatorSNRDisplay - never the chirp-correlation proxy). The PONG and the CONNECT cross
// the same channel in opposite directions. Measured (GUI, fast forced on both stations): the fast frame
// decoded at a PONG reading of -5 dB (wideband AWGN 0; 500 Hz AWGN 0 read +3), and the one loss was a fast
// CONNECT_ACK in an ITU Good 5 dB fade where the PONG gave no reading at all. 6 dB leaves ~11 dB (wideband)
// and >= 3 dB (500 Hz, whose IF filter lifts the reading ~8 dB) over the working point for fades and a
// link that is not reciprocal. A miss costs one CONNECT timeout; the retry is the robust frame.
bool ModemEngine::fastHandshakeForFirstConnect() const {
    const int mode = handshake_mfsk::fastHandshakeMode();
    if (mode == 2) return true;
    if (mode != 1 || !last_probe_snr_valid_.load(std::memory_order_relaxed)) return false;
    constexpr float kFastHandshakeMinProbeSnrDb = 6.0f;
    return last_probe_snr_db_.load(std::memory_order_relaxed) >= kFastHandshakeMinProbeSnrDb;
}

std::vector<float> ModemEngine::transmitPing() {
    // Both decode slots: either may judge the reply (the dual-listen listener decodes handshake
    // frames too, and the primary can flip).
    for (int k = 0; k < 2; ++k) {
        if (StreamingDecoder* d = streaming_decoder_.slot(k)) d->noteOwnPingKeyed();
    }
    return transmitChirpProbe();
}

std::vector<float> ModemEngine::transmitChirpProbe() {
    handshake_connect_tx_count_.store(0, std::memory_order_relaxed);
    auto samples = streaming_encoder_->encodePing();
    const size_t mcdpsk_chirp_span = streaming_encoder_->takeMcDpskChirpSpan();

    LOG_MODEM(INFO, "[%s] TX PING (chirp): %zu samples",
              log_prefix_.c_str(), samples.size());

    size_t lead_in_samples = 0;
    auto processed = postProcessTx(samples, -1, -1, nullptr, &lead_in_samples);
    liftMcDpskChirpToBurstPeak(processed, mcdpsk_chirp_span, lead_in_samples);
    return processed;
}

std::vector<float> ModemEngine::transmitToneBurstAck(
    const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload,
    uint32_t symbol_ms) {
    // §15 step 4d-iii. Delegate to StreamingEncoder::encodeToneBurstAck (4c).
    // Returned samples flow through the same postProcessTx pipeline as every
    // other TX (peak normalization, etc.) so the audio output amplitude
    // matches what the rest of the modem produces.
    if (!streaming_encoder_) {
        LOG_MODEM(ERROR, "[%s] transmitToneBurstAck: no streaming encoder",
                  log_prefix_.c_str());
        return {};
    }
    auto samples = streaming_encoder_->encodeToneBurstAck(payload, symbol_ms);
    LOG_MODEM(INFO,
              "[%s] TX ToneBurstAck: group_seq=%u type=%s frame_mask=0x%04X "
              "samples=%zu",
              log_prefix_.c_str(),
              static_cast<unsigned>(payload.group_seq),
              payload.type == ultra::waveform::tone_burst_ack::AckType::Nack
                  ? "NACK"
                  : "ACK",
              static_cast<unsigned>(payload.frame_mask),
              samples.size());
    // #68: the ACK's lead-in lands squarely in the half-duplex turnaround, and an ACK is a tiny
    // (~324ms) low-PA-thermal tone-burst — the safest TX to shorten. ULTRA_TX_ACK_LEADIN_MS (default
    // -1 = use the global lead-in, i.e. unchanged) lets the ACK lead-in be reduced independently of
    // the higher-PA-duty data bursts. Conservative-by-default until real-radio-proven.
    static const int kAckLeadInMs = [] {
        const char* e = std::getenv("ULTRA_TX_ACK_LEADIN_MS");
        return (e && *e) ? std::max(0, std::atoi(e)) : -1;
    }();
    return postProcessTx(samples, /*lead_in_ms=*/kAckLeadInMs);
}

std::vector<float> ModemEngine::transmitPong() {
    // Pong is identical to ping - context determines meaning
    // (Ping = initiator probe, Pong = responder reply)
    LOG_MODEM(INFO, "[%s] TX PONG (same as PING)", log_prefix_.c_str());
    return transmitChirpProbe();
}

// ============================================================================
// TX POST-PROCESSING (lead-in, filter, scale, stats)
// ============================================================================

// Settling symbols for the lead-in after the silent T/R-relay floor, when our radio keys by VOX
// (INV-TX-RELEASE-001): its VOX keys on them, so the frame that follows reaches the air whole.
std::vector<float> ModemEngine::voxTriggerFill() {
    if (!own_vox_keying_.load(std::memory_order_relaxed) || !streaming_encoder_) return {};
    const size_t lead = static_cast<size_t>(protocol::connection_policy::txGuardSamplesForMs(
        protocol::connection_policy::configuredTxLeadInMs()));
    const size_t floor = static_cast<size_t>(protocol::connection_policy::txGuardSamplesForMs(
        protocol::connection_policy::kTxRelaySilentFloorMs));
    return lead > floor ? streaming_encoder_->settlingLeadInFill(lead - floor)
                        : std::vector<float>{};
}

// INV-MCDPSK-CHIRP-PEAK-001. A transmitter is limited by its PEAK, so on air every part of a burst
// sits where the burst's peak puts it. The MC-DPSK chirp is generated at 0.5 while the training and
// reference symbols sum every carrier in phase (peak 1.0) and a DBPSK payload's filtered, clipped
// peaks land elsewhere again: before this the chirp rode 6.0 dB under a PING's peak and ~3.8 dB under
// a DBPSK CONNECT's, so every PING, PONG and CONNECT was acquired that much later than the
// transmitter allowed (measured: PING floor ~-12 dB PEP-SNR before, ~-18 dB after; a dial offset
// does not matter).
// The chirp goes to the peak of the rest of the burst, measured on the final waveform (after the
// TX filter, which smooths a DPSK payload's peaks, and after the clip), and the burst then goes back
// to the transmit peak postProcessTx set (0.8): neither the chirp nor anything after it stands above
// the other. A 16-FSK frame is already there (gain ~1). Detection is a normalized correlation;
// receivers that measure the chirp's POWER (the physical-SNR ring, the idle SNR's reference) take the
// lift back off against the unlifted training (StreamingDecoder sync acquisition), so a lifting and a
// pre-lift sender read alike there.
void ModemEngine::liftMcDpskChirpToBurstPeak(std::vector<float>& burst, size_t chirp_span,
                                              size_t lead_in_samples) const {
    if (chirp_span == 0) return;
    const size_t begin = lead_in_samples;
    const size_t end = begin + chirp_span;  // includes the chirp's trailing gap (> the filter delay)
    if (end >= burst.size()) return;
    float chirp_peak = 0.0f;
    float rest_peak = 0.0f;
    for (size_t i = begin; i < end; ++i) chirp_peak = std::max(chirp_peak, std::fabs(burst[i]));
    for (size_t i = end; i < burst.size(); ++i) rest_peak = std::max(rest_peak, std::fabs(burst[i]));
    if (!(chirp_peak > 0.0f) || !(rest_peak > 0.0f)) return;
    const float gain = rest_peak / chirp_peak;
    for (size_t i = begin; i < end; ++i) burst[i] *= gain;
    float peak = 0.0f;
    for (float v : burst) peak = std::max(peak, std::fabs(v));
    if (peak > 0.0f) {
        const float scale = 0.8f / peak;
        for (float& v : burst) v *= scale;
    }
    LOG_MODEM(DEBUG, "[%s] MC-DPSK chirp to the burst peak: %+.1f dB", log_prefix_.c_str(),
              20.0f * std::log10(gain));
}

std::vector<float> ModemEngine::postProcessTx(const std::vector<float>& samples,
                                              int lead_in_ms, int tail_ms,
                                              const std::vector<float>* lead_in_fill,
                                              size_t* lead_in_samples_out) {
    // TX guard timing (#68). The lead-in is purely TX/PA-side margin (PTT relay + PA ramp + ALC
    // settling) so the chirp/signal isn't clipped during key-up — the RECEIVER does not need it
    // (the chirp detector searches). The legacy fixed 150ms is early-project (Jan/Feb 2026)
    // over-provisioning vs real radios (IC-7300 T/R ~15ms, FT-891 ~20ms; ALC settling tens of ms);
    // it sits FIXED on EVERY TX (data, ACK, ping), and the ACK's copy lands squarely in the
    // half-duplex turnaround. Now CONFIGURABLE (default-unchanged): callers may pass a shorter
    // lead-in (the ACK path does — ACKs are tiny + low PA-thermal), or override globally via
    // ULTRA_TX_LEADIN_MS / ULTRA_TX_TAIL_MS. FIDELITY CAVEAT: the cheap-card rig has no real 100W
    // PA, so a reduction stays CONFIGURABLE + conservative-by-default until real-radio-proven.
    int eff_lead_in_ms = (lead_in_ms >= 0)
        ? lead_in_ms
        : protocol::connection_policy::configuredTxLeadInMs();
    // INV-TX-RELEASE-001: the first audible sample never lands inside the peer's transmit release
    // (its VOX still holds its transmitter keyed, so it cannot hear us). The lead-in is silence, so
    // it is where the wait goes.
    const uint32_t peer_release_left = peerTxReleaseRemainingMs();
    if (peer_release_left > static_cast<uint32_t>(eff_lead_in_ms)) {
        LOG_MODEM(INFO, "[%s] TX lead-in %d -> %u ms: the peer's transmitter is still keyed",
                  log_prefix_.c_str(), eff_lead_in_ms, peer_release_left);
        eff_lead_in_ms = static_cast<int>(peer_release_left);
    }
    const int eff_tail_ms = (tail_ms >= 0)
        ? tail_ms
        : protocol::connection_policy::configuredTxTailMs();

    // Combine lead-in + signal + tail guard
    const size_t LEAD_IN_SAMPLES = static_cast<size_t>(
        protocol::connection_policy::txGuardSamplesForMs(eff_lead_in_ms));
    const size_t TAIL_SAMPLES = static_cast<size_t>(
        protocol::connection_policy::txGuardSamplesForMs(eff_tail_ms));
    if (lead_in_samples_out) *lead_in_samples_out = LEAD_IN_SAMPLES;

    std::vector<float> output;
    output.reserve(LEAD_IN_SAMPLES + samples.size() + TAIL_SAMPLES);
    output.resize(LEAD_IN_SAMPLES, 0.0f);
    if (lead_in_fill && !lead_in_fill->empty()) {
        const size_t n = std::min(lead_in_fill->size(), LEAD_IN_SAMPLES);
        std::copy(lead_in_fill->end() - static_cast<std::ptrdiff_t>(n), lead_in_fill->end(),
                  output.begin() + static_cast<std::ptrdiff_t>(LEAD_IN_SAMPLES - n));
    }
    output.insert(output.end(), samples.begin(), samples.end());
    output.resize(output.size() + TAIL_SAMPLES, 0.0f);

    // Apply TX bandpass filter
    if (filter_config_.enabled && tx_filter_) {
        SampleSpan span(output.data(), output.size());
        output = tx_filter_->process(span);
    }

    // Scale for audio output
    float max_val = 0.0f;
    for (float s : output) {
        max_val = std::max(max_val, std::abs(s));
    }
    if (max_val > 0.0f) {
        float scale = 0.8f / max_val;
        for (float& s : output) {
            s *= scale;
        }
    }

    // Update stats
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.frames_sent++;

        int bits_per_carrier = static_cast<int>(getBitsPerSymbol(config_.modulation));
        float code_rate = getCodeRateValue(config_.code_rate);
        float symbol_rate = config_.sample_rate / (float)config_.getSymbolDuration();
        stats_.throughput_bps = static_cast<int>(
            config_.getDataCarriers() * bits_per_carrier * code_rate * symbol_rate
        );
    }

    return output;
}

// ============================================================================
// TEST SIGNAL GENERATION
// ============================================================================

std::vector<float> ModemEngine::generateTestTone(float duration_sec) {
    size_t num_samples = static_cast<size_t>(config_.sample_rate * duration_sec);
    std::vector<float> tone(num_samples);

    float freq = 1500.0f;
    float phase = 0.0f;
    float phase_inc = 2.0f * M_PI * freq / config_.sample_rate;

    for (size_t i = 0; i < num_samples; i++) {
        tone[i] = 0.7f * std::sin(phase);
        phase += phase_inc;
        if (phase > 2.0f * M_PI) phase -= 2.0f * M_PI;
    }

    LOG_MODEM(INFO, "Generated test tone: %.1f Hz, %.1f sec, %zu samples",
              freq, duration_sec, num_samples);
    return tone;
}

std::vector<float> ModemEngine::transmitTestPattern(int pattern) {
    Bytes test_data(21);

    switch (pattern) {
        case 0:
            std::fill(test_data.begin(), test_data.end(), 0x00);
            LOG_MODEM(INFO, "TX Test Pattern: ALL ZEROS (%zu bytes)", test_data.size());
            break;
        case 1:
            {
                uint8_t deadbeef[] = {0xDE, 0xAD, 0xBE, 0xEF};
                for (size_t i = 0; i < test_data.size(); i++) {
                    test_data[i] = deadbeef[i % 4];
                }
            }
            LOG_MODEM(INFO, "TX Test Pattern: DEADBEEF (%zu bytes)", test_data.size());
            break;
        case 2:
            std::fill(test_data.begin(), test_data.end(), 0x55);
            LOG_MODEM(INFO, "TX Test Pattern: ALTERNATING 0101 (%zu bytes)", test_data.size());
            break;
        default:
            std::fill(test_data.begin(), test_data.end(), 0xAA);
            LOG_MODEM(INFO, "TX Test Pattern: ALTERNATING 1010 (%zu bytes)", test_data.size());
    }

    // Use StreamingEncoder for test pattern TX
    streaming_encoder_->setMode(protocol::WaveformMode::OFDM_CHIRP);
    streaming_encoder_->setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    auto samples = streaming_encoder_->encodeFrame(test_data);

    if (samples.empty()) {
        LOG_MODEM(ERROR, "TX Test: Failed to encode");
        return {};
    }

    LOG_MODEM(INFO, "TX Test: %zu bytes -> %zu samples (R1/4 forced)", test_data.size(), samples.size());
    return postProcessTx(samples);
}

std::vector<float> ModemEngine::transmitRawOFDM(int pattern) {
    // Generate raw OFDM test (no LDPC) for layer-by-layer debugging
    size_t test_size = 81;  // Size of one R1/4 encoded codeword
    Bytes test_data(test_size);

    switch (pattern) {
        case 0:
            for (size_t i = 0; i < test_size; i++) {
                test_data[i] = (i % 2 == 0) ? 0xAA : 0x55;
            }
            LOG_MODEM(INFO, "TX Raw OFDM: AA/55 alternating (%zu bytes)", test_size);
            break;
        case 1:
            {
                uint8_t deadbeef[] = {0xDE, 0xAD, 0xBE, 0xEF};
                for (size_t i = 0; i < test_size; i++) {
                    test_data[i] = deadbeef[i % 4];
                }
            }
            LOG_MODEM(INFO, "TX Raw OFDM: DEADBEEF (%zu bytes)", test_size);
            break;
        default:
            std::fill(test_data.begin(), test_data.end(), 0xAA);
            LOG_MODEM(INFO, "TX Raw OFDM: ALL 0xAA (%zu bytes)", test_size);
    }

    // Use StreamingEncoder's waveform directly for raw (no LDPC) modulation
    streaming_encoder_->setMode(protocol::WaveformMode::OFDM_CHIRP);
    streaming_encoder_->setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    IWaveform* wfm = streaming_encoder_->getWaveform();
    if (!wfm) {
        LOG_MODEM(ERROR, "TX Raw OFDM: Failed to create waveform");
        return {};
    }

    Samples preamble = wfm->generatePreamble();
    Samples modulated = wfm->modulate(test_data);

    std::vector<float> output;
    output.reserve(preamble.size() + modulated.size());
    output.insert(output.end(), preamble.begin(), preamble.end());
    output.insert(output.end(), modulated.begin(), modulated.end());

    // Scale for audio output
    float max_val = 0.0f;
    for (float s : output) max_val = std::max(max_val, std::abs(s));
    if (max_val > 0.0f) {
        float scale = 0.8f / max_val;
        for (float& s : output) s *= scale;
    }

    LOG_MODEM(INFO, "TX Raw OFDM: %zu bytes -> %zu samples",
              test_size, output.size());
    return output;
}

// ============================================================================
// STATUS & DATA ACCESS
// ============================================================================

bool ModemEngine::hasReceivedData() const {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    return !rx_data_queue_.empty();
}

std::string ModemEngine::getReceivedText() {
    Bytes data = getReceivedData();
    std::string text(data.begin(), data.end());
    text.erase(std::remove(text.begin(), text.end(), '\0'), text.end());
    return text;
}

Bytes ModemEngine::getReceivedData() {
    std::lock_guard<std::mutex> lock(rx_mutex_);

    if (rx_data_queue_.empty()) {
        return {};
    }

    Bytes data = rx_data_queue_.front();
    rx_data_queue_.pop();
    return data;
}

LoopbackStats ModemEngine::getStats() const {
    LoopbackStats out;
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        out = stats_;
    }
    // LIVE OVERLAY: the cache above is
    // refreshed only by the per-frame callback, which the burst transport
    // suppresses (frames deliver as a unit) — so during a file transfer every
    // getStats() consumer (GUI meters, polled TNC) froze at the handshake-era
    // values while the protocol correctly consumed the decoder's lock-free
    // atomics. Overlay those same live values here so one snapshot serves all
    // consumers: per-frame OFDM broadband (updated inside bursts), the live
    // idle-noise meter, and the current fading index.
    if (streaming_decoder_) {
        if (streaming_decoder_->hasLastOFDMBroadbandSNREstimate()) {
            const float bb = streaming_decoder_->getLastOFDMBroadbandSNREstimate();
            if (std::isfinite(bb)) {
                out.snr_db = bb;
                out.snr_source = SNRSource::OFDM_BROADBAND;
                out.has_ofdm_broadband_snr_db = true;
                out.ofdm_broadband_snr_db = bb;
            }
        }
        const auto idle = streaming_decoder_->getIdleNoiseSNRSnapshot();
        if (idle.snr_valid && std::isfinite(idle.idle_in_band_snr_db)) {
            out.has_idle_in_band_snr_db = true;
            out.idle_in_band_snr_db = idle.idle_in_band_snr_db;
        }
    }
    return out;
}

DecoderStats ModemEngine::getDecoderStats() const {
    if (streaming_decoder_) {
        return streaming_decoder_->getStats();
    }
    return DecoderStats{};
}

bool ModemEngine::isSynced() const {
    if (streaming_decoder_) {
        return streaming_decoder_->isSynced();
    }
    return false;
}

float ModemEngine::getCurrentSNR() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_.snr_db;
}

float ModemEngine::getFadingIndex() const {
    if (streaming_decoder_) {
        return streaming_decoder_->getLastFadingIndex();
    }
    return 0.0f;
}

bool ModemEngine::hasFadingIndex() const {
    return streaming_decoder_ && streaming_decoder_->hasLastFadingIndex();
}

std::vector<float> ModemEngine::getLastGroupTemporalCvFrames() const {
    return streaming_decoder_ ? streaming_decoder_->getLastGroupTemporalCvFrames()
                              : std::vector<float>{};
}

std::vector<float> ModemEngine::getLastGroupEvmSnrFrames() const {
    return streaming_decoder_ ? streaming_decoder_->getLastGroupEvmSnrFrames()
                              : std::vector<float>{};
}

float ModemEngine::getDopplerCoherenceScore() const {
    return streaming_decoder_ ? streaming_decoder_->getLastDopplerCoherenceScore() : 0.0f;
}

bool ModemEngine::getDopplerCoherenceValid() const {
    return streaming_decoder_ ? streaming_decoder_->getLastDopplerCoherenceValid() : false;
}

bool ModemEngine::rxSignalActive(int64_t within_ms) const {
    return streaming_decoder_ && streaming_decoder_->rxSignalActiveWithin(within_ms);
}

int64_t ModemEngine::lastRxSignalMs() const {
    return streaming_decoder_ ? streaming_decoder_->lastRxSignalMs() : -1000000;
}

bool ModemEngine::hasLastPhysicalSnr() const {
    return streaming_decoder_ && streaming_decoder_->hasLastPhysicalSnr();
}

float ModemEngine::lastPhysicalSnrDb() const {
    return streaming_decoder_ ? streaming_decoder_->lastPhysicalSnrDb() : 0.0f;
}

size_t ModemEngine::physicalSnrStats(float& mean_db, float& spread_db) const {
    if (!streaming_decoder_) { mean_db = 0.0f; spread_db = 0.0f; return 0; }
    return streaming_decoder_->physicalSnrStats(mean_db, spread_db);
}

Modulation ModemEngine::lastMcDpskRxModulation() const {
    return streaming_decoder_ ? streaming_decoder_->lastMcDpskRxModulation() : Modulation::DBPSK;
}

int64_t ModemEngine::lastRxSubstantiveMs() const {
    return streaming_decoder_ ? streaming_decoder_->lastRxSubstantiveMs() : -1000000;
}

int64_t ModemEngine::lastAnchoredBackstopMs() const {
    return streaming_decoder_ ? streaming_decoder_->lastAnchoredBackstopMs() : -1000000;
}

float ModemEngine::getDopplerCoherenceDopplerHz() const {
    return streaming_decoder_ ? streaming_decoder_->getLastMeasuredDopplerHz() : 0.0f;
}

int ModemEngine::getRxLevelVerdict() const {
    return streaming_decoder_ ? streaming_decoder_->getRxLevelVerdict() : 0;
}

uint32_t ModemEngine::getRxLevelVerdictSeq() const {
    return streaming_decoder_ ? streaming_decoder_->getRxLevelVerdictSeq() : 0;
}

bool ModemEngine::hasLastOFDMBroadbandSNR() const {
    return streaming_decoder_ ? streaming_decoder_->hasLastOFDMBroadbandSNREstimate() : false;
}

float ModemEngine::getLastOFDMBroadbandSNR() const {
    return streaming_decoder_ ? streaming_decoder_->getLastOFDMBroadbandSNREstimate() : 0.0f;
}

bool ModemEngine::hasLastEvmSnr() const {
    return streaming_decoder_ ? streaming_decoder_->hasLastEvmSnr() : false;
}

float ModemEngine::getLastEvmSnrDb() const {
    return streaming_decoder_ ? streaming_decoder_->getLastEvmSnrDb() : 0.0f;
}

bool ModemEngine::isFading() const {
    return getFadingIndex() > 0.65f;
}

ChannelQuality ModemEngine::getChannelQuality() const {
    // ChannelQuality not exposed through streaming_decoder_ yet
    // Return default for now
    return ChannelQuality{};
}

void ModemEngine::setKnownCFO(float cfo_hz) {
    if (streaming_decoder_) {
        streaming_decoder_->setKnownCFO(cfo_hz);
    }
}

std::vector<std::complex<float>> ModemEngine::getConstellationSymbols() const {
    if (streaming_decoder_) {
        return streaming_decoder_->getConstellationSymbols();
    }
    return {};
}

Modulation ModemEngine::getConstellationModulation() const {
    if (streaming_decoder_) {
        return streaming_decoder_->getConstellationModulation();
    }
    return Modulation::QPSK;
}

bool ModemEngine::isNarrowbandDetected() const {
    if (streaming_decoder_) {
        return streaming_decoder_->getDetectedBandwidth() == BandwidthMode::NARROW;
    }
    return false;
}

void ModemEngine::setNarrowbandControl(bool narrowband) {
    if (streaming_encoder_) {
        streaming_encoder_->setNarrowbandControl(narrowband);
    }
}

void ModemEngine::reset() {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    std::queue<Bytes> empty;
    std::swap(rx_data_queue_, empty);

    use_connected_waveform_once_ = false;

    // Reset the StreamingDecoders (the primary and a dual-listen listener)
    forEachRxDecoder([](StreamingDecoder* d) { d->reset(); });

    {
        std::lock_guard<std::mutex> lock2(stats_mutex_);
        stats_ = LoopbackStats{};
    }
}

void ModemEngine::clearRxBuffer(bool for_tx_echo) {
    // Clear streaming decoder buffer to discard any pending audio
    // Use this before TX to prevent decoding our own transmission (acoustic echo).
    // PRESERVE the slow Doppler-coherence estimator (reset_doppler_coherence=false): this fires
    // every half-duplex turnaround (before each ACK), and the disc needs ~31 per-frame snapshots
    // across many groups to validate — wiping it here kept it permanently invalid on real
    // transfers (task #55). The disc still resets on a true connection/mode reset (ModemEngine::reset).
    if (!streaming_decoder_) return;

    // WARM TURNAROUND: the pre-TX
    // half-duplex echo-clear (for_tx_echo) fires before EVERY ACK during a connected OFDM transfer.
    // The decoder reset() it triggers zeroes the ring timeline (total_fed_) and wipes the warm-sync
    // frame-arrival prediction, so every subsequent burst was COLD-re-acquired (min_search ~2.5 s)
    // instead of warm (~0.2 s) — measured ~2 s/cycle (~27% goodput) on the IONOS rig. The audio side
    // (setRxMuted + stopCapture + AudioEngine::clearRxBuffer) already prevents echo, so on this path
    // the decoder reset is harmful overkill. Skipping it makes the rig behave like OTASim, which never
    // runs this path at all (its sim-TX returns before the echo-clear) and keeps warm-sync alive across
    // turnarounds. Correct by construction; worst case is a stale prediction -> cold fallback (== the
    // full reset), never a stranded frame. The faithful OTASim gate cannot exercise this path (sim TX
    // skips it).
    // Each decoder by its own waveform (dual-listen runs one of each): an OFDM decoder keeps its
    // warm timeline across the turnaround, an MC-DPSK one is cleared.
    forEachRxDecoder([&](StreamingDecoder* d) {
        if (!streaming_decoder_.isPrimary(d) && !streaming_decoder_.listenerActive()) {
            return;  // an idle slot is not fed
        }
        const protocol::WaveformMode mode =
            streaming_decoder_.isPrimary(d) ? waveform_mode_.load()
                                            : listener_waveform_.load(std::memory_order_acquire);
        if (for_tx_echo && connected_ && protocol::isOFDMMode(mode)) {
            return;  // preserve warm-sync state + ring timeline across the turnaround
        }
        d->reset(/*reset_doppler_coherence=*/false);
    });
}

} // namespace gui
} // namespace ultra
