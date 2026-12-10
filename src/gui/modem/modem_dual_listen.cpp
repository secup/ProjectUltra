// modem_dual_listen.cpp - ModemEngine's receive decoders: callback wiring for any decoder slot and
// dual-listen (a second decoder on the other waveform while a wideband session is connected).
// Design: docs/DUAL_LISTEN_DESIGN_2026_11_11.md.

#include "modem_engine.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "diagnostics/diagnostics_recorder.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"

#include <cmath>
#include <cstdio>

namespace ultra {
namespace gui {

void copyDecodeSnrMetrics(LoopbackStats& stats, const DecodeResult& result) {
    stats.snr_db = result.snr_db;
    stats.snr_source = result.snr_source;
    stats.mcdpsk_snr_routed_data_aided = result.mcdpsk_snr_routed_data_aided;
    stats.has_idle_in_band_snr_db = result.has_idle_in_band_snr_db;
    stats.idle_in_band_snr_db = result.idle_in_band_snr_db;
    stats.has_ofdm_broadband_snr_db = result.has_ofdm_broadband_snr_db;
    stats.ofdm_broadband_snr_db = result.ofdm_broadband_snr_db;
    stats.ofdm_internal_snr_db = result.ofdm_internal_snr_db;
    stats.sync_quality_db = result.sync_quality_db;
    stats.has_frame_physical_snr_db = result.has_physical_snr_db;
    stats.frame_physical_snr_db = result.physical_snr_db;
}

// The callbacks every decoder slot gets. A decoder that is not the
// primary - dual-listen's listener on the other waveform - delivers only what decoded: its failures
// are locks on the other waveform's identical chirp, not this session's evidence. Before a
// listener's frame or group is delivered, the engine reports its waveform (noteListenerDelivery), so
// the protocol switches to it first.
void ModemEngine::wireDecoderCoreCallbacks(StreamingDecoder* decoder) {
    decoder->setFrameCallback([this, decoder](const DecodeResult& result) {
        const bool delivered = result.success && !result.frame_data.empty();
        if (!streaming_decoder_.isPrimary(decoder)) {
            if (!delivered) {
                return;
            }
            // DATA on the other waveform is the peer's traffic moving there; a control frame is
            // delivered as it came (a late repeat must not move the session).
            if (v2::isDataFrame(result.frame_type)) {
                noteListenerDelivery(decoder);
            }
        }
        if (delivered && result.physical_turn_complete) {
            // The peer's turn is over: the other decoder's provisional air gate guards nothing
            // (BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK) - drop it before this frame's ACK is decided.
            for (int i = 0; i < 2; ++i) {
                StreamingDecoder* other = streaming_decoder_.slot(i);
                if (other != nullptr && other != decoder) other->notePeerTurnCompletedElsewhere();
            }
        }
        // Update SNR/sync stats before delivering frame so downstream callbacks
        // (ProtocolEngine via raw_data_callback_) read fresh channel estimates.
        updateStats([&](LoopbackStats& s) {
            copyDecodeSnrMetrics(s, result);
            s.synced = result.success;
        });

        if (delivered) {
            // The peer's CFO, from this frame, before it is delivered: delivering the CONNECT (or
            // CONNECT_ACK) enters the session, and setConnected seeds the decoders' session CFO
            // from peer_cfo_hz_ inside this call. Saved after delivery, every session would be
            // seeded from the frame BEFORE the one that completed the handshake - the responder from
            // the PING, the initiator from the PONG (BUG-HANDSHAKE-CFO-SEED-STALE: a 0.71-correlation
            // PING read 5.95 Hz on a 7.30 Hz link, and the 1 Hz connected clamp then rejects every
            // later 7.30 Hz chirp). Only an LDPC-verified frame speaks for the peer: a failed
            // decode's chirp may be a false lock.
            // A measured 0 Hz is a measurement: well-calibrated rigs sit within a fraction of a hertz,
            // and a magnitude test here (or at the two seeding sites) would leave such a session with
            // no reference at all (BUG-PEER-CFO-ZERO-SENTINEL).
            if (std::isfinite(result.cfo_hz)) {
                peer_cfo_hz_ = result.cfo_hz;
                peer_cfo_known_ = true;
            }
            if (result.frame_type == v2::FrameType::CONNECT ||
                result.frame_type == v2::FrameType::CONNECT_ACK ||
                result.frame_type == v2::FrameType::CONNECT_NAK) {
                // A handshake frame heard while not connected names the call's bandwidth too, before
                // the reply is built inside this delivery (a CONNECT whose PING was missed, or a
                // third station's PING heard between our PONG and the CONNECT).
                if (!connected_ && streaming_decoder_.isPrimary(decoder)) {
                    setCallNarrowband(decoder->getDetectedBandwidth() == BandwidthMode::NARROW);
                }
                peer_handshake_mfsk_.store(result.handshake_mfsk, std::memory_order_relaxed);
                peer_handshake_fast_.store(result.handshake_fast, std::memory_order_relaxed);
                if (result.frame_type != v2::FrameType::CONNECT) {
                    handshake_connect_tx_count_.store(0, std::memory_order_relaxed);
                }
            }
            if (decode_observer_) decode_observer_(result);
            if (deliverFrame(result)) {
                notifyFrameParsed(result.frame_data, result.frame_type);
            }
        } else if (!result.success && result.codewords_failed > 0) {
            char fields[192];
            std::snprintf(fields, sizeof(fields),
                          "{\"cw_ok\":%d,\"cw_failed\":%d,\"snr_db\":%.1f,"
                          "\"snr_source\":\"%s\"}",
                          result.codewords_ok, result.codewords_failed, result.snr_db,
                          snrSourceToString(result.snr_source));
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText(
                "phy", "decode.fail", fields);
        }
        last_rx_complete_time_ = std::chrono::steady_clock::now();
    });

    // §14.27: forward a decoded interleaved burst (delivered as a unit) to the
    // protocol layer's burst transport. Only fires when burst-transport RX is
    // enabled on the decoder.
    decoder->setBurstGroupCallback(
        [this, decoder](uint16_t group_seq, const std::vector<Bytes>& frames, bool all_ok,
                        float quality, uint16_t frame_mask,
                        uint8_t group_size, bool geometry_proven) {
            if (!streaming_decoder_.isPrimary(decoder)) {
                if (!all_ok && frame_mask == 0) {
                    return;  // an empty group on the listener: the other waveform's chirp
                }
                noteListenerDelivery(decoder);
            }
            updateStats([&](LoopbackStats& s) { s.synced = all_ok; });
            if (burst_group_callback_) {
                burst_group_callback_(group_seq, frames, all_ok, quality, frame_mask,
                                      group_size, geometry_proven);
            }
            last_rx_complete_time_ = std::chrono::steady_clock::now();
        });

    decoder->setDataSyncAcceptedCallback([this, decoder](float sync_correlation) {
        if (data_sync_accepted_callback_ && streaming_decoder_.isPrimary(decoder)) {
            data_sync_accepted_callback_(sync_correlation);
        }
    });

    decoder->setPingCallback([this, decoder](float snr_db, float cfo_hz) {
        if (!streaming_decoder_.isPrimary(decoder)) {
            return;  // a listener runs only inside a session
        }
        notePingHeard(snr_db, cfo_hz, decoder->chirpPhantomBoundHz(),
                      decoder->getDetectedBandwidth() == BandwidthMode::NARROW);
    });
}

void ModemEngine::notePingHeard(float snr_db, float cfo_hz, float cfo_phantom_bound_hz, bool narrow) {
    last_probe_cfo_bound_hz_.store(cfo_phantom_bound_hz);
    last_probe_cfo_hz_.store(std::isfinite(cfo_hz) ? cfo_hz : std::numeric_limits<float>::quiet_NaN());
    // The call's bandwidth is this chirp's, both ways: the PONG / CONNECT that answers it goes
    // on the band it came on (BUG-STICKY-NARROWBAND-DETECTION: a narrowband PING switched the
    // control frames to narrowband for good).
    if (narrow != narrowbandCall()) {
        LOG_MODEM(INFO, "[%s] %s chirp heard: control frames for this call go %s",
                  log_prefix_.c_str(), narrow ? "Narrowband" : "Wideband",
                  narrow ? "narrowband" : "wideband");
    }
    setCallNarrowband(narrow);
    {
        // The physical in-band reading the operator sees, never the chirp-correlation proxy.
        const auto phys = selectOperatorSNRDisplay(getStats());
        last_probe_snr_valid_.store(phys.valid, std::memory_order_relaxed);
        last_probe_snr_db_.store(phys.valid ? phys.snr_db : 0.0f, std::memory_order_relaxed);
    }
    if (ping_observer_) ping_observer_(snr_db, cfo_hz);
    if (ping_received_callback_) {
        ping_received_callback_(snr_db);
    }
    updateStats([&](LoopbackStats& s) {
        s.frames_received++;
        s.snr_db = snr_db;
        s.snr_source = SNRSource::SYNC_QUALITY;
        s.sync_quality_db = snr_db;
        s.synced = true;
    });
    last_rx_complete_time_ = std::chrono::steady_clock::now();
}

// ============================================================================
// THE IDLE RECEIVER BESIDE A SESSION (INV-CLOSE-GRACE-PING-001, INV-HANDSHAKE-HALFOPEN-001)
// ============================================================================

// The receiver an idle station runs, as setConnected(false) leaves the primary: disconnected MC-DPSK
// on the engine's profile, the wideband chirp first and the 500 Hz one as its dual listen
// (INV-CALL-BANDWIDTH-001), a new handshake era. Off its decode thread: every step is deferred to it
// or taken under the ring's mutex, as for the dual-listen listener.
void ModemEngine::configureIdleReceiver() {
    StreamingDecoder* d = idle_rx_.get();
    d->requestHandshakeMfskClear();
    d->setHandshakeConfirmationPending(false);
    d->reset();
    d->beginIdleEra();
    d->setMode(protocol::WaveformMode::MC_DPSK, /*connected=*/false);
    d->setMCDPSKConfig(mc_dpsk_config_);
    d->setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    d->endCallBandwidth();
    d->setBareChirpExpected(true);
}

void ModemEngine::setCloseGraceReceive(bool active) {
    setIdleReceiveReason(idle_rx_close_grace_, active, "Close grace");
}

void ModemEngine::setHalfOpenReceive(bool active) {
    setIdleReceiveReason(idle_rx_half_open_, active, "Half-open");
}

// One reason to run the idle receiver comes or goes. It starts fresh (a new idle era) only when no
// other reason already runs it, and stops being fed when the last one goes.
void ModemEngine::setIdleReceiveReason(std::atomic<bool>& reason, bool active, const char* why) {
    if (!active) {
        if (reason.exchange(false, std::memory_order_acq_rel)) {
            LOG_MODEM(INFO, "[%s] %s: idle receiver %s", log_prefix_.c_str(), why,
                      idleReceiverActive() ? "kept for its other use" : "stopped");
        }
        return;
    }
    if (reason.load(std::memory_order_acquire)) return;
    if (!idle_rx_) {
        idle_rx_ = std::make_unique<StreamingDecoder>();
        idle_rx_->setRealTimeAudio(true);
        idle_rx_->setNoiseFloorSource(&spectral_carrier_sense_);
        idle_rx_->setLogPrefix(log_prefix_.str() + "/idle");
        // Every decoded result passes onIdleReceiverFrame, which keeps what a reason asks for (a PING
        // emits the frame callback before the PING callback, with its verdict's evidence).
        idle_rx_->setFrameCallback([this](const DecodeResult& r) { onIdleReceiverFrame(r); });
    }
    if (!idleReceiverActive()) configureIdleReceiver();
    reason.store(true, std::memory_order_release);
    startRxIdleThread();
    LOG_MODEM(INFO, "[%s] %s: idle receiver listening for %s beside the session's %s",
              log_prefix_.c_str(), why, &reason == &idle_rx_half_open_ ? "the caller's CONNECT" : "PINGs",
              protocol::waveformModeToString(waveform_mode_));
}

void ModemEngine::onIdleReceiverFrame(const DecodeResult& r) {
    if (!r.success) return;  // frames are the session decoders' to deliver
    if (r.frame_type == v2::FrameType::CONNECT && idle_rx_half_open_.load(std::memory_order_acquire)) {
        // The caller repeats the CONNECT whose ACK it missed: delivered as the session's decoders
        // would deliver it, mirroring its framing for the replayed ACK (as wireDecoderCoreCallbacks).
        LOG_MODEM(INFO, "[%s/idle] Half-open: CONNECT heard beside the %s session (SNR %.1f dB)",
                  log_prefix_.c_str(), protocol::waveformModeToString(waveform_mode_), r.snr_db);
        peer_handshake_mfsk_.store(r.handshake_mfsk, std::memory_order_relaxed);
        peer_handshake_fast_.store(r.handshake_fast, std::memory_order_relaxed);
        if (deliverFrame(r)) notifyFrameParsed(r.frame_data, r.frame_type);
        return;
    }
    if (!r.is_ping || !idle_rx_close_grace_.load(std::memory_order_acquire)) return;
    if (!r.ping_payload_absence_proven) {
        // The peer's repeated DISCONNECT is the frame this grace waits for: a chirp whose window
        // only reads as noise may be its anchor (an OFDM anchor at low SNR reads so: the LTS test
        // has no power there). Answering would end the grace that frame needs.
        LOG_MODEM(INFO, "[%s/idle] Close grace: PING without proven payload absence - not taken "
                        "(the peer's DISCONNECT may be on the air)",
                  log_prefix_.c_str());
        return;
    }
    const bool narrow = idle_rx_->getDetectedBandwidth() == BandwidthMode::NARROW;
    LOG_MODEM(INFO, "[%s/idle] Close grace: %s PING heard (SNR %.1f dB) - its sender is idle",
              log_prefix_.c_str(), narrow ? "narrowband" : "wideband", r.snr_db);
    // The grace ends first (the session's end resets the call's bandwidth); then the PING is an
    // idle station's, on its own chirp's bandwidth.
    if (!close_grace_ping_gate_ || !close_grace_ping_gate_()) {
        LOG_MODEM(INFO, "[%s/idle] Close grace: the station is not idle - PING dropped",
                  log_prefix_.c_str());
        return;
    }
    notePingHeard(r.snr_db, r.cfo_hz, idle_rx_->chirpPhantomBoundHz(), narrow);
}

// One pass of the idle receiver: decode, then drop its queue - what a reason asks for went through
// onIdleReceiverFrame, and nothing else it decodes is this session's evidence or the station's
// statistics.
void ModemEngine::processIdleReceiver() {
    StreamingDecoder* decoder = idle_rx_.get();
    if (decoder == nullptr) return;
    decoder->processBuffer();
    while (decoder->hasFrame()) (void)decoder->getFrame();
}

void ModemEngine::startRxIdleThread() {
    if (!idle_rx_ || synchronous_mode_ || rx_idle_running_) return;
    rx_idle_running_ = true;
    rx_idle_thread_ = std::thread([this] {
        // Not fed while inactive: processBuffer then waits on its own condition variable.
        while (rx_idle_running_) processIdleReceiver();
    });
}

void ModemEngine::stopRxIdleThread() {
    if (!rx_idle_running_) return;
    rx_idle_running_ = false;
    if (idle_rx_) idle_rx_->stop();
    if (rx_idle_thread_.joinable()) rx_idle_thread_.join();
    if (idle_rx_) idle_rx_->clearShutdown();
}

// The protocol's decoder callbacks, on every slot: the failure reports only from the primary.
void ModemEngine::wireDecoderRoleCallbacks() {
    forEachRxDecoder([this](StreamingDecoder* d) {
        d->setAnchoredBurstNoGroupCallback([this, d](bool payload_seen) {
            if (anchored_no_group_cb_ && streaming_decoder_.isPrimary(d)) {
                anchored_no_group_cb_(payload_seen);
            }
        });
        d->setMcDpskMarginCallback([this, d](bool upper_rung_margin) {
            if (mcdpsk_margin_cb_ && streaming_decoder_.isPrimary(d)) {
                mcdpsk_margin_cb_(upper_rung_margin);
            }
        });
        d->setMcDpskGeometryCallback([this, d](int cw_count) {
            if (mcdpsk_geometry_cb_ && streaming_decoder_.isPrimary(d)) {
                mcdpsk_geometry_cb_(cw_count);
            }
        });
        d->setMcDpskFrameLostCallback([this, d](int modulation) {
            if (mcdpsk_frame_lost_cb_ && streaming_decoder_.isPrimary(d)) {
                mcdpsk_frame_lost_cb_(modulation);
            }
        });
        // Any decoder that delivered the burst's frames: a listener's delivery moves the session
        // to its waveform (noteListenerDelivery), and those frames want their ACK as much.
        d->setMcDpskBurstTailLostCallback([this](int frames_delivered) {
            if (mcdpsk_burst_tail_lost_cb_) mcdpsk_burst_tail_lost_cb_(frames_delivered);
        });
        d->setBurstOutcomeUnknownCallback([this, d]() {
            if (burst_outcome_unknown_cb_ && streaming_decoder_.isPrimary(d)) {
                burst_outcome_unknown_cb_();
            }
        });
        d->setDescriptorModeChangeCallback(
            [this, d](Modulation mod, CodeRate rate, int cw_per_frame) {
                if (descriptor_mode_change_cb_ && streaming_decoder_.isPrimary(d)) {
                    descriptor_mode_change_cb_(mod, rate, cw_per_frame);
                }
            });
        d->setBurstWindowAnchorCallback([this](uint8_t epoch, uint16_t base_low) {
            if (burst_window_anchor_cb_) burst_window_anchor_cb_(epoch, base_low);
        });
        // Dual-listen chirp hint: the MC-DPSK listener's chirp lock tells the OFDM primary where a
        // full-chirp frame began (its structure-only group search does not look for chirps).
        // A connected MC-DPSK decoder's chirp lock hints the OTHER decoder of the pair when that
        // one runs wide OFDM (primary or listener: after a receiver-commanded crossing the OFDM
        // decoder is the listener, and the sender's next OFDM group can still arrive on it).
        d->setChirpLockCallback([this, d](size_t samples_ago) {
            // The receiving decoder uses the hint only while its own mode (read on its own thread)
            // is connected wide OFDM, so no cross-thread mode read here.
            if (!streaming_decoder_.listenerActive()) return;
            for (int i = 0; i < 2; ++i) {
                StreamingDecoder* other = streaming_decoder_.slot(i);
                if (other && other != d) other->noteExternalChirpAnchor(samples_ago);
            }
        });
    });
}

void ModemEngine::applyStoredDecoderSettings(StreamingDecoder* decoder) {
    decoder->setRealTimeAudio(true);
    decoder->setLogPrefix(decoder == streaming_decoder_.slot(1) ? log_prefix_.str() + "/listen"
                                                                 : log_prefix_.str());
    if (soft_combine_buffer_) decoder->setSoftCombineBuffer(soft_combine_buffer_);
    if (tone_ack_cb_) decoder->setToneBurstAckCallback(tone_ack_cb_);
    if (tone_ack_predicate_) decoder->setToneBurstAckAcceptancePredicate(tone_ack_predicate_);
    if (tone_ack_span_provider_) decoder->setToneBurstAckInFlightSpanProvider(tone_ack_span_provider_);
    decoder->setMcDpskSessionAddresses(mcdpsk_local_hash_, mcdpsk_peer_hash_);
    decoder->setBurstTransportRxEnabled(burst_transport_rx_enabled_);
    if (carrier_ldpc_interleaver_set_) decoder->setCarrierLdpcInterleaver(carrier_ldpc_interleaver_);
    if (monitor_seed_book_) decoder->setMonitorSeedBook(monitor_seed_book_);
    decoder->setMonitorCfoPrior(monitor_cfo_prior_);
    decoder->setMonitorRungLadder(monitor_rung_ladder_);
}

// The listener's waveform for the session: the wideband one the primary is not running.
void ModemEngine::configureListener(StreamingDecoder* listener, protocol::WaveformMode waveform) {
    listener->reset();
    listener->setHandshakeConfirmationPending(false);
    listener->setIdleNoiseLearning(false);  // the peer's traffic on the session waveform is not noise
    if (waveform == protocol::WaveformMode::OFDM_CHIRP) {
        // The first OFDM burst after a switch carries the full dual chirp and its descriptor names
        // the rung; the floor data mode only seeds the decoder until then.
        ModemConfig ofdm = config_;
        ofdm.modulation = Modulation::QPSK;
        ofdm.code_rate = CodeRate::R1_4;
        ofdm.use_pilots = true;
        ofdm.pilot_spacing =
            ofdm_link_adaptation::recommendedPilotSpacing(Modulation::QPSK, CodeRate::R1_4);
        listener->setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, ofdm, Modulation::QPSK,
                                       CodeRate::R1_4);
        listener->expectFullOFDMAnchorOnce();
    } else {
        // The MC-DPSK geometry a down-crossing lands on (ROBUST_MID: 8 carriers, 1024 samples per
        // symbol, DBPSK, 3 codewords); the first-frame retry reads DQPSK too.
        const auto rung = protocol::connection_policy::ladderRungForId(
            protocol::LadderRungId::ROBUST_MID);
        MultiCarrierDPSKConfig mc = mc_dpsk_config_;
        mc.num_carriers = 8;
        mc.samples_per_symbol = 1024;
        mc.bits_per_symbol = 1;
        listener->setMode(protocol::WaveformMode::MC_DPSK, /*connected=*/true);
        listener->setMCDPSKConfig(mc);
        listener->setDataMode(rung.modulation, rung.code_rate);
        listener->setFixedFrameCodewords(rung.cw_count);
    }
    if (peer_cfo_known_.load()) {
        listener->setKnownCFO(peer_cfo_hz_.load());
    }
    listener->setDualListenListener(true);
    if (StreamingDecoder* primary = streaming_decoder_.primary(); primary && primary != listener) {
        primary->setDualListenListener(false);
    }
    listener_waveform_.store(waveform, std::memory_order_release);
    LOG_MODEM(INFO, "[%s] Listener: listening for %s alongside %s", log_prefix_.c_str(),
              protocol::waveformModeToString(waveform),
              protocol::waveformModeToString(waveform_mode_));
}

// Dual-listen runs while a wideband session is connected: the listener takes the waveform the
// primary is not running.
void ModemEngine::updateDualListen() {
    const bool wideband = waveform_mode_ == protocol::WaveformMode::MC_DPSK ||
                          waveform_mode_ == protocol::WaveformMode::OFDM_CHIRP;
    // From the moment the session exists (a responder is connected once it sends CONNECT_ACK), not
    // from handshake confirmation: the responder confirms on the first frame it decodes from the
    // initiator, and if the session started on a waveform the channel cannot carry, the initiator's
    // follow crossing to the other waveform is that first frame - which only the listener hears
    // (BUG-LISTENER-WAITS-FOR-CONFIRMATION: half-open timeout after 240 s, GUI Good +5 dB).
    const bool want = connected_ && wideband;
    if (!want) {
        if (streaming_decoder_.listenerActive()) {
            // The other slot is no longer fed; its thread idles on its own condition variable.
            // Whichever slot is primary stays primary (the caller reconfigures it).
            streaming_decoder_.setListenerActive(false);
            LOG_MODEM(INFO, "[%s] Listener: listener stopped", log_prefix_.c_str());
        }
        return;
    }
    if (streaming_decoder_.listenerActive()) {
        return;
    }
    const int listener_slot = 1 - streaming_decoder_.primaryIndex();
    StreamingDecoder* listener = streaming_decoder_.slot(listener_slot);
    if (listener == nullptr) {
        streaming_decoder_.setSlot(listener_slot, std::make_unique<StreamingDecoder>());
        listener = streaming_decoder_.slot(listener_slot);
        listener->setNoiseFloorSource(&spectral_carrier_sense_);
        wireDecoderCoreCallbacks(listener);
        wireDecoderRoleCallbacks();
    }
    applyStoredDecoderSettings(listener);
    configureListener(listener, waveform_mode_ == protocol::WaveformMode::MC_DPSK
                                    ? protocol::WaveformMode::OFDM_CHIRP
                                    : protocol::WaveformMode::MC_DPSK);
    streaming_decoder_.setListenerActive(true);
    startRxListenerThread();
}

// Slot 1's decode thread: started with the second decoder and kept for the engine's life, whichever
// role the object has (slot 0's is rx_decode_thread_).
void ModemEngine::startRxListenerThread() {
    StreamingDecoder* decoder = streaming_decoder_.slot(1);
    if (decoder == nullptr || synchronous_mode_ || rx_listener_running_) {
        return;
    }
    rx_listener_running_ = true;
    rx_listener_thread_ =
        std::thread([this, decoder] { rxDecodeLoopFor(decoder, rx_listener_running_); });
}

// A listener decoded something: the peer is on the listener's waveform. Report it before the frame
// is delivered; the protocol crosses to it (Connection::noteRxWaveform), which flips the roles here
// (setWaveformMode), so the frame reaches a protocol and a primary on its own waveform.
void ModemEngine::noteListenerDelivery(StreamingDecoder* decoder) {
    (void)decoder;
    const protocol::WaveformMode waveform = listener_waveform_.load(std::memory_order_acquire);
    LOG_MODEM(INFO, "[%s] Listener: %s arrived while the session ran %s", log_prefix_.c_str(),
              protocol::waveformModeToString(waveform),
              protocol::waveformModeToString(waveform_mode_));
    if (rx_waveform_observed_cb_) {
        rx_waveform_observed_cb_(waveform);
    }
}

}  // namespace gui
}  // namespace ultra
