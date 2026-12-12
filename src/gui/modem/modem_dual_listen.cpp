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

// A receive decoder for a slot (INV-DECODER-CALLBACKS-001, H1): its callbacks are installed here,
// before any thread runs it, and never again. Each one decides at CALL time what varies - the
// decoder's role (streaming_decoder_.isPrimary: a role flip moves no callback) and the engine's
// target the protocol installed (CallbackSlot, read when called) - so nothing reassigns a
// std::function a decode thread may be calling. Until 2026-12-11 every protocol setter and the
// listener's creation re-ran the role wiring on every slot, the running primary's included.
std::unique_ptr<StreamingDecoder> ModemEngine::makeRxDecoder() {
    auto decoder = std::make_unique<StreamingDecoder>();
    decoder->setStationClock(&clock_);
    decoder->setNoiseFloorSource(&spectral_carrier_sense_);
    installDecoderCallbacks(decoder.get());
    return decoder;
}

// The callbacks every decoder slot gets. A decoder that is not the
// primary - dual-listen's listener on the other waveform - delivers only what decoded: its failures
// are locks on the other waveform's identical chirp, not this session's evidence. Before a
// listener's frame or group is delivered, the engine reports its waveform (noteListenerDelivery), so
// the protocol switches to it first. The protocol's failure reports come only from the primary.
// Called by makeRxDecoder only, on a decoder no thread runs yet.
void ModemEngine::installDecoderCallbacks(StreamingDecoder* decoder) {
    // Capture (this decode thread): the decoder-side facts of a decoded frame; its delivery - the
    // role rules, the session-state writes, the event - is dispatchFrame's (INV-RX-THREAD-001).
    decoder->setFrameCallback([this, decoder](const DecodeResult& result) {
        const bool delivered = result.success && !result.frame_data.empty();
        if (delivered && result.physical_turn_complete) {
            // The peer's turn is over: the other decoder's provisional air gate guards nothing
            // (BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK) - drop it before this frame's ACK is decided.
            for (int i = 0; i < 2; ++i) {
                StreamingDecoder* other = streaming_decoder_.slot(i);
                if (other != nullptr && other != decoder) other->notePeerTurnCompletedElsewhere();
            }
        }
        // A listener's failures never reach the session (dispatchFrame drops them too).
        if (!delivered && !streaming_decoder_.isPrimary(decoder)) return;
        // Update SNR/sync stats before delivering frame so downstream callbacks
        // (ProtocolEngine via raw_data_callback_) read fresh channel estimates.
        updateStats([&](LoopbackStats& s) {
            copyDecodeSnrMetrics(s, result);
            s.synced = result.success;
        });
        PendingRx item = captureRx(PendingRx::Kind::Frame, decoder);
        item.result = result;
        postRx(std::move(item));
    });

    // A present frame that failed (the decoder's own presence proof; setFrameFailedCallback): its
    // own evidence, for the class decision's unbiased pool (INV-RX-EVENT-001; no consumer yet). The
    // frame callback above only ever sees decoded frames: until 2026-12-11 its failure branch (the
    // decode.fail journal line) never ran. A listener's failures are locks on the other waveform's
    // identical chirp, not this session's evidence.
    decoder->setFrameFailedCallback([this, decoder](const DecodeResult& result) {
        PendingRx item = captureRx(PendingRx::Kind::FrameFailed, decoder);
        item.result = result;
        postRx(std::move(item));
    });

    // §14.27: forward a decoded interleaved burst (delivered as a unit) to the
    // protocol layer's burst transport. Only fires when burst-transport RX is
    // enabled on the decoder.
    decoder->setBurstGroupCallback(
        [this, decoder](uint16_t group_seq, const std::vector<Bytes>& frames, bool all_ok,
                        float quality, uint16_t frame_mask,
                        uint8_t group_size, bool geometry_proven) {
            // An empty group on the listener is the other waveform's chirp (dispatchRx drops it).
            if (!streaming_decoder_.isPrimary(decoder) && !all_ok && frame_mask == 0) return;
            updateStats([&](LoopbackStats& s) { s.synced = all_ok; });
            journalBurstGroupFrames(*decoder, group_seq, frame_mask, group_size);
            // The group's evidence, read now off the decoder that delivered it (INV-RX-EVENT-001):
            // its per-member metrics (groupDecoder() in this scope), its broadband reading and level
            // verdict. Delivered by the dispatcher (INV-RX-THREAD-001), which runs the role rules.
            PendingRx item = captureRx(PendingRx::Kind::Group, decoder);
            const ModemEngine* const outer_engine = t_group_engine_;
            StreamingDecoder* const outer_decoder = t_group_decoder_;
            t_group_engine_ = this;
            t_group_decoder_ = decoder;
            rx_event::Group group;
            group.rx_ms = item.emit_ms;
            group.group_seq = group_seq;
            group.frames = frames;
            group.all_ok = all_ok;
            group.quality = quality;
            group.frame_mask = frame_mask;
            group.group_size = group_size;
            group.geometry_proven = geometry_proven;
            group.fading_index = getGroupFadingIndex();
            group.ofdm_measured = decoder->hasLastOFDMBroadbandSNREstimate();
            if (group.ofdm_measured) {
                group.snr_db = decoder->getLastOFDMBroadbandSNREstimate();
                group.snr_source = SNRSource::OFDM_BROADBAND;
            } else {
                const LoopbackStats stats = getStats();
                group.snr_db = stats.snr_db;
                group.snr_source = stats.snr_source;
            }
            // Each member's evidence (the decoder's per-member readings, finalizeGroupEvmSnr: one
            // slot per physical member, all five the same length).
            const std::vector<snr_scale::ChannelSnr> channel = getLastGroupChannelSnrFrames();
            const std::vector<float> evm = getLastGroupEvmSnrFrames();
            const std::vector<FrameCarrierReadings> carriers = getLastGroupFrameCarriers();
            const std::vector<float> temporal_cv = getLastGroupTemporalCvFrames();
            const std::vector<FadingEvidence> fading = getLastGroupFadingEvidenceFrames();
            group.members.resize(fading.size());
            for (size_t i = 0; i < group.members.size(); ++i) {
                rx_event::FrameEvidence& m = group.members[i];
                m.decoder = item.source_primary ? rx_event::FrameEvidence::Decoder::Primary
                                                : rx_event::FrameEvidence::Decoder::Listener;
                m.rx_ms = item.emit_ms;
                m.decoded = i < 16 && ((frame_mask >> i) & 1u) != 0;
                m.fading = fading[i];
                if (i < channel.size()) m.channel = channel[i];
                if (i < evm.size()) m.evm_snr_db = evm[i];
                if (i < carriers.size()) m.carriers = carriers[i];
                if (i < temporal_cv.size()) m.temporal_cv = temporal_cv[i];
            }
            group.level_verdict = decoder->getRxLevelVerdict();
            group.level_verdict_seq = decoder->getRxLevelVerdictSeq();
            item.event = std::move(group);
            // Inline (synchronous mode) the delivery runs in this scope too.
            postRx(std::move(item));
            t_group_engine_ = outer_engine;
            t_group_decoder_ = outer_decoder;
        });

    decoder->setDataSyncAcceptedCallback([this, decoder](float sync_correlation) {
        postRxEvent(decoder, rx_event::DataSyncAccepted{sync_correlation}, /*primary_only=*/true);
    });

    // The protocol's decoder callbacks: the failure reports only from the primary.
    decoder->setAnchoredBurstNoGroupCallback([this, decoder](bool payload_seen) {
        postRxEvent(decoder, rx_event::AnchoredNoGroup{payload_seen}, true);
    });
    decoder->setMcDpskMarginCallback([this, decoder](bool upper_rung_margin) {
        postRxEvent(decoder, rx_event::McDpskMargin{upper_rung_margin}, true);
    });
    decoder->setMcDpskGeometryCallback([this, decoder](int cw_count) {
        postRxEvent(decoder, rx_event::McDpskGeometry{cw_count}, true);
    });
    decoder->setMcDpskFrameLostCallback([this, decoder](int modulation) {
        postRxEvent(decoder, rx_event::McDpskFrameLost{modulation}, true);
    });
    // Any decoder that delivered the burst's frames: a listener's delivery moves the session
    // to its waveform (noteListenerDelivery), and those frames want their ACK as much.
    decoder->setMcDpskBurstTailLostCallback([this, decoder](int frames_delivered) {
        postRxEvent(decoder, rx_event::McDpskBurstTailLost{frames_delivered}, false);
    });
    decoder->setBurstOutcomeUnknownCallback([this, decoder]() {
        postRxEvent(decoder, rx_event::BurstOutcomeUnknown{}, true);
    });
    decoder->setDescriptorModeChangeCallback(
        [this, decoder](Modulation mod, CodeRate rate, int cw_per_frame) {
            postRxEvent(decoder, rx_event::DescriptorModeChange{mod, rate, cw_per_frame}, true);
        });
    // From every decoder (INV-DESC-WINDOW-001: the session has one ARQ).
    decoder->setBurstWindowAnchorCallback([this, decoder](uint8_t epoch, uint16_t base_low) {
        postRxEvent(decoder, rx_event::BurstWindowAnchor{epoch, base_low}, false);
    });
    // Dual-listen chirp hint: the MC-DPSK listener's chirp lock tells the OFDM primary where a
    // full-chirp frame began (its structure-only group search does not look for chirps).
    // A connected MC-DPSK decoder's chirp lock hints the OTHER decoder of the pair when that
    // one runs wide OFDM (primary or listener: after a receiver-commanded crossing the OFDM
    // decoder is the listener, and the sender's next OFDM group can still arrive on it).
    decoder->setChirpLockCallback([this, decoder](size_t samples_ago) {
        // The receiving decoder uses the hint only while its own mode (read on its own thread)
        // is connected wide OFDM, so no cross-thread mode read here.
        if (!streaming_decoder_.listenerActive()) return;
        for (int i = 0; i < 2; ++i) {
            StreamingDecoder* other = streaming_decoder_.slot(i);
            if (other && other != decoder) other->noteExternalChirpAnchor(samples_ago);
        }
    });
}

// ============================================================================
// THE IDLE RECEIVER BESIDE A SESSION (INV-CLOSE-GRACE-CALL-001, INV-HANDSHAKE-HALFOPEN-001)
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
    d->setMode(protocol::WaveformMode::MC_DPSK, /*connected=*/false);
    d->setMCDPSKConfig(mc_dpsk_config_);
    d->setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    d->endCallBandwidth();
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
        idle_rx_->setStationClock(&clock_);
        idle_rx_->setRealTimeAudio(rx_real_time_audio_.load());
        idle_rx_->setNoiseFloorSource(&spectral_carrier_sense_);
        idle_rx_->setLogPrefix(log_prefix_.str() + "/idle");
        // Every decoded result passes onIdleReceiverFrame, which keeps what a reason asks for.
        idle_rx_->setFrameCallback([this](const DecodeResult& r) { onIdleReceiverFrame(r); });
    }
    if (!idleReceiverActive()) configureIdleReceiver();
    reason.store(true, std::memory_order_release);
    startRxIdleThread();
    LOG_MODEM(INFO, "[%s] %s: idle receiver listening for %s beside the session's %s",
              log_prefix_.c_str(), why, &reason == &idle_rx_half_open_ ? "the caller's CONNECT" : "calls",
              protocol::waveformModeToString(waveform_mode_));
}

// The idle receiver's thread: a decoded frame is captured with what its delivery reads off the idle
// decoder, and delivered by the dispatcher (INV-RX-THREAD-001), in order with the session's outcomes:
// the close-grace gate asks the protocol, which must have seen everything decoded before it.
void ModemEngine::onIdleReceiverFrame(const DecodeResult& r) {
    if (!r.success) return;  // frames are the session decoders' to deliver
    if (r.frame_type != v2::FrameType::CONNECT) return;
    PendingRx item = captureRx(PendingRx::Kind::IdleFrame, idle_rx_.get());
    item.result = r;
    postRx(std::move(item));
}

void ModemEngine::dispatchIdleFrame(PendingRx& item) {
    const DecodeResult& r = item.result;
    if (r.frame_type == v2::FrameType::CONNECT && idle_rx_half_open_.load(std::memory_order_acquire)) {
        // The caller repeats the CONNECT whose ACK it missed: delivered as the session's decoders
        // would deliver it, mirroring its framing for the replayed ACK (as installDecoderCallbacks).
        LOG_MODEM(INFO, "[%s/idle] Half-open: CONNECT heard beside the %s session (SNR %.1f dB)",
                  log_prefix_.c_str(), protocol::waveformModeToString(waveform_mode_), r.snr_db);
        peer_handshake_mfsk_.store(r.handshake_mfsk, std::memory_order_relaxed);
        peer_handshake_fast_.store(r.handshake_fast, std::memory_order_relaxed);
        deliverIdleReceiverFrame(item);
        return;
    }
    if (r.frame_type != v2::FrameType::CONNECT || !idle_rx_close_grace_.load(std::memory_order_acquire)) {
        return;
    }
    // A CRC-verified CONNECT: its sender is idle (the peer's repeated DISCONNECT cannot pass for
    // one), so the grace ends when it calls this station (the gate checks the destination).
    const auto cf = v2::ConnectFrame::deserialize(r.frame_data);
    if (!cf) return;
    const bool narrow = item.detected_bandwidth == BandwidthMode::NARROW;
    LOG_MODEM(INFO, "[%s/idle] Close grace: %s CONNECT heard (SNR %.1f dB) - its sender is idle",
              log_prefix_.c_str(), narrow ? "narrowband" : "wideband", r.snr_db);
    // The grace ends first (the session's end resets the call's bandwidth and the CFO reference);
    // then the CONNECT is an idle station's, on its own chirp's bandwidth.
    const auto call_gate = close_grace_call_gate_.get();
    if (!call_gate || !(*call_gate)(cf->dst_hash)) {
        LOG_MODEM(INFO, "[%s/idle] Close grace: not a call to this station, or the station is not "
                        "idle - CONNECT dropped",
                  log_prefix_.c_str());
        return;
    }
    setCallNarrowband(narrow);
    if (std::isfinite(r.cfo_hz)) {
        peer_cfo_hz_ = r.cfo_hz;
        peer_cfo_known_ = true;
    }
    peer_handshake_mfsk_.store(r.handshake_mfsk, std::memory_order_relaxed);
    peer_handshake_fast_.store(r.handshake_fast, std::memory_order_relaxed);
    deliverIdleReceiverFrame(item);
}

// A frame the idle receiver decoded, delivered with the evidence a session decoder's frame carries
// (installDecoderCallbacks): the frame's SNR reading and the idle receiver's fading reading ride the
// frame (deliverFrame), its physical reading goes to the primary decoder's ring. Delivered without them, a CONNECT that ended the close
// grace was negotiated on a 0 dB "none" reading - the primary decoder had just been reset for idle -
// and every such call opened on MC-DPSK 16-FSK-F at 28 dB. After the grace
// the primary is fresh, so its physical-SNR ring then holds exactly this CONNECT's reading, as when
// it decodes an idle CONNECT itself.
void ModemEngine::deliverIdleReceiverFrame(const PendingRx& item) {
    const DecodeResult& r = item.result;
    updateStats([&](LoopbackStats& s) {
        copyDecodeSnrMetrics(s, r);
        s.synced = true;
    });
    if (r.has_physical_snr_db && std::isfinite(r.physical_snr_db) && streaming_decoder_) {
        streaming_decoder_->notePhysicalSnrSample(mcDpskPhysicalSampleOf(r, r.physical_snr_db));
    }
    if (const auto observer = decode_observer_.get()) (*observer)(r);
    // The idle receiver decoded it: its fading reading rides the frame (the session decoder's was reset
    // by the close, BUG-IDLE-RECEIVER-CONNECT-NO-FADING).
    if (deliverFrame(r, item)) notifyFrameParsed(r.frame_data, r.frame_type);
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
    if (!idle_rx_ || synchronous_mode_ || rx_idle_running_ || rx_shutdown_) return;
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

void ModemEngine::setRealTimeAudioForTesting(bool on) {
    rx_real_time_audio_.store(on);
    for (int slot = 0; slot < 2; ++slot) {
        if (StreamingDecoder* decoder = streaming_decoder_.slot(slot)) decoder->setRealTimeAudio(on);
    }
    // The idle receiver is built (unlocked) on the protocol thread; it reads the flag when it is.
}

void ModemEngine::applyStoredDecoderSettings(StreamingDecoder* decoder) {
    decoder->setRealTimeAudio(rx_real_time_audio_.load());
    decoder->setLogPrefix(decoder == streaming_decoder_.slot(1) ? log_prefix_.str() + "/listen"
                                                                 : log_prefix_.str());
    if (soft_combine_buffer_) decoder->setSoftCombineBuffer(soft_combine_buffer_);
    if (tone_ack_cb_) decoder->setToneBurstAckCallback(tone_ack_cb_);
    if (tone_ack_predicate_) decoder->setToneBurstAckAcceptancePredicate(tone_ack_predicate_);
    if (tone_ack_span_provider_) decoder->setToneBurstAckInFlightSpanProvider(tone_ack_span_provider_);
    decoder->setMcDpskSessionAddresses(mcdpsk_local_hash_.load(), mcdpsk_peer_hash_.load());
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
        // Created with its callbacks; its decode thread starts below (startRxListenerThread).
        streaming_decoder_.setSlot(listener_slot, makeRxDecoder());
        listener = streaming_decoder_.slot(listener_slot);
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
    if (decoder == nullptr || synchronous_mode_ || rx_listener_running_ || rx_shutdown_) {
        return;
    }
    rx_listener_running_ = true;
    rx_listener_thread_ =
        std::thread([this, decoder] { rxDecodeLoopFor(decoder, rx_listener_running_); });
}

// ============================================================================
// DELIVERY (the receiver's dispatcher, or inline in synchronous mode; INV-RX-THREAD-001)
// ============================================================================

ModemEngine::PendingRx ModemEngine::captureRx(PendingRx::Kind kind, StreamingDecoder* source) const {
    PendingRx item;
    item.kind = kind;
    item.source = source;
    item.emit_ms = clock_.ms();
    item.source_primary = streaming_decoder_.isPrimary(source);
    if (source != nullptr) {
        item.source_resets = source->explicitResets();
        item.detected_bandwidth = source->getDetectedBandwidth();
        item.source_fading_valid = source->hasLastFadingIndex();
        if (item.source_fading_valid) item.source_fading = source->getLastFadingIndex();
        item.doppler_score = source->getLastDopplerCoherenceScore();
        item.doppler_hz = source->getLastMeasuredDopplerHz();
        item.doppler_valid = source->getLastDopplerCoherenceValid();
        item.source_substantive_ms = source->lastRxSubstantiveMs();
        item.source_backstop_ms = source->lastAnchoredBackstopMs();
    }
    item.rx_sample = clock_.samples();
    if (const StreamingDecoder* primary = streaming_decoder_.primary()) {
        item.primary_substantive_ms = primary->lastRxSubstantiveMs();
        item.primary_backstop_ms = primary->lastAnchoredBackstopMs();
    } else {
        item.primary_substantive_ms = item.primary_backstop_ms = -1000000;
    }
    return item;
}

void ModemEngine::postRxEvent(StreamingDecoder* source, rx_event::RxEvent event, bool primary_only) {
    PendingRx item = captureRx(PendingRx::Kind::Event, source);
    item.primary_only = primary_only;
    item.event = std::move(event);
    postRx(std::move(item));
}

void ModemEngine::dispatchRx(PendingRx& item) {
    // An outcome of audio a reset has since discarded (the reset came with an earlier outcome's
    // delivery): never delivered, as when delivery ran inside the decode pass the reset abandoned.
    if (item.source != nullptr && item.source->explicitResets() != item.source_resets) {
        LOG_MODEM(DEBUG, "[%s] RX dispatch: an outcome captured before a decoder reset - dropped",
                  log_prefix_.c_str());
        return;
    }
    if (item.kind == PendingRx::Kind::IdleFrame) {
        dispatchIdleFrame(item);
        return;
    }
    // The decode stamps the delivery answers with are the primary's as of capture, the primary
    // being the decoder that is primary once the role rules below have run.
    RxDispatchStamps stamps;
    stamps.engine = this;
    stamps.emit_ms = item.emit_ms;
    const auto setStamps = [&] {
        const bool from_source = streaming_decoder_.isPrimary(item.source);
        stamps.substantive_ms = from_source ? item.source_substantive_ms : item.primary_substantive_ms;
        stamps.backstop_ms = from_source ? item.source_backstop_ms : item.primary_backstop_ms;
    };
    setStamps();
    RxDispatchStamps* const outer = t_rx_dispatch_;
    t_rx_dispatch_ = &stamps;
    switch (item.kind) {
        case PendingRx::Kind::Frame:
            dispatchFrame(item);
            break;
        case PendingRx::Kind::FrameFailed: {
            // A listener's failures are locks on the other waveform's identical chirp.
            if (!streaming_decoder_.isPrimary(item.source)) break;
            const DecodeResult& result = item.result;
            char fields[224];
            std::snprintf(fields, sizeof(fields),
                          "{\"cw_ok\":%d,\"cw_failed\":%d,\"snr_db\":%.1f,"
                          "\"snr_source\":\"%s\",\"mcdpsk\":%d}",
                          result.codewords_ok, result.codewords_failed, result.snr_db,
                          snrSourceToString(result.snr_source), result.decoded_mcdpsk ? 1 : 0);
            ultra::diagnostics::DiagnosticsRecorder::instance().emitText("phy", "decode.fail", fields);
            rx_event::FrameFailed failed;
            failed.evidence = frameEvidenceOf(result);
            failed.evidence.decoded = false;
            failed.evidence.rx_ms = item.emit_ms;
            failed.evidence.decoder = rx_event::FrameEvidence::Decoder::Primary;  // checked above
            emitRxEvent(failed);
            break;
        }
        case PendingRx::Kind::Group: {
            const auto& group = std::get<rx_event::Group>(item.event);
            if (!streaming_decoder_.isPrimary(item.source)) {
                // An empty group on the listener: the other waveform's chirp.
                if (!group.all_ok && group.frame_mask == 0) break;
                noteListenerDelivery(item.source);
                setStamps();
            }
            // In synchronous mode the views still read the group accessors in the group's scope.
            const ModemEngine* const outer_engine = t_group_engine_;
            StreamingDecoder* const outer_decoder = t_group_decoder_;
            t_group_engine_ = this;
            t_group_decoder_ = item.source;
            emitRxEvent(item.event);
            t_group_engine_ = outer_engine;
            t_group_decoder_ = outer_decoder;
            // After the protocol's reaction, as when the group was delivered in the decode pass: a
            // reply rendered in it times the peer's release from the evidence before this group.
            last_rx_complete_ms_ = clock_.ms();
            break;
        }
        case PendingRx::Kind::Event:
            if (item.primary_only && !streaming_decoder_.isPrimary(item.source)) break;
            emitRxEvent(item.event);
            break;
        case PendingRx::Kind::IdleFrame:
            break;
    }
    t_rx_dispatch_ = outer;
}

void ModemEngine::dispatchFrame(PendingRx& item) {
    const DecodeResult& result = item.result;
    const bool delivered = result.success && !result.frame_data.empty();
    if (!streaming_decoder_.isPrimary(item.source)) {
        if (!delivered) return;
        // DATA on the other waveform is the peer's traffic moving there; a control frame is
        // delivered as it came (a late repeat must not move the session).
        if (v2::isDataFrame(result.frame_type)) {
            noteListenerDelivery(item.source);
            // The listener's frame moved the session: the stamps are its decoder's now.
            if (t_rx_dispatch_ != nullptr && streaming_decoder_.isPrimary(item.source)) {
                t_rx_dispatch_->substantive_ms = item.source_substantive_ms;
                t_rx_dispatch_->backstop_ms = item.source_backstop_ms;
            }
        }
    }
    // Only a frame of this station's peer sets the peer's CFO and handshake state (H8).
    const bool peer_evidence = delivered && framePeerEvidence(result);
    if (delivered) {
        // The peer's CFO, from this frame, before it is delivered: delivering the CONNECT (or
        // CONNECT_ACK) enters the session, and setConnected seeds the decoders' session CFO
        // from peer_cfo_hz_ inside this call. Saved after delivery, every session would be
        // seeded from the frame BEFORE the one that completed the handshake
        // (BUG-HANDSHAKE-CFO-SEED-STALE: a 0.71-correlation PING read 5.95 Hz on a 7.30 Hz link,
        // and the 1 Hz connected clamp then rejects every later 7.30 Hz chirp). Only an LDPC-verified frame speaks for the peer: a failed
        // decode's chirp may be a false lock.
        // A measured 0 Hz is a measurement: well-calibrated rigs sit within a fraction of a hertz,
        // and a magnitude test here (or at the two seeding sites) would leave such a session with
        // no reference at all (BUG-PEER-CFO-ZERO-SENTINEL).
        if (peer_evidence && std::isfinite(result.cfo_hz)) {
            peer_cfo_hz_ = result.cfo_hz;
            peer_cfo_known_ = true;
        }
        if (peer_evidence && (result.frame_type == v2::FrameType::CONNECT ||
                              result.frame_type == v2::FrameType::CONNECT_ACK ||
                              result.frame_type == v2::FrameType::CONNECT_NAK)) {
            // A handshake frame heard while not connected names the call's bandwidth, before the
            // reply is built inside this delivery: the CONNECT opens the call on its chirp's
            // bandwidth, and the CONNECT_ACK / CONNECT_NAK answers on the caller's.
            if (!connected_ && streaming_decoder_.isPrimary(item.source)) {
                setCallNarrowband(item.detected_bandwidth == BandwidthMode::NARROW);
            }
            peer_handshake_mfsk_.store(result.handshake_mfsk, std::memory_order_relaxed);
            peer_handshake_fast_.store(result.handshake_fast, std::memory_order_relaxed);
            if (result.frame_type != v2::FrameType::CONNECT) {
                handshake_connect_tx_count_.store(0, std::memory_order_relaxed);
            }
        }
        if (const auto observer = decode_observer_.get()) (*observer)(result);
        if (deliverFrame(result, item)) {
            notifyFrameParsed(result.frame_data, result.frame_type);
        }
    }
    // After the protocol's reaction (see the Group case in dispatchRx).
    last_rx_complete_ms_ = clock_.ms();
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
    emitRxEvent(rx_event::WaveformObserved{waveform});
}

}  // namespace gui
}  // namespace ultra
