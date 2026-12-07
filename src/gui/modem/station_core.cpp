#include "gui/modem/station_core.hpp"

#include "diagnostics/diagnostics_recorder.hpp"
#include "protocol/connection.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"
#include "diagnostics/redaction.hpp"

#include <algorithm>
#include <cstdio>
#include <utility>

namespace ultra::gui {

namespace cp = protocol::connection_policy;
using protocol::ConnectionState;
using protocol::WaveformMode;

StationCore::StationCore(ModemEngine& modem, protocol::ProtocolEngine& protocol)
    : modem_(modem), protocol_(protocol) {}

bool StationCore::isInQsoDataFrame(const Bytes& frame) {
    const auto header = protocol::v2::parseHeader(frame);
    return header.valid && protocol::v2::isDataFrame(header.type);
}

bool StationCore::isDisconnectTeardownControlFrame(const Bytes& frame) {
    const auto header = protocol::v2::parseHeader(frame);
    return header.valid && header.seq == protocol::v2::DISCONNECT_SEQ &&
           (header.type == protocol::v2::FrameType::DISCONNECT ||
            header.type == protocol::v2::FrameType::ACK);
}

int64_t StationCore::nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void StationCore::log(const std::string& line) const {
    if (fe_.log) {
        fe_.log(line);
    } else {
        LOG_MODEM(INFO, "%s", line.c_str());
    }
}

void StationCore::install(StationFrontend frontend, ModemProtocolFrontendHooks rx_hooks) {
    fe_ = std::move(frontend);

    // Modem -> protocol: the shared binding. Every decoded frame's SNR and fading feed the tone-ACK
    // staircase (lock-free readings the ACK callback picks its symbol duration from, never the
    // ProtocolEngine: that callback runs under its mutex) before the front end's own reaction.
    {
        auto front_after_rx = std::move(rx_hooks.after_rx_data);
        rx_hooks.after_rx_data = [this, front_after_rx](const Bytes& data, float snr_db, float fading,
                                                        SNRSource snr_source, bool used_for_quality) {
            tone_ack_staircase_.noteFrame(snr_db, snr_source, fading);
            if (front_after_rx) front_after_rx(data, snr_db, fading, snr_source, used_for_quality);
        };
        wireModemToProtocol(modem_, protocol_, std::move(rx_hooks));
    }

    // BUG-MC-RETRY-SPURIOUS: the MODE_CHANGE retry deadline holds while our transmitter is keyed -
    // half-duplex: keyed time is not ACK-loss evidence.
    protocol_.setTxActiveProvider([this] { return fe_.tx_active && fe_.tx_active(); });

    // Keepalive ACK busy gate: never re-emit an ACK while a burst is arriving.
    protocol_.setChannelBusyQuery([this] {
        return modem_.channelBusyForTx() || modem_.burstAirSamplesRemaining() > 0;
    });

    protocol_.setTxDataCallback([this](const Bytes& data, bool expect_full_ofdm_anchor_after_tx) {
        const bool in_qso_data = isInQsoDataFrame(data);
        const bool disconnect_control = isDisconnectTeardownControlFrame(data);
        if (teardownActive() && !disconnect_control) {
            LOG_MODEM(WARN, "Teardown egress: dropped non-close protocol frame before encode");
            return;
        }
        auto samples = modem_.transmit(data);
        if (!samples.empty()) {
            fe_.queue_tx(samples, "TX audio", in_qso_data, disconnect_control);
            if (expect_full_ofdm_anchor_after_tx) {
                modem_.expectFullOFDMAnchorOnce();
            }
        }
    });

    protocol_.setTransmitBurstCallback([this](const std::vector<Bytes>& frames, uint16_t group_seq,
                                              uint8_t anchor_reason) {
        if (teardownActive()) {
            LOG_MODEM(WARN, "Teardown egress: dropped queued DATA burst before encode");
            return;
        }
        // The resend / mode-switch anchor belongs to this exact physical request (a shared encoder
        // latch armed before a carrier-sense deferral could leak into another burst).
        const uint8_t reason = anchor_reason & protocol::Connection::kAnchorReasonMask;
        const bool full_group_anchor = reason == protocol::Connection::kAnchorReasonResend ||
                                       reason == protocol::Connection::kAnchorReasonModeSwitch;
        BurstAnchorOptions anchor_options{
            full_group_anchor, reason != protocol::Connection::kAnchorReasonNone};
        anchor_options.steady_delivery =
            (anchor_reason & protocol::Connection::kAnchorFlagSteadyDelivery) != 0;
        const bool in_qso_data = std::any_of(frames.begin(), frames.end(),
                                             [](const Bytes& f) { return isInQsoDataFrame(f); });
        auto samples = modem_.transmitBurst(frames, group_seq, anchor_options);
        if (!samples.empty()) {
            fe_.queue_tx(samples, "TX burst audio", in_qso_data, false);
        }
    });

    protocol_.setTransmitToneBurstAckCallback(
        [this](const waveform::tone_burst_ack::ToneBurstAckPayload& payload,
               bool inbound_group_complete) { onToneBurstAck(payload, inbound_group_complete); });

    // A newly committed DATA round: arm the tone-ACK monitor for its window (replace the prior
    // round's deadline, not only extend it).
    protocol_.setArmToneBurstAckMonitorCallback(
        [this](uint32_t window_ms) { modem_.rearmToneBurstAckMonitor(window_ms); });

    // Software ALC: the peer's verdict on our level rides back on its tone ACK.
    protocol_.setDriveAdvisoryCallback([this](uint8_t advisory, uint8_t group_seq) {
        if (fe_.on_drive_advisory) fe_.on_drive_advisory(advisory, group_seq);
    });

    // A turn reversal: the first frame after we take the DATA turn carries a full chirp + LTS
    // anchor, and the yielding peer cold-acquires it.
    protocol_.setDataTurnAcquiredCallback([this] { modem_.forceNextFrameFullPreamble(); });
    protocol_.setFullOFDMAnchorExpectedCallback([this] { modem_.expectFullOFDMAnchorOnce(); });

    protocol_.setDisconnectTeardownCallback([this](bool active) { onTeardown(active); });
    protocol_.setLocalCloseCallback([this]() { onLocalClose(); });

    protocol_.setStationConnectionChangedCallback(
        [this](ConnectionState state, const std::string& info) { onConnectionChanged(state, info); });

    // A presence probe (PING), and our answer to one (PONG).
    protocol_.setPingTxCallback([this] {
        if (teardownActive()) {
            LOG_MODEM(WARN, "Teardown egress: dropped PING");
            return;
        }
        log("TX PING: Probing for remote station...");
        diagnostics::DiagnosticsRecorder::instance().emitText("protocol", "ping.tx",
                                                              "{\"kind\":\"ping\"}");
        auto samples = modem_.transmitPing();
        if (!samples.empty()) fe_.queue_tx(samples, "PING audio", false, false);
    });
    protocol_.setPingReceivedCallback([this] {
        if (teardownActive()) {
            LOG_MODEM(WARN, "Teardown egress: dropped PONG");
            return;
        }
        log("RX PING: Incoming probe, sending PONG...");
        diagnostics::DiagnosticsRecorder::instance().emitText("protocol", "ping.tx",
                                                              "{\"kind\":\"pong\"}");
        auto samples = modem_.transmitPong();
        if (!samples.empty()) fe_.queue_tx(samples, "PONG audio", false, false);
        // #70 STAGE2: we PONGed, so the initiator's CONNECT (a DATA frame) is expected next: stop
        // answering bare-chirp PINGs for one CONNECT reception, so a faded CONNECT is retried as
        // data, not re-PONGed. tick() re-arms after the window if no CONNECT came.
        modem_.setBareChirpExpected(false);
        responder_connect_expected_until_ms_.store(nowMs() + kResponderConnectExpectedMs,
                                                   std::memory_order_relaxed);
    });

    // The modem heard a PING / PONG chirp (its thread; the protocol mutex is not held).
    modem_.setPingReceivedCallback([this](float snr) {
        if (fe_.on_ping_heard) fe_.on_ping_heard(snr);
        // The call's bandwidth is this chirp's (BUG-STICKY-NARROWBAND-DETECTION): a narrowband PING /
        // PONG negotiates OFDM_NARROW, a wideband one does not, whatever an earlier call was. Only
        // while the chirp opens or answers a call (idle, probing): a stray PING heard during a
        // handshake must not re-price it. The chirp's bandwidth is the call's the modem has just set
        // from it (notePingHeard): the decoder that heard it may be the close grace's idle receiver,
        // not the primary, which the grace's end has just reset to wideband.
        const ConnectionState st = state();
        if (st == ConnectionState::DISCONNECTED || st == ConnectionState::PROBING) {
            protocol_.setNarrowbandOverride(modem_.narrowbandCall() ? WaveformMode::OFDM_NARROW
                                                                    : WaveformMode::AUTO);
        }
        protocol_.onPingReceived();
    });

    // INV-CLOSE-GRACE-PING-001: a PING the close grace's idle receiver heard ends the grace (the
    // station is then DISCONNECTED: onConnectionChanged has reset the modem for idle), and the PING
    // goes the idle path above. Called from the modem's thread with no protocol lock held.
    modem_.setCloseGracePingGate([this] { return protocol_.endCloseGraceForPing(); });

    protocol_.setDataModeChangedCallback([this](Modulation mod, CodeRate rate, int cw_count,
                                                float peer_snr_db, float peer_fading,
                                                int mc_dpsk_num_carriers,
                                                int mc_dpsk_samples_per_symbol, bool snr_is_wire) {
        // The profile on the modem's own MC-DPSK config (a fresh default config with 16-FSK at 2
        // bits per symbol sent DQPSK frames labelled 16-FSK-F, BUG-MCDPSK-REBUILD-DROPS-MODULATION).
        if (mc_dpsk_num_carriers > 0 && mc_dpsk_samples_per_symbol > 0) {
            modem_.setMCDPSKProfile(mc_dpsk_num_carriers, mc_dpsk_samples_per_symbol,
                                    (mod == Modulation::DBPSK || isMfskModulation(mod)) ? 1
                                    : mod == Modulation::D8PSK                           ? 3
                                                                                         : 2);
        }
        modem_.setDataMode(mod, rate);
        // The negotiated codeword count from the wire (CONNECT_ACK / MODE_CHANGE). Never re-enter
        // the ProtocolEngine here: its mutex is held.
        modem_.setFixedFrameCodewords(cw_count);
        if (fe_.on_data_mode_changed) {
            fe_.on_data_mode_changed(mod, rate, cw_count, peer_snr_db, peer_fading,
                                     mc_dpsk_num_carriers, mc_dpsk_samples_per_symbol, snr_is_wire);
        }
    });

    protocol_.setModeNegotiatedCallback([this](WaveformMode mode) {
        if (fe_.on_mode_negotiated) fe_.on_mode_negotiated(mode);
        modem_.setWaveformMode(mode);
    });

    // A CONNECT retry moves to the 16-FSK connect waveform (and back for the next attempt).
    protocol_.setConnectWaveformChangedCallback([this](WaveformMode mode) {
        log(std::string("CONNECT_WAVEFORM: Switching to ") +
            (mode == WaveformMode::MFSK ? "MFSK" : "DPSK") + " for connection attempts");
        modem_.setConnectWaveform(mode);
        if (fe_.on_connect_waveform_changed) fe_.on_connect_waveform_changed(mode);
    });

    protocol_.setHandshakeConfirmedCallback([this] {
        log("HANDSHAKE: Confirmed, switching to negotiated waveform");
        modem_.setHandshakeComplete(true);
    });
}

void StationCore::onConnectionChanged(ConnectionState state, const std::string& info) {
    state_.store(state, std::memory_order_relaxed);
    // The session (and any close grace in it) is over: no idle receiver beside a session that is
    // gone (tick() starts it while a grace runs). Only a flag: this may run on its own thread.
    if (state == ConnectionState::DISCONNECTED) {
        modem_.setCloseGraceReceive(false);
        modem_.setHalfOpenReceive(false);
    }
    // Any real transition out of DISCONNECTED resolves the responder's CONNECT window.
    if (state != ConnectionState::DISCONNECTED) {
        responder_connect_expected_until_ms_.store(0, std::memory_order_relaxed);
    }

    // The modem stays connected through DISCONNECTING to receive the close ACK on the session's
    // waveform, but restricted to the hardened one-codeword control geometry: a false lock on the
    // final ACK's tail must not escalate to the data geometry and hold the decoder.
    const bool modem_connected =
        state == ConnectionState::CONNECTED || state == ConnectionState::DISCONNECTING;
    modem_.setControlOnlyReceive(state == ConnectionState::DISCONNECTING || teardownActive());

    // BUG-TNC-SESSION-001: at the end of a session the capture path stops while the modem resets
    // its decoders, then what queued meanwhile is drained (a multi-second backlog would bury the
    // next session's CONNECT_ACK window).
    const bool ended_session = state == ConnectionState::DISCONNECTED && was_modem_connected_;
    if (ended_session && fe_.quiesce_input) fe_.quiesce_input(true);
    modem_.setConnected(modem_connected);
    // #70 stage 2: bare-chirp PING reception only while a bare chirp is what comes next - idle (a
    // PING) or PROBING (the PONG). CONNECTING expects a CONNECT_ACK, a data frame.
    modem_.setBareChirpExpected(state == ConnectionState::PROBING ||
                                state == ConnectionState::DISCONNECTED);
    if (ended_session && fe_.quiesce_input) fe_.quiesce_input(false);
    was_modem_connected_ = modem_connected;

    auto& diagnostics = diagnostics::DiagnosticsRecorder::instance();
    switch (state) {
    case ConnectionState::PROBING:
        diagnostics.ensureSessionActive();
        diagnostics.emitText("session", "session.state", "{\"state\":\"probing\"}");
        break;
    case ConnectionState::CONNECTING:
        diagnostics.ensureSessionActive();
        diagnostics.emitText("session", "session.state", "{\"state\":\"connecting\"}");
        break;
    case ConnectionState::CONNECTED:
        diagnostics.ensureSessionActive();
        diagnostics.emitText("session", "session.state", "{\"state\":\"connected\"}");
        break;
    case ConnectionState::DISCONNECTING:
        diagnostics.emitText("session", "session.state", "{\"state\":\"disconnecting\"}");
        break;
    case ConnectionState::DISCONNECTED: {
        // Idle: the next session starts from the connect waveform, MC-DPSK.
        modem_.setWaveformMode(WaveformMode::OFDM_CHIRP);
        modem_.setConnectWaveform(WaveformMode::MC_DPSK);
        // The call is over, a session or a handshake that never became one: the next call decides
        // its own bandwidth (BUG-STICKY-NARROWBAND-DETECTION).
        modem_.endCall();
        const std::string fields = std::string("{\"state\":\"disconnected\",\"reason\":\"") +
                                   diagnostics::jsonEscape(info) + "\"}";
        diagnostics.emitText("session", "session.state", fields.c_str());
        const auto summary = diagnostics.finishSession(info);
        if (fe_.on_session_debrief) fe_.on_session_debrief(summary);
        break;
    }
    }

    if (fe_.on_connection_changed) fe_.on_connection_changed(state, info, ended_session);
}

void StationCore::onTeardown(bool active) {
    const bool previous = teardown_active_.exchange(active, std::memory_order_acq_rel);
    modem_.setControlOnlyReceive(active);
    if (active) {
        // A deferred ACK is outside Connection's egress gate: it must not leak into the
        // responder's grace or collide with the peer's close retry.
        clearDeferredAck();
    }
    if (previous != active) {
        log(std::string("Disconnect teardown phase: ") + (active ? "entered" : "left") +
            " (control-only RX" + (active ? ", non-close App TX suppressed)" : " disabled)"));
    }
    if (fe_.on_teardown_changed) fe_.on_teardown_changed(active);
}

// This station's host closes the session. A group-boundary ACK held only while the peer's burst
// tail is on the air (the single-frame carrier sense, ~0.1 s) answers data the peer is waiting to
// hear delivered: it goes out now, ahead of the DISCONNECT, before the teardown discards held ACKs.
// The TX lead-in (150 ms) outlasts the tail it was held for. An ACK held for anything else (the
// group still arriving, decoder evidence of the peer transmitting) is not keyed over the peer.
// Without this the peer resends its delivered data into the close and its host never hears the
// session end (TNC sweep 13, Good 5 dB seed 44 `both`, BUG-LOCAL-CLOSE-DROPS-HELD-ACK).
void StationCore::onLocalClose() {
    std::vector<float> samples;
    {
        std::lock_guard<std::mutex> lk(ack_mutex_);
        if (!ack_defer_pending_ || !ack_defer_inbound_group_complete_) return;
        samples = std::move(ack_defer_samples_);
    }
    clearDeferredAck();
    if (samples.empty()) return;
    LOG_MODEM(INFO, "LISTEN-BEFORE-ACK: the host closes - the held group ACK goes ahead of the DISCONNECT");
    submitToneAck(samples);
}

void StationCore::onToneBurstAck(const waveform::tone_burst_ack::ToneBurstAckPayload& payload,
                                 bool inbound_group_complete) {
    if (teardownActive()) return;
    // §15.5 staircase: a shorter ACK at high SNR cuts the turnaround airtime, a longer one at low
    // SNR integrates more so it is not missed. Lock-free readings only (protocol mutex held). The
    // sender's monitor scans every rung, so any value decodes.
    const auto staircase = tone_ack_staircase_.choose();
    // Capped so the ACK ends before the sender's resend: the modelled cap, then the same deadline
    // from the audio time measured since the group's anchor (a receiver decoding behind live audio
    // keys later than the model budgets, BUG-ACK-OUTLIVES-RESEND).
    const uint32_t model_cap_ms = protocol_.toneAckMaxSymbolMs();
    const int64_t since_anchor_ms = modem_.msSinceLastGroupAnchor();
    const uint32_t peer_rto_ms = protocol_.toneAckPeerRtoMs();
    const uint32_t anchor_cap_ms = cp::toneAckSymbolMsCapSinceAnchor(
        since_anchor_ms, peer_rto_ms, waveform::tone_burst_ack::kTotalSymbols);
    const uint32_t symbol_ms = waveform::tone_burst_ack::capSymbolMsToRung(
        staircase.symbol_ms, std::min(model_cap_ms, anchor_cap_ms));
    LOG_MODEM(INFO,
              "ToneBurstAck staircase: symbol_ms=%u (picked %u, model cap %d, anchor cap %d: "
              "%lld ms since the group anchor, sender resend %u ms) snr_used=%.1f "
              "snr_current=%.1f src=%s fading_index=%.2f fading_present=%d",
              symbol_ms, staircase.symbol_ms,
              model_cap_ms == UINT32_MAX ? -1 : static_cast<int>(model_cap_ms),
              anchor_cap_ms == UINT32_MAX ? -1 : static_cast<int>(anchor_cap_ms),
              static_cast<long long>(since_anchor_ms), peer_rto_ms, staircase.snr_used,
              staircase.snr_current, snrSourceToString(staircase.source), staircase.fading_index,
              staircase.fading_present ? 1 : 0);
    auto samples = modem_.transmitToneBurstAck(payload, symbol_ms);
    if (samples.empty()) return;

    // LISTEN-BEFORE-ACK: keying over the sender's incoming audio blanks our own receive of the
    // group's head. Three independent inbound sensors - the carrier sense, the declared air-end of
    // the group still arriving (descriptor geometry), and fresh decoder evidence (only for an
    // asynchronous ACK: a group-boundary ACK has equally fresh evidence and is causally safe) -
    // and any of them defers the ACK to tick().
    const uint64_t air_rem = modem_.burstAirSamplesRemaining();
    const bool rx_evidence = modem_.rxSignalActive(cp::kDescriptorLostReverseTxHoldMs);
    // A group-boundary ACK answers a transmission that has ended: only a signal on the air now
    // holds it (the single-frame test; the block test still reads that transmission's tail for
    // ~0.36 s, INV-CS-SPECTRAL-001).
    const bool channel_busy = inbound_group_complete ? modem_.channelActiveForTx()
                                                     : modem_.channelBusyForTx();
    if (cp::shouldDeferToneBurstAck(channel_busy, air_rem, rx_evidence, inbound_group_complete)) {
        const uint32_t air_rem_ms = static_cast<uint32_t>(air_rem / 48);  // 48 kHz
        const uint32_t defer_ms = cp::deferredToneAckBudgetMs(air_rem);
        LOG_MODEM(INFO, "ToneBurstAck: deferring up to %u ms (%s%s%u ms of burst still arriving)",
                  defer_ms,
                  channel_busy ? "channel busy; " : (rx_evidence ? "decoder RX evidence; " : ""),
                  air_rem > 0 ? "" : "no ", air_rem_ms);
        std::lock_guard<std::mutex> lk(ack_mutex_);
        ack_defer_samples_ = std::move(samples);
        ack_defer_deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(defer_ms);
        // A newer cumulative ACK replaces the pending one and starts its quiet confirmation over.
        ack_defer_quiet_ticks_ = 0;
        ack_defer_inbound_group_complete_ = inbound_group_complete;
        // The decode that produced this ACK: only substantive evidence NEWER than it says the peer
        // is still transmitting - unless the ACK is the backstop timer's re-confirm, which keeps the
        // age rule (INV-TONE-ACK-005, BUG-BACKSTOP-RACES-RTO).
        ack_defer_armed_substantive_ms_ = modem_.lastRxSubstantiveMs();
        ack_defer_timer_reconfirm_ =
            cp::toneAckIsTimerReconfirm(nowMs(), modem_.lastAnchoredBackstopMs());
        ack_defer_pending_ = true;
        return;
    }
    // A causally safe group-boundary ACK supersedes an older deferred one (it would key stale
    // cumulative state after this one).
    clearDeferredAck();
    submitToneAck(samples);
}

void StationCore::submitToneAck(const std::vector<float>& samples) {
    if (teardownActive()) {
        clearDeferredAck();
        return;
    }
    if (fe_.queue_tx(samples, "TX tone-burst ACK audio", false, false)) {
        // Later and authoritative: listen-before-ACK may defer, supersede or drop a rendered ACK
        // before it reaches the transmitter.
        LOG_MODEM(INFO, "TX-AUDIO-COMMIT: tone-ack source=primary samples=%zu", samples.size());
    }
}

void StationCore::clearDeferredAck() {
    std::lock_guard<std::mutex> lk(ack_mutex_);
    ack_defer_pending_ = false;
    ack_defer_samples_.clear();
    ack_defer_deadline_ = {};
    ack_defer_quiet_ticks_ = 0;
    ack_defer_inbound_group_complete_ = false;
}

void StationCore::tick() {
    // #70 STAGE2 re-arm: we PONGed but no CONNECT came within the window (still DISCONNECTED):
    // answer bare-chirp PINGs again (a spurious PONG must not leave us deaf).
    const int64_t deadline = responder_connect_expected_until_ms_.load(std::memory_order_relaxed);
    if (deadline != 0 && nowMs() >= deadline) {
        responder_connect_expected_until_ms_.store(0, std::memory_order_relaxed);
        if (state() == ConnectionState::DISCONNECTED) {
            modem_.setBareChirpExpected(true);
        }
    }
    // INV-CLOSE-GRACE-PING-001: while a close grace runs (the peer's DISCONNECT is in hand and only a
    // repeat of it is still answered), the station hears PINGs too - the modem's idle receiver beside
    // the session's control receiver. Polled here, outside the protocol lock: a crossed close enters
    // its grace while the teardown phase is already on, so no teardown edge marks it. One tick late at
    // most; the grace's end stops it at once (onConnectionChanged).
    const bool grace = protocol_.closeGraceActive();
    if (grace != modem_.closeGraceReceiveActive()) modem_.setCloseGraceReceive(grace);
    // INV-HANDSHAKE-HALFOPEN-001: a 500 Hz responder whose CONNECT_ACK is unconfirmed hears its
    // caller's repeated CONNECT on the idle receiver - the session's decoders cannot (its anchor chirp
    // is not the handshake's). Wideband sessions read the retry on their own decoders.
    const bool half_open = protocol_.awaitingConnectAckConfirmation() &&
                           modem_.getWaveformMode() == WaveformMode::OFDM_NARROW;
    if (half_open != modem_.halfOpenReceiveActive()) modem_.setHalfOpenReceive(half_open);
    maybeFireDeferredAck();
}

// Listen-before-ACK poll: a deferred ACK keys after confirmed quiet. At the deadline, energy-only
// busy goes through (a mislearned CCA floor), decoder / geometry evidence drops the stale ACK rather
// than key over the sender (half duplex).
void StationCore::maybeFireDeferredAck() {
    if (teardownActive()) {
        clearDeferredAck();
        return;
    }
    {
        std::lock_guard<std::mutex> lk(ack_mutex_);
        if (!ack_defer_pending_) return;
    }
    // The resend deadline's inputs, read with no core lock held (the engine takes its own mutex and
    // the ACK callback takes ack_mutex_ under it, so never the other way round).
    const uint32_t peer_resend_ms = protocol_.expectedPeerResendMs();
    const int64_t since_anchor_ms = modem_.msSinceLastGroupAnchor();
    std::vector<float> send;
    bool deadline_with_busy = false;
    {
        std::lock_guard<std::mutex> lk(ack_mutex_);
        if (!ack_defer_pending_) return;
        if (state() != ConnectionState::CONNECTED) {
            ack_defer_pending_ = false;  // the session ended: moot
            ack_defer_samples_.clear();
            ack_defer_inbound_group_complete_ = false;
            return;
        }
        // BUG-DEFERRED-ACK-INTO-RESEND: keyed now, would it still be on the air at the sender's
        // resend? Nobody would hear it, and it blanks our receive of the resend's head. A
        // physically complete group's ACK keeps its own timing.
        if (!ack_defer_inbound_group_complete_ &&
            cp::deferredToneAckCannotEndBeforeResend(
                since_anchor_ms, static_cast<uint32_t>(ack_defer_samples_.size() / 48),
                peer_resend_ms)) {
            ack_defer_pending_ = false;
            ack_defer_samples_.clear();
            ack_defer_quiet_ticks_ = 0;
            char buf[200];
            std::snprintf(buf, sizeof(buf),
                          "LISTEN-BEFORE-ACK: the ACK could no longer end before the sender's resend "
                          "(%lld ms after the group's anchor, resend %u ms after key-up) — DROPPED",
                          static_cast<long long>(since_anchor_ms), peer_resend_ms);
            log(buf);
            return;
        }
        // Quiet on every sensor for 3 consecutive ticks sends (one quiet sample races a fade null).
        // Decoder evidence = substantive evidence NEWER than the decode that produced this ACK
        // (BUG-ASYNC-ACK-ALWAYS-DROPPED).
        const bool new_inbound = cp::deferredToneAckSeesNewInbound(
            ack_defer_inbound_group_complete_, ack_defer_timer_reconfirm_,
            modem_.lastRxSubstantiveMs(), ack_defer_armed_substantive_ms_,
            modem_.rxSignalActive(cp::kDescriptorLostReverseTxHoldMs));
        const bool air_arriving = modem_.burstAirSamplesRemaining() > 0;  // geometric gate
        const bool channel_busy = ack_defer_inbound_group_complete_
                                      ? modem_.channelActiveForTx()
                                      : modem_.channelBusyForTx();
        if (channel_busy || new_inbound || air_arriving) {
            ack_defer_quiet_ticks_ = 0;
        } else {
            ++ack_defer_quiet_ticks_;
        }
        const auto action =
            cp::decideDeferredToneAck(air_arriving, channel_busy, new_inbound, ack_defer_quiet_ticks_,
                                      std::chrono::steady_clock::now() >= ack_defer_deadline_);
        if (action == cp::DeferredAckAction::HOLD) return;
        ack_defer_pending_ = false;
        ack_defer_quiet_ticks_ = 0;
        ack_defer_inbound_group_complete_ = false;
        if (action == cp::DeferredAckAction::DROP) {
            ack_defer_samples_.clear();
            log("LISTEN-BEFORE-ACK: inbound signal (new decoder evidence/declared airtime) through "
                "the defer window — ACK DROPPED (RTO covers)");
            return;
        }
        deadline_with_busy = channel_busy;
        send.swap(ack_defer_samples_);
    }
    log(deadline_with_busy ? "LISTEN-BEFORE-ACK: deadline with carrier-sense-only busy (no decoder "
                             "evidence = ambient noise) — sending ACK"
                           : "LISTEN-BEFORE-ACK: channel clear (confirmed) — sending deferred ACK");
    submitToneAck(send);
}

}  // namespace ultra::gui
