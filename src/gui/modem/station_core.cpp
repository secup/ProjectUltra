#include "gui/modem/station_core.hpp"

#include "gui/modem/station_action.hpp"
#include "gui/modem/monitor_utc.hpp"

#include "diagnostics/diagnostics_recorder.hpp"
#include "protocol/connection.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"
#include "diagnostics/redaction.hpp"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <utility>

namespace ultra::gui {

namespace cp = protocol::connection_policy;
using protocol::ConnectionState;
using protocol::WaveformMode;

StationCore::StationCore(ModemEngine& modem, protocol::ProtocolEngine& protocol)
    : modem_(modem), protocol_(protocol) {}

// INV-RX-SHUTDOWN-001 (BUG-RX-SINK-SHUTDOWN-UAF): no delivery may run on this station's hooks or on a
// protocol declared after the modem once this returns. No StationCore lock is held here: the delivery
// in flight, which stopReceiving waits for, may take one.
StationCore::~StationCore() {
    modem_.stopReceiving();
    // Every hook install() gave the protocol and the modem captures this station: none outlives it
    // (INV-RX-SHUTDOWN-001). A protocol driven after its station dies (an abort, a timer) finds its
    // callbacks unset, never a dead station; its clock falls back to the system's steady clock. No
    // lock is held here, and the receiver is stopped: nothing calls these hooks while they change.
    protocol_.setArmToneBurstAckMonitorCallback(nullptr);
    protocol_.setChannelBusyQuery(nullptr);
    protocol_.setConnectWaveformChangedCallback(nullptr);
    protocol_.setDataModeChangedCallback(nullptr);
    protocol_.setDataTurnAcquiredCallback(nullptr);
    protocol_.setDisconnectTeardownCallback(nullptr);
    protocol_.setDriveAdvisoryCallback(nullptr);
    protocol_.setExpectConnectAckToneCallback(nullptr);
    protocol_.setFullOFDMAnchorExpectedCallback(nullptr);
    protocol_.setHandshakeConfirmedCallback(nullptr);
    protocol_.setLocalCloseCallback(nullptr);
    protocol_.setModeNegotiatedCallback(nullptr);
    protocol_.setOutboundCallStartCallback(nullptr);
    protocol_.setSessionCallsignsCallback(nullptr);
    protocol_.setStationConnectionChangedCallback(nullptr);
    protocol_.setStationIdCallback(nullptr);
    protocol_.setStationIdLeadCallback(nullptr);
    protocol_.setSteadyClock(nullptr);
    protocol_.setTransmitBurstCallback(nullptr);
    protocol_.setTransmitConnectAckToneCallback(nullptr);
    protocol_.setTransmitToneBurstAckCallback(protocol::ProtocolEngine::TransmitToneBurstAckCallback{});
    protocol_.setTxActiveProvider(nullptr);
    protocol_.setTxDataCallback(nullptr);
    modem_.setCloseGraceCallGate(nullptr);
}

bool StationCore::isInQsoDataFrame(const Bytes& frame) {
    const auto header = protocol::v2::parseHeader(frame);
    return header.valid && protocol::v2::isDataFrame(header.type);
}

bool StationCore::isDisconnectTeardownControlFrame(const Bytes& frame) {
    return protocol::v2::isDisconnectTeardownFrame(frame);
}

int64_t StationCore::nowMs() const { return modem_.clock().ms(); }

void StationCore::log(const std::string& line) const {
    if (fe_.log) {
        fe_.log(line);
    } else {
        LOG_MODEM(INFO, "%s", line.c_str());
    }
}

void StationCore::install(StationFrontend frontend, ModemProtocolFrontendHooks rx_hooks) {
    fe_ = std::move(frontend);
    // The protocol's time is the station clock (ultra/station_clock.hpp): its timeouts and the
    // sender's burst-end model read the receive audio's time, as the modem's evidence does.
    protocol_.setSteadyClock([this] { return modem_.clock().timePoint(); });

    // Modem -> protocol: the shared binding. Every decoded frame's SNR and fading feed the tone-ACK
    // staircase (lock-free readings the ACK callback picks its symbol duration from, never the
    // ProtocolEngine: that callback runs under its mutex) BEFORE the protocol handles the frame: the
    // reply to it - a tone CONNECT_ACK keyed inside onRxData, a group's ACK inside
    // onBurstGroupReceived - is sized on its reading (BUG-CONNECT-ACK-TONE-STALE-STAIRCASE).
    {
        auto front_before_rx = std::move(rx_hooks.before_rx_data);
        rx_hooks.before_rx_data = [this, front_before_rx](const Bytes& data, float snr_db,
                                                          float fading, SNRSource snr_source,
                                                          bool used_for_quality, float channel_db) {
            tone_ack_staircase_.noteFrame(channel_db, fading);
            if (front_before_rx) {
                front_before_rx(data, snr_db, fading, snr_source, used_for_quality, channel_db);
            }
        };
        wireModemToProtocol(modem_, protocol_, std::move(rx_hooks));
    }

    // Remembered callsigns (INV-CALLBOOK-001): our own, and the peer's as its handshake frame named
    // it. Callbook::learn keeps a callsign only if it hashes to the address it came with (and is one:
    // the callsign alphabet). Its leaf lock only: never the ProtocolEngine, never a disk.
    if (fe_.callbook) {
        protocol_.setSessionCallsignsCallback(
            [book = fe_.callbook](const std::string& local_call, uint32_t local_hash,
                                  const std::string& peer_call, uint32_t peer_hash) {
                const int64_t now = utcNowMs();
                book->learn(local_call, local_hash, now);
                if (!peer_call.empty()) book->learn(peer_call, peer_hash, now);
            });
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
        // A DISCONNECT / close ACK of a station whose callsign base the frame cannot hold keys behind
        // its IDENT (INV-CALLSIGN-CODEC-001); no other frame here carries a lead.
        if (disconnect_control && !station_id_lead_.empty() && !samples.empty()) {
            samples.insert(samples.begin(), station_id_lead_.begin(), station_id_lead_.end());
        }
        if (disconnect_control) station_id_lead_.clear();
        if (!samples.empty()) {
            fe_.queue_tx(samples, tx_context::kFrame, in_qso_data, disconnect_control);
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
        // This station's IDENT, when due, keys at the head of the burst (INV-STATION-ID-001).
        const bool has_station_id = !station_id_lead_.empty();
        if (has_station_id && !samples.empty()) {
            samples.insert(samples.begin(), station_id_lead_.begin(), station_id_lead_.end());
        }
        station_id_lead_.clear();
        const bool queued =
            !samples.empty() && fe_.queue_tx(samples, tx_context::kBurst, in_qso_data, false);
        if (has_station_id && !queued) protocol_.noteStationIdLeadUnsent();
    });

    // Station identification (INV-STATION-ID-001): the IDENT the protocol hands over is rendered at
    // once and keyed at the head of the next burst or tone ACK; the peer's IDs go to the log.
    protocol_.setStationIdLeadCallback([this](const Bytes& ident) -> uint32_t {
        if (ident.empty()) {
            station_id_lead_.clear();
            return 0;
        }
        station_id_lead_ = modem_.renderStationIdent(ident);
        return static_cast<uint32_t>(station_id_lead_.size() / 48);  // 48 kHz
    });
    protocol_.setStationIdCallback([this](const std::string& callsign) {
        log("STATION ID: " + callsign);
    });

    // The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001). Responder: the staircase rung for the
    // CONNECT's reading, keyed only when shorter on the air than the frame the reply would mirror.
    protocol_.setTransmitConnectAckToneCallback(
        [this](const waveform::tone_burst_ack::ToneBurstAckPayload& payload, uint16_t crc_domain,
               uint32_t robust_frame_ms, uint32_t fast_frame_ms, bool narrowband) -> bool {
            const auto staircase = tone_ack_staircase_.choose();
            const uint32_t tone_ms = staircase.symbol_ms * waveform::tone_burst_ack::kTotalSymbols;
            const uint32_t frame_ms = modem_.peerHandshakeFast() ? fast_frame_ms : robust_frame_ms;
            if (tone_ms >= frame_ms) {
                char buf[160];
                std::snprintf(buf, sizeof(buf),
                              "CONNECT_ACK: a %u ms tone (%u ms symbols) is not shorter than the "
                              "%u ms frame; sending the frame",
                              tone_ms, staircase.symbol_ms, frame_ms);
                log(buf);
                return false;
            }
            auto samples = modem_.transmitConnectAckTone(payload, staircase.symbol_ms, crc_domain,
                                                         narrowband);
            if (samples.empty()) return false;
            return fe_.queue_tx(samples, tx_context::kToneConnectAck, false, false);
        });
    protocol_.setExpectConnectAckToneCallback(
        [this](uint16_t crc_domain, uint32_t window_ms, bool narrowband) {
            modem_.expectConnectAckTone(crc_domain, window_ms, narrowband);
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

    // A call of our own starts: the modem's per-call handshake state begins afresh.
    protocol_.setOutboundCallStartCallback([this] { modem_.beginOutboundCall(); });

    // INV-CLOSE-GRACE-CALL-001: a CONNECT to this station the close grace's idle receiver heard ends
    // the grace (the station is then DISCONNECTED: onConnectionChanged has reset the modem for idle),
    // and the CONNECT is delivered as an idle station's. Called from the modem's thread with no
    // protocol lock held.
    modem_.setCloseGraceCallGate(
        [this](uint32_t dst_hash) { return protocol_.endCloseGraceForCall(dst_hash); });

    protocol_.setDataModeChangedCallback([this](Modulation mod, CodeRate rate, int cw_count,
                                                float peer_snr_db, float peer_fading,
                                                int mc_dpsk_num_carriers,
                                                int mc_dpsk_samples_per_symbol, bool snr_is_wire) {
        // The profile on the modem's own MC-DPSK config (a fresh default config with 16-FSK at 2
        // bits per symbol sent DQPSK frames labelled 16-FSK-F, BUG-MCDPSK-REBUILD-DROPS-MODULATION).
        if (mc_dpsk_num_carriers > 0 && mc_dpsk_samples_per_symbol > 0) {
            modem_.setMCDPSKProfile(mc_dpsk_num_carriers, mc_dpsk_samples_per_symbol,
                                    MultiCarrierDPSKConfig::bitsPerSymbolFor(mod));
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

    // The modem's side (station_action.cpp, shared with the replay and the monitor's followers):
    // control-only receive through the close and the teardown, connected through DISCONNECTING,
    // and at DISCONNECTED the idle waveforms and the call's end.
    // BUG-TNC-SESSION-001: at the end of a session the capture path stops while the modem resets
    // its decoders, then what queued meanwhile is drained (a multi-second backlog would bury the
    // next session's CONNECT_ACK window).
    const bool modem_connected =
        state == ConnectionState::CONNECTED || state == ConnectionState::DISCONNECTING;
    const bool ended_session = state == ConnectionState::DISCONNECTED && was_modem_connected_;
    applyConnectionStateToModem(modem_, state, teardownActive(),
                                ended_session ? fe_.quiesce_input : std::function<void(bool)>{});
    was_modem_connected_ = modem_connected;

    auto& diagnostics = diagnostics::DiagnosticsRecorder::instance();
    switch (state) {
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
        // (The idle waveforms and the call's end: applyConnectionStateToModem above.)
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
    // An IDENT keyed ahead of this ACK (INV-STATION-ID-001) delays its start by its airtime.
    const uint32_t id_lead_ms = protocol_.toneAckStationIdLeadMs();
    const uint32_t anchor_cap_ms = cp::toneAckSymbolMsCapSinceAnchor(
        since_anchor_ms >= 0 ? since_anchor_ms + static_cast<int64_t>(id_lead_ms) : since_anchor_ms,
        peer_rto_ms, waveform::tone_burst_ack::kTotalSymbols);
    const uint32_t symbol_ms = waveform::tone_burst_ack::capSymbolMsToRung(
        staircase.symbol_ms, std::min(model_cap_ms, anchor_cap_ms));
    LOG_MODEM(INFO,
              "ToneBurstAck staircase: symbol_ms=%u (picked %u, model cap %d, anchor cap %d: "
              "%lld ms since the group anchor, sender resend %u ms) channel snr_used=%.1f "
              "snr_current=%.1f%s fading_index=%.2f fading_present=%d",
              symbol_ms, staircase.symbol_ms,
              model_cap_ms == UINT32_MAX ? -1 : static_cast<int>(model_cap_ms),
              anchor_cap_ms == UINT32_MAX ? -1 : static_cast<int>(anchor_cap_ms),
              static_cast<long long>(since_anchor_ms), peer_rto_ms, staircase.snr_used,
              staircase.snr_current, staircase.measured ? "" : " (unmeasured)", staircase.fading_index,
              staircase.fading_present ? 1 : 0);
    auto samples = modem_.transmitToneBurstAck(payload, symbol_ms);
    const bool has_station_id = id_lead_ms > 0 && !station_id_lead_.empty();
    if (has_station_id && !samples.empty()) {
        samples.insert(samples.begin(), station_id_lead_.begin(), station_id_lead_.end());
    }
    if (id_lead_ms > 0) station_id_lead_.clear();
    if (samples.empty()) {
        if (has_station_id) protocol_.noteStationIdLeadUnsent();
        return;
    }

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
        const uint32_t air_rem_ms = static_cast<uint32_t>(StationClock::samplesToMs(air_rem));
        const uint32_t defer_ms = cp::deferredToneAckBudgetMs(air_rem);
        LOG_MODEM(INFO, "ToneBurstAck: deferring up to %u ms (%s%s%u ms of burst still arriving)",
                  defer_ms,
                  channel_busy ? "channel busy; " : (rx_evidence ? "decoder RX evidence; " : ""),
                  air_rem > 0 ? "" : "no ", air_rem_ms);
        std::lock_guard<std::mutex> lk(ack_mutex_);
        // A newer ACK replaces a pending one: an IDENT that one carried has not gone out.
        if (ack_defer_pending_ && ack_defer_has_station_id_ && !has_station_id) {
            noteDeferredStationIdLostLocked();
        }
        ack_defer_has_station_id_ = has_station_id;
        ack_defer_samples_ = std::move(samples);
        ack_defer_deadline_ms_ = nowMs() + defer_ms;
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
    if (fe_.queue_tx(samples, tx_context::kToneAck, false, false)) {
        // Later and authoritative: listen-before-ACK may defer, supersede or drop a rendered ACK
        // before it reaches the transmitter.
        LOG_MODEM(INFO, "TX-AUDIO-COMMIT: tone-ack source=primary samples=%zu", samples.size());
    }
}

void StationCore::noteDeferredStationIdLostLocked() {
    if (ack_defer_has_station_id_) protocol_.noteStationIdLeadUnsent();
    ack_defer_has_station_id_ = false;
}

void StationCore::clearDeferredAck() {
    std::lock_guard<std::mutex> lk(ack_mutex_);
    if (ack_defer_pending_) noteDeferredStationIdLostLocked();
    ack_defer_has_station_id_ = false;
    ack_defer_pending_ = false;
    ack_defer_samples_.clear();
    ack_defer_deadline_ms_ = 0;
    ack_defer_quiet_ticks_ = 0;
    ack_defer_inbound_group_complete_ = false;
}

void StationCore::tick() {
    // The protocol's countdowns advance by the audio heard since the last tick (the frontend calls
    // this after feeding its audio): a render or scheduling stall delays them with the audio, it
    // never lets a timeout run ahead of a frame still in the feed.
    const int64_t now = nowMs();
    if (last_protocol_tick_ms_ < 0) last_protocol_tick_ms_ = now;
    if (now > last_protocol_tick_ms_) {
        protocol_.tick(static_cast<uint32_t>(now - last_protocol_tick_ms_));
        last_protocol_tick_ms_ = now;
    }
    // INV-CLOSE-GRACE-CALL-001: while a close grace runs (the peer's DISCONNECT is in hand and only a
    // repeat of it is still answered), the station hears calls too - the modem's idle receiver beside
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
    // The operator's channel SNR, read here on the front end's loop (the protocol lock is the tick's;
    // the meter and the TNC read the cache).
    {
        const bool connected = state() == protocol::ConnectionState::CONNECTED;
        protocol::ChannelSnrEstimate recent, last;
        if (connected) {
            recent = protocol_.channelSnrEstimate(kOperatorSnrPoolMaxAgeMs, kOperatorSnrPoolFrames);
            if (!recent.valid()) last = protocol_.channelSnrEstimate(UINT64_MAX, 1);
        }
        const ModemEngine::HeardChannelSnr heard = modem_.lastHeardChannelSnr();
        const OperatorChannelSnr shown = operatorChannelSnrFrom(
            connected, recent, last, heard.channel, heard.at_ms >= 0 ? now - heard.at_ms : -1);
        std::lock_guard<std::mutex> lk(operator_snr_mutex_);
        operator_snr_ = shown;
    }
    maybeFireDeferredAck();
}

OperatorChannelSnr StationCore::operatorChannelSnr() const {
    std::lock_guard<std::mutex> lk(operator_snr_mutex_);
    return operator_snr_;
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
            noteDeferredStationIdLostLocked();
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
                                      nowMs() >= ack_defer_deadline_ms_);
        if (action == cp::DeferredAckAction::HOLD) return;
        ack_defer_pending_ = false;
        ack_defer_quiet_ticks_ = 0;
        ack_defer_inbound_group_complete_ = false;
        if (action == cp::DeferredAckAction::DROP) {
            noteDeferredStationIdLostLocked();
            ack_defer_samples_.clear();
            log("LISTEN-BEFORE-ACK: inbound signal (new decoder evidence/declared airtime) through "
                "the defer window — ACK DROPPED (RTO covers)");
            return;
        }
        deadline_with_busy = channel_busy;
        ack_defer_has_station_id_ = false;  // the IDENT goes out with this ACK
        send.swap(ack_defer_samples_);
    }
    log(deadline_with_busy ? "LISTEN-BEFORE-ACK: deadline with carrier-sense-only busy (no decoder "
                             "evidence = ambient noise) — sending ACK"
                           : "LISTEN-BEFORE-ACK: channel clear (confirmed) — sending deferred ACK");
    submitToneAck(send);
}

}  // namespace ultra::gui
