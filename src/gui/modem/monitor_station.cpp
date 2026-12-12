// monitor_station.cpp - monitor mode: a listen-only station that follows other stations' sessions.
// Design and measurements: docs/MONITOR_MODE_DESIGN_2026_12_07.md.

#include "gui/modem/monitor_station.hpp"
#include "ultra/fnv1a.hpp"

#include "fec/soft_combine.hpp"
#include "gui/modem/callbook.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/monitor_seed_book.hpp"
#include "gui/modem/monitor_utc.hpp"
#include "wire/connect_ack_tone.hpp"
#include "protocol/connection.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "protocol/selective_repeat_arq.hpp"
#include "protocol/selective_repeat_arq_policy.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <tuple>
#include <utility>

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;
namespace cp = protocol::connection_policy;
using protocol::ConnectionState;
using protocol::WaveformMode;

uint64_t monitorFrameFnv(const Bytes& bytes) { return fnv1a64(bytes); }

// ============================================================================
// MonitorEventQueue
// ============================================================================
MonitorEventQueue::MonitorEventQueue(size_t capacity) : slots_(std::max<size_t>(1, capacity)) {}

bool MonitorEventQueue::push(MonitorEvent&& event) {
    const size_t tail = tail_.load(std::memory_order_relaxed);
    const size_t head = head_.load(std::memory_order_acquire);
    if (tail - head >= slots_.size()) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    slots_[tail % slots_.size()] = std::move(event);
    tail_.store(tail + 1, std::memory_order_release);
    return true;
}

bool MonitorEventQueue::pop(MonitorEvent& out) {
    const size_t head = head_.load(std::memory_order_relaxed);
    const size_t tail = tail_.load(std::memory_order_acquire);
    if (head == tail) return false;
    out = std::move(slots_[head % slots_.size()]);
    head_.store(head + 1, std::memory_order_release);
    return true;
}

size_t MonitorEventQueue::size() const {
    return tail_.load(std::memory_order_acquire) - head_.load(std::memory_order_acquire);
}

// ============================================================================
// SessionFollower
// ============================================================================
namespace {

StationAction stateAction(ConnectionState s) {
    StationAction a;
    a.kind = StationAction::Kind::ConnectionState;
    a.state = static_cast<int>(s);
    return a;
}

StationAction waveformAction(WaveformMode w) {
    StationAction a;
    a.kind = StationAction::Kind::Waveform;
    a.waveform = w;
    a.has_waveform = true;
    return a;
}

StationAction phyMaskAction(bool enabled) {
    StationAction a;
    a.kind = StationAction::Kind::PhyMask;
    a.enabled = enabled;
    return a;
}

StationAction dataModeAction(Modulation mod, CodeRate rate, int cw) {
    StationAction a;
    a.kind = StationAction::Kind::DataMode;
    a.modulation = mod;
    a.has_modulation = true;
    a.code_rate = rate;
    a.has_code_rate = true;
    a.cw_count = cw;
    return a;
}

// The initiator's wait for a tone CONNECT_ACK (ModemEngine::expectConnectAckTone); the data-ACK
// domain ends it.
StationAction connectAckToneWaitAction(uint16_t crc_domain, uint32_t window_ms, bool narrowband) {
    StationAction a;
    a.kind = StationAction::Kind::ConnectAckToneWait;
    a.crc_domain = crc_domain;
    a.window_ms = window_ms;
    a.enabled = narrowband;
    return a;
}

// How long the initiator waits for the answer to one CONNECT (Connection::expectConnectAckTone):
// its retry interval on the call's handshake profile, plus the retry's random back-off (up to half
// an interval; the first CONNECT has none). Neither the CONNECT's control modulation (forced
// DQPSK / D8PSK frames are shorter) nor the back-off is on the air: the longest of them, so the
// monitor's wait covers every wait the initiator can be in.
uint32_t connectAckToneWindowMs(bool narrowband) {
    const protocol::ConnectionConfig config{};
    const uint32_t interval_ms = cp::connectRetryIntervalMs(cp::handshakeControlFrameAirtimeMs(
        Modulation::DBPSK, config.mc_dpsk_num_carriers, config.mc_dpsk_samples_per_symbol,
        narrowband, v2::kConnectFrameCodewords));
    return interval_ms + interval_ms / 2u;
}

StationAction handshakeConfirmedAction() {
    StationAction a;
    a.kind = StationAction::Kind::HandshakeConfirmed;
    return a;
}

SessionFollower::Command applyCmd(int direction, StationAction action) {
    SessionFollower::Command c;
    c.kind = SessionFollower::Command::Kind::Apply;
    c.direction = direction;
    c.action = std::move(action);
    return c;
}

SessionFollower::Command receiverFor(int direction, bool adopt) {
    SessionFollower::Command c;
    c.kind = adopt ? SessionFollower::Command::Kind::AdoptDecoder
                   : SessionFollower::Command::Kind::CreateReceiver;
    c.direction = direction;
    return c;
}

bool isHandshakeFrame(v2::FrameType t) {
    return t == v2::FrameType::CONNECT || t == v2::FrameType::CONNECT_ACK ||
           t == v2::FrameType::CONNECT_NAK;
}

// The sender's ARQ at this rung, as Connection::configureArqForCurrentDataMode sets it: the
// retransmission timeout (the scalar, the full window's - Connection::peerSilentLinkLostMs takes the
// larger of the window's and one frame's, and the scalar is the window's) and the retry limit.
struct SessionArq {
    uint64_t rto_ms = 1;
    int max_retries = 0;
};

SessionArq sessionArq(WaveformMode waveform, Modulation mod, CodeRate rate, int cw) {
    SessionArq arq;
    arq.max_retries = protocol::ConnectionConfig{}.arq.max_retries;
    switch (waveform) {
        case WaveformMode::OFDM_NARROW: {
            const int frame_cw = cw > 0 ? cw : cp::kNarrowOFDMFrameCodewords;
            arq.rto_ms = cp::computeNarrowOFDMAckTimeoutMs(mod, rate, frame_cw,
                                                           cp::narrowOFDMBurstFrames(frame_cw),
                                                           cp::kCarrierSenseSackCoalesceMs);
            arq.max_retries = 15;  // Connection::configureArqForCurrentDataMode, OFDM_NARROW
            break;
        }
        case WaveformMode::OFDM_CHIRP: {
            const int frame_cw =
                cw > 0 ? cw : cp::recommendCWCount(mod, rate, WaveformMode::OFDM_CHIRP);
            const auto timing = cp::wideOFDMFrameTiming(mod, rate, frame_cw);
            const uint64_t sack_delay_ms = std::min<uint64_t>(
                static_cast<uint64_t>(timing.data_ms) + timing.ack_ms +
                    cp::kCarrierSenseSackCoalesceMs,
                UINT32_MAX);
            arq.rto_ms = cp::computeWideOFDMAckTimeoutMs(mod, rate, cp::ofdmWindowSize(mod, rate),
                                                         static_cast<uint32_t>(sack_delay_ms),
                                                         frame_cw);
            arq.max_retries = 15;  // Connection::configureArqForCurrentDataMode, wideband OFDM
            break;
        }
        default: {
            // The session's MC-DPSK geometry: every rung runs the handshake profile (8 carriers,
            // 1024 samples per symbol; ladderRungForId).
            const auto rung = cp::ladderRungForId(protocol::LadderRungId::ROBUST_LOW);
            const Modulation m = isMcDpskModulation(mod) ? mod : rung.modulation;
            const int frame_cw = cw > 0 ? cw : rung.cw_count;
            const auto timing = cp::mcDpskFrameTiming(m, rung.num_carriers,
                                                      rung.samples_per_symbol, frame_cw);
            arq.rto_ms = cp::computeMCDPSKAckTimeoutMs(timing, cp::mcDpskWindowSizeForTiming(timing),
                                                       cp::mcDpskPartialSackHoldMs(timing));
            break;
        }
    }
    arq.rto_ms = std::max<uint64_t>(1, arq.rto_ms);
    return arq;
}

// Connection::peerSilentLinkLostMs (connection_session.cpp): how long a station owed an exchange
// waits, hearing nothing from its peer, before it declares the link lost - never past the sender's
// whole retry budget, no sooner than four retransmission rounds or 180 s. A session neither end of
// which the monitor has heard for that long is over for both stations. (Its two constants are
// function-local there, and the retry limits are set inline in configureArqForCurrentDataMode;
// mirrored here until they move to connection_policy.)
uint32_t peerSilentLinkLostMs(const SessionArq& arq) {
    const uint64_t budget = static_cast<uint64_t>(arq.max_retries + 1) * arq.rto_ms;
    constexpr uint64_t kLinkLossRounds = 4;
    constexpr uint64_t kLinkLossSilenceFloorMs = 180000;
    const uint64_t bound =
        std::min(budget, std::max(kLinkLossRounds * arq.rto_ms, kLinkLossSilenceFloorMs));
    return static_cast<uint32_t>(std::min<uint64_t>(bound, UINT32_MAX));
}

}  // namespace

SessionFollower::SessionFollower(uint32_t initiator_hash, uint32_t responder_hash, int64_t t_ms)
    : initiator_(initiator_hash),
      responder_(responder_hash),
      last_heard_ms_(t_ms) {}

int SessionFollower::directionOfSender(uint32_t src) const {
    if (src == initiator_) return kHearsInitiator;
    if (src == responder_) return kHearsResponder;
    return -1;
}

StationAddresses SessionFollower::addresses(int direction) const {
    StationAddresses a;
    if (direction == kHearsInitiator) {
        a.local_hash = responder_;
        a.peer_hash = initiator_;
    } else {
        a.local_hash = initiator_;
        a.peer_hash = responder_;
    }
    return a;
}

uint32_t SessionFollower::linkLossHorizonMs(WaveformMode waveform, Modulation mod, CodeRate rate,
                                            int cw) {
    return peerSilentLinkLostMs(sessionArq(waveform, mod, rate, cw));
}

uint32_t SessionFollower::silenceHorizonMs() const {
    // The session can move off its connect pick (the receiver's rate commands, and on a wideband
    // session the waveform follow): its bound is the longest of the pick's and of the most robust
    // rung of every waveform it can run - wideband OFDM QPSK R1/4 and MC-DPSK 16-FSK, or 500 Hz
    // OFDM QPSK R1/4.
    uint32_t horizon = 0;
    if (pick_known_) horizon = linkLossHorizonMs(waveform_, pick_mod_, pick_rate_, pick_cw_);
    if (waveform_ == WaveformMode::OFDM_NARROW) {
        horizon = std::max(horizon, linkLossHorizonMs(WaveformMode::OFDM_NARROW, Modulation::QPSK,
                                                      CodeRate::R1_4, 0));
    } else {
        horizon = std::max(horizon, linkLossHorizonMs(WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                                      CodeRate::R1_4, 0));
        horizon = std::max(horizon, linkLossHorizonMs(WaveformMode::MC_DPSK, Modulation::AUTO,
                                                      CodeRate::R1_4, 0));
    }
    return horizon;
}

uint32_t SessionFollower::longestSilenceHorizonMs() {
    uint32_t longest = 0;
    for (WaveformMode w : {WaveformMode::OFDM_CHIRP, WaveformMode::OFDM_NARROW}) {
        SessionFollower probe(0, 0, 0);
        probe.waveform_ = w;
        longest = std::max(longest, probe.silenceHorizonMs());
    }
    return longest;
}

uint32_t SessionFollower::closeHorizonMs() const {
    // The close's hard timeout (Connection::disconnectHardTimeoutMs: the configured one; stretched
    // on MC-DPSK and 500 Hz to fit its retries, which a monitor that dropped the session then hears
    // on its idle receiver as frames of no followed session).
    return protocol::ConnectionConfig{}.disconnect_timeout_ms;
}

void SessionFollower::end(int64_t t_ms, const std::string& reason) {
    if (ended_) return;
    ended_ = true;
    end_reason_ = reason;
    end_t_ms_ = t_ms;
}

void SessionFollower::onTime(int64_t t_ms) {
    if (ended_) return;
    if (closing_) {
        if (t_ms - closing_t_ms_ > static_cast<int64_t>(closeHorizonMs())) {
            end(t_ms, "close: no ACK heard within the close timeout");
        }
        return;
    }
    if (t_ms - last_heard_ms_ > static_cast<int64_t>(silenceHorizonMs())) {
        end(t_ms, "neither station heard past the link-loss bound");
    }
}

// The connect pick, as the station applies it at CONNECT_ACK: waveform, PHY mask, [connected],
// data mode (StationCore: setModeNegotiatedCallback, setPhyMaskV1NegotiatedCallback, the state
// callback, setDataModeChangedCallback - the order both ends' journals record).
void SessionFollower::applyPick(std::vector<Command>& out, int direction, bool include_state) {
    out.push_back(applyCmd(direction, waveformAction(waveform_)));
    out.push_back(applyCmd(direction, phyMaskAction(phy_mask_)));
    if (include_state) {
        out.push_back(applyCmd(direction, stateAction(ConnectionState::CONNECTED)));
        out.push_back(applyCmd(direction, handshakeConfirmedAction()));
    }
    out.push_back(applyCmd(direction, dataModeAction(pick_mod_, pick_rate_, pick_cw_)));
}

// The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001): a CONNECT that says its sender hears one
// (CONNECT_TONE_ACK_OK) may be answered by one tone burst, CRC-verified in the call's domain
// (connectAckCrcDomain of the initiator's and the responder's hashes) and carrying the connect pick
// but no callsign. The initiator's receiver waits for it as the initiator does - the call's domain,
// band and window - so a monitor that heard the call reads the pick, at the initiator's false-accept
// rate (the call's 12-bit CRC and the word's field validity, the widest span's candidate floor).
void SessionFollower::waitForToneConnectAck(std::vector<Command>& out) {
    tone_wait_ = true;
    out.push_back(applyCmd(kHearsResponder,
                           connectAckToneWaitAction(v2::connectAckCrcDomain(initiator_, responder_),
                                                    connectAckToneWindowMs(narrowband_),
                                                    narrowband_)));
}

// The wait ends as the initiator's does: on the CONNECT_ACK (tone or frame), or on the session's
// traffic (the CONNECT_ACK missed).
void SessionFollower::endToneConnectAckWait(std::vector<Command>& out) {
    if (!tone_wait_) return;
    tone_wait_ = false;
    out.push_back(applyCmd(kHearsResponder,
                           connectAckToneWaitAction(waveform::tone_burst_ack::kDataAckCrcDomain, 0,
                                                    narrowband_)));
}

std::vector<SessionFollower::Command> SessionFollower::onConnect(const Heard& f) {
    std::vector<Command> out;
    const bool tone_ack =
        f.connect && (f.connect->flags & v2::Flags::CONNECT_TONE_ACK_OK) != 0;
    if (have_receiver_[kHearsInitiator]) {
        // A retry: the responder answers from its cached CONNECT_ACK - its tone again, when the
        // first answer went as one: the initiator's receiver waits for it anew.
        if (tone_ack && !pick_known_ && !connected_[kHearsResponder]) waitForToneConnectAck(out);
        return out;
    }
    narrowband_ = f.narrowband_call;
    // The responder's PHY mask: both ends advertise PHY_MASK_V1 (the initiator here; every build
    // since the capability exists advertises it - ConnectionConfig::mode_capabilities).
    phy_mask_ = f.connect && protocol::hasPhyMaskV1Capability(f.connect->mode_capabilities) &&
                protocol::hasPhyMaskV1Capability(protocol::ConnectionConfig{}.mode_capabilities);
    // The waveform the responder will pick, as far as the CONNECT tells: the initiator's forced
    // waveform, else the call's bandwidth (a 500 Hz chirp negotiates OFDM_NARROW, a wideband call
    // one of the two wideband waveforms - dual-listen runs the other beside it, and every OFDM
    // group's descriptor declares its own rung). The CONNECT_ACK, when heard, corrects it.
    WaveformMode forced = WaveformMode::AUTO;
    if (f.connect) forced = static_cast<WaveformMode>(f.connect->negotiated_mode);
    if (forced == WaveformMode::MC_DPSK || forced == WaveformMode::OFDM_CHIRP ||
        forced == WaveformMode::OFDM_NARROW) {
        waveform_ = forced;
    } else {
        waveform_ = narrowband_ ? WaveformMode::OFDM_NARROW : WaveformMode::OFDM_CHIRP;
    }
    // Direction 0: the responder's receiver, as it is once it has sent its CONNECT_ACK. The
    // receiver that decoded the CONNECT heard the initiator's chirp: it carries the session CFO
    // reference into the session (ModemEngine seeds it from the handshake frame at setConnected).
    // Its handshake is confirmed at once: the responder keeps it pending until the initiator's
    // first frame (Connection::maybeConfirmResponderHandshake) so that its receiver still answers a
    // CONNECT retry from the cached CONNECT_ACK; a monitor answers nothing (its idle receiver hears
    // the retries), and a receiver left pending without the connect pick lost the session's first
    // group (the replay corpus with one direction's air only: 177 of 281 DATA frames pending, 238
    // confirmed; docs/MONITOR_MODE_DESIGN_2026_12_07.md).
    out.push_back(receiverFor(kHearsInitiator, f.decoded_by_idle));
    have_receiver_[kHearsInitiator] = true;
    out.push_back(applyCmd(kHearsInitiator, waveformAction(waveform_)));
    out.push_back(applyCmd(kHearsInitiator, phyMaskAction(phy_mask_)));
    out.push_back(applyCmd(kHearsInitiator, stateAction(ConnectionState::CONNECTED)));
    out.push_back(applyCmd(kHearsInitiator, handshakeConfirmedAction()));
    connected_[kHearsInitiator] = true;
    // Direction 1: the initiator's receiver, CONNECTING - waiting for the CONNECT_ACK.
    if (!have_receiver_[kHearsResponder]) {
        out.push_back(receiverFor(kHearsResponder, false));
        have_receiver_[kHearsResponder] = true;
        out.push_back(applyCmd(kHearsResponder, stateAction(ConnectionState::CONNECTING)));
    }
    if (tone_ack && !pick_known_ && !connected_[kHearsResponder]) waitForToneConnectAck(out);
    return out;
}

std::vector<SessionFollower::Command> SessionFollower::onConnectAck(const Heard& f) {
    std::vector<Command> out;
    if (!f.connect) return out;
    const auto& ack = *f.connect;
    const auto neg = static_cast<WaveformMode>(ack.negotiated_mode);
    const bool repeat = pick_known_;
    pick_known_ = true;
    waveform_ = neg;
    pick_mod_ = static_cast<Modulation>(ack.initial_modulation);
    pick_rate_ = static_cast<CodeRate>(ack.initial_code_rate);
    pick_cw_ = ack.data_frame_cw_count != 0
                   ? v2::sanitizeFixedFrameCodewords(ack.data_frame_cw_count)
                   : cp::recommendCWCount(pick_mod_, pick_rate_, neg);
    phy_mask_ = v2::hasPhyMaskV1Capability(ack) &&
                protocol::hasPhyMaskV1Capability(protocol::ConnectionConfig{}.mode_capabilities);
    if (repeat) return out;  // a replayed CONNECT_ACK: the pick is applied

    // Direction 1: the initiator's receiver (Connection::handleConnectAck): waveform, PHY mask,
    // connected, handshake confirmed (the initiator's handshake completes here), data mode.
    if (!have_receiver_[kHearsResponder]) {
        out.push_back(receiverFor(kHearsResponder, f.decoded_by_idle));
        have_receiver_[kHearsResponder] = true;
    }
    out.push_back(applyCmd(kHearsResponder, waveformAction(waveform_)));
    out.push_back(applyCmd(kHearsResponder, phyMaskAction(phy_mask_)));
    out.push_back(applyCmd(kHearsResponder, stateAction(ConnectionState::CONNECTED)));
    out.push_back(applyCmd(kHearsResponder, handshakeConfirmedAction()));
    out.push_back(applyCmd(kHearsResponder, dataModeAction(pick_mod_, pick_rate_, pick_cw_)));
    connected_[kHearsResponder] = true;
    endToneConnectAckWait(out);

    // Direction 0: the responder's receiver had the pick from its own CONNECT_ACK. Heard here
    // first (the CONNECT was missed) it is created connected; else the CONNECT's estimate is
    // corrected to the pick.
    const bool create = !have_receiver_[kHearsInitiator];
    if (create) {
        out.push_back(receiverFor(kHearsInitiator, false));
        have_receiver_[kHearsInitiator] = true;
    }
    applyPick(out, kHearsInitiator, /*include_state=*/!connected_[kHearsInitiator]);
    connected_[kHearsInitiator] = true;
    return out;
}

std::vector<SessionFollower::Command> SessionFollower::onJoin(const Heard& f, WaveformMode waveform) {
    std::vector<Command> out;
    if (have_receiver_[kHearsInitiator] || have_receiver_[kHearsResponder]) return out;
    joined_ = true;
    established_ = true;  // the session already carries traffic
    last_heard_ms_ = std::max(last_heard_ms_, f.t_ms);
    waveform_ = waveform;
    narrowband_ = waveform == WaveformMode::OFDM_NARROW;
    // PHY_MASK_V1: both ends advertise it on every build since the capability exists
    // (ConnectionConfig::mode_capabilities); the CONNECT that would say so was not heard.
    phy_mask_ = protocol::hasPhyMaskV1Capability(protocol::ConnectionConfig{}.mode_capabilities);
    for (int d = 0; d < 2; ++d) {
        out.push_back(receiverFor(d, false));
        have_receiver_[d] = true;
        out.push_back(applyCmd(d, waveformAction(waveform_)));
        out.push_back(applyCmd(d, phyMaskAction(phy_mask_)));
        out.push_back(applyCmd(d, stateAction(ConnectionState::CONNECTED)));
        out.push_back(applyCmd(d, handshakeConfirmedAction()));
        connected_[d] = true;
    }
    return out;
}

std::vector<SessionFollower::Command> SessionFollower::onFrame(const Heard& f) {
    std::vector<Command> out;
    if (ended_) return out;
    const int dir = directionOfSender(f.src_hash);
    if (dir < 0) return out;
    last_heard_ms_ = std::max(last_heard_ms_, f.t_ms);

    switch (f.type) {
        case v2::FrameType::CONNECT:
            if (f.src_hash == initiator_) return onConnect(f);
            return out;
        case v2::FrameType::CONNECT_ACK:
            if (f.src_hash == responder_) return onConnectAck(f);
            return out;
        case v2::FrameType::CONNECT_NAK:
            end(f.t_ms, "CONNECT_NAK");
            return out;
        default:
            break;
    }

    // A frame past the handshake: the session carries traffic.
    established_ = true;

    // ...which proves the CONNECT_ACK went out and was decoded: the initiator sends nothing past
    // its CONNECT before it, and the responder's own traffic follows it. Missed here (the monitor's
    // path fades on its own: the mixed-audio gate lost it on 500 Hz Good 10 dB, both seeds), the
    // initiator's receiver connects now as the CONNECT left the responder's - waveform, PHY mask,
    // connected, confirmed, the pick unknown (each group's descriptor declares its rung). Left
    // CONNECTING, the responder's frames had no receiver of their own: its control frames decoded
    // only in the other direction's receiver, whose session CFO isolateSessionCfo then restores.
    if (!connected_[kHearsResponder]) {
        if (!have_receiver_[kHearsResponder]) {
            out.push_back(receiverFor(kHearsResponder, false));
            have_receiver_[kHearsResponder] = true;
        }
        out.push_back(applyCmd(kHearsResponder, waveformAction(waveform_)));
        out.push_back(applyCmd(kHearsResponder, phyMaskAction(phy_mask_)));
        out.push_back(applyCmd(kHearsResponder, stateAction(ConnectionState::CONNECTED)));
        out.push_back(applyCmd(kHearsResponder, handshakeConfirmedAction()));
        connected_[kHearsResponder] = true;
    }
    endToneConnectAckWait(out);

    if (f.type == v2::FrameType::DISCONNECT) {
        if (!closing_) {
            closing_ = true;
            closing_t_ms_ = f.t_ms;
            closing_from_ = f.src_hash;
            // Both receivers to the close: control-only receive on the session's waveform, for
            // the DISCONNECT's repeats and its ACK.
            for (int d = 0; d < 2; ++d) {
                if (have_receiver_[d] && connected_[d]) {
                    out.push_back(applyCmd(d, stateAction(ConnectionState::DISCONNECTING)));
                }
            }
        }
        return out;
    }
    // The close's ACK (v2::isDisconnectAck: an ACK at DISCONNECT_SEQ carrying its sender's station ID,
    // makeCloseAck; a SACK whose base is 0xFFFF - its receiver has nothing in order yet - is not one)
    // from the other station.
    if (closing_ && f.disconnect_ack && f.src_hash != closing_from_) {
        end(f.t_ms, "DISCONNECT acknowledged");
        return out;
    }
    // ...and with the DISCONNECT itself lost to the monitor's own path (BUG-MONITOR-MISSED-
    // DISCONNECT-NO-END): a station sends the close's ACK only to echo a DISCONNECT it decoded
    // (Connection::handleDisconnect). One between the session's two stations proves its sender
    // heard the other close, and the closer stops at it.
    if (!closing_ && f.disconnect_ack &&
        f.dst_hash == (f.src_hash == initiator_ ? responder_ : initiator_)) {
        end(f.t_ms, "DISCONNECT acknowledged (the DISCONNECT itself not heard)");
    }
    return out;
}

// ============================================================================
// MonitorStation
// ============================================================================
struct MonitorStation::Report {
    Bytes data;
    int64_t t_ms = 0;
    float snr_db = NAN;  // the channel SNR (MonitorEvent::snr_db)
    snr_scale::ChannelStatus snr_status = snr_scale::ChannelStatus::NotMeasured;
    float cfo_hz = NAN;
    float evm_db = NAN;
    WaveformMode waveform = WaveformMode::MC_DPSK;
    Modulation modulation = Modulation::AUTO;
    CodeRate code_rate = CodeRate::AUTO;
    int burst_group = -1;
    int burst_index = -1;
    bool narrowband_call = false;
    // A tone CONNECT_ACK verified in the call's CRC domain (its 32-bit word), no frame bytes.
    bool tone_connect_ack = false;
    uint32_t tone_word = 0;
    uint16_t tone_domain = 0;
    uint32_t tone_symbol_ms = 0;
};

struct MonitorStation::Receiver {
    int id = 0;
    std::string label;
    bool idle = true;
    bool scout = false;
    fec::SoftCombineBuffer harq;  // a station hands its modem the connection's chase buffer
    ModemEngine modem;
    std::vector<Report> reports;
    std::optional<DecodeResult> last;
    // A direction receiver's session CFO state after its connect or its own sender's last frame
    // any receiver decoded (isolateSessionCfo); unset until it is connected.
    std::optional<ModemEngine::SessionCfoState> cfo_checkpoint;
    // A scout's seed book (INV-MONITOR-SEED-001); null on every other receiver.
    std::shared_ptr<MonitorSeedBook> book;
    // The CRC domain its tone bursts verify in: a call's while the follower waits for a tone
    // CONNECT_ACK (StationAction::ConnectAckToneWait), else the data ACKs' - which it never reports
    // (a data ACK names no station).
    uint16_t tone_domain = waveform::tone_burst_ack::kDataAckCrcDomain;
};

// A frame of a direction the monitor does not know yet: a seed candidate's frame, held until the
// seed is confirmed (never shown before).
struct MonitorStation::HeldFrame {
    MonitorSeedBook::Candidate c;
    int64_t t_ms = 0;
    Receiver* by = nullptr;  // only for the report's receiver label (a scout: never freed)
};

struct MonitorStation::PendingSeed {
    uint32_t seed = 0;
    std::vector<HeldFrame> frames;
    int64_t last_ms = 0;
};

namespace {
constexpr size_t kSampleRate = 48000;

// Joining mid-QSO: memory bounds (not channel quantities). A frequency carries a few sessions at
// once; each pending seed holds at most one sender window of distinct frames.
constexpr size_t kMaxPendingSeeds = 32;
constexpr size_t kMaxHeldFramesPerSeed = static_cast<size_t>(
    protocol::selective_repeat_arq_policy::kMaxWindow);
constexpr size_t kMaxAnonymousDirections = 32;
constexpr size_t kMaxHeardPairs = 64;

uint64_t mix64(uint64_t x) {
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

std::pair<uint32_t, uint32_t> orderedPair(uint32_t a, uint32_t b) {
    return a < b ? std::make_pair(a, b) : std::make_pair(b, a);
}
}  // namespace

MonitorStation::MonitorStation() : MonitorStation(Options{}) {}

MonitorStation::MonitorStation(const Options& options)
    : events_(options.event_capacity), options_(options) {
    idle_ = makeReceiver("idle");
    if (options_.join_mid_qso) {
        scouts_[0] = makeScout(WaveformMode::OFDM_CHIRP);
        scouts_[1] = makeScout(WaveformMode::OFDM_NARROW);
    }
}

MonitorStation::~MonitorStation() = default;

int64_t MonitorStation::audioTimeMs() const {
    return static_cast<int64_t>((samples_fed_ * 1000ULL) / kSampleRate);
}

size_t MonitorStation::receiverCount() const {
    size_t n = idle_ ? 1 : 0;
    for (const auto& s : scouts_) n += s ? 1 : 0;
    for (const auto& s : sessions_) {
        for (const auto& r : s.rx) n += r ? 1 : 0;
    }
    return n;
}

std::string MonitorStation::nameOf(uint32_t hash) const {
    auto id = identified_.find(hash);
    if (id != identified_.end()) return nameOf(id->second);
    auto ph = placeholders_.find(hash);
    if (ph != placeholders_.end()) return "?" + std::to_string(ph->second);
    auto it = names_.find(hash);
    if (it != names_.end()) return it->second;
    // Remembered from an earlier run (INV-CALLBOOK-001): marked, never shown as a name heard here.
    if (options_.callbook) {
        const std::string remembered = options_.callbook->nameFor(hash);
        if (!remembered.empty()) return "~" + remembered;
    }
    char buf[16];
    std::snprintf(buf, sizeof(buf), "#%06X", static_cast<unsigned>(hash & 0xFFFFFFu));
    return buf;
}

// A station's receiver as the GUI runs it (ModemEngine, both dual-listen decoders, the engine's
// MC-DPSK profile and geometry rules), synchronous: fed and processed on the monitor's thread. No
// callsign: it delivers every station's frames (ModemEngine::deliverFrame filters only on a set
// callsign or log label), and the monitor attributes each frame by its header's addresses.
std::unique_ptr<MonitorStation::Receiver> MonitorStation::makeReceiver(const std::string& label) {
    auto rx = std::make_unique<Receiver>();
    rx->id = next_receiver_id_++;
    rx->label = label;
    Receiver* r = rx.get();
    ModemEngine& m = r->modem;
    // Its own log prefix (the monitor's [monitor] lines name rx<id>): the receivers' decoder logs
    // were all "[MODEM]", one indistinguishable stream. The id only - a label may carry a callsign
    // off the air.
    m.setLogPrefix("rx" + std::to_string(r->id));
    m.setSynchronousMode(true);
    m.setSoftCombineBuffer(&r->harq);
    m.setDecodeObserver([r](const DecodeResult& result) { r->last = result; });
    auto modeOf = [r](Report& rep, const DecodeResult* result) {
        rep.waveform = r->modem.getWaveformMode();
        std::tie(rep.modulation, rep.code_rate) = r->modem.getDecoderDataMode();
        if (result && result->decoded_mcdpsk) {
            rep.waveform = WaveformMode::MC_DPSK;
            if (result->decoded_mcdpsk_mod != Modulation::AUTO) {
                rep.modulation = result->decoded_mcdpsk_mod;
            }
        }
        rep.narrowband_call = r->modem.narrowbandCall();
    };
    m.setRawDataCallback([r, modeOf](const Bytes& data, bool /*physical_turn_complete*/) {
        Report rep;
        rep.data = data;
        const DecodeResult* result = r->last ? &*r->last : nullptr;
        modeOf(rep, result);
        if (result) {
            if (result->channel_snr.estimated()) {
                rep.snr_db = result->channel_snr.boundDb();
                rep.snr_status = result->channel_snr.status;
            }
            rep.cfo_hz = result->cfo_hz;
            if (result->has_evm_snr_db) rep.evm_db = result->evm_snr_db;
        }
        r->last.reset();
        r->reports.push_back(std::move(rep));
    });
    m.setBurstGroupCallback([r, modeOf](uint16_t group_seq, const std::vector<Bytes>& frames,
                                        bool /*all_ok*/, float /*quality*/, uint16_t frame_mask,
                                        uint8_t group_size, bool /*geometry_proven*/) {
        // `frames` holds the decoded members in order; bit i of `frame_mask` says member i decoded
        // (16 bits: members past it are decoded ones only).
        const size_t members = std::max<size_t>(group_size, frames.size());
        // Each member's own channel SNR (until 2026-12-11 every member showed the decoder's last
        // OFDM LTS average, one value for the whole group).
        const std::vector<snr_scale::ChannelSnr> channel = r->modem.getLastGroupChannelSnrFrames();
        size_t next = 0;
        for (size_t i = 0; i < members && next < frames.size(); ++i) {
            if (i < 16 && ((frame_mask >> i) & 1u) == 0) continue;
            Report rep;
            rep.data = frames[next++];
            modeOf(rep, nullptr);
            rep.burst_group = group_seq;
            rep.burst_index = static_cast<int>(i);
            if (i < channel.size() && channel[i].estimated()) {
                rep.snr_db = channel[i].boundDb();
                rep.snr_status = channel[i].status;
            }
            r->reports.push_back(std::move(rep));
        }
    });
    // The tone CONNECT_ACK, as the initiator hears it (wireModemToProtocol): a candidate only when
    // its word is one a responder sends (Connection::isToneBurstAckCandidatePlausible while the
    // initiator waits), at the widest span's candidate floor (Connection::expectConnectAckTone).
    m.setToneBurstAckAcceptancePredicate(
        [r](const waveform::tone_burst_ack::ToneBurstAckPayload& payload) {
            return r->tone_domain != waveform::tone_burst_ack::kDataAckCrcDomain &&
                   v2::unpackConnectAckWord(v2::connectAckWordOf(payload)).has_value();
        });
    m.setToneBurstAckInFlightSpanProvider([] { return SIZE_MAX; });
    m.setToneBurstAckCallback([r](const waveform::tone_burst_ack::ToneBurstAckDetection& d) {
        if (r->tone_domain == waveform::tone_burst_ack::kDataAckCrcDomain) return;
        Report rep;
        rep.tone_connect_ack = true;
        rep.tone_word = v2::connectAckWordOf(d.payload);
        rep.tone_domain = r->tone_domain;
        rep.tone_symbol_ms = d.symbol_ms_used;
        rep.narrowband_call = r->modem.narrowbandCall();
        r->reports.push_back(std::move(rep));
    });
    return rx;
}

// A scout (joining mid-QSO, INV-MONITOR-SEED-001): a receiver connected on `waveform` with no
// session - the state of a station's receiver in some session, minus the addresses. It decodes
// every session's control frames (v2 headers, no address in the CRC), every group's descriptor
// (descriptors carry no identity), and compact DATA frames against its seed book, solving the seed
// of the frames none verifies. It hears every transmitter on purpose: no CFO is certified across
// frames (MonitorCfoPrior::Always: each frame's LTS pair reads its own offset). The wideband scout
// runs dual-listen like any wideband session receiver: its MC-DPSK decoder hears MC-DPSK control
// frames too.
std::unique_ptr<MonitorStation::Receiver> MonitorStation::makeScout(WaveformMode waveform) {
    auto rx = makeReceiver(waveform == WaveformMode::OFDM_NARROW ? "scout 500 Hz" : "scout");
    rx->idle = false;
    rx->scout = true;
    rx->book = std::make_shared<MonitorSeedBook>();
    const StationAddresses none{};
    applyStationAction(rx->modem, waveformAction(waveform), none);
    applyStationAction(
        rx->modem,
        phyMaskAction(protocol::hasPhyMaskV1Capability(protocol::ConnectionConfig{}.mode_capabilities)),
        none);
    applyStationAction(rx->modem, stateAction(ConnectionState::CONNECTED), none);
    applyStationAction(rx->modem, handshakeConfirmedAction(), none);
    rx->modem.setMonitorCfoPrior(StreamingDecoder::MonitorCfoPrior::Always);
    rx->modem.setMonitorSeedBook(rx->book);
    rx->modem.setMonitorRungLadder(true);  // no session: no rung known
    return rx;
}

MonitorStation::Followed* MonitorStation::findSession(uint32_t a, uint32_t b) {
    for (auto& s : sessions_) {
        if (!s.follower->ended() && s.follower->involves(a, b)) return &s;
    }
    return nullptr;
}

void MonitorStation::emit(MonitorEvent&& event) { events_.push(std::move(event)); }

void MonitorStation::startSession(uint32_t initiator, uint32_t responder, int64_t t_ms) {
    Followed s;
    s.follower = std::make_unique<SessionFollower>(initiator, responder, t_ms);
    sessions_.push_back(std::move(s));
    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::SessionStart;
    ev.t_ms = t_ms;
    ev.from_hash = initiator;
    ev.to_hash = responder;
    ev.from = nameOf(initiator);
    ev.to = nameOf(responder);
    ev.summary = "session " + ev.from + " -> " + ev.to;
    emit(std::move(ev));
}

void MonitorStation::endSession(Followed& session, int64_t t_ms, const std::string& reason) {
    SessionFollower& f = *session.follower;
    if (!f.ended()) f.end(t_ms, reason);
    ended_[orderedPair(f.initiator(), f.responder())] = f.endTimeMs();
    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::SessionEnd;
    ev.t_ms = f.endTimeMs();
    ev.from_hash = f.initiator();
    ev.to_hash = f.responder();
    ev.from = nameOf(f.initiator());
    ev.to = nameOf(f.responder());
    ev.summary = "session " + ev.from + " -> " + ev.to + " ended: " + f.endReason();
    ev.text = f.endReason();
    emit(std::move(ev));
}

void MonitorStation::applyCommands(Followed& session,
                                   const std::vector<SessionFollower::Command>& commands,
                                   Receiver* decoder) {
    SessionFollower& f = *session.follower;
    for (const auto& c : commands) {
        auto& slot = session.rx[static_cast<size_t>(c.direction)];
        const std::string label =
            "from " + nameOf(c.direction == SessionFollower::kHearsInitiator ? f.initiator()
                                                                            : f.responder());
        switch (c.kind) {
            case SessionFollower::Command::Kind::AdoptDecoder:
                if (!slot && decoder != nullptr && decoder == idle_.get()) {
                    slot = std::move(idle_);
                    slot->idle = false;
                    slot->label = label;
                    idle_ = makeReceiver("idle");
                    // Until the connect pick is heard (a DataMode action), a lone frame's rung
                    // is unknown (BUG-MONITOR-LONE-FRAME-NO-PICK): the decoder's rung ladder.
                    slot->modem.setMonitorRungLadder(true);
                    break;
                }
                [[fallthrough]];
            case SessionFollower::Command::Kind::CreateReceiver:
                if (!slot) {
                    slot = makeReceiver(label);
                    slot->idle = false;
                    slot->modem.setMonitorRungLadder(true);
                }
                break;
            case SessionFollower::Command::Kind::Apply:
                if (slot) {
                    // A direction receiver that never heard its sender's chirp (created fresh,
                    // or joined mid-QSO) has no CFO reference: its LTS pair reads the sender's
                    // offset over its whole unambiguous range (setMonitorCfoPrior). One adopted
                    // from the idle receiver keeps the handshake chirp's reference, unchanged.
                    slot->modem.setMonitorCfoPrior(
                        StreamingDecoder::MonitorCfoPrior::WithoutReference);
                    applyStationAction(slot->modem, c.action, f.addresses(c.direction));
                    if (c.action.kind == StationAction::Kind::ConnectAckToneWait) {
                        slot->tone_domain = c.action.crc_domain;
                    }
                    if (c.action.kind == StationAction::Kind::DataMode) {
                        slot->modem.setMonitorRungLadder(false);  // the pick is known
                    }
                    // Connected: the session CFO its connect seeded is its own sender's (the
                    // handshake frame's CFO) - the state isolateSessionCfo returns it to.
                    if (c.action.kind == StationAction::Kind::ConnectionState &&
                        static_cast<ConnectionState>(c.action.state) ==
                            ConnectionState::CONNECTED) {
                        slot->cfo_checkpoint = slot->modem.sessionCfoState();
                    }
                }
                break;
        }
    }
}

// A direction receiver hears both ends of its session (and any other station on the frequency); a
// station's own receiver hears only its peer, because it is deaf while it transmits. The other
// end's chirps vote for this receiver's session CFO reference and two that agree step it
// (INV-CFO-007), and its frames move the peer CFO: knowledge of the wrong transmitter. The
// mixed-audio gate lost the responder's OFDM TURN_REQUEST to it - the initiator's messages had
// stepped the responder's receiver to the initiator's offset, 7.3 Hz away, beyond what the LTS
// correction reaches (docs/MONITOR_MODE_DESIGN_2026_12_07.md). A decoded frame names its sender,
// and on a half-duplex channel the air just heard was that sender's: once any receiver decodes
// one, the receiver that hears that sender keeps its state as its checkpoint - decoded or not, it
// holds what the sender's own chirps and frames taught it - and every other followed receiver goes
// back to its checkpoint, dropping what that transmission taught it (the control frames it decoded,
// the chirps it pooled). Audio no receiver decodes (a tone ACK, a frame lost to a fade) names no
// one and changes nothing here.
// The burst group too (BUG-MONITOR-FOREIGN-DESCRIPTOR, 2026-12-08): a descriptor carries no
// identity, so every direction receiver takes the group the transmitting station declared; the
// receivers that do not hear that station drop it (abandonBurstGroupForMonitor) - held, it would
// swallow their own sender's next lone frame as an unarmed member.
void MonitorStation::isolateSessionCfo(uint32_t src) {
    for (auto& s : sessions_) {
        if (s.follower->ended()) continue;
        const int sender_dir = s.follower->directionOfSender(src);
        for (int d = 0; d < 2; ++d) {
            Receiver* r = s.rx[static_cast<size_t>(d)].get();
            if (r == nullptr || !r->cfo_checkpoint) continue;
            if (d == sender_dir) {
                r->cfo_checkpoint = r->modem.sessionCfoState();
            } else {
                r->modem.restoreSessionCfoState(*r->cfo_checkpoint);
                char why[64];
                std::snprintf(why, sizeof(why), "a frame from #%06X decoded",
                              static_cast<unsigned>(src & 0xFFFFFFu));
                if (r->modem.abandonBurstGroupForMonitor(why)) {
                    ++join_stats_.foreign_groups_dropped;
                }
            }
            const auto& slot0 = r->cfo_checkpoint->decoders[0];
            LOG_MODEM(DEBUG, "[monitor] rx%d %s: frame from #%06X -> %s (session CFO %.2f Hz%s)",
                      r->id, r->label.c_str(), static_cast<unsigned>(src),
                      d == sender_dir ? "checkpoint" : "restored",
                      slot0 ? slot0->cfo : NAN, slot0 && slot0->has_certified ? ", certified" : "");
        }
    }
}

bool MonitorStation::duplicateReport(uint64_t fnv, const Receiver* by) {
    SeenFrame& seen = seen_[fnv];
    const int n = ++seen.reports[by->id];
    seen.last_t_ms = audioTimeMs();
    if (n <= seen.emitted) return true;
    seen.emitted = n;
    return false;
}

void MonitorStation::expireDuplicateMemory() {
    // A sender repeats an identical frame within its retransmission timeout; the longest the
    // protocol keeps a silent session alive bounds every repeat.
    static const int64_t horizon = SessionFollower::longestSilenceHorizonMs();
    const int64_t now = audioTimeMs();
    for (auto it = seen_.begin(); it != seen_.end();) {
        if (now - it->second.last_t_ms > horizon) {
            it = seen_.erase(it);
        } else {
            ++it;
        }
    }
}

// ----------------------------------------------------------------------------------------------
// Joining mid-QSO (INV-MONITOR-SEED-001, docs/MONITOR_MODE_DESIGN_2026_12_07.md "Step 5")
// ----------------------------------------------------------------------------------------------

// A frame that names two stations on the air (its v2 header: control frames, a v2-layout DATA
// frame) and belongs to no followed session: the monitor joins their session. Not the handshake
// (its own path), not a descriptor (sent with an empty identity, kBurstDescriptorIdentity), not a
// broadcast, and never a DATA frame rebuilt with placeholder addresses.
bool MonitorStation::joinable(const v2::HeaderInfo& header) const {
    if (!options_.join_mid_qso || !header.valid) return false;
    if (isHandshakeFrame(header.type) || header.type == v2::FrameType::BURST_HEADER ||
        header.type == v2::FrameType::BEACON) {
        return false;
    }
    if (!v2::isAssignableCallsignHash(header.src_hash) ||
        !v2::isAssignableCallsignHash(header.dst_hash) || header.src_hash == header.dst_hash) {
        return false;
    }
    return !isPlaceholder(header.src_hash) && !isPlaceholder(header.dst_hash);
}

// The waveform a joined session's receivers start on, from the frame that revealed it: a frame heard
// on the 500 Hz scout or on a 500 Hz chirp is a 500 Hz session's (it runs OFDM_NARROW once
// connected); a wideband frame's own waveform otherwise (a wideband session receiver is
// dual-listen: it hears the other wideband waveform beside it).
WaveformMode MonitorStation::sessionWaveformOf(const Receiver* by, const Report& rep) const {
    if (by == scouts_[1].get() || rep.narrowband_call || rep.waveform == WaveformMode::OFDM_NARROW) {
        return WaveformMode::OFDM_NARROW;
    }
    return rep.waveform == WaveformMode::MC_DPSK ? WaveformMode::MC_DPSK : WaveformMode::OFDM_CHIRP;
}

// A session that ended moments ago still repeats its close (the DISCONNECT and its ACK, for up to
// the close's hard timeout): those frames must not open it again.
bool MonitorStation::recentlyEnded(uint32_t a, uint32_t b, int64_t t_ms) const {
    auto it = ended_.find(orderedPair(a, b));
    if (it == ended_.end()) return false;
    return t_ms - it->second <=
           static_cast<int64_t>(protocol::ConnectionConfig{}.disconnect_timeout_ms);
}

MonitorStation::Followed* MonitorStation::joinSession(uint32_t src, uint32_t dst,
                                                      WaveformMode waveform,
                                                      const SessionFollower::Heard& heard,
                                                      int64_t t_ms) {
    Followed s;
    s.follower = std::make_unique<SessionFollower>(src, dst, t_ms);
    sessions_.push_back(std::move(s));
    Followed* session = &sessions_.back();
    ++join_stats_.joins;
    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::SessionStart;
    ev.t_ms = t_ms;
    ev.joined = true;
    ev.from_hash = src;
    ev.to_hash = dst;
    ev.from = nameOf(src);
    ev.to = nameOf(dst);
    ev.summary = "session " + ev.from + " -> " + ev.to + " (joined mid-QSO, " +
                 protocol::waveformModeToString(waveform) + ")";
    emit(std::move(ev));
    applyCommands(*session, session->follower->onJoin(heard, waveform), nullptr);
    return session;
}

void MonitorStation::notePairHeard(uint32_t src, uint32_t dst, int64_t t_ms) {
    if (!v2::isAssignableCallsignHash(src) || !v2::isAssignableCallsignHash(dst) || src == dst ||
        isPlaceholder(src) || isPlaceholder(dst)) {
        return;
    }
    bool known = false;
    for (auto& p : heard_pairs_) {
        if (orderedPair(p.src, p.dst) == orderedPair(src, dst)) {
            p.t_ms = t_ms;
            known = true;
        }
    }
    if (!known) {
        if (heard_pairs_.size() >= kMaxHeardPairs) {
            heard_pairs_.erase(std::min_element(
                heard_pairs_.begin(), heard_pairs_.end(),
                [](const HeardPair& a, const HeardPair& b) { return a.t_ms < b.t_ms; }));
        }
        heard_pairs_.push_back(HeardPair{src, dst, t_ms});
    }
    identifyPair(src, dst, t_ms);
}

// The pair (a, b) was named on the air: a direction known by its seed alone whose seed is the
// pair's (either way) is theirs (Identified), and a pending candidate whose seed is the pair's is
// confirmed by it (a 32-bit match; its frames are released with the stations' addresses).
void MonitorStation::identifyPair(uint32_t a, uint32_t b, int64_t t_ms) {
    (void)t_ms;
    const uint32_t ab = protocol::ofdm_frame::sessionCrcSeed(a, b);
    const uint32_t ba = protocol::ofdm_frame::sessionCrcSeed(b, a);
    for (auto it = anonymous_.begin(); it != anonymous_.end();) {
        if (it->seed != ab && it->seed != ba) {
            ++it;
            continue;
        }
        const uint32_t src = it->seed == ab ? a : b;
        const uint32_t dst = it->seed == ab ? b : a;
        MonitorEvent ev;
        ev.kind = MonitorEvent::Kind::Identified;
        ev.t_ms = audioTimeMs();
        ev.alias_from_hash = it->src;
        ev.alias_to_hash = it->dst;
        ev.alias_from = nameOf(it->src);
        ev.alias_to = nameOf(it->dst);
        identified_[it->src] = src;
        identified_[it->dst] = dst;
        ev.from_hash = src;
        ev.to_hash = dst;
        ev.from = nameOf(src);
        ev.to = nameOf(dst);
        ev.summary = ev.alias_from + " -> " + ev.alias_to + " identified: " + ev.from + " -> " +
                     ev.to;
        ++join_stats_.identified;
        emit(std::move(ev));
        it = anonymous_.erase(it);
    }
    for (auto& hold : pending_) {
        for (size_t i = 0; i < hold.size();) {
            PendingSeed& p = *hold[i];
            if (p.seed != ab && p.seed != ba) {
                ++i;
                continue;
            }
            ++join_stats_.seeds_by_pair;
            auto held = std::move(hold[i]);
            hold.erase(hold.begin() + static_cast<std::ptrdiff_t>(i));
            releaseHeld(*held, held->seed == ab ? a : b, held->seed == ab ? b : a);
        }
    }
}

// The held frames of a confirmed seed, in the order heard, as the decoder would have delivered
// them with the direction's addresses (real, or placeholders).
void MonitorStation::releaseHeld(PendingSeed& pending, uint32_t src, uint32_t dst) {
    for (HeldFrame& h : pending.frames) {
        Report rep;
        if (h.c.mcdpsk) {
            auto frame = protocol::mcdpsk_frame::rebuildFrame(h.c.info, h.c.cw_count, h.c.rate, src, dst);
            if (!frame) continue;
            rep.data = std::move(*frame);
        } else {
            auto frame =
                protocol::ofdm_frame::rebuildFrame(h.c.info, h.c.header, h.c.cw_count, src, dst);
            if (!frame) continue;
            rep.data = std::move(*frame);
        }
        rep.t_ms = h.t_ms;
        // No SNR: a held candidate carries its sync correlation quality, which is not one.
        rep.cfo_hz = h.c.cfo_hz;
        rep.waveform = h.c.waveform;
        rep.modulation = h.c.modulation;
        rep.code_rate = h.c.rate;
        rep.burst_index = h.c.burst_index;
        // Held audio is in the past: no CFO isolation from it (isolateSessionCfo acts on the
        // transmission just heard).
        handleReport(h.by, rep, /*isolate=*/false);
    }
    pending.frames.clear();
}

// A seed candidate a scout solved (MonitorSeedBook). What it proves, in order:
//  1. its seed is a direction the monitor already knows (the book changed after the decode): it
//     verified with that seed's full CRC-32C - a frame of that direction;
//  2. its seed is sessionCrcSeed of a pair of stations heard together on the air (both orders):
//     a 32-bit match among at most 2 x kMaxHeardPairs hypotheses - the pair's frame (and their
//     session is joined if it is not followed);
//  3. another candidate held for the same seed carries a different sequence number: two frames,
//     each verifying the seed by its full CRC-32C and its own header CRC-16, from two different
//     transmissions (a re-decode of the same air cannot differ in seq) - a direction known by its
//     seed alone, its frames shown with placeholder addresses until a pair is heard;
//  4. else it is held (never shown) until one of the above, or it expires.
void MonitorStation::noteSeedCandidate(Receiver* by, int64_t t_ms) {
    for (MonitorSeedBook::Candidate& c : by->book->takeCandidates()) {
        ++join_stats_.candidates;
        LOG_MODEM(DEBUG, "[monitor] %s: seed candidate %08X seq %u (%u bytes, %s %s cw=%d)",
                  by->label.c_str(), static_cast<unsigned>(c.seed),
                  static_cast<unsigned>(c.header.seq), static_cast<unsigned>(c.header.length),
                  modulationToString(c.modulation), codeRateToString(c.rate), c.cw_count);
        HeldFrame held{std::move(c), t_ms, by};
        const uint32_t seed = held.c.seed;
        // 1. A known direction.
        bool done = false;
        for (auto& a : anonymous_) {
            if (a.seed == seed) {
                PendingSeed one;
                one.frames.push_back(std::move(held));
                a.last_ms = t_ms;
                releaseHeld(one, a.src, a.dst);
                done = true;
                break;
            }
        }
        if (done) continue;
        for (auto& s : sessions_) {
            if (s.follower->ended()) continue;
            const uint32_t i = s.follower->initiator(), r = s.follower->responder();
            for (const auto& dir : {std::make_pair(i, r), std::make_pair(r, i)}) {
                if (!done && protocol::ofdm_frame::sessionCrcSeed(dir.first, dir.second) == seed) {
                    PendingSeed one;
                    one.frames.push_back(std::move(held));
                    releaseHeld(one, dir.first, dir.second);
                    done = true;
                }
            }
            if (done) break;
        }
        if (done) continue;
        // 2. A pair heard together.
        for (const auto& p : heard_pairs_) {
            for (const auto& dir : {std::make_pair(p.src, p.dst), std::make_pair(p.dst, p.src)}) {
                if (done || protocol::ofdm_frame::sessionCrcSeed(dir.first, dir.second) != seed) {
                    continue;
                }
                ++join_stats_.seeds_by_pair;
                if (!findSession(dir.first, dir.second) &&
                    !recentlyEnded(dir.first, dir.second, t_ms)) {
                    SessionFollower::Heard heard;
                    heard.t_ms = t_ms;
                    heard.type = v2::FrameType::DATA;
                    heard.src_hash = dir.first;
                    heard.dst_hash = dir.second;
                    heard.seq = held.c.header.seq;
                    joinSession(dir.first, dir.second,
                                held.c.waveform == WaveformMode::OFDM_NARROW ? WaveformMode::OFDM_NARROW
                                : held.c.mcdpsk                              ? WaveformMode::MC_DPSK
                                                                             : WaveformMode::OFDM_CHIRP,
                                heard, t_ms);
                }
                PendingSeed one;
                one.frames.push_back(std::move(held));
                releaseHeld(one, dir.first, dir.second);
                done = true;
            }
            if (done) break;
        }
        if (done) continue;
        // 3. A second frame of a pending seed - held by this waveform, or by the other (one seed
        // space: an MC-DPSK and an OFDM frame of one direction confirm each other).
        const size_t own = held.c.mcdpsk ? 1 : 0;
        auto findPending = [&](size_t w) -> PendingSeed* {
            for (auto& p : pending_[w]) {
                if (p->seed == seed) return p.get();
            }
            return nullptr;
        };
        PendingSeed* pending = findPending(own);
        PendingSeed* other_hold = findPending(1 - own);
        if (pending || other_hold) {
            bool other_seq = false;
            bool same_frame = false;
            for (PendingSeed* p : {pending, other_hold}) {
                if (!p) continue;
                p->last_ms = t_ms;
                for (const HeldFrame& h : p->frames) {
                    if (h.c.header.seq != held.c.header.seq) other_seq = true;
                    if (h.c.mcdpsk == held.c.mcdpsk && h.c.info == held.c.info) same_frame = true;
                }
            }
            if (!pending) {
                auto fresh = std::make_unique<PendingSeed>();
                fresh->seed = seed;
                fresh->last_ms = t_ms;
                pending = fresh.get();
                pending_[own].push_back(std::move(fresh));
            }
            if (!same_frame && pending->frames.size() < kMaxHeldFramesPerSeed) {
                pending->frames.push_back(std::move(held));
            }
            if (!other_seq) continue;
            // Confirmed by seed alone: placeholder addresses, never a heard hash.
            ++join_stats_.seeds_confirmed;
            SeedDirection dir;
            dir.seed = seed;
            dir.last_ms = t_ms;
            uint64_t state = (static_cast<uint64_t>(seed) << 8) ^ 0x4D4F4E49544F52ull;  // "MONITOR"
            auto draw = [&]() {
                for (;;) {
                    state = mix64(state);
                    const uint32_t h = static_cast<uint32_t>(state & 0xFFFFFFu);
                    bool heard = names_.count(h) != 0 || isPlaceholder(h);
                    for (const auto& p : heard_pairs_) heard = heard || p.src == h || p.dst == h;
                    for (const auto& s : sessions_) {
                        heard = heard || s.follower->initiator() == h || s.follower->responder() == h;
                    }
                    if (v2::isAssignableCallsignHash(h) && !heard) return h;
                }
            };
            dir.src = draw();
            placeholders_[dir.src] = next_placeholder_++;
            dir.dst = draw();
            placeholders_[dir.dst] = next_placeholder_++;
            if (anonymous_.size() >= kMaxAnonymousDirections) {
                anonymous_.erase(std::min_element(
                    anonymous_.begin(), anonymous_.end(),
                    [](const SeedDirection& x, const SeedDirection& y) { return x.last_ms < y.last_ms; }));
            }
            anonymous_.push_back(dir);
            LOG_MODEM(INFO, "[monitor] seed %08X confirmed by two frames: %s -> %s (joined by "
                      "seed; addresses unknown until a control frame names them)",
                      static_cast<unsigned>(seed), nameOf(dir.src).c_str(), nameOf(dir.dst).c_str());
            for (auto& hold : pending_) {  // both waveforms' frames of the seed, OFDM's first
                for (size_t i = 0; i < hold.size(); ++i) {
                    if (hold[i]->seed != seed) continue;
                    auto confirmed = std::move(hold[i]);
                    hold.erase(hold.begin() + static_cast<std::ptrdiff_t>(i));
                    releaseHeld(*confirmed, dir.src, dir.dst);
                    break;
                }
            }
            continue;
        }
        // 4. Held, in this waveform's hold.
        auto& hold = pending_[own];
        if (hold.size() >= kMaxPendingSeeds) {
            hold.erase(std::min_element(
                hold.begin(), hold.end(),
                [](const auto& x, const auto& y) { return x->last_ms < y->last_ms; }));
        }
        auto p = std::make_unique<PendingSeed>();
        p->seed = seed;
        p->last_ms = t_ms;
        p->frames.push_back(std::move(held));
        hold.push_back(std::move(p));
    }
}

// The scouts' books: every direction the monitor knows - both directions of each followed session
// (real addresses) and the directions known by seed alone (placeholders). Solving stays on.
void MonitorStation::refreshSeedBooks() {
    std::vector<protocol::ofdm_frame::SeedHypothesis> hyps;
    for (const auto& s : sessions_) {
        if (s.follower->ended()) continue;
        const uint32_t i = s.follower->initiator(), r = s.follower->responder();
        hyps.push_back({protocol::ofdm_frame::sessionCrcSeed(i, r), i, r});
        hyps.push_back({protocol::ofdm_frame::sessionCrcSeed(r, i), r, i});
    }
    for (const auto& a : anonymous_) hyps.push_back({a.seed, a.src, a.dst});
    for (auto& s : scouts_) {
        if (s && s->book) s->book->setHypotheses(hyps, /*solve=*/true);
    }
}

// Pending seeds and directions known by seed alone live as long as a session can stay silent and
// still be alive (SessionFollower::longestSilenceHorizonMs); a closed session's pair as long as
// its close repeats.
void MonitorStation::expireJoinState(int64_t t_ms) {
    static const int64_t horizon = SessionFollower::longestSilenceHorizonMs();
    for (auto& hold : pending_) {
        hold.erase(std::remove_if(hold.begin(), hold.end(),
                                  [&](const auto& p) { return t_ms - p->last_ms > horizon; }),
                   hold.end());
    }
    anonymous_.erase(std::remove_if(anonymous_.begin(), anonymous_.end(),
                                    [&](const SeedDirection& a) { return t_ms - a.last_ms > horizon; }),
                     anonymous_.end());
    const int64_t close = static_cast<int64_t>(protocol::ConnectionConfig{}.disconnect_timeout_ms);
    for (auto it = ended_.begin(); it != ended_.end();) {
        it = t_ms - it->second > close ? ended_.erase(it) : std::next(it);
    }
}

namespace {

std::string printablePreview(const Bytes& payload, size_t max_chars) {
    std::string s;
    for (size_t i = 0; i < payload.size() && s.size() < max_chars; ++i) {
        const unsigned char c = payload[i];
        s.push_back(std::isprint(c) ? static_cast<char>(c) : '.');
    }
    if (payload.size() > max_chars) s += "...";
    return s;
}

// The connect pick as a summary line shows it: ": OFDM-CHIRP QPSK R1/2, 8 codewords/frame, peer
// SNR 12.0 dB".
std::string pickSummary(const v2::ConnectFrame& ack) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), ": %s %s %s, %d codewords/frame, peer SNR %.1f dB",
                  protocol::waveformModeToString(static_cast<WaveformMode>(ack.negotiated_mode)),
                  modulationToString(static_cast<Modulation>(ack.initial_modulation)),
                  codeRateToString(static_cast<CodeRate>(ack.initial_code_rate)),
                  static_cast<int>(ack.data_frame_cw_count), v2::decodeSNR(ack.measured_snr));
    return buf;
}

}  // namespace

// A tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001) the initiator's receiver of a followed call heard
// in that call's CRC domain: the responder's answer, followed as the CONNECT_ACK frame it replaces
// (v2::connectAckFrameOf) - the pick on both receivers, the initiator's connected. It names no
// one: the responder is shown by its address (or the callbook's "~CALL") until its first IDENT,
// which a station that answered with a tone sends at once (INV-STATION-ID-001). A tone changes no
// receiver's CFO state (isolateSessionCfo): it carries no chirp and no frame for one to learn from.
void MonitorStation::handleToneConnectAck(Receiver* by, const Report& rep) {
    Followed* session = nullptr;
    for (auto& s : sessions_) {
        if (!s.follower->ended() && s.rx[SessionFollower::kHearsResponder].get() == by) {
            session = &s;
            break;
        }
    }
    if (!session) return;
    SessionFollower& f = *session->follower;
    const uint32_t responder = f.responder();
    const uint32_t initiator = f.initiator();
    if (rep.tone_domain != v2::connectAckCrcDomain(initiator, responder)) return;
    const auto ack = v2::unpackConnectAckWord(rep.tone_word);
    if (!ack) return;
    const v2::ConnectFrame frame = v2::connectAckFrameOf(*ack, responder, initiator);

    MonitorEvent ev;
    ev.kind = MonitorEvent::Kind::Frame;
    ev.t_ms = rep.t_ms;
    ev.receiver = by->label;
    // No CFO: the tone pins its carrier to half a hypothesis step (10 Hz at 25 ms symbols, 21 Hz at
    // 12 ms), not to the decoded frames' tenth of a hertz the column shows.
    ev.has_frame_type = true;
    ev.frame_type = v2::FrameType::CONNECT_ACK;
    ev.from_hash = responder;
    ev.to_hash = initiator;
    ev.frame_bytes = 4;  // the word: the tone's 32 information bits
    const Bytes key{static_cast<uint8_t>(rep.tone_word), static_cast<uint8_t>(rep.tone_word >> 8),
                    static_cast<uint8_t>(rep.tone_word >> 16),
                    static_cast<uint8_t>(rep.tone_word >> 24),
                    static_cast<uint8_t>(rep.tone_domain), static_cast<uint8_t>(rep.tone_domain >> 8)};
    ev.frame_fnv = monitorFrameFnv(key);
    if (duplicateReport(ev.frame_fnv, by)) return;

    SessionFollower::Heard heard;
    heard.t_ms = rep.t_ms;
    heard.type = v2::FrameType::CONNECT_ACK;
    heard.src_hash = responder;
    heard.dst_hash = initiator;
    heard.connect = frame;
    heard.narrowband_call = rep.narrowband_call;
    applyCommands(*session, f.onFrame(heard), by);

    ev.from = nameOf(responder);
    ev.to = nameOf(initiator);
    char tone[48];
    std::snprintf(tone, sizeof(tone), " (tone, %u ms symbols)", rep.tone_symbol_ms);
    ev.summary = std::string(v2::frameTypeToString(ev.frame_type)) + " " + ev.from + " -> " + ev.to +
                 tone + pickSummary(frame);
    emit(std::move(ev));
}

void MonitorStation::handleReport(Receiver* by, Report& rep, bool isolate) {
    if (rep.tone_connect_ack) {
        handleToneConnectAck(by, rep);
        return;
    }
    MonitorEvent ev;
    ev.t_ms = rep.t_ms;
    ev.receiver = by->label;
    ev.snr_db = rep.snr_db;
    ev.snr_status = rep.snr_status;
    ev.cfo_hz = rep.cfo_hz;
    ev.evm_db = rep.evm_db;
    const auto header = v2::parseHeader(rep.data);
    if (header.valid && v2::isOFDMBurstPadHeader(header)) return;  // a burst's padding member
    // Every receiver's decode names the sender, the repeats of a frame included (the event is
    // reported once; the CFO knowledge is per receiver).
    if (header.valid && isolate) isolateSessionCfo(header.src_hash);
    ev.kind = MonitorEvent::Kind::Frame;
    ev.has_mode = true;
    ev.waveform = rep.waveform;
    ev.modulation = rep.modulation;
    ev.code_rate = rep.code_rate;
    ev.frame_bytes = rep.data.size();
    ev.burst_group = rep.burst_group;
    ev.burst_index = rep.burst_index;
    ev.frame_fnv = monitorFrameFnv(rep.data);
    if (duplicateReport(ev.frame_fnv, by)) return;
    ev.frame = rep.data;  // passive reassembly (MonitorTraffic) reads the DATA payloads
    if (!header.valid) {
        ev.summary = "frame (" + std::to_string(rep.data.size()) + " bytes, no v2 header)";
        emit(std::move(ev));
        return;
    }
    ev.has_frame_type = true;
    ev.frame_type = header.type;
    ev.seq = header.seq;
    ev.from_hash = header.src_hash;
    ev.to_hash = header.dst_hash;
    ev.payload_bytes = header.payload_len;
    for (auto& a : anonymous_) {
        if (a.src == header.src_hash && a.dst == header.dst_hash) a.last_ms = rep.t_ms;
    }

    // Names first: a CONNECT / CONNECT_ACK carries its sender's full callsign.
    std::optional<v2::ConnectFrame> connect;
    if (isHandshakeFrame(header.type)) {
        connect = v2::ConnectFrame::deserialize(rep.data);
        if (connect) {
            const std::string call = connect->getSrcCallsign();
            if (!call.empty()) names_[connect->src_hash] = displaySafeCallsign(call);  // INV-OFFAIR-001
            // Remembered for later runs only when the callsign hashes to the address it came from
            // (Callbook::learn checks it, and the callsign alphabet): INV-CALLBOOK-001.
            if (options_.callbook) options_.callbook->learn(call, connect->src_hash, utcNowMs());
        }
    }
    // ...and so does a station ID (INV-STATION-ID-001: IDENT, DISCONNECT, the close's ACK), whose
    // callsign must hash to its source (v2::stationIdOf).
    if (v2::isControlFrame(header.type) && !isHandshakeFrame(header.type)) {
        if (const auto ctrl = v2::ControlFrame::deserialize(rep.data)) {
            if (const auto call = v2::stationIdOf(*ctrl)) {
                names_[ctrl->src_hash] = displaySafeCallsign(*call);  // INV-OFFAIR-001
                if (options_.callbook) options_.callbook->learn(*call, ctrl->src_hash, utcNowMs());
            }
        }
    }

    // A pair named on the air (never a placeholder pair) may own a direction known by its seed
    // alone, or held seed candidates: identified first (Identified, and the held frames released -
    // older audio than this frame), so that what was shown under placeholders moves to the pair
    // before their session is joined.
    if (options_.join_mid_qso) notePairHeard(header.src_hash, header.dst_hash, rep.t_ms);

    // The session it belongs to: a CONNECT opens one (a new CONNECT between two stations whose
    // session has carried data is a new session), a CONNECT_ACK opens one whose CONNECT was missed,
    // and (joining mid-QSO) any other frame that names two stations on the air opens theirs.
    Followed* session = findSession(header.src_hash, header.dst_hash);
    if (header.type == v2::FrameType::CONNECT && session && session->follower->established()) {
        endSession(*session, rep.t_ms, "a new CONNECT");
        session = nullptr;
    }
    if (!session && (header.type == v2::FrameType::CONNECT ||
                     header.type == v2::FrameType::CONNECT_ACK)) {
        const bool connect_frame = header.type == v2::FrameType::CONNECT;
        startSession(connect_frame ? header.src_hash : header.dst_hash,
                     connect_frame ? header.dst_hash : header.src_hash, rep.t_ms);
        session = &sessions_.back();
    }
    SessionFollower::Heard heard;
    heard.t_ms = rep.t_ms;
    heard.type = header.type;
    heard.src_hash = header.src_hash;
    heard.dst_hash = header.dst_hash;
    heard.seq = header.seq;
    if (header.type == v2::FrameType::ACK && header.seq == v2::DISCONNECT_SEQ) {
        const auto ctrl = v2::ControlFrame::deserialize(rep.data);
        heard.disconnect_ack = ctrl && v2::isDisconnectAck(*ctrl);
    }
    heard.connect = connect;
    heard.narrowband_call = rep.narrowband_call;
    heard.decoded_by_idle = by == idle_.get();
    if (!session && joinable(header) &&
        !recentlyEnded(header.src_hash, header.dst_hash, rep.t_ms)) {
        session = joinSession(header.src_hash, header.dst_hash, sessionWaveformOf(by, rep), heard,
                              rep.t_ms);
    }
    if (session) {
        const bool was_ended = session->follower->ended();
        applyCommands(*session, session->follower->onFrame(heard), by);
        if (!was_ended && session->follower->ended()) {
            endSession(*session, rep.t_ms, session->follower->endReason());
        }
    }

    ev.from = nameOf(header.src_hash);
    ev.to = nameOf(header.dst_hash);
    std::string s = std::string(v2::frameTypeToString(header.type)) + " " + ev.from + " -> " + ev.to;
    if (connect && header.type == v2::FrameType::CONNECT_ACK) {
        s += pickSummary(*connect);
    } else if (connect && header.type == v2::FrameType::CONNECT) {
        const auto forced = static_cast<WaveformMode>(connect->negotiated_mode);
        if (forced != WaveformMode::AUTO) {
            s += std::string(" (asks for ") + protocol::waveformModeToString(forced) + ")";
        }
    } else if (v2::isDataFrame(header.type)) {
        if (auto df = v2::DataFrame::deserialize(rep.data)) {
            ev.payload_bytes = df->payload.size();
            s += " seq " + std::to_string(header.seq) + ", " + std::to_string(df->payload.size()) +
                 " bytes: \"" + printablePreview(df->payload, 32) + "\"";
        }
    } else if (monitorFrameSeqMeaningful(header.type, header.seq)) {
        s += " seq " + std::to_string(header.seq);
    }
    ev.summary = std::move(s);
    emit(std::move(ev));
}

void MonitorStation::feedAudio(const float* samples, size_t count) {
    // Every receiver hears the block, in the order they exist; then what they decoded is acted on
    // (never inside a decoder's callback: a station action reconfigures the decoders).
    std::vector<Receiver*> receivers;
    receivers.push_back(idle_.get());
    for (auto& s : scouts_) {
        if (s) receivers.push_back(s.get());
    }
    for (auto& s : sessions_) {
        for (auto& r : s.rx) {
            if (r) receivers.push_back(r.get());
        }
    }
    samples_fed_ += count;
    const int64_t now = audioTimeMs();
    for (Receiver* r : receivers) {
        // Receivers share the log and none has a callsign (the log prefix doubles as the address
        // filter's fallback): this line names the receiver whose lines follow, up to the next one.
        LOG_MODEM(TRACE, "[monitor] rx%d %s block to %lld ms", r->id, r->label.c_str(),
                  static_cast<long long>(now));
        r->modem.feedAudio(samples, count);
        r->modem.processRxBuffer();
    }
    for (Receiver* r : receivers) {
        if (r->reports.empty()) continue;
        std::vector<Report> reports;
        reports.swap(r->reports);
        for (auto& rep : reports) {
            rep.t_ms = now;
            handleReport(r, rep);
        }
    }
    // Seed candidates after the frames (a control frame decoded in this block may name their pair).
    for (auto& s : scouts_) {
        if (s && s->book) noteSeedCandidate(s.get(), now);
    }
    for (auto& s : sessions_) {
        const bool was_ended = s.follower->ended();
        s.follower->onTime(now);
        if (!was_ended && s.follower->ended()) endSession(s, now, s.follower->endReason());
    }
    // Ended sessions free their receivers (their rung-ladder counts kept).
    for (const auto& s : sessions_) {
        if (!s.follower->ended()) continue;
        for (const auto& r : s.rx) {
            if (!r) continue;
            const auto l = r->modem.monitorLadderStats();
            join_stats_.ladder_frames += l.frames;
            join_stats_.ladder_demodulations += l.demodulations;
            join_stats_.ladder_decodes += l.decodes;
            join_stats_.ladder_recovered += l.recovered;
        }
    }
    sessions_.erase(std::remove_if(sessions_.begin(), sessions_.end(),
                                   [](const Followed& s) { return s.follower->ended(); }),
                    sessions_.end());
    expireDuplicateMemory();
    if (options_.join_mid_qso) {
        expireJoinState(now);
        refreshSeedBooks();
    }
}

MonitorStation::JoinStats MonitorStation::joinStats() {
    JoinStats out = join_stats_;
    auto add = [&](Receiver* r) {
        if (!r) return;
        const auto l = r->modem.monitorLadderStats();
        out.ladder_frames += l.frames;
        out.ladder_demodulations += l.demodulations;
        out.ladder_decodes += l.decodes;
        out.ladder_recovered += l.recovered;
    };
    for (auto& s : scouts_) {
        add(s.get());
        if (s && s->book) {
            out.mcdpsk_solve_skipped += s->book->mcDpskSolveSkipped();
            out.mcdpsk_ambiguous += s->book->mcDpskAmbiguous();
        }
    }
    for (auto& s : sessions_) {
        for (auto& r : s.rx) add(r.get());
    }
    return out;
}

void MonitorStation::setSeedSolveAllowed(bool allowed) {
    for (auto& s : scouts_) {
        if (s && s->book) s->book->setMcDpskSolveAllowed(allowed);
    }
}

void MonitorStation::finish() {
    const int64_t now = audioTimeMs();
    for (auto& s : sessions_) {
        if (!s.follower->ended()) endSession(s, now, "end of audio");
        for (const auto& r : s.rx) {
            if (!r) continue;
            const auto l = r->modem.monitorLadderStats();
            join_stats_.ladder_frames += l.frames;
            join_stats_.ladder_demodulations += l.demodulations;
            join_stats_.ladder_decodes += l.decodes;
            join_stats_.ladder_recovered += l.recovered;
        }
    }
    sessions_.clear();
}

}  // namespace gui
}  // namespace ultra
