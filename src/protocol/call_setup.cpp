// call_setup.cpp - Layer 8 CallSetup (call_setup.hpp).

#include "protocol/call_setup.hpp"

#include "protocol/connect_ack_tone.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"

#include <cstdio>

namespace ultra {
namespace protocol {
namespace call {

namespace {

Action act(Action::Kind k) {
    Action a;
    a.kind = k;
    return a;
}
Action key(Bytes frame) {
    Action a = act(Action::Kind::Key);
    a.frame = std::move(frame);
    return a;
}
Action text(Action::Kind k, std::string t) {
    Action a = act(k);
    a.text = std::move(t);
    return a;
}

}  // namespace

// ── the accept table ──────────────────────────────────────────────────────────

ConnectVerdict classifyConnect(const ConnectFacts& f) {
    switch (f.phase) {
        case CallPhase::Idle:
            return f.answer_calls ? ConnectVerdict::Admit : ConnectVerdict::NotTakingCalls;
        case CallPhase::Calling:
            if (f.sender != Sender::Target) return ConnectVerdict::NakBusy;
            if (!f.src_has_callsign) return ConnectVerdict::NakNoCallsign;
            if (f.tie_break < 0) return ConnectVerdict::CollisionOurs;
            if (f.tie_break > 0) return ConnectVerdict::CollisionTheirs;
            return ConnectVerdict::NakSameCallsign;
        case CallPhase::SessionHalfOpen:
            if (f.sender != Sender::SessionPeer || !f.have_ack_copy) return ConnectVerdict::NakBusy;
            return f.replayed_within_half_interval ? ConnectVerdict::SameTransmission
                                                   : ConnectVerdict::ReplayAck;
        case CallPhase::Session:
            if (f.sender == Sender::SessionPeer && f.past_stale_window)
                return ConnectVerdict::PeerCalledAgain;
            return ConnectVerdict::NakBusy;
        case CallPhase::Closing:
            return ConnectVerdict::NakBusy;
    }
    return ConnectVerdict::NakBusy;
}

ReplyVerdict classifyConnectReply(CallPhase phase, Sender) {
    return phase == CallPhase::Calling ? ReplyVerdict::Take : ReplyVerdict::Ignore;
}

const char* toString(ConnectVerdict v) {
    switch (v) {
        case ConnectVerdict::NotTakingCalls: return "not taking calls";
        case ConnectVerdict::Admit: return "admit";
        case ConnectVerdict::CollisionTheirs: return "collision (theirs wins)";
        case ConnectVerdict::CollisionOurs: return "collision (ours wins)";
        case ConnectVerdict::NakNoCallsign: return "refused (no callsign)";
        case ConnectVerdict::NakSameCallsign: return "refused (our own callsign)";
        case ConnectVerdict::NakBusy: return "refused busy";
        case ConnectVerdict::ReplayAck: return "replay the CONNECT_ACK";
        case ConnectVerdict::SameTransmission: return "the same transmission";
        case ConnectVerdict::PeerCalledAgain: return "peer called again";
    }
    return "?";
}

std::string CallSetup::displayName(const std::string& src_call, uint32_t src_hash) {
    if (!src_call.empty()) return displaySafeCallsign(src_call);
    char hash_name[16];
    std::snprintf(hash_name, sizeof(hash_name), "0x%06X", static_cast<unsigned>(src_hash & 0xFFFFFFu));
    return hash_name;
}

CallPhase CallSetup::phaseOf(const SessionView& session) const {
    switch (session.phase) {
        case SessionView::Phase::None:
            return calling_.active ? CallPhase::Calling : CallPhase::Idle;
        case SessionView::Phase::Session:
            return (session.initiator || session.handshake_confirmed) ? CallPhase::Session
                                                                      : CallPhase::SessionHalfOpen;
        case SessionView::Phase::Closing:
            return CallPhase::Closing;
    }
    return CallPhase::Idle;
}

Sender CallSetup::senderOf(const RxConnectFrame& rx, const SessionView& session) const {
    const uint32_t src_hash = rx.frame.src_hash;
    if (calling_.active) {
        if ((!rx.src_call.empty() && rx.src_call == calling_.target) ||
            (!calling_.target.empty() && src_hash == calling_.target_hash)) {
            return Sender::Target;
        }
        return Sender::Other;
    }
    if (session.phase != SessionView::Phase::None) {
        if ((!rx.src_call.empty() && rx.src_call == session.peer_call) ||
            (src_hash != 0 && src_hash == v2::hashCallsign(session.peer_call)) ||
            (session.peer_hash != 0 && src_hash == session.peer_hash)) {
            return Sender::SessionPeer;
        }
    }
    return Sender::Other;
}

// ── our call ──────────────────────────────────────────────────────────────────

Actions CallSetup::placeCall(const PlaceCall& call) {
    Actions out;
    // This station's own call: a call parked for the operator will not be answered.
    releaseParked(out, "this station places its own call");
    // The call's target has told us no transmit release yet (its CONNECT_ACK will): the last
    // session's peer's does not carry over (A5).
    out.push_back(act(Action::Kind::PeerTxRelease));
    LOG_MODEM(INFO, "Connection: Connecting to %s", call.target.c_str());
    out.push_back(act(Action::Kind::ConnectWaveform));
    // The modem's per-call state starts afresh: the call's CONNECT count, its bandwidth, the
    // reverse link's tone reading.
    out.push_back(act(Action::Kind::OutboundCallStart));

    Calling c;
    c.active = true;
    c.target = call.target;
    c.target_hash = v2::hashCallsign(call.target);
    c.forced_modulation = call.forced_modulation;
    c.forced_code_rate = call.forced_code_rate;
    calling_ = c;
    cancel_ = Cancel{};  // this call supersedes a cancelled one's DISCONNECT

    // INV-CONNECT-LBT-001: listen before keying the first CONNECT too, as every retry does. It is
    // due now; the tick keys it once the channel reads clear, held at most one retry interval.
    calling_.first_pending = true;
    calling_.timer_ms = 0;
    return out;
}

void CallSetup::keyConnect(Actions& out, const Settings& s, const HandshakeTiming& t,
                           const Env& env, bool retry) {
    // A random back-off on every wait (BUG-SIMULTANEOUS-CONNECT-LOCKSTEP): two stations whose
    // CONNECTs crossed drift apart instead of keying over each other every time.
    const uint32_t jitter = env.jitter ? env.jitter(t.retry_interval_ms / 2u) : 0u;
    calling_.timer_ms = t.retry_interval_ms + jitter;

    auto f = v2::ConnectFrame::makeConnect(s.local_call, calling_.target, s.mode_capabilities,
                                           s.preferred_mode,
                                           static_cast<uint8_t>(calling_.forced_modulation),
                                           static_cast<uint8_t>(calling_.forced_code_rate));
    f.tx_release_10ms = s.tx_release_10ms;
    // This station hears a tone CONNECT_ACK when its frontend listens for one.
    if (s.hears_connect_ack_tone) f.flags |= v2::Flags::CONNECT_TONE_ACK_OK;
    Bytes data = f.serialize();
    LOG_MODEM(INFO, "Connection: Sending CONNECT%s (%zu bytes, forced_mod=%d, forced_rate=%d)",
              retry ? " retry" : "", data.size(), static_cast<int>(calling_.forced_modulation),
              static_cast<int>(calling_.forced_code_rate));
    out.push_back(key(std::move(data)));
    calling_.connect_keyed = true;
    calling_.armed_ms = calling_.timer_ms;
    // INV-HANDSHAKE-TONE-ACK-001: listen for a tone CONNECT_ACK until the next CONNECT.
    if (s.hears_connect_ack_tone) {
        calling_.tone_expected = true;
        Action a = act(Action::Kind::ExpectConnectAckTone);
        a.domain = v2::connectAckCrcDomain(v2::hashCallsign(s.local_call), calling_.target_hash);
        a.ms = calling_.timer_ms;
        a.narrowband = s.call_narrowband;
        out.push_back(std::move(a));
    }
}

void CallSetup::endToneWait(Actions& out) {
    if (!calling_.tone_expected) return;
    calling_.tone_expected = false;
    out.push_back(act(Action::Kind::EndConnectAckToneWait));
}

void CallSetup::tickCalling(Actions& out, uint32_t elapsed_ms, const Settings& s,
                            const HandshakeTiming& t, const Env& env) {
    Calling& c = calling_;
    // The hold of a due CONNECT counts every tick, not only the poll ticks that read the carrier
    // sense: counted per poll it grew by one tick per 100 ms poll, and a busy channel held each
    // CONNECT interval x poll / tick (~125 s at a 60 Hz tick) instead of one interval
    // (BUG-LBT-HOLD-COUNTS-POLLS-NOT-TIME).
    if (c.due) c.defer_ms = c.defer_ms > UINT32_MAX - elapsed_ms ? UINT32_MAX : c.defer_ms + elapsed_ms;
    if (elapsed_ms >= c.timer_ms && c.defer_ms < t.retry_interval_ms && env.channel_busy &&
        env.channel_busy()) {
        // Listen before keying a CONNECT (INV-CONNECT-LBT-001): no retry budget spent; bounded by
        // one retry interval per CONNECT.
        if (c.first_pending && !c.due) {
            LOG_MODEM(INFO, "Connection: channel busy - the first CONNECT waits for it to clear "
                            "(listen before talk)");
        }
        c.due = true;
        c.timer_ms = t.poll_ms;
        return;
    }
    if (elapsed_ms < c.timer_ms) {
        c.timer_ms -= elapsed_ms;
        return;
    }
    c.defer_ms = 0;
    c.due = false;
    if (c.first_pending) {
        c.first_pending = false;
        if (c.due) LOG_MODEM(INFO, "Connection: channel clear - sending the first CONNECT");
        keyConnect(out, s, t, env, /*retry=*/false);
        return;
    }
    ++c.retries;
    if (c.retries >= s.connect_retries) {
        LOG_MODEM(ERROR, "Connection: Connect failed after %d attempts", s.connect_retries);
        char reason[64];
        std::snprintf(reason, sizeof(reason), "Connection timeout after %d attempts",
                      s.connect_retries);
        Action a = text(Action::Kind::CallEnded, reason);
        a.failed = true;
        out.push_back(std::move(a));
        return;
    }
    LOG_MODEM(WARN, "Connection: Connect timeout, retrying (%d/%d)", c.retries + 1,
              s.connect_retries);
    keyConnect(out, s, t, env, /*retry=*/true);
}

Actions CallSetup::cancel(const Settings& s, const HandshakeTiming& t) {
    Actions out;
    if (!calling_.active) return out;
    Cancel next;
    if (calling_.connect_keyed && !calling_.target.empty()) {
        next.frame = v2::ControlFrame::makeDisconnect(s.local_call, calling_.target).serialize();
        // Keyed inside the target's answer window it lands on a target transmitting its answer.
        const uint32_t since_keyed =
            calling_.armed_ms > calling_.timer_ms ? calling_.armed_ms - calling_.timer_ms : 0u;
        const uint32_t window = t.cancelAnswerWindowMs();
        next.wait_ms = window > since_keyed ? window - since_keyed : 0u;
    }
    const std::string target = calling_.target;
    out.push_back(text(Action::Kind::CallEnded, "Cancelled"));
    // The session owner's sessionEnded() runs inside CallEnded; the cancel is the idle station's.
    cancel_ = std::move(next);
    if (!cancel_.frame.empty()) {
        LOG_MODEM(INFO, "Connection: call to %s cancelled after its CONNECT went out - one "
                        "DISCONNECT to it after its answer window (%u ms) and a clear channel",
                  target.c_str(), cancel_.wait_ms);
    }
    return out;
}

void CallSetup::tickCancel(Actions& out, uint32_t elapsed_ms, const HandshakeTiming& t,
                           const Env& env) {
    Cancel& c = cancel_;
    if (c.frame.empty()) return;
    if (c.wait_ms > 0) {
        c.wait_ms -= std::min(c.wait_ms, elapsed_ms);
        return;
    }
    if (c.hold_ms < t.retry_interval_ms && env.channel_busy && env.channel_busy()) {
        c.hold_ms += elapsed_ms;
        return;
    }
    LOG_MODEM(INFO, "Connection: Sending the cancelled call's DISCONNECT (held %u ms)", c.hold_ms);
    Bytes frame = std::move(c.frame);
    cancel_ = Cancel{};
    out.push_back(key(std::move(frame)));
}

// ── a CONNECT to us ───────────────────────────────────────────────────────────

Actions CallSetup::onConnect(const RxConnectFrame& rx, const SessionView& session,
                             const Settings& s, const HandshakeTiming& t) {
    Actions out;
    const v2::ConnectFrame& frame = rx.frame;
    const CallPhase phase = phaseOf(session);
    const Sender sender = senderOf(rx, session);
    const std::string name = displayName(rx.src_call, frame.src_hash);

    ConnectFacts f;
    f.phase = phase;
    f.sender = sender;
    f.answer_calls = s.answer_calls;
    f.src_has_callsign = !rx.src_call.empty();
    f.tie_break = rx.src_call.empty() ? 0 : s.local_call.compare(rx.src_call);
    f.past_stale_window = session.age_ms > t.stale_copy_window_ms;
    f.have_ack_copy = !answered_.ack_frame.empty();
    f.replayed_within_half_interval =
        answered_.replayed &&
        session.age_ms - answered_.replayed_at_ms < t.retry_interval_ms / 2u;
    const ConnectVerdict v = classifyConnect(f);

    // Before anything is answered: the CONNECT_ACK must not start inside the caller's release. Only a
    // CONNECT we may answer sets it - an idle station's caller, our target or our session peer
    // (INV-TX-RELEASE-001, A5). A peer calling again is noted when its CONNECT is classified anew.
    if ((phase == CallPhase::Idle || sender != Sender::Other) &&
        v != ConnectVerdict::PeerCalledAgain) {
        Action a = act(Action::Kind::PeerTxRelease);
        a.ms = static_cast<uint32_t>(frame.tx_release_10ms) * 10u;
        out.push_back(std::move(a));
    }

    const auto nak = [&] {
        out.push_back(key(v2::ConnectFrame::makeConnectNakByHash(s.local_call, frame.src_hash).serialize()));
    };
    bool admit = false;
    bool from_target = false;
    switch (v) {
        case ConnectVerdict::NotTakingCalls:
            LOG_MODEM(INFO, "Connection: CONNECT from %s while not taking calls - not answered",
                      name.c_str());
            return out;
        case ConnectVerdict::Admit:
            admit = true;
            break;
        case ConnectVerdict::NakBusy:
            if (phase == CallPhase::Calling) {
                LOG_MODEM(WARN, "Connection: Rejecting CONNECT from %s (busy calling %s)",
                          name.c_str(), calling_.target.c_str());
            } else {
                LOG_MODEM(WARN, "Connection: Rejecting CONNECT from %s (busy)", name.c_str());
            }
            nak();
            return out;
        case ConnectVerdict::NakNoCallsign:
            LOG_MODEM(WARN, "Connection: Simultaneous CONNECT without callsign, rejecting");
            nak();
            return out;
        case ConnectVerdict::NakSameCallsign:
            LOG_MODEM(WARN, "Connection: Simultaneous CONNECT with identical callsign %s, rejecting",
                      s.local_call.c_str());
            nak();
            return out;
        case ConnectVerdict::CollisionOurs:
            LOG_MODEM(INFO, "Connection: Simultaneous CONNECT, local %s < remote %s, keeping our "
                            "connect attempt", s.local_call.c_str(), rx.src_call.c_str());
            return out;
        case ConnectVerdict::CollisionTheirs:
            LOG_MODEM(INFO, "Connection: Simultaneous CONNECT, local %s > remote %s, abandoning "
                            "local and accepting inbound", s.local_call.c_str(), rx.src_call.c_str());
            // Our call yields to theirs: the session we asked for, answered even when this station
            // takes no unsolicited calls (BUG-SIMULTANEOUS-CALL-LOCKSTEP).
            endToneWait(out);
            calling_ = Calling{};
            out.push_back(act(Action::Kind::CallYielded));
            admit = true;
            from_target = true;
            break;
        case ConnectVerdict::SameTransmission:
            out.push_back(act(Action::Kind::HalfOpenPeerHeard));
            LOG_MODEM(INFO, "Connection: Duplicate CONNECT from %s %u ms after the last CONNECT_ACK "
                            "replay: the same transmission (heard twice), not replayed again",
                      name.c_str(), session.age_ms - answered_.replayed_at_ms);
            return out;
        case ConnectVerdict::ReplayAck: {
            out.push_back(act(Action::Kind::HalfOpenPeerHeard));
            LOG_MODEM(WARN, "Connection: Duplicate CONNECT from %s while responder ACK unconfirmed; "
                            "re-sending cached CONNECT_ACK", name.c_str());
            Action a = act(Action::Kind::KeyConnectAck);
            a.frame = answered_.ack_frame;
            a.tone = answered_.tone;
            a.domain = answered_.domain;
            a.narrowband = answered_.narrowband;
            out.push_back(std::move(a));
            answered_.replayed = true;
            answered_.replayed_at_ms = session.age_ms;
            return out;
        }
        case ConnectVerdict::PeerCalledAgain: {
            // Our peer calls again: it holds no session, so ours is over (INV-PEER-RECALL-001); the
            // call is then a new inbound one under this station's own call settings: the session's
            // owner ends the session and hands the CONNECT back (Idle row).
            LOG_MODEM(WARN, "Connection: %s called again %u ms into our session - its session is "
                            "gone; ending ours and taking the call", name.c_str(), session.age_ms);
            Action a = text(Action::Kind::EndSession, "Peer called again (its session ended)");
            a.rx = rx;
            out.push_back(std::move(a));
            return out;
        }
    }
    if (!admit) return out;

    if (s.auto_accept || from_target) {
        Action a = act(Action::Kind::Answer);
        a.rx = rx;
        out.push_back(std::move(a));
        // A call parked before auto-accept was turned back on: answered now, or superseded.
        if (parked_.active) {
            releaseParked(out, frame.src_hash == parked_.frame.src_hash
                                   ? "answered automatically"
                                   : "this station answered another call");
        }
        return out;
    }
    park(out, rx, s, t);
    return out;
}

// ── the operator's call ───────────────────────────────────────────────────────

void CallSetup::park(Actions& out, const RxConnectFrame& rx, const Settings& s,
                     const HandshakeTiming& t) {
    const v2::ConnectFrame& frame = rx.frame;
    if (parked_.active && frame.src_hash != parked_.frame.src_hash) {
        // One call at a time: the operator is deciding on the first; answering a second caller
        // would key over the first one's retries. The second caller keeps retrying.
        LOG_MODEM(INFO, "Connection: CONNECT from %s while the call from %s waits for the operator - "
                        "not answered",
                  displayName(rx.src_call, frame.src_hash).c_str(),
                  displayName(parked_.src_call, parked_.frame.src_hash).c_str());
        return;
    }
    if (!parked_.active) {
        Parked p;
        p.active = true;
        p.frame = frame;
        p.src_call = rx.src_call;
        parked_ = p;
        const std::string name = displayName(rx.src_call, frame.src_hash);
        LOG_MODEM(INFO, "Connection: Incoming call from %s parked for the operator (an answer within "
                        "%u ms of a CONNECT goes at once; the call is dropped after %u ms of silence)",
                  name.c_str(), t.parkedAnswerWindowMs(), t.parkedSilenceLimitMs());
        out.push_back(text(Action::Kind::IncomingCall, name));
        return;
    }
    // The caller's retry of the parked CONNECT: its freshest frame, received now.
    parked_.frame = frame;
    if (!rx.src_call.empty()) parked_.src_call = rx.src_call;
    parked_.since_heard_ms = 0;
    const std::string name = displayName(parked_.src_call, parked_.frame.src_hash);
    if (parked_.decision == Parked::Decision::Pending) {
        LOG_MODEM(INFO, "Connection: CONNECT retry from %s - the call still waits for the operator",
                  name.c_str());
        return;
    }
    LOG_MODEM(INFO, "Connection: CONNECT retry from %s - answering the operator's %s now",
              name.c_str(), parked_.decision == Parked::Decision::Accept ? "accept" : "reject");
    answerParkedNow(out, s);
}

Actions CallSetup::acceptCall(const Settings& s, const HandshakeTiming& t, bool& ok) {
    Actions out;
    ok = parked_.active;
    if (ok) decide(out, Parked::Decision::Accept, s, t);
    return out;
}

Actions CallSetup::rejectCall(const Settings& s, const HandshakeTiming& t, bool& ok) {
    Actions out;
    ok = parked_.active;
    if (ok) decide(out, Parked::Decision::Reject, s, t);
    return out;
}

// The operator's decision: at once while the caller still listens for the CONNECT it last sent,
// else on the reception of its next CONNECT.
void CallSetup::decide(Actions& out, Parked::Decision d, const Settings& s,
                       const HandshakeTiming& t) {
    const bool accept = d == Parked::Decision::Accept;
    const std::string name = displayName(parked_.src_call, parked_.frame.src_hash);
    const uint32_t window_ms = t.parkedAnswerWindowMs();
    if (parked_.since_heard_ms <= window_ms) {
        LOG_MODEM(INFO, "Connection: %s the call from %s %u ms after its CONNECT (the caller listens "
                        "%u ms): answering now",
                  accept ? "Accepting" : "Rejecting", name.c_str(), parked_.since_heard_ms, window_ms);
        // The answer must not start inside the caller's release: a CONNECT from another station since
        // may have replaced the release noted on reception (INV-TX-RELEASE-001).
        Action r = act(Action::Kind::PeerTxRelease);
        r.ms = static_cast<uint32_t>(parked_.frame.tx_release_10ms) * 10u;
        out.push_back(std::move(r));
        parked_.decision = d;
        answerParkedNow(out, s);
        return;
    }
    parked_.decision = d;
    LOG_MODEM(INFO, "Connection: %s the call from %s %u ms after its CONNECT - past the caller's %u ms "
                    "listening window: answering its next CONNECT on reception",
              accept ? "Accepting" : "Rejecting", name.c_str(), parked_.since_heard_ms, window_ms);
}

// Accept through the answer path, reject with a CONNECT_NAK by the caller's hash. The call is no
// longer parked once answered, and the prompt goes away after the answer.
void CallSetup::answerParkedNow(Actions& out, const Settings& s) {
    const Parked call = parked_;
    parked_ = Parked{};
    if (call.decision == Parked::Decision::Accept) {
        Action a = act(Action::Kind::Answer);
        a.rx = RxConnectFrame{call.frame, call.src_call};
        out.push_back(std::move(a));
    } else {
        Bytes nak = v2::ConnectFrame::makeConnectNakByHash(s.local_call, call.frame.src_hash).serialize();
        LOG_MODEM(INFO, "Connection: Sending CONNECT_NAK to %s (%zu bytes)",
                  displayName(call.src_call, call.frame.src_hash).c_str(), nak.size());
        out.push_back(key(std::move(nak)));
    }
    out.push_back(text(Action::Kind::IncomingCall, ""));
}

void CallSetup::releaseParked(Actions& out, const char* why) {
    if (!parked_.active) return;
    LOG_MODEM(INFO, "Connection: The call from %s no longer waits for the operator (%s)",
              displayName(parked_.src_call, parked_.frame.src_hash).c_str(), why);
    parked_ = Parked{};
    out.push_back(text(Action::Kind::IncomingCall, ""));
}

// ── replies ───────────────────────────────────────────────────────────────────

Actions CallSetup::onConnectAck(const RxConnectFrame& rx, const Settings&) {
    Actions out;
    const Sender sender =
        calling_.active && ((!rx.src_call.empty() && rx.src_call == calling_.target) ||
                            rx.frame.src_hash == calling_.target_hash)
            ? Sender::Target
            : Sender::Other;
    if (classifyConnectReply(calling_.active ? CallPhase::Calling : CallPhase::Idle, sender) !=
        ReplyVerdict::Take) {
        LOG_MODEM(DEBUG, "Connection: Ignoring CONNECT_ACK (no call out)");
        return out;
    }
    Action a = act(Action::Kind::CallConnected);
    a.rx = rx;
    out.push_back(std::move(a));
    return out;
}

Actions CallSetup::onConnectNak(const RxConnectFrame& rx, const Settings&) {
    Actions out;
    if (classifyConnectReply(calling_.active ? CallPhase::Calling : CallPhase::Idle, Sender::Other) !=
        ReplyVerdict::Take) {
        return out;
    }
    LOG_MODEM(WARN, "Connection: Connection rejected by %s", calling_.target.c_str());
    (void)rx;
    Action a = text(Action::Kind::CallEnded, "Connection rejected");
    a.failed = true;
    out.push_back(std::move(a));
    return out;
}

void CallSetup::answered(const Bytes& ack_frame,
                         const std::optional<waveform::tone_burst_ack::ToneBurstAckPayload>& tone,
                         uint16_t domain, bool narrowband) {
    Answered a;
    a.ack_frame = ack_frame;
    a.tone = tone;
    a.domain = domain;
    a.narrowband = narrowband;
    answered_ = a;
}

// ── lifetimes ─────────────────────────────────────────────────────────────────

Actions CallSetup::sessionStarted() {
    Actions out;
    endToneWait(out);
    calling_ = Calling{};
    cancel_ = Cancel{};  // a cancelled call's DISCONNECT belongs to the idle station only
    return out;
}

Actions CallSetup::sessionEnded() {
    Actions out;
    endToneWait(out);
    calling_ = Calling{};
    answered_ = Answered{};
    releaseParked(out, "session reset");
    return out;
}

Actions CallSetup::reset() {
    Actions out;
    releaseParked(out, "connection reset");
    *this = CallSetup{};
    return out;
}

Actions CallSetup::tick(uint32_t elapsed_ms, const Settings& s, const HandshakeTiming& t,
                        const Env& env) {
    Actions out;
    // A parked call ages; a caller silent past its longest retry gap gave up.
    if (parked_.active) {
        parked_.since_heard_ms = parked_.since_heard_ms > UINT32_MAX - elapsed_ms
                                     ? UINT32_MAX
                                     : parked_.since_heard_ms + elapsed_ms;
        const uint32_t limit = t.parkedSilenceLimitMs();
        if (parked_.since_heard_ms > limit) {
            char why[96];
            std::snprintf(why, sizeof(why), "its caller silent %u ms, past its longest retry gap %u ms",
                          parked_.since_heard_ms, limit);
            releaseParked(out, why);
        }
    }
    if (calling_.active) {
        tickCalling(out, elapsed_ms, s, t, env);
    } else {
        tickCancel(out, elapsed_ms, t, env);
    }
    return out;
}

}  // namespace call
}  // namespace protocol
}  // namespace ultra
