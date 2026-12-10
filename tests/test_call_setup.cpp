// CallSetup (src/protocol/call_setup.hpp): the Layer 8 call state machine, tested on its own - the
// accept table row by row, and each lifetime against the invariants it carries (INV-CONNECT-LBT-001,
// INV-CALL-COLLISION-001, INV-CALL-CANCEL-001, INV-PEER-RECALL-001, INV-HANDSHAKE-TONE-ACK-001,
// INV-TX-RELEASE-001's scope, the parked-call windows, the half-open replay rule).

#include "protocol/call_setup.hpp"
#include "protocol/connect_ack_tone.hpp"

#include <cstdio>
#include <string>

using namespace ultra;
using namespace ultra::protocol;
using namespace ultra::protocol::call;
using K = Action::Kind;

namespace {

int g_failed = 0;
int g_passed = 0;
#define CHECK(cond, msg)                                                         \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, msg);       \
            ++g_failed;                                                          \
            return;                                                              \
        }                                                                        \
    } while (0)

void run(const char* name, void (*fn)()) {
    const int before = g_failed;
    fn();
    std::printf("  %s: %s\n", name, g_failed == before ? "PASS" : "FAIL");
    if (g_failed == before) ++g_passed;
}

Settings settings(const std::string& call = "TEST5M") {
    Settings s;
    s.local_call = call;
    s.connect_retries = 6;
    s.mode_capabilities = 0x07;
    s.preferred_mode = 0x01;
    s.tx_release_10ms = 3;
    s.hears_connect_ack_tone = true;
    return s;
}
HandshakeTiming timing() {
    HandshakeTiming t;
    t.retry_interval_ms = 20000;
    t.connect_airtime_ms = 5000;
    t.poll_ms = 100;
    t.stale_copy_window_ms = 50000;
    return t;
}
struct FakeEnv {
    bool busy = false;
    int busy_reads = 0;
    int jitter_draws = 0;
    uint32_t jitter_value = 1000;
    Env env() {
        Env e;
        e.channel_busy = [this] { ++busy_reads; return busy; };
        e.jitter = [this](uint32_t span) { ++jitter_draws; return std::min(jitter_value, span); };
        return e;
    }
};

int count(const Actions& a, K k) {
    int n = 0;
    for (const auto& x : a) n += x.kind == k;
    return n;
}
const Action* find(const Actions& a, K k) {
    for (const auto& x : a)
        if (x.kind == k) return &x;
    return nullptr;
}
v2::FrameType keyedType(const Action& a) {
    const auto h = v2::parseHeader(a.frame);
    return h.valid ? h.type : v2::FrameType::DATA;
}
RxConnectFrame connectFrom(const std::string& from, const std::string& to, uint8_t release_10ms = 0) {
    RxConnectFrame rx;
    rx.frame = v2::ConnectFrame::makeConnect(from, to, 0x07, 0x01, 0xFF, 0xFF);
    rx.frame.tx_release_10ms = release_10ms;
    rx.src_call = from;
    return rx;
}
SessionView idle() { return SessionView{}; }
SessionView session(const std::string& peer, bool initiator, bool confirmed, uint32_t age_ms) {
    SessionView v;
    v.phase = SessionView::Phase::Session;
    v.initiator = initiator;
    v.handshake_confirmed = confirmed;
    v.peer_call = peer;
    v.peer_hash = v2::hashCallsign(peer);
    v.age_ms = age_ms;
    return v;
}
// Our call, and the tick right after it that keys the first CONNECT (as Connection runs it).
Actions place(CallSetup& c, const PlaceCall& call, const Settings& s, const HandshakeTiming& t,
              FakeEnv& fe) {
    Actions a = c.placeCall(call);
    Actions b = c.tick(0, s, t, fe.env());
    a.insert(a.end(), b.begin(), b.end());
    return a;
}
// Tick until an action of kind k appears (or limit_ms passes); returns the elapsed time.
uint32_t tickUntil(CallSetup& c, K k, const Settings& s, const HandshakeTiming& t, FakeEnv& fe,
                   uint32_t limit_ms, Actions* got = nullptr) {
    for (uint32_t ms = 10; ms <= limit_ms; ms += 10) {
        Actions a = c.tick(10, s, t, fe.env());
        if (find(a, k)) {
            if (got) *got = a;
            return ms;
        }
    }
    return UINT32_MAX;
}

// ── the accept table ──────────────────────────────────────────────────────────

void table_rows() {
    ConnectFacts f;
    f.phase = CallPhase::Idle;
    CHECK(classifyConnect(f) == ConnectVerdict::Admit, "idle admits");
    f.answer_calls = false;
    CHECK(classifyConnect(f) == ConnectVerdict::NotTakingCalls, "idle not taking calls");

    f = {};
    f.phase = CallPhase::Calling;
    f.sender = Sender::Other;
    CHECK(classifyConnect(f) == ConnectVerdict::NakBusy, "calling: a third station is refused (A2)");
    f.sender = Sender::Target;
    CHECK(classifyConnect(f) == ConnectVerdict::NakNoCallsign, "calling: target without callsign");
    f.src_has_callsign = true;
    f.tie_break = -1;
    CHECK(classifyConnect(f) == ConnectVerdict::CollisionOurs, "calling: ours wins");
    f.tie_break = 1;
    CHECK(classifyConnect(f) == ConnectVerdict::CollisionTheirs, "calling: theirs wins");
    f.tie_break = 0;
    CHECK(classifyConnect(f) == ConnectVerdict::NakSameCallsign, "calling: same callsign");
    f.answer_calls = false;
    f.tie_break = 1;
    CHECK(classifyConnect(f) == ConnectVerdict::CollisionTheirs,
          "calling: the session we asked for is taken without answer_calls");

    f = {};
    f.phase = CallPhase::SessionHalfOpen;
    f.sender = Sender::SessionPeer;
    CHECK(classifyConnect(f) == ConnectVerdict::NakBusy, "half-open without an ACK copy");
    f.have_ack_copy = true;
    CHECK(classifyConnect(f) == ConnectVerdict::ReplayAck, "half-open replays");
    f.replayed_within_half_interval = true;
    CHECK(classifyConnect(f) == ConnectVerdict::SameTransmission, "half-open: the same copy");
    f.sender = Sender::Other;
    CHECK(classifyConnect(f) == ConnectVerdict::NakBusy, "half-open: a stranger is refused");

    f = {};
    f.phase = CallPhase::Session;
    f.sender = Sender::SessionPeer;
    CHECK(classifyConnect(f) == ConnectVerdict::NakBusy, "session: a late copy is refused busy");
    f.past_stale_window = true;
    CHECK(classifyConnect(f) == ConnectVerdict::PeerCalledAgain, "session: the peer calls again (A3)");
    f.sender = Sender::Other;
    CHECK(classifyConnect(f) == ConnectVerdict::NakBusy, "session: a stranger is refused");

    f = {};
    f.phase = CallPhase::Closing;
    for (Sender s : {Sender::SessionPeer, Sender::Other}) {
        f.sender = s;
        CHECK(classifyConnect(f) == ConnectVerdict::NakBusy, "closing refuses");
    }

    for (CallPhase p : {CallPhase::Idle, CallPhase::SessionHalfOpen, CallPhase::Session,
                        CallPhase::Closing}) {
        CHECK(classifyConnectReply(p, Sender::Target) == ReplyVerdict::Ignore,
              "a reply outside a call is ignored");
    }
    CHECK(classifyConnectReply(CallPhase::Calling, Sender::Target) == ReplyVerdict::Take,
          "our target's reply is taken");
}

// ── our call ──────────────────────────────────────────────────────────────────

void first_connect_listens_before_talk() {
    CallSetup c;
    Settings s = settings();
    HandshakeTiming t = timing();
    FakeEnv fe;
    fe.busy = true;
    Actions a = place(c, {"TEST7Q"}, s, t, fe);
    CHECK(c.calling(), "the call is out");
    CHECK(count(a, K::Key) == 0, "no CONNECT keyed over a busy channel");
    CHECK(count(a, K::OutboundCallStart) == 1 && count(a, K::ConnectWaveform) == 1,
          "the modem's call state starts");
    CHECK(fe.jitter_draws == 0, "no jitter drawn before a CONNECT");
    fe.busy = false;
    Actions got;
    const uint32_t at = tickUntil(c, K::Key, s, t, fe, 2000, &got);
    CHECK(at <= 200, "the first CONNECT keys once the channel clears");
    CHECK(c.connectKeyed(), "the CONNECT reached the transmitter");
    CHECK(fe.jitter_draws == 1, "one jitter draw for the CONNECT");
}

void connect_frame_is_the_wire_frame() {
    CallSetup c;
    Settings s = settings();
    FakeEnv fe;
    Actions a = place(c, {"TEST7Q", Modulation::QPSK, CodeRate::R1_2}, s, timing(), fe);
    const Action* k = find(a, K::Key);
    CHECK(k != nullptr, "the first CONNECT keys on a clear channel");
    auto want = v2::ConnectFrame::makeConnect("TEST5M", "TEST7Q", 0x07, 0x01,
                                              static_cast<uint8_t>(Modulation::QPSK),
                                              static_cast<uint8_t>(CodeRate::R1_2));
    want.tx_release_10ms = 3;
    want.flags |= v2::Flags::CONNECT_TONE_ACK_OK;
    CHECK(k->frame == want.serialize(), "byte-identical to the CONNECT Connection built");
    const Action* e = find(a, K::ExpectConnectAckTone);
    CHECK(e != nullptr, "the tone CONNECT_ACK is listened for");
    CHECK(e->domain == v2::connectAckCrcDomain(v2::hashCallsign("TEST5M"), v2::hashCallsign("TEST7Q")),
          "in the call's CRC domain");
    CHECK(e->ms == 20000 + 1000, "until the next CONNECT");
    CHECK(c.connectAckToneExpected(), "the tone wait runs");
}

void retry_budget_and_spacing() {
    CallSetup c;
    Settings s = settings();
    HandshakeTiming t = timing();
    FakeEnv fe;
    Actions a = place(c, {"TEST7Q"}, s, t, fe);
    int connects = count(a, K::Key);
    uint32_t since = 0;
    bool ended = false;
    for (int i = 0; i < 20000 && !ended; ++i) {
        Actions b = c.tick(10, s, t, fe.env());
        since += 10;
        if (find(b, K::Key)) {
            CHECK(since == 21000, "a retry comes interval + jitter after the previous CONNECT");
            since = 0;
            ++connects;
        }
        if (const Action* e = find(b, K::CallEnded)) {
            CHECK(e->failed, "a timed-out call is counted failed");
            CHECK(e->text == "Connection timeout after 6 attempts", "the reason");
            ended = true;
        }
    }
    CHECK(ended, "the call ends");
    CHECK(connects == 6, "six CONNECTs in all");
    CHECK(fe.busy_reads == 7, "the carrier sense is read only when a CONNECT is due: at the call "
                              "and at each of the six expiries");
}

void busy_hold_is_bounded() {
    CallSetup c;
    Settings s = settings();
    HandshakeTiming t = timing();
    FakeEnv fe;
    place(c, {"TEST7Q"}, s, t, fe);
    fe.busy = true;
    const uint32_t at = tickUntil(c, K::Key, s, t, fe, 100000);
    CHECK(at != UINT32_MAX, "a channel that never clears is keyed over");
    CHECK(at >= 21000 + 20000 && at <= 21000 + 20000 + 200,
          "after one retry interval of hold, counted in time, not in polls");
    CHECK(fe.busy_reads <= 1 + 20000 / 100 + 2, "the carrier sense is read once per poll");
}

void collision_tie_break() {
    // Our target calls us at once: the higher callsign yields and answers.
    CallSetup hi;
    FakeEnv fe;
    place(hi, {"TEST1A"}, settings("TEST9Z"), timing(), fe);
    Settings off = settings("TEST9Z");
    off.answer_calls = false;
    Actions a = hi.onConnect(connectFrom("TEST1A", "TEST9Z"), idle(), off, timing());
    CHECK(count(a, K::CallYielded) == 1 && count(a, K::Answer) == 1,
          "theirs wins: ours yields and theirs is answered, calls taken or not");
    CHECK(count(a, K::EndConnectAckToneWait) == 1, "our tone wait ends");
    CHECK(!hi.calling(), "our call is gone");

    CallSetup lo;
    place(lo, {"TEST9Z"}, settings("TEST1A"), timing(), fe);
    Actions b = lo.onConnect(connectFrom("TEST9Z", "TEST1A"), idle(), settings("TEST1A"), timing());
    CHECK(count(b, K::Key) == 0 && count(b, K::Answer) == 0, "ours wins: ignored");
    CHECK(lo.calling(), "our call goes on");
}

void third_caller_is_refused_and_our_call_goes_on() {
    CallSetup c;
    FakeEnv fe;
    Settings s = settings("TEST5M");
    place(c, {"TEST7Q"}, s, timing(), fe);
    Actions a = c.onConnect(connectFrom("TEST1A", "TEST5M", 50), idle(), s, timing());
    const Action* k = find(a, K::Key);
    CHECK(k && keyedType(*k) == v2::FrameType::CONNECT_NAK, "the third caller gets the busy NAK");
    CHECK(count(a, K::Answer) == 0 && count(a, K::CallYielded) == 0, "our call is not cancelled");
    CHECK(count(a, K::PeerTxRelease) == 0, "a refused station's release is not the session's (A5)");
    CHECK(c.calling() && c.target() == "TEST7Q", "our call goes on to its target");
}

void idle_caller_release_is_noted() {
    CallSetup c;
    Actions a = c.onConnect(connectFrom("TEST1A", "TEST5M", 50), idle(), settings(), timing());
    const Action* r = find(a, K::PeerTxRelease);
    CHECK(r && r->ms == 500, "the caller's release, before the answer");
    CHECK(a.front().kind == K::PeerTxRelease, "noted first");
    CHECK(count(a, K::Answer) == 1, "auto-accept answers");
}

void not_taking_calls_is_silent() {
    CallSetup c;
    Settings s = settings();
    s.answer_calls = false;
    Actions a = c.onConnect(connectFrom("TEST1A", "TEST5M"), idle(), s, timing());
    CHECK(count(a, K::Key) == 0 && count(a, K::Answer) == 0, "nothing keyed");
}

// ── the operator's call ───────────────────────────────────────────────────────

void parked_call_answer_windows() {
    HandshakeTiming t = timing();  // answer window 20000 - 3 x 5000 = 5000 ms
    Settings s = settings();
    s.auto_accept = false;
    FakeEnv fe;
    {
        CallSetup c;
        Actions a = c.onConnect(connectFrom("TEST1A", "TEST5M", 20), idle(), s, t);
        const Action* p = find(a, K::IncomingCall);
        CHECK(p && p->text == "TEST1A", "the operator is asked");
        CHECK(count(a, K::Answer) == 0, "not answered yet");
        for (int i = 0; i < 400; ++i) c.tick(10, s, t, fe.env());  // 4 s: inside the window
        bool ok = false;
        Actions b = c.acceptCall(s, t, ok);
        CHECK(ok && count(b, K::Answer) == 1, "answered at once inside the window");
        CHECK(b.front().kind == K::PeerTxRelease && b.front().ms == 200, "the caller's release first");
        CHECK(b.back().kind == K::IncomingCall && b.back().text.empty(), "the prompt goes away last");
        CHECK(!c.hasParkedCall(), "no longer parked");
    }
    {
        CallSetup c;
        c.onConnect(connectFrom("TEST1A", "TEST5M"), idle(), s, t);
        for (int i = 0; i < 700; ++i) c.tick(10, s, t, fe.env());  // 7 s: past the window
        bool ok = false;
        Actions b = c.rejectCall(s, t, ok);
        CHECK(ok && count(b, K::Key) == 0, "past the window nothing keys now");
        Actions r = c.onConnect(connectFrom("TEST1A", "TEST5M"), idle(), s, t);
        const Action* k = find(r, K::Key);
        CHECK(k && keyedType(*k) == v2::FrameType::CONNECT_NAK, "the retry is refused on reception");
    }
    {
        CallSetup c;
        c.onConnect(connectFrom("TEST1A", "TEST5M"), idle(), s, t);
        Actions second = c.onConnect(connectFrom("TEST2B", "TEST5M"), idle(), s, t);
        CHECK(count(second, K::IncomingCall) == 0 && count(second, K::Key) == 0,
              "a second caller is not answered while the first waits");
        CHECK(c.parkedCallsign() == "TEST1A", "the first stays parked");
        Actions gone;
        const uint32_t at = tickUntil(c, K::IncomingCall, s, t, fe, 100000, &gone);
        CHECK(at == t.parkedSilenceLimitMs() + 10, "a caller silent past its longest gap gave up");
        CHECK(!c.hasParkedCall(), "released");
    }
}

// ── the session's CONNECT_ACK and its peer ────────────────────────────────────

void half_open_replay_once_per_transmission() {
    CallSetup c;
    HandshakeTiming t = timing();
    Settings s = settings();
    const Bytes ack = v2::ConnectFrame::makeConnect("TEST5M", "TEST1A", 0, 0, 0, 0).serialize();
    c.answered(ack, std::nullopt, 0, false);
    Actions a = c.onConnect(connectFrom("TEST1A", "TEST5M"), session("TEST1A", false, false, 12000), s, t);
    const Action* r = find(a, K::KeyConnectAck);
    CHECK(r && r->frame == ack && !r->tone, "the cached CONNECT_ACK is replayed");
    CHECK(count(a, K::HalfOpenPeerHeard) == 1, "the half-open clock restarts");
    Actions b = c.onConnect(connectFrom("TEST1A", "TEST5M"), session("TEST1A", false, false, 15000), s, t);
    CHECK(count(b, K::KeyConnectAck) == 0 && count(b, K::Key) == 0,
          "a second copy within half an interval is the same transmission");
    Actions d = c.onConnect(connectFrom("TEST1A", "TEST5M"), session("TEST1A", false, false, 34000), s, t);
    CHECK(count(d, K::KeyConnectAck) == 1, "the next retry is replayed to");
    c.handshakeConfirmed();
    Actions e = c.onConnect(connectFrom("TEST1A", "TEST5M"), session("TEST1A", false, true, 40000), s, t);
    const Action* k = find(e, K::Key);
    CHECK(k && keyedType(*k) == v2::FrameType::CONNECT_NAK && count(e, K::KeyConnectAck) == 0,
          "after confirmation the copy is gone");
}

void peer_calling_again() {
    HandshakeTiming t = timing();
    Settings s = settings();
    {
        CallSetup c;
        Actions a = c.onConnect(connectFrom("TEST7Q", "TEST5M", 40), session("TEST7Q", true, true, 60000), s, t);
        const Action* e = find(a, K::EndSession);
        CHECK(e && e->rx && count(a, K::Answer) == 0 && count(a, K::PeerTxRelease) == 0,
              "past the stale window: ours ends, the CONNECT handed back (A3)");
        c.sessionEnded();
        Actions b = c.onConnect(*e->rx, idle(), s, t);
        CHECK(count(b, K::Answer) == 1 && find(b, K::PeerTxRelease)->ms == 400,
              "classified anew against the idle station, it is answered");
    }
    {
        CallSetup c;
        Actions a = c.onConnect(connectFrom("TEST7Q", "TEST5M"), session("TEST7Q", true, true, 30000), s, t);
        CHECK(count(a, K::EndSession) == 0 && count(a, K::Answer) == 0, "inside it, a late copy");
    }
    {
        CallSetup c;
        Settings off = s;
        off.answer_calls = false;
        Actions a = c.onConnect(connectFrom("TEST7Q", "TEST5M"), session("TEST7Q", true, true, 60000), off, t);
        CHECK(count(a, K::EndSession) == 1, "a station taking no calls ends the dead session");
        Actions b = c.onConnect(*find(a, K::EndSession)->rx, idle(), off, t);
        CHECK(count(b, K::Answer) == 0 && count(b, K::Key) == 0, "and does not answer the call");
    }
}

// ── the cancel ────────────────────────────────────────────────────────────────

void cancel_after_connect_sends_one_disconnect() {
    CallSetup c;
    Settings s = settings();
    HandshakeTiming t = timing();
    FakeEnv fe;
    place(c, {"TEST7Q"}, s, t, fe);
    for (int i = 0; i < 300; ++i) c.tick(10, s, t, fe.env());  // 3 s after the CONNECT
    Actions a = c.cancel(s, t);
    const Action* e = find(a, K::CallEnded);
    CHECK(e && e->text == "Cancelled" && !e->failed, "the call ends at once, not counted failed");
    c.sessionEnded();  // what the session owner does on CallEnded
    CHECK(c.cancelPending(), "one DISCONNECT is held");
    Actions got;
    const uint32_t at = tickUntil(c, K::Key, s, t, fe, 60000, &got);
    CHECK(at == 3 * 5000 - 3000 + 10, "after the target's answer window (3A from the CONNECT)");
    CHECK(keyedType(*find(got, K::Key)) == v2::FrameType::DISCONNECT, "a DISCONNECT");
    CHECK(tickUntil(c, K::Key, s, t, fe, 60000) == UINT32_MAX, "once only");
}

void cancel_before_connect_sends_nothing() {
    CallSetup c;
    Settings s = settings();
    HandshakeTiming t = timing();
    FakeEnv fe;
    fe.busy = true;
    place(c, {"TEST7Q"}, s, t, fe);
    c.cancel(s, t);
    c.sessionEnded();
    CHECK(!c.cancelPending(), "a CONNECT never on the air leaves nothing to undo");
}

void a_new_session_drops_the_cancel() {
    CallSetup c;
    Settings s = settings();
    HandshakeTiming t = timing();
    FakeEnv fe;
    place(c, {"TEST7Q"}, s, t, fe);
    c.cancel(s, t);
    c.sessionEnded();
    c.sessionStarted();
    CHECK(!c.cancelPending(), "dropped");
}

// ── the tone wait and the replies ─────────────────────────────────────────────

void tone_wait_lifecycle() {
    CallSetup c;
    Settings s = settings();
    FakeEnv fe;
    place(c, {"TEST7Q"}, s, timing(), fe);
    RxConnectFrame ack;
    ack.frame = v2::ConnectFrame::makeConnect("TEST7Q", "TEST5M", 0, 0, 0, 0);
    ack.src_call = "TEST7Q";
    Actions a = c.onConnectAck(ack, s);
    CHECK(count(a, K::CallConnected) == 1, "our target's CONNECT_ACK opens the session");
    Actions b = c.sessionStarted();
    CHECK(count(b, K::EndConnectAckToneWait) == 1, "the tone wait ends at the session's start");
    CHECK(!c.calling() && !c.connectAckToneExpected(), "the call is over");
    CHECK(count(c.onConnectAck(ack, s), K::CallConnected) == 0, "a late CONNECT_ACK is ignored");
    CHECK(count(c.onConnectNak(ack, s), K::CallEnded) == 0, "a late NAK is ignored");
    CHECK(count(c.sessionEnded(), K::EndConnectAckToneWait) == 0, "ended once only");
}

void nak_ends_the_call() {
    CallSetup c;
    Settings s = settings();
    FakeEnv fe;
    place(c, {"TEST7Q"}, s, timing(), fe);
    RxConnectFrame nak;
    nak.frame = v2::ConnectFrame::makeConnectNakByHash("TEST7Q", v2::hashCallsign("TEST5M"));
    Actions a = c.onConnectNak(nak, s);
    const Action* e = find(a, K::CallEnded);
    CHECK(e && e->failed && e->text == "Connection rejected", "rejected, counted failed");
}

}  // namespace

int main() {
    std::printf("CallSetup\n");
    run("accept table, row by row", table_rows);
    run("the first CONNECT listens before talk", first_connect_listens_before_talk);
    run("the CONNECT is the wire frame", connect_frame_is_the_wire_frame);
    run("retry budget and spacing", retry_budget_and_spacing);
    run("a busy hold is bounded", busy_hold_is_bounded);
    run("call collision tie-break", collision_tie_break);
    run("a third caller is refused, our call goes on", third_caller_is_refused_and_our_call_goes_on);
    run("an idle caller's release is noted first", idle_caller_release_is_noted);
    run("not taking calls is silent", not_taking_calls_is_silent);
    run("parked call windows", parked_call_answer_windows);
    run("half-open replay once per transmission", half_open_replay_once_per_transmission);
    run("the session peer calling again", peer_calling_again);
    run("a cancel after the CONNECT sends one DISCONNECT", cancel_after_connect_sends_one_disconnect);
    run("a cancel before the CONNECT sends nothing", cancel_before_connect_sends_nothing);
    run("a new session drops the cancel", a_new_session_drops_the_cancel);
    run("the tone wait's lifecycle", tone_wait_lifecycle);
    run("a NAK ends the call", nak_ends_the_call);
    std::printf("%d passed, %d failed\n", g_passed, g_failed);
    return g_failed ? 1 : 0;
}
