// The audit of a call opened by a first burst: DATA behind the answer signature, before anything
// connected. Synthetic station events and trace records only.
#include <cstdint>
#include <optional>
#include <stdexcept>

#include "check.hpp"
#include "v2_audit.hpp"

namespace ultra::parity {

namespace {

using Kind = engine::StationEventKind;
using Job = session::ControlJob;
using engine::TraceKey;
using engine::TraceKind;

constexpr SampleTime kLimit = samplesFromMs(60'000);
constexpr wire::StationHash kCaller{11}, kPeer{12};
constexpr std::uint16_t kSeq = 2;

template <class F>
bool rejects(F check) {
    try {
        check();
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

struct Opening {
    StationAudit caller{true, kPeer, 123};
    StationAudit peer{false, kCaller, 123};
    Result result{};

    static engine::StationEvent event(Kind kind, wire::StationHash who, SampleTime at) {
        engine::StationEvent e{};
        e.kind = kind;
        e.at = at;
        e.peer = who;
        e.seq = kSeq;
        return e;
    }

    void send(Job job, SampleTime at) {
        auto e = event(Kind::ControlSent, kPeer, at);
        e.control = job;
        caller.observe(e, result.sender, kLimit);
    }

    // One DATA key-down from `begin`; its end.
    SampleTime burst(SampleTime begin, std::uint32_t generation = 1, std::uint32_t seq = kSeq) {
        engine::CallTrace data{};
        data.kind = TraceKind::DataKeyDown;
        data.rung = kOfdmRungCodes.front();
        data.call = generation;
        data.turn = caller.turn + 1;
        data.seq = seq;
        data.count = 1;
        data.anchor = engine::TraceAnchor::Kept;
        data.chirp = sync::ChirpLength::Full;
        data.at = begin + engine::dataBurstSamples(Band::Wide, data.rung, 1, true, data.chirp);
        engine::CallTrace span{};
        span.kind = TraceKind::KeyedSpan;
        span.call = generation;
        span.key = TraceKey::Data;
        span.begin = begin;
        span.at = data.at;
        caller.trace(span, kLimit);
        caller.trace(data, kLimit);
        peer.burst_seq = caller.burst_seq;
        return data.at;
    }

    void connect(StationAudit& station, End& end, bool brief, SampleTime at, bool coded = false) {
        auto e = event(Kind::Connected, station.peer, at);
        e.data_rung = kOfdmRungCodes.front();
        e.short_call = brief;
        if (coded) e.short_code = wire::ControlCode::Bits224;
        station.observe(e, end, kLimit);
    }

    // The answerer takes the header, the caller's name, then the item.
    void receive(SampleTime at) {
        connect(peer, result.receiver, true, at);
        take(at);
    }

    void take(SampleTime at) {
        peer.observe(event(Kind::PeerIdentified, kCaller, at + 5), result.receiver, kLimit);
        auto received = event(Kind::FileReceived, kCaller, at + 10);
        received.item_end = 141;  // with the 18-byte caller item
        peer.observe(received, result.receiver, kLimit);
        result.matches = true;
    }

    void acknowledge(SampleTime begin) {
        engine::CallTrace span{};
        span.kind = TraceKind::KeyedSpan;
        span.call = 1;
        span.key = TraceKey::Ack;
        span.begin = begin;
        span.at = begin + 10;
        peer.trace(span, kLimit);
    }

    void confirm(SampleTime at) {
        auto sent = event(Kind::FileSent, kPeer, at);
        sent.item_end = 141;
        caller.observe(sent, result.sender, kLimit);
    }

    void check() const { checkReceipts(caller, peer, result, kLimit); }
};

}  // namespace

ULTRA_TEST(aFirstBurstDeliversBeforeItsAnswerConnectsTheCaller) {
    Opening e;
    e.send(Job::CallSignature, 5);
    const SampleTime end = e.burst(100);
    e.receive(end + 20);
    e.check();  // delivered, though the caller has not heard so
    e.acknowledge(end + 40);
    e.connect(e.caller, e.result.sender, true, end + 60);
    e.confirm(end + 60);
    e.check();
    CHECK(e.caller.evidence.setup == "burst" && !e.caller.evidence.fallback);
    CHECK(e.caller.evidence.first_data == 100 && e.caller.evidence.stream_bytes == 141);
    CHECK(e.caller.dataFrom(e.result.sender) == 100);
    // A receipt from before the burst began, or a caller connected without one, is refused.
    Opening early;
    early.send(Job::CallSignature, 5);
    const SampleTime late = early.burst(100);
    early.receive(50);
    early.acknowledge(late + 40);
    early.connect(early.caller, early.result.sender, true, late + 60);
    early.confirm(late + 60);
    CHECK(rejects([&] { early.check(); }));
    Opening none;
    none.send(Job::CallSignature, 5);
    CHECK(rejects([&] { none.connect(none.caller, none.result.sender, true, 90); }));
}

ULTRA_TEST(aConnectAfterFirstBurstsSendsTheSameStreamAtTheSameSeq) {
    Opening e;
    e.send(Job::CallSignature, 5);
    const SampleTime again = e.burst(100) + 1000;
    const SampleTime end = e.burst(again);
    e.receive(end + 20);  // it reads the second, and the caller never hears so
    e.send(Job::Connect, end + 2000);
    CHECK(rejects([copy = e, end]() mutable { copy.burst(end + 3000); }));
    e.caller.observe(Opening::event(Kind::PeerIdentified, kPeer, end + 4000), e.result.sender,
                     kLimit);
    e.connect(e.caller, e.result.sender, false, end + 4000);
    CHECK(rejects([copy = e, end]() mutable { copy.burst(end + 5000, 2, kSeq + 1); }));
    const SampleTime last = e.burst(end + 5000, 2);  // the ConnectAck's own setup
    e.acknowledge(last + 40);
    e.confirm(last + 60);
    e.check();
    CHECK(e.caller.evidence.setup == "burst-fallback" && e.caller.evidence.fallback);
    CHECK(e.caller.evidence.stream_bytes == 141 && e.caller.evidence.first_data == 100);
    CHECK(e.caller.turn == 3);
}

ULTRA_TEST(aFirstBurstFollowsACallSignatureAlone) {
    Opening unsigned_call;
    CHECK(rejects([&] { unsigned_call.burst(100); }));
    Opening declined;
    declined.send(Job::CallSignature, 5);
    declined.send(Job::ShortConnect, 50);
    CHECK(rejects([&] { declined.burst(100); }));
    Opening moved;
    moved.send(Job::CallSignature, 5);
    const SampleTime end = moved.burst(100);
    CHECK(rejects([&] { moved.burst(end + 100, 1, kSeq + 1); }));
    moved.send(Job::ShortConnect, end + 200);  // frame 3 asks after it, once
    CHECK(rejects([&] { moved.send(Job::ShortConnect, end + 400); }));
}

// The header is lost: frame 3 asks, frame 4 answers and the stream starts over.
ULTRA_TEST(frame4AfterAFirstBurstSendsTheStreamAgain) {
    Opening e;
    e.send(Job::CallSignature, 5);
    const SampleTime end = e.burst(100);
    e.send(Job::ShortConnect, end + 200);
    e.connect(e.peer, e.result.receiver, true, end + 300, true);
    e.connect(e.caller, e.result.sender, true, end + 310, true);
    Opening silent = e;  // the item again, but no DATA after the burst the answerer missed
    Opening stale = e;
    CHECK(rejects([&] { stale.burst(end + 400); }));  // the missed exchange's own generation
    const SampleTime last = e.burst(end + 400, 2);
    e.take(last + 20);
    e.acknowledge(last + 40);
    e.confirm(last + 60);
    e.check();
    CHECK(e.caller.evidence.setup == "burst-short" && !e.caller.evidence.fallback);
    CHECK(e.caller.evidence.first_data == 100 && e.caller.evidence.stream_bytes == 141);
    silent.take(last + 20);
    silent.acknowledge(last + 40);
    silent.confirm(last + 60);
    CHECK(rejects([&] { silent.check(); }));
}

// Frame 4 is lost too: the answerer keeps its short setup through the full Connect.
ULTRA_TEST(aConnectAfterALostFrame4FindsTheAnswerersShortSetup) {
    Opening e;
    e.send(Job::CallSignature, 5);
    const SampleTime end = e.burst(100);
    e.send(Job::ShortConnect, end + 200);
    e.connect(e.peer, e.result.receiver, true, end + 300, true);
    e.send(Job::Connect, end + 2000);
    e.caller.observe(Opening::event(Kind::PeerIdentified, kPeer, end + 4000), e.result.sender,
                     kLimit);
    e.connect(e.caller, e.result.sender, false, end + 4000);
    Opening silent = e;
    const SampleTime last = e.burst(end + 5000, 2);
    e.take(last + 20);
    e.acknowledge(last + 40);
    e.confirm(last + 60);
    e.check();
    CHECK(e.caller.evidence.setup == "burst-fallback");
    silent.take(last + 20);
    silent.acknowledge(last + 40);
    silent.confirm(last + 60);
    CHECK(rejects([&] { silent.check(); }));
    // No frame 3 to have been answered, or another setup than the one kept: refused.
    Opening unasked = e;
    unasked.caller.short_request = false;
    CHECK(rejects([&] { unasked.check(); }));
    Opening moved = e;
    moved.peer.seq = kSeq + 1;
    CHECK(rejects([&] { moved.check(); }));
    Opening slower = e;
    slower.peer.rung = kOfdmRungCodes.back();
    CHECK(rejects([&] { slower.check(); }));
}

// Neither the header nor frame 3 is read: the full Connect is the answerer's first word of the
// call.
ULTRA_TEST(aConnectAfterAMissedFrame3NeedsTheStreamAgain) {
    Opening e;
    e.send(Job::CallSignature, 5);
    const SampleTime end = e.burst(100);
    e.send(Job::ShortConnect, end + 200);
    e.send(Job::Connect, end + 2000);
    e.connect(e.peer, e.result.receiver, false, end + 3000);
    e.caller.observe(Opening::event(Kind::PeerIdentified, kPeer, end + 4000), e.result.sender,
                     kLimit);
    e.connect(e.caller, e.result.sender, false, end + 4000);
    Opening silent = e;
    const SampleTime last = e.burst(end + 5000, 2);
    for (Opening* call : {&e, &silent}) {
        call->take(last + 20);
        call->acknowledge(last + 40);
        call->confirm(last + 60);
    }
    e.check();
    CHECK(e.caller.evidence.setup == "burst-fallback");
    CHECK(rejects([&] { silent.check(); }));
}

}  // namespace ultra::parity
