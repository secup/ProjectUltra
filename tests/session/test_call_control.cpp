// The CONNECT exchange between CallControls: the ordinary paths (call_harness.hpp).

#include <cstdint>
#include <optional>
#include <set>
#include <variant>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

ULTRA_TEST(aCallIsAnswered) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    CHECK(b.control.acceptance() == Acceptance::FirstContact);
    a.control.call(callsignOf("W1AW"));
    CHECK(a.control.acceptance() == Acceptance::FromPeer);
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(connect.decoded && connect.modulation == Modulation::Spread && connect.end == 353536);
    // It offers every rung's waveform, as the catalog has them: a call has no type.
    const auto* offer = std::get_if<wire::Connect>(&connect.frame.body);
    CHECK(offer != nullptr && offer->waveform_mask == catalogWaveformMask(Band::Wide));
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    CHECK(ack.decoded && std::holds_alternative<wire::ConnectAck>(ack.frame.body));
    CHECK(ack.modulation == Modulation::Spread && ack.end - ack.start == 353536);
    CHECK(ack.frame.seq == connect.frame.seq);
    // The answer starts after the caller hears again, and its chirp is due by the deadline.
    CHECK(ack.start >= connect.end + kDeafAfter);
    a.control.advance(ack.start);
    CHECK(a.control.state() == CallState::Calling && !a.control.takeJob());
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Connected && b.control.state() == CallState::Connected);
    CHECK((eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::Connected}));
    CHECK((eventsOf(b.control) == std::vector{CallEventKind::Connected}));
    CHECK(a.control.peer() == b.hash && b.control.peer() == a.hash);
}

// A call's seq comes from the run's seed: the same seed replays it, as a simulated run must, and
// other seeds draw others. A restart on the same seed repeats it, and with it the call's ACK key
// (wire.md): a real station seeds from its clock.
ULTRA_TEST(aCallsSeqComesFromTheRunsSeed) {
    const wire::StationHash peer = wire::hashCallsign(callsignOf("W1AW"));
    const auto first_seq = [peer](std::uint64_t seed) {
        Station a = stationOf("VE2ABC", seed);
        a.control.call(callsignOf("W1AW"));
        return a.transmit(0, peer).value_or(OnAir{}).frame.seq;
    };
    CHECK(first_seq(1) == first_seq(1));
    std::set<std::uint16_t> seqs;
    for (std::uint64_t seed = 1; seed <= 16; ++seed)
        seqs.insert(first_seq(seed));
    CHECK(seqs.size() == 16);
}

// Each later one is the next: a peer still holding an earlier call never meets its seq again.
ULTRA_TEST(aStationsSeqsCountUp) {
    Station a = stationOf("VE2ABC", 1);
    std::uint16_t last = 0;
    for (int call = 0; call < 5; ++call) {
        CHECK(a.control.call(callsignOf("W1AW")));
        if (call > 0) CHECK(a.control.callSeq() == static_cast<std::uint16_t>(last + 1));
        last = a.control.callSeq();
        a.control.hangUp();
    }
}

// A call taken between two of its own does not bring the first one's seq back, whatever seq its
// caller chose; that one is skipped too.
ULTRA_TEST(aCallTakenBetweenBringsNoSeqBack) {
    for (const int ahead : {1, 2, 500}) {
        Station a = stationOf("VE2ABC", 1);
        Station c = stationOf("K1JT", 3);
        a.control.takeCalls(Answering::Automatic);
        CHECK(a.control.call(callsignOf("W1AW")));
        const std::uint16_t first = a.control.callSeq();
        a.control.hangUp();
        CHECK(c.control.call(callsignOf("VE2ABC")));
        OnAir connect = c.transmit(samplesFromMs(60'000), a.hash).value_or(OnAir{});
        connect.frame.seq = static_cast<std::uint16_t>(first + ahead);
        a.control.heard(heardOf(connect));
        CHECK(a.control.state() == CallState::Answered);
        CHECK(a.control.callSeq() == connect.frame.seq);
        a.control.hangUp();
        CHECK(a.control.call(callsignOf("W1AW")));
        CHECK(a.control.callSeq() == static_cast<std::uint16_t>(first + (ahead == 1 ? 2 : 1)));
    }
}

ULTRA_TEST(aMissedAnswerIsRepeatedIdentically) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    CHECK(a.control.call(callsignOf("W1AW"), 0x1234));
    const OnAir first = a.transmit(0, b.hash).value_or(OnAir{});
    const auto* request = std::get_if<wire::Connect>(&first.frame.body);
    CHECK(first.decoded && request && request->payload_bytes == 0x1234);
    CHECK(!a.control.call(callsignOf("K1JT"), 1));  // cannot replace the pending request
    b.control.heard(heardOf(first));
    CHECK(!b.control.call(callsignOf("K1JT"), 2));  // already answering A
    const OnAir lost_ack = b.transmit(first.end, a.hash).value_or(OnAir{});
    // A never hears it: past its deadline, the identical Connect.
    const OnAir retry = nextFrame(a, lost_ack.end, b.hash).value_or(OnAir{});
    CHECK(retry.decoded && retry.air == first.air && retry.modulation == Modulation::Spread);
    b.control.heard(heardOf(retry));
    const OnAir ack = b.transmit(retry.end, a.hash).value_or(OnAir{});
    CHECK(ack.air == lost_ack.air);  // the same ConnectAck, so its copies combine too
    CHECK(ack.start >= retry.end + kDeafAfter);
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Connected);
    CHECK(!a.control.call(callsignOf("K1JT"), 3));
    CHECK((eventsOf(b.control) == std::vector{CallEventKind::Connected}));  // once
}

// A missed answer may occupy the entire long frame and leave its sender deaf for
// another 2550 ms. Both retry slots start only after that window plus the guard.
ULTRA_TEST(aRetryWaitsForTheFullSpreadAnswer) {
    constexpr SampleTime kFrame = 353536;
    constexpr SampleTime kDeadline =
        kFrame + kDeafAfter + 2 * kReplyGuard + kReplySlack + link::kRoundTrip;
    constexpr SampleTime kFirst = kDeadline + kFrame + SampleTime{2550} * 48 + kReplyGuard;
    constexpr SampleTime kSlot =
        2 * kFrame + 2 * kDeafAfter + 2 * kReplyGuard + kReplySlack + link::kRoundTrip;
    std::set<SampleTime> starts;
    for (std::uint64_t seed = 1; seed <= 16; ++seed) {
        Station a = stationOf("VE2ABC", seed);
        const auto peer = callsignOf("W1AW");
        a.control.call(peer);
        const auto sent = a.transmit(0, wire::hashCallsign(peer));
        CHECK(sent && sent->end == kFrame);
        a.control.advance(kDeadline + 1);
        a.control.advance(kFirst - 1);
        CHECK(!a.control.nextJobAt());
        a.control.advance(kFirst);
        if (!a.control.nextJobAt()) {
            a.control.advance(kFirst + kSlot - 1);
            CHECK(!a.control.nextJobAt());
            a.control.advance(kFirst + kSlot);
        }
        starts.insert(a.control.nextJobAt().value_or(-1));
    }
    CHECK((starts == std::set<SampleTime>{kFirst, kFirst + kSlot}));
}

ULTRA_TEST(aCallFailsAfterItsAttempts) {
    Station a = stationOf("VE2ABC", 1);
    const wire::StationHash nobody = wire::hashCallsign(callsignOf("W1AW"));
    CHECK(a.control.call(callsignOf("W1AW"), 65535));
    int connects = 0;
    SampleTime now = 0;
    while (const std::optional<OnAir> sent = nextFrame(a, now, nobody)) {
        const auto* request = std::get_if<wire::Connect>(&sent->frame.body);
        CHECK(sent->decoded && request && request->payload_bytes == 65535);
        ++connects;
        now = sent->end;
    }
    CHECK(connects == 6);
    CHECK((eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::CallFailed}));
    CHECK(a.control.state() == CallState::Idle && !a.control.takeJob());
    // The next dial has no announced size, even to the same station.
    CHECK(a.control.call(callsignOf("W1AW")));
    const OnAir redial = a.transmit(now, nobody).value_or(OnAir{});
    const auto* request = std::get_if<wire::Connect>(&redial.frame.body);
    CHECK(redial.decoded && request && request->payload_bytes == 0);
}

ULTRA_TEST(onlyTheAnswerToThisCallConnects) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    ack.frame.seq = static_cast<std::uint16_t>(ack.frame.seq + 1);  // an earlier call's answer
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Calling);
    ack.frame.seq = connect.frame.seq;
    ack.frame.from = wire::hashCallsign(callsignOf("K1ABC"));  // another station's
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Calling);
}

ULTRA_TEST(aStationAnswersOnlyWhenTakingCallsAndCalled) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));  // not taking calls
    CHECK(!b.control.takeJob() && b.control.state() == CallState::Idle);
    CHECK(b.control.acceptance() == Acceptance::None);
    Station c = stationOf("K1ABC", 3);
    c.control.takeCalls(Answering::Automatic);
    c.control.heard(heardOf(connect));  // a call to W1AW
    CHECK(!c.control.takeJob() && c.control.state() == CallState::Idle);
}

ULTRA_TEST(crossedCallsAreSettledByTheLowerHash) {
    // A tie-break unit test: each hears the other's Connect.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    a.control.call(callsignOf("W1AW"));
    b.control.call(callsignOf("VE2ABC"));
    const OnAir from_a = a.transmit(0, b.hash).value_or(OnAir{});
    const OnAir from_b = b.transmit(from_a.end + 2 * kDeafAfter, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(from_b));
    b.control.heard(heardOf(from_a));
    Station& lower = a.hash.value < b.hash.value ? a : b;
    Station& higher = a.hash.value < b.hash.value ? b : a;
    CHECK(lower.control.state() == CallState::Answered);
    CHECK(higher.control.state() == CallState::Calling);
    const OnAir ack = lower.transmit(from_b.end, higher.hash).value_or(OnAir{});
    higher.control.heard(heardOf(ack));
    CHECK(lower.control.state() == CallState::Connected);
    CHECK(higher.control.state() == CallState::Connected);
}

ULTRA_TEST(hangingUpEndsBothEndsOnceThePeerHears) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    a.control.hangUp();
    const OnAir bye = a.transmit(ack.end, b.hash).value_or(OnAir{});
    // The Disconnect (206,080 samples), then its sender's Ident on the same key-down.
    CHECK(bye.modulation == Modulation::Spread && bye.first_end - bye.start == 206080);
    CHECK(bye.end - bye.first_end == CallControl::longFrameSamples(Band::Wide));
    CHECK(bye.decoded && std::holds_alternative<wire::Disconnect>(bye.frame.body));
    CHECK(bye.start >= ack.end + kDeafAfter);  // B hears again first
    (void)eventsOf(b.control);
    b.control.heard(heardOf(bye));
    CHECK(a.control.state() == CallState::Idle && b.control.state() == CallState::Idle);
    CHECK((eventsOf(b.control) == std::vector{CallEventKind::Disconnected}));
}

ULTRA_TEST(hangingUpWhileCallingKeysNothingMore) {
    Station a = stationOf("VE2ABC", 1);
    a.control.call(callsignOf("W1AW"));
    CHECK(a.control.nextJobAt().value_or(-1) == 0);
    a.control.hangUp();
    CHECK(!a.control.nextJobAt() && !a.control.takeJob() && a.control.state() == CallState::Idle);
    CHECK(
        (eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::Disconnected}));
}

}  // namespace ultra::session
