// The CONNECT exchange between two CallControls. Each key-down's frame is decoded from its coded
// air bits (noiseless, the real fec and wire path) and heard by the other station; times are on
// one shared clock, so a reply's not_before can be checked against the caller's deafness.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "check.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "session/call_control.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::session {

namespace {

constexpr SampleTime kDeafAfter = 4800;    // 100 ms
constexpr SampleTime kReplySlack = 24000;  // 0.5 s

wire::Callsign callsignOf(const char* text) {
    return wire::makeCallsign(text).value_or(wire::Callsign{});
}

CallSettings settingsFor(const char* callsign, std::uint64_t seed) {
    CallSettings settings{};
    settings.me = callsignOf(callsign);
    settings.seed = seed;
    settings.deaf_after = kDeafAfter;
    settings.reply_slack = kReplySlack;
    return settings;
}

// A key-down on the air: its frame decoded back to a control frame, and its timing.
struct OnAir {
    wire::ControlFrame frame;
    Modulation modulation;
    SampleTime start;
    SampleTime end;
    std::vector<std::uint8_t> air;
};

// Decodes the frame the way a receiver that knows `from` and `to` would.
OnAir airOf(const tx::TxJob& job, SampleTime start, wire::StationHash from, wire::StationHash to) {
    const tx::TxFrame& f = job.frames.front();
    std::vector<fec::Llr> llrs(f.air_bits);
    for (std::size_t i = 0; i < f.air_bits; ++i)
        llrs[i] = ((f.air[i / 8] >> (7 - i % 8)) & 1U) != 0 ? -8.0F : 8.0F;
    const bool long_frame =
        f.air_bits == tx::controlCode(f.modulation, wire::kLongContentBytes).air_bits;
    const std::size_t content_bytes =
        long_frame ? wire::kLongContentBytes : wire::kShortContentBytes;
    const fec::CodeSpec spec = tx::controlCode(f.modulation, content_bytes);
    std::vector<std::uint8_t> block(spec.info_bits / 8);
    const std::uint32_t key = wire::pairKey(from, to);
    fec::Codec(spec).decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    std::vector<std::uint8_t> content(content_bytes);
    wire::openInfoBlock(block, content);
    const std::optional<wire::ControlFrame> frame = wire::parseControl(content);
    OnAir air{frame.value_or(wire::ControlFrame{}), f.modulation, start,
              start + tx::robustFrameSamples(f.modulation, f.air_bits), f.air};
    return air;
}

struct Station {
    CallControl control;
    wire::StationHash hash;
    SampleTime ready = 0;  // the transmitter is free from here

    // Takes the station's next job and puts it on the air no earlier than `now`.
    std::optional<OnAir> transmit(SampleTime now, wire::StationHash to) {
        const std::optional<tx::TxJob> job = control.takeJob();
        if (!job) return std::nullopt;
        SampleTime start = job->not_before > now ? job->not_before : now;
        start = start > ready ? start : ready;
        OnAir air = airOf(*job, start, hash, to);
        ready = air.end + kDeafAfter;
        control.sent(Sent{air.end, air.end + kDeafAfter});
        return air;
    }
};

Station stationOf(const char* callsign, std::uint64_t seed) {
    const CallSettings settings = settingsFor(callsign, seed);
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

Heard heardOf(const OnAir& air) {
    return Heard{air.frame, air.modulation, air.start};
}

std::vector<CallEventKind> eventsOf(CallControl& control) {
    std::vector<CallEventKind> kinds;
    while (const std::optional<CallEvent> event = control.takeEvent())
        kinds.push_back(event->kind);
    return kinds;
}

}  // namespace

ULTRA_TEST(aCallIsAnswered) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    CHECK(b.control.acceptance() == Acceptance::FirstContact);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(connect.modulation == Modulation::Fsk16);
    CHECK(connect.end == 390400);
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    CHECK(std::holds_alternative<wire::ConnectAck>(ack.frame.body));
    CHECK(ack.frame.seq == connect.frame.seq);
    // The answer starts after the caller hears again, and before the caller gives up.
    CHECK(ack.start >= connect.end + kDeafAfter);
    a.control.advance(ack.start);
    CHECK(a.control.state() == CallState::Calling);
    CHECK(!a.control.takeJob());  // no retry: the ACK's chirp is due by the deadline
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Connected);
    CHECK(b.control.state() == CallState::Connected);
    CHECK((eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::Connected}));
    CHECK((eventsOf(b.control) == std::vector{CallEventKind::Connected}));
    CHECK(a.control.peer() == b.hash && b.control.peer() == a.hash);
}

ULTRA_TEST(aMissedAnswerIsRepeatedIdentically) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir first = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(first));
    const OnAir lost_ack = b.transmit(first.end, a.hash).value_or(OnAir{});
    // A never hears it: past its deadline, the identical Connect.
    a.control.advance(lost_ack.end + 10 * kReplySlack);
    const OnAir retry = a.transmit(lost_ack.end + 10 * kReplySlack, b.hash).value_or(OnAir{});
    CHECK(retry.air == first.air);
    b.control.heard(heardOf(retry));
    const OnAir ack = b.transmit(retry.end, a.hash).value_or(OnAir{});
    CHECK(ack.air == lost_ack.air);  // the same ConnectAck, so its copies combine too
    CHECK(ack.start >= retry.end + kDeafAfter);
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Connected);
}

ULTRA_TEST(aCallFailsAfterItsAttempts) {
    Station a = stationOf("VE2ABC", 1);
    const wire::StationHash nobody = wire::hashCallsign(callsignOf("W1AW"));
    a.control.call(callsignOf("W1AW"));
    SampleTime now = 0;
    int connects = 0;
    for (int round = 0; round < 20 && a.control.state() == CallState::Calling; ++round) {
        if (const std::optional<OnAir> sent = a.transmit(now, nobody)) {
            ++connects;
            now = sent->end;
        }
        now += 10 * kReplySlack;
        a.control.advance(now);
    }
    CHECK(connects == 6);
    CHECK((eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::CallFailed}));
    CHECK(a.control.state() == CallState::Idle);
}

ULTRA_TEST(onlyTheAnswerToThisCallConnects) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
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
    c.control.takeCalls(true);
    c.control.heard(heardOf(connect));  // a call to W1AW
    CHECK(!c.control.takeJob() && c.control.state() == CallState::Idle);
}

ULTRA_TEST(crossedCallsAreSettledByTheLowerHash) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    a.control.call(callsignOf("W1AW"));
    b.control.call(callsignOf("VE2ABC"));
    const OnAir from_a = a.transmit(0, b.hash).value_or(OnAir{});
    const OnAir from_b = b.transmit(0, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(from_b));
    b.control.heard(heardOf(from_a));
    Station& lower = a.hash.value < b.hash.value ? a : b;
    Station& higher = a.hash.value < b.hash.value ? b : a;
    CHECK(lower.control.state() == CallState::Answered);
    CHECK(higher.control.state() == CallState::Calling);
    const OnAir ack = lower.transmit(from_a.end, higher.hash).value_or(OnAir{});
    higher.control.heard(heardOf(ack));
    CHECK(lower.control.state() == CallState::Connected);
    CHECK(higher.control.state() == CallState::Connected);
}

ULTRA_TEST(theBackoffReplaysFromItsSeed) {
    const auto retry_starts = [](std::uint64_t seed) {
        Station a = stationOf("VE2ABC", seed);
        const wire::StationHash nobody = wire::hashCallsign(callsignOf("W1AW"));
        a.control.call(callsignOf("W1AW"));
        std::vector<SampleTime> starts;
        SampleTime now = 0;
        for (int round = 0; round < 6; ++round) {
            if (const std::optional<OnAir> sent = a.transmit(now, nobody)) {
                starts.push_back(sent->start);
                now = sent->end;
            }
            now += 10 * kReplySlack;
            a.control.advance(now);
        }
        return starts;
    };
    CHECK(retry_starts(7) == retry_starts(7));
    CHECK(retry_starts(7) != retry_starts(8));
}

ULTRA_TEST(hangingUpEndsBothEnds) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    a.control.hangUp();
    const OnAir bye = a.transmit(ack.end, b.hash).value_or(OnAir{});
    CHECK(std::holds_alternative<wire::Disconnect>(bye.frame.body));
    (void)eventsOf(b.control);
    b.control.heard(Heard{bye.frame, bye.modulation, bye.start});
    CHECK(a.control.state() == CallState::Idle && b.control.state() == CallState::Idle);
    CHECK((eventsOf(b.control) == std::vector{CallEventKind::Disconnected}));
}

ULTRA_TEST(hangingUpWhileCallingKeysNothingMore) {
    Station a = stationOf("VE2ABC", 1);
    a.control.call(callsignOf("W1AW"));
    a.control.hangUp();
    CHECK(!a.control.takeJob());
    CHECK(a.control.state() == CallState::Idle);
    CHECK(
        (eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::Disconnected}));
}

}  // namespace ultra::session
