// The call's DataSetup (docs/design/engine.md): published once per call, before DATA can come.

#include <cstdint>
#include <optional>
#include <variant>

#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

ULTRA_TEST(theAnswererPublishesItsSetupWhenItsAnswerIsTaken) {
    // The answerer is Connected only on its ConnectAck's report, which comes a period or more after
    // the audio; the caller may key DATA as soon as the ConnectAck ends. So the setup comes when
    // the job is taken, before any report.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    CHECK(!b.control.takeSetup());  // queued, revocable: nothing yet
    const std::optional<tx::TxJob> job = b.control.takeJob();
    CHECK(job.has_value() && b.control.state() == CallState::Answered);
    const std::optional<DataSetup> setup = b.control.takeSetup();
    CHECK(setup.has_value());
    if (!setup) return;
    CHECK(setup->role == CallRole::Answerer && setup->peer == a.hash);
    CHECK(setup->payload_bytes == 0);
    CHECK(setup->seq == connect.frame.seq && setup->first_rung == kFirstDataRung);
    CHECK(setup->deaf_after == kDeafAfter && setup->peer_deaf_after == kDeafAfter);
    CHECK(setup->peer_frame_start == connect.start);
    CHECK(setup->peer_free_at == b.control.peerFreeAt());
    CHECK(!b.control.takeSetup());  // taken once
}

ULTRA_TEST(theCallerPublishesItsSetupWhenItAcceptsTheAnswer) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"), 1234);
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(!a.control.takeSetup());
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    const std::optional<DataSetup> setup = a.control.takeSetup();
    CHECK(setup.has_value());
    if (!setup) return;
    CHECK(setup->role == CallRole::Caller && setup->peer == b.hash);
    CHECK(setup->payload_bytes == 1234);
    CHECK(setup->seq == connect.frame.seq && setup->first_rung == kFirstDataRung);
    CHECK(setup->peer_frame_start == ack.start);
    // The first burst keys no earlier than the answerer hears again after its ConnectAck.
    CHECK(setup->peer_free_at == a.control.peerFreeAt() && setup->peer_free_at > ack.end);
}

ULTRA_TEST(aRepeatedAnswerPublishesNoSecondSetup) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"), 0x1234);
    const OnAir first = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(first));
    const OnAir lost_ack = b.transmit(first.end, a.hash).value_or(OnAir{});
    const std::optional<DataSetup> setup = b.control.takeSetup();
    CHECK(setup && setup->payload_bytes == 0x1234);
    const OnAir retry = nextFrame(a, lost_ack.end, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(retry));
    const OnAir ack = b.transmit(retry.end, a.hash).value_or(OnAir{});
    CHECK(std::holds_alternative<wire::ConnectAck>(ack.frame.body));
    CHECK(!b.control.takeSetup());  // the same call: its expectation stands
    a.control.heard(heardOf(ack));
    const auto caller = a.control.takeSetup();
    CHECK(caller && caller->payload_bytes == 0x1234);
}

ULTRA_TEST(aDuplicateRequestCannotReviseThePendingAnswerSize) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"), 321);
    Heard request = heardOf(a.transmit(0, b.hash).value_or(OnAir{}));
    b.control.heard(request);
    auto* body = std::get_if<wire::Connect>(&request.frame.body);
    CHECK(body);
    if (!body) return;
    body->payload_bytes = 123;
    request.start += request.samples + 100000;
    b.control.heard(request);
    CHECK(b.control.takeJob());
    const auto setup = b.control.takeSetup();
    CHECK(setup && setup->payload_bytes == 321);
}

ULTRA_TEST(aRenewedCallPublishesANewGeneration) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"), 1234);
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    const std::optional<DataSetup> first = b.control.takeSetup();
    // A misses the answer and redials without content. A late answer cannot revive the size.
    a.control.hangUp();
    CHECK(a.control.call(callsignOf("W1AW")));
    const OnAir again = a.transmit(ack.end + 100000, b.hash).value_or(OnAir{});
    CHECK(again.frame.seq != connect.frame.seq);
    a.control.heard(heardOf(ack));
    CHECK(!a.control.takeSetup());
    b.control.heard(heardOf(again));
    const OnAir answer = b.transmit(again.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(answer));
    const auto caller = a.control.takeSetup();
    CHECK(caller && caller->seq == again.frame.seq && caller->payload_bytes == 0);
    const std::optional<DataSetup> second = b.control.takeSetup();
    CHECK(first.has_value() && second.has_value());
    if (!first || !second) return;
    CHECK(second->seq == again.frame.seq && second->generation != first->generation);
    CHECK(first->payload_bytes == 1234 && second->payload_bytes == 0);
}

ULTRA_TEST(aSetupNotTakenEndsWithItsCall) {
    // A hang-up between publication and the engine's next step leaves no setup to install.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    (void)b.transmit(connect.end, a.hash);
    b.control.hangUp();
    CHECK(!b.control.takeSetup());
}

ULTRA_TEST(aSetupStandsUntilItsExchangeEnds) {
    // A renewed call while Answered ends the exchange with no Disconnected event, so the engine
    // needs the generation itself.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    CHECK(!b.control.setupGeneration());
    CHECK(b.control.takeJob().has_value());  // taken: on the air, its report not yet in
    const std::optional<DataSetup> first = b.control.takeSetup();
    CHECK(first.has_value() && b.control.setupGeneration() == first->generation);
    OnAir again = connect;  // A lost the call and calls anew before B's report
    again.frame.seq = static_cast<std::uint16_t>(connect.frame.seq + 1);
    again.start = connect.end + 600000;
    b.control.heard(heardOf(again));
    CHECK(b.control.state() == CallState::Answered && !b.control.setupGeneration());
    CHECK(b.control.takeJob().has_value());
    const std::optional<DataSetup> second = b.control.takeSetup();
    CHECK(second.has_value() && b.control.setupGeneration() == second->generation);
    if (first && second) CHECK(second->generation != first->generation);
    b.control.hangUp();
    CHECK(!b.control.setupGeneration());
}

ULTRA_TEST(crossedCallsPublishBothRolesUnderTheHigherSeq) {
    // W1AW (the higher hash) and VE2ABC call each other; the lower answers the higher's Connect.
    Station higher = stationOf("W1AW", 3);
    Station lower = stationOf("VE2ABC", 4);
    CHECK(higher.hash.value > lower.hash.value);
    higher.control.call(callsignOf("VE2ABC"), 1234);
    const OnAir from_higher = higher.transmit(0, lower.hash).value_or(OnAir{});
    lower.control.call(callsignOf("W1AW"), 4321);
    const OnAir from_lower = lower.transmit(from_higher.end + 480, higher.hash).value_or(OnAir{});
    lower.control.heard(heardOf(from_higher));
    higher.control.heard(heardOf(from_lower));
    CHECK(!lower.control.takeSetup() && !higher.control.takeSetup());
    const OnAir ack = lower.transmit(from_lower.end, higher.hash).value_or(OnAir{});
    const std::optional<DataSetup> answerer = lower.control.takeSetup();
    higher.control.heard(heardOf(ack));
    const std::optional<DataSetup> caller = higher.control.takeSetup();
    CHECK(answerer.has_value() && caller.has_value());
    if (!answerer || !caller) return;
    CHECK(answerer->role == CallRole::Answerer && answerer->peer == higher.hash);
    CHECK(caller->role == CallRole::Caller && caller->peer == lower.hash);
    CHECK(answerer->seq == from_higher.frame.seq && caller->seq == from_higher.frame.seq);
    CHECK(answerer->payload_bytes == 1234 && caller->payload_bytes == 1234);
    CHECK(answerer->peer_frame_start == from_higher.start && caller->peer_frame_start == ack.start);
    CHECK(!lower.control.takeSetup() && !higher.control.takeSetup());
}

ULTRA_TEST(theSetupCarriesTheAnnouncedDeafAfters) {
    // Non-round deaf-afters: each is announced rounded up to 10 ms (4,801 -> 5,280 samples, 9,601
    // -> 10,080), and each end holds its own and its peer's as announced.
    CallSettings a_settings = settingsFor("VE2ABC", 1);
    a_settings.deaf_after = 4801;
    CallSettings b_settings = settingsFor("W1AW", 2);
    b_settings.deaf_after = 9601;
    Station a{CallControl(a_settings), wire::hashCallsign(a_settings.me), 4801};
    Station b{CallControl(b_settings), wire::hashCallsign(b_settings.me), 9601};
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    const std::optional<DataSetup> at_a = a.control.takeSetup();
    const std::optional<DataSetup> at_b = b.control.takeSetup();
    CHECK(at_a.has_value() && at_b.has_value());
    if (!at_a || !at_b) return;
    CHECK(at_a->deaf_after == 5280 && at_a->peer_deaf_after == 10080);
    CHECK(at_b->deaf_after == 10080 && at_b->peer_deaf_after == 5280);
    // A's first burst waits for B to hear again: the answer's end, B's announced deaf-after, the
    // guard.
    CHECK(at_a->peer_free_at == ack.end + 10080 + kReplyGuard);
}

}  // namespace ultra::session
