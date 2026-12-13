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
    // Codex on #141: the answerer is Connected only on its ConnectAck's report, which comes a
    // period or more after the audio; the caller may key DATA as soon as the ConnectAck ends. So
    // the setup comes when the job is taken, before any report.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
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
    CHECK(setup->seq == connect.frame.seq && setup->first_rung == kFirstDataRung);
    CHECK(setup->deaf_after == kDeafAfter && setup->peer_deaf_after == kDeafAfter);
    CHECK(setup->peer_frame_start == connect.start);
    CHECK(setup->peer_free_at == b.control.peerFreeAt());
    CHECK(!b.control.takeSetup());  // taken once
}

ULTRA_TEST(theCallerPublishesItsSetupWhenItAcceptsTheAnswer) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(!a.control.takeSetup());
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    const std::optional<DataSetup> setup = a.control.takeSetup();
    CHECK(setup.has_value());
    if (!setup) return;
    CHECK(setup->role == CallRole::Caller && setup->peer == b.hash);
    CHECK(setup->seq == connect.frame.seq && setup->first_rung == kFirstDataRung);
    CHECK(setup->peer_frame_start == ack.start);
    // The first burst keys no earlier than the answerer hears again after its ConnectAck.
    CHECK(setup->peer_free_at == a.control.peerFreeAt() && setup->peer_free_at > ack.end);
}

ULTRA_TEST(aRepeatedAnswerPublishesNoSecondSetup) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir first = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(first));
    const OnAir lost_ack = b.transmit(first.end, a.hash).value_or(OnAir{});
    const std::optional<DataSetup> setup = b.control.takeSetup();
    CHECK(setup.has_value());
    const OnAir retry = nextFrame(a, lost_ack.end, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(retry));
    const OnAir ack = b.transmit(retry.end, a.hash).value_or(OnAir{});
    CHECK(std::holds_alternative<wire::ConnectAck>(ack.frame.body));
    CHECK(!b.control.takeSetup());  // the same call: its expectation stands
}

ULTRA_TEST(aRenewedCallPublishesANewGeneration) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    const std::optional<DataSetup> first = b.control.takeSetup();
    OnAir again = connect;
    again.frame.seq = static_cast<std::uint16_t>(connect.frame.seq + 1);
    again.start = ack.end + 100000;
    b.control.heard(heardOf(again));
    (void)b.transmit(again.start + 400000, a.hash);
    const std::optional<DataSetup> second = b.control.takeSetup();
    CHECK(first.has_value() && second.has_value());
    if (!first || !second) return;
    CHECK(second->seq == again.frame.seq && second->generation != first->generation);
}

ULTRA_TEST(aSetupNotTakenEndsWithItsCall) {
    // A hang-up between publication and the engine's next step leaves no setup to install.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    (void)b.transmit(connect.end, a.hash);
    b.control.hangUp();
    CHECK(!b.control.takeSetup());
}

}  // namespace ultra::session
