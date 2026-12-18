// M3's teardown (docs/design/engine.md, The data path): a hang-up, the final Disconnect and link
// loss never key into the peer's answer or its recovery, and never reach the next call.

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

ULTRA_TEST(theFinalDisconnectWaitsForTheAckersRecovery) {
    Station a(settingsFor("VE2ABC", 7));
    Station b(slowToHear("W1AW", 8));
    CHECK(a.core.sendFile(fileOf(150, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 400.0) > 0.0);
    CHECK(a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::FileReceived));
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
}

ULTRA_TEST(anOperatorHangUpMidTransferWaitsForTheAckersRecovery) {
    // The hang-up comes as B's first ACK leaves the air, its window still open at A.
    Station a(settingsFor("VE2ABC", 7));
    Station b(slowToHear("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(400, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    // B keys its ConnectAck, then its first ACK.
    CHECK(runUntil(a, b, air, 200.0, [&] { return b.sent >= 2; }) > 0.0);
    CHECK(a.core.hangUp());
    (void)runUntil(a, b, air, 200.0, [&] { return a.saw(StationEventKind::Disconnected); });
    (void)runUntil(a, b, air, 10.0, [] { return false; });  // the Disconnect on the air
    CHECK(!a.saw(StationEventKind::FileSent));
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
}

namespace {

// The old Disconnect remains committed when the next call starts in the same control step.
void checkRedialControls(const Station& a, std::size_t first, wire::StationHash next) {
    CHECK(a.controls_sent.size() >= first + 2);
    if (a.controls_sent.size() < first + 2) return;
    const auto& disconnect = a.controls_sent[first];
    CHECK(disconnect.control == session::ControlJob::Disconnect);
    CHECK(disconnect.peer == wire::hashCallsign(callsignOf("W1AW")));
    for (std::size_t i = first + 1; i < a.controls_sent.size(); ++i) {
        const auto& connect = a.controls_sent[i];
        CHECK(connect.control == session::ControlJob::Connect);
        CHECK(connect.peer == next);
        CHECK(disconnect.at < connect.at);
    }
}

}  // namespace

ULTRA_TEST(aHangUpAndRedialInTheFinalAcksStepLeaveTheNewCallAlone) {
    // Codex on 90b2681a: the final ACK's result is due in the step that also carries a hang-up and
    // a call to C. The same transfer run twice, identically: the first finds the period.
    const auto transfer = [](Station& a) {
        CHECK(a.core.sendFile(fileOf(150, 4)));
        CHECK(a.core.call(callsignOf("W1AW")));
    };
    SampleTime decided = -1;
    {
        Station a(settingsFor("VE2ABC", 9));
        Station b(settingsFor("W1AW", 10));
        Air air{0, 51, 52};
        transfer(a);
        while (!a.saw(StationEventKind::FileSent) && air.at < samplesFromMs(200'000))
            step(a, b, air, kQuiet);
        CHECK(a.saw(StationEventKind::FileSent));
        decided = air.at - static_cast<SampleTime>(kPeriod);  // the period that reported it
    }
    Station a(settingsFor("VE2ABC", 9));
    Station b(settingsFor("W1AW", 10));
    Air air{0, 51, 52};
    transfer(a);
    while (air.at < decided)
        step(a, b, air, kQuiet);
    CHECK(air.at == decided && !a.saw(StationEventKind::FileSent));
    const int sent_before = a.sent;
    const std::size_t events_before = a.events.size();
    const std::size_t controls_before = a.controls_sent.size();
    CHECK(a.core.hangUp());
    CHECK(a.core.call(callsignOf("K1ABC")));
    // Wait for the Disconnect with its Ident, the possible return Ident and the new Connect.
    (void)runUntil(a, b, air, 40.0, [&] { return a.sent >= sent_before + 2; });
    const wire::StationHash c = wire::hashCallsign(callsignOf("K1ABC"));
    for (std::size_t i = 0; i < a.events.size(); ++i)
        CHECK(a.peers[i] != c || a.events[i] == StationEventKind::Calling);
    CHECK(a.count(StationEventKind::Calling) == 2 && a.count(StationEventKind::Disconnected) == 1);
    CHECK(a.events.back() == StationEventKind::Calling && a.peers.back() == c);
    CHECK(a.sent >= sent_before + 2);  // B's Disconnect, then C's Connect, on the air
    checkRedialControls(a, controls_before, c);
    // Nothing of B's transfer from the commands on, the same step's events included (Codex on
    // bfeac66b: from the last Calling on, the range was empty).
    const auto from = a.events.begin() + static_cast<std::ptrdiff_t>(events_before);
    CHECK(std::none_of(from, a.events.end(), [](StationEventKind kind) {
        return kind == StationEventKind::FileSent || kind == StationEventKind::TransferFailed;
    }));
}

ULTRA_TEST(anAnswerersLinkTimerRunsFromTheLatestAcceptedConnect) {
    // Codex on 90b2681a: A never hears B's ConnectAck and keeps calling; B answers each retry of
    // the call. B's call ends 180 s after the latest retry, not the first, and as no DATA came it
    // reports no failed transfer.
    Station a(settingsFor("VE2ABC", 11));
    Station b(settingsFor("W1AW", 12));
    Air air{0, 61, 62};
    a.deaf_to_peer = true;
    CHECK(a.core.call(callsignOf("W1AW")));
    (void)runUntil(a, b, air, 900.0, [&] {
        return a.saw(StationEventKind::CallFailed) && b.saw(StationEventKind::Disconnected);
    });
    CHECK(a.saw(StationEventKind::CallFailed) && b.saw(StationEventKind::Disconnected));
    const std::vector<std::pair<SampleTime, SampleTime>> calls = transmissions(a);
    CHECK(calls.size() >= 3);
    if (calls.size() < 3) return;
    // The last retry B heard before its call ended.
    const SampleTime ended = b.timeOf(StationEventKind::Disconnected);
    SampleTime latest = -1;
    for (const auto& span : calls)
        if (span.first < ended) latest = span.first;
    CHECK(ended > calls[1].first + kLinkLost);  // the first's timer would have ended it earlier
    CHECK(ended > latest + kLinkLost && ended < latest + kLinkLost + samplesFromMs(5'000));
    CHECK(!b.saw(StationEventKind::TransferFailed));
}

ULTRA_TEST(aHangUpWhileABurstIsOnTheAirWaitsForItsAnswer) {
    // Codex on f6541dd6: the operator hangs up while A's first DATA burst is on the air, its end
    // not yet reported. The Disconnect is held for that report, then waits for B's latest possible
    // ACK and its 2 s recovery: it never keys into B's answer.
    Station a(settingsFor("VE2ABC", 7));
    Station b(slowToHear("W1AW", 8));
    Air air{0, 71, 72};
    CHECK(a.core.sendFile(fileOf(400, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] { return a.saw(StationEventKind::Connected); }) > 0.0);
    const int sent = a.sent;
    // Halfway into the burst: A's transmitter has carried it for a second, unreported.
    SampleTime keyed = 0;
    while (keyed < samplesFromMs(1000) && air.at < samplesFromMs(120'000)) {
        step(a, b, air, kQuiet);
        keyed = a.airAt(air.at - 1) != 0.0F ? keyed + static_cast<SampleTime>(kPeriod) : keyed;
    }
    CHECK(keyed >= samplesFromMs(1000) && a.sent == sent);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 120.0, [&] {
              return a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    (void)runUntil(a, b, air, 5.0, [] { return false; });
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
    // Exactly the bound from the burst's report, not B's actual (fast) answer (Codex on
    // bfeac66b): A's announced deaf-after 1,920, two guards, the ACK's latest-start allowance
    // 72,000, the rendered ACK 75,776, B's announced deaf-after 96,960, a guard.
    constexpr SampleTime kHeldBound = 1920 + 2 * 480 + 72000 + 75776 + 96960 + 480;
    static_assert(kHeldBound == 248096);
    CHECK(a.sent_at.size() > static_cast<std::size_t>(sent));
    CHECK(transmissions(a).back().first >= a.sent_at[static_cast<std::size_t>(sent)] + kHeldBound);
    // B heard the Disconnect: its call ended long before its link-lost timer could end it.
    CHECK(b.timeOf(StationEventKind::Disconnected) <
          a.timeOf(StationEventKind::Connected) + kLinkLost);
}

}  // namespace ultra::engine
