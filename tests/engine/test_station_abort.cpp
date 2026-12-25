// The operator's stop (docs/design/engine.md, Abort): off the air at once, whatever is on it, and
// nothing keyed by itself afterwards; the callsign it owes waits for a word.

#include <algorithm>
#include <cstddef>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

bool silentFrom(const Station& station, SampleTime from) {
    return std::all_of(station.air.begin() + from, station.air.end(),
                       [](float x) { return x == 0.0F; });
}

bool keying(const Station& station) {
    return std::ranges::any_of(station.played, [](float x) { return x != 0.0F; });
}

// Until `sent` key-downs have left the air and the next has been on it for a second.
void untilKeying(Station& sender, Station& a, Station& b, Air& air, int sent) {
    SampleTime since = -1;
    while (air.at < samplesFromMs(300'000)) {
        step(a, b, air, air.level);
        if (sender.sent < sent || !keying(sender))
            since = -1;
        else if (since < 0)
            since = air.at;
        if (since >= 0 && air.at - since >= samplesFromMs(1000)) return;
    }
    CHECK(false);
}

// `station` aborts and is silent from its next period on, through `seconds`.
void abortAndListen(Station& station, Station& a, Station& b, Air& air, double seconds) {
    CHECK(station.core.abort());
    const SampleTime from = air.at + station.keying.output_latency;
    (void)runUntil(a, b, air, seconds, [] { return false; });
    CHECK(silentFrom(station, from));
    CHECK(station.core.settled());
    CHECK(station.core.status().call == session::CallState::Idle);
}

constexpr double kPeerWait =
    static_cast<double>(kLinkLostSamples + 3 * kMaxKeyDownSpanSamples) / kSampleRateHz;

}  // namespace

ULTRA_TEST(anAbortEndsABurstInItsMiddle) {
    Station a(settingsFor("VE2ABC", 7));
    Station b(settingsFor("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(400, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    untilKeying(a, a, b, air, 1);  // its first DATA burst
    CHECK(a.saw(StationEventKind::Connected) && !a.core.status().ident_owed);
    abortAndListen(a, a, b, air, kPeerWait);
    CHECK(a.count(StationEventKind::Disconnected) == 1);
    CHECK(a.failed_why == std::vector{TransferEnd::HungUp});
    CHECK(a.core.underruns() == 0);
    // The peer finds the call lost by itself.
    CHECK(b.saw(StationEventKind::Disconnected) && b.core.settled());
    // The callsign it owes goes only on a word, once.
    CHECK(a.core.status().ident_owed);
    const std::size_t before = a.controls_sent.size();
    CHECK(a.core.sendOwedIdent());
    CHECK(runUntil(a, b, air, 60.0, [&] { return a.controls_sent.size() > before; }) > 0.0);
    CHECK(a.controls_sent.back().control == session::ControlJob::Ident);
    CHECK(a.controls_sent.back().peer == wire::hashCallsign(callsignOf("W1AW")));
    CHECK(!a.core.status().ident_owed);
    CHECK(a.core.sendOwedIdent());
    (void)runUntil(a, b, air, 30.0, [] { return false; });
    CHECK(a.controls_sent.size() == before + 1);
}

ULTRA_TEST(anAbortedReceiverAnswersNothing) {
    Station a(settingsFor("VE2ABC", 7));
    Station b(settingsFor("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(400, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    untilKeying(a, a, b, air, 1);
    abortAndListen(b, a, b, air, kPeerWait);
    CHECK(b.count(StationEventKind::Disconnected) == 1);
    CHECK(a.saw(StationEventKind::TransferFailed) && a.saw(StationEventKind::Disconnected));
}

ULTRA_TEST(anAbortedDisconnectKeysNoIdent) {
    // Normally a Disconnect cut short is followed by its Ident alone.
    Station a(settingsFor("VE2ABC", 7));
    Station b(settingsFor("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(20, 3)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (!a.saw(StationEventKind::FileSent) && air.at < samplesFromMs(200'000))
        step(a, b, air, air.level);
    untilKeying(a, a, b, air, a.sent);
    abortAndListen(a, a, b, air, 60.0);
    CHECK(a.controls_sent.back().control == session::ControlJob::Disconnect);
    CHECK(a.core.status().ident_owed);
}

ULTRA_TEST(theOwedIdentWaitsForAFrameBeingHeard) {
    // B sends on to the station that left, and the word comes in the middle of its burst.
    Station a(settingsFor("VE2ABC", 7));
    Station b(settingsFor("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(b.core.sendFile(fileOf(400, 3)));
    CHECK(b.core.call(callsignOf("VE2ABC")));
    untilKeying(b, a, b, air, 2);  // A has answered a burst, so it owes its callsign
    CHECK(a.core.abort());
    const int sent = a.sent;
    const std::size_t controls = a.controls_sent.size();
    while (!a.core.status().receiving && air.at < samplesFromMs(300'000))
        step(a, b, air, air.level);
    CHECK(a.core.status().receiving);
    CHECK(a.core.sendOwedIdent());
    bool over_frame = false;
    while (a.sent == sent && air.at < samplesFromMs(600'000)) {
        const bool receiving = a.core.status().receiving;
        const bool before = keying(a);
        step(a, b, air, air.level);
        over_frame = over_frame || (receiving && !before && keying(a));
    }
    CHECK(!over_frame);
    CHECK(a.controls_sent.size() == controls + 1);
    CHECK(a.controls_sent.back().control == session::ControlJob::Ident);
}

ULTRA_TEST(aStoppedStationAnswersNoCall) {
    // The stopped caller tries again, and is answered once the operator takes calls anew.
    Station a(settingsFor("VE2ABC", 7));
    Station b(settingsFor("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] { return b.saw(StationEventKind::Connected); }) > 0.0);
    CHECK(b.core.status().answering == session::Answering::Automatic);
    CHECK(b.core.abort() && a.core.abort());
    (void)runUntil(a, b, air, 30.0, [] { return false; });
    CHECK(b.core.status().answering == session::Answering::Off);
    const int sent = b.sent;
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 300.0, [&] { return a.saw(StationEventKind::CallFailed); }) > 0.0);
    CHECK(b.sent == sent && b.count(StationEventKind::Connected) == 1);
    CHECK(b.core.takeCalls(session::Answering::Automatic));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60.0, [&] { return b.count(StationEventKind::Connected) == 2; }) >
          0.0);
    CHECK(b.core.status().answering == session::Answering::Automatic);
}

// Stopped in the first key-down of a station that owed nothing, and asked for its callsign before
// that key-down's report is read: the request waits for the report, and the Ident goes.
ULTRA_TEST(anIdentAskedForBehindACutWaitsForItsReport) {
    for (const bool answers : {false, true}) {
        Station a(settingsFor("VE2ABC", 7));
        Station b(settingsFor("W1AW", 8));
        Air air{0, 11, 22};
        CHECK(a.core.call(callsignOf("W1AW")));
        Station& stopped = answers ? b : a;
        untilKeying(stopped, a, b, air, 0);
        CHECK(!stopped.core.status().ident_owed);
        CHECK(stopped.core.abort() && stopped.core.sendOwedIdent());
        CHECK(runUntil(a, b, air, 90.0,
                       [&] { return stopped.saw(StationEventKind::IdentSettled); }) > 0.0);
        CHECK(!stopped.controls_sent.empty() &&
              stopped.controls_sent.back().control == session::ControlJob::Ident);
        CHECK(!stopped.core.status().ident_owed);
        CHECK(stopped.count(StationEventKind::IdentSettled) == 1);
    }
}

ULTRA_TEST(aStopTakesBackTheIdentAskedForBeforeIt) {
    // Both words read in one step, then the second while a frame holds the first.
    for (const bool in_one_step : {true, false}) {
        Station a(settingsFor("VE2ABC", 7));
        Station b(settingsFor("W1AW", 8));
        Air air{0, 11, 22};
        CHECK(b.core.sendFile(fileOf(400, 3)));
        CHECK(b.core.call(callsignOf("VE2ABC")));
        untilKeying(b, a, b, air, 2);
        CHECK(a.core.abort());
        const int sent = a.sent;
        while ((!a.core.status().receiving || !a.core.status().ident_owed) &&
               air.at < samplesFromMs(300'000))
            step(a, b, air, air.level);
        CHECK(a.core.sendOwedIdent());
        if (!in_one_step) step(a, b, air, air.level);
        abortAndListen(a, a, b, air, kPeerWait);
        CHECK(a.sent == sent && a.core.status().ident_owed);
        const std::size_t controls = a.controls_sent.size();
        CHECK(a.core.sendOwedIdent());
        (void)runUntil(a, b, air, 30.0, [] { return false; });
        CHECK(a.controls_sent.size() == controls + 1 && !a.core.status().ident_owed);
    }
}

ULTRA_TEST(aCallMadeRightAfterAnAbortGoesThrough) {
    // The abort's place in the queue: the first call goes, the second stands.
    Station a(settingsFor("VE2ABC", 7));
    Station b(settingsFor("W1AW", 8));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(400, 3)));
    CHECK(a.core.call(callsignOf("W1AW"), 1));
    untilKeying(a, a, b, air, 1);
    CHECK(a.core.abort());
    CHECK(a.core.sendFile(fileOf(20, 5)));
    CHECK(a.core.call(callsignOf("W1AW"), 2));
    const SampleTime aborted = air.at;
    CHECK(runUntil(a, b, air, 400.0, [&] { return a.saw(StationEventKind::FileSent); }) > 0.0);
    CHECK(b.saw(StationEventKind::FileReceived));
    CHECK(a.dials.back().dial == 2);
    // Nor does it key into what the peer may still answer: no two transmissions overlap.
    for (const auto& mine : transmissions(a))
        for (const auto& theirs : transmissions(b))
            CHECK(mine.second < aborted || mine.first > theirs.second ||
                  mine.second < theirs.first);
    CHECK(!a.core.status().ident_owed);
}

}  // namespace ultra::engine
