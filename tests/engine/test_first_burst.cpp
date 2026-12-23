// A call opened by its first burst over the air (session.md, A first burst): the two signatures,
// then DATA. An answer lost once is met by the same burst again, lost twice by the full Connect at
// the same seq, and nothing is delivered twice; a caller on a chosen rung sends frame 3 instead.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Job = session::ControlJob;

StationSettings autoSettings(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    return settings;
}

std::vector<Job> controlsOf(const Station& station) {
    std::vector<Job> kinds;
    kinds.reserve(station.controls_sent.size());
    for (const StationEvent& sent : station.controls_sent)
        kinds.push_back(sent.control);
    return kinds;
}

std::ptrdiff_t dataSent(const Station& station) {
    return std::ranges::count_if(station.data_frames_sent, [](auto n) { return n > 0; });
}

}  // namespace

ULTRA_TEST(aFirstBurstOpensTheCallAndDeliversInIt) {
    auto caller = autoSettings("VE2ABC", 1);
    caller.trace_capacity = 256;
    Station a{caller};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(60, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file);
    CHECK((controlsOf(a) == std::vector{Job::CallSignature, Job::Disconnect}));
    CHECK((controlsOf(b) == std::vector{Job::AnswerSignature, Job::Ident}));
    CHECK(dataSent(a) == 1);
    CHECK(a.connected.size() == 1 && a.connected.front().short_call);
    CHECK(b.connected.size() == 1 && b.connected.front().short_call);
    CHECK(b.identified.size() == 1);
    const auto before = [](const Station& s, StationEventKind first, StationEventKind then) {
        const auto at = std::ranges::find(s.events, first);
        return at != s.events.end() && std::find(at, s.events.end(), then) != s.events.end();
    };
    CHECK(before(a, StationEventKind::Connected, StationEventKind::FileSent));
    CHECK(before(b, StationEventKind::Connected, StationEventKind::FileReceived));
    // The burst's trace row places it by its chirp, before Connected, under the call's seq.
    std::vector<CallTrace> rows(256);
    rows.resize(a.core.takeTraces(rows));
    const auto sent = std::ranges::find(rows, TraceKind::DataKeyDown, &CallTrace::kind);
    CHECK(sent != rows.end());
    if (sent == rows.end() || a.connected.empty() || b.connected.empty()) return;
    CHECK(sent->seq == b.connected.front().seq && sent->seq == a.connected.front().seq);
    CHECK(sent->count == 1);  // its one frame alone, behind the Short chirp
    CHECK(sent->chirp_at < sent->at && sent->at < a.timeOf(StationEventKind::Connected));
}

namespace {

// The caller hears no answer to its first burst `lost` times.
void loseAnswers(std::ptrdiff_t lost, bool connects) {
    Station a{autoSettings("VE2ABC", 1)};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(60, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60, [&] { return dataSent(a) == 1; }) >= 0);
    a.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 60, [&] {
              return connects ? controlsOf(a).back() == Job::Connect : dataSent(a) == lost + 1;
          }) >= 0);
    a.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 120, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file);
    CHECK(b.count(StationEventKind::FileReceived) == 1 && !b.core.takeFile(got));
    CHECK(a.count(StationEventKind::FileSent) == 1);
    CHECK(a.count(StationEventKind::Connected) == 1 && b.count(StationEventKind::Connected) == 1);
    CHECK(a.failed_why.empty() && b.failed_why.empty());
    // Heard again as the burst it is, its header read: no third send, no Connect.
    if (connects) return;
    CHECK(dataSent(a) == 2);
    CHECK((controlsOf(a) == std::vector{Job::CallSignature, Job::Disconnect}));
    CHECK(std::ranges::count(b.frames_heard, rx::RxEventKind::DescriptorDecoded,
                             &StationEvent::frame_kind) == 2);
}

}  // namespace

ULTRA_TEST(aFirstBurstsLostAnswerIsAnsweredOnItsRepeat) {
    loseAnswers(1, false);
}

ULTRA_TEST(aFirstBurstUnansweredTwiceBecomesAFullConnectAndDeliversOnce) {
    loseAnswers(2, true);
}

// The callee hears neither burst: the full Connect starts the call, its stream still named.
ULTRA_TEST(aFirstBurstNeverHeardGivesWayToAFullConnect) {
    Station a{autoSettings("VE2ABC", 1)};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(60, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60,
                   [&] { return !b.controls_sent.empty() && !b.core.transmitting(); }) >= 0);
    b.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 90, [&] { return dataSent(a) == 2; }) >= 0);
    b.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 120, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file);
    CHECK((controlsOf(a) == std::vector{Job::CallSignature, Job::Connect, Job::Disconnect}));
    CHECK((controlsOf(b) == std::vector{Job::AnswerSignature, Job::ConnectAck, Job::Ident}));
}

// What a first burst carried may have arrived though no answer came: the operator hangs up, or the
// Connect series ends unheard. It is reported and never sent again; the next dial takes Y alone.
ULTRA_TEST(aFirstBurstsItemsNeverGoOutOnTheNextDial) {
    for (const bool hangs_up : {true, false}) {
        Station a{autoSettings("VE2ABC", 1)};
        Station b{autoSettings("W1AW", 2)};
        const auto x = fileOf(60, 7);
        const auto y = fileOf(45, 8);
        CHECK(a.core.sendFile(x));
        Air air{0, 11, 22, kQuiet};
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(runUntil(a, b, air, 60, [&] { return dataSent(a) == 1; }) >= 0);
        a.deaf_to_peer = true;
        CHECK(runUntil(a, b, air, 30, [&] { return b.saw(StationEventKind::FileReceived); }) >= 0);
        if (hangs_up) CHECK(a.core.hangUp());
        CHECK(runUntil(a, b, air, 400, [&] {
                  return a.saw(StationEventKind::TransferFailed) &&
                         b.saw(StationEventKind::Disconnected);
              }) >= 0);
        CHECK(!a.saw(StationEventKind::FileSent));
        CHECK((a.failed_why == std::vector{TransferEnd::LinkLost}));
        a.deaf_to_peer = false;
        CHECK(a.core.sendFile(y));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(runUntil(a, b, air, 120, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
        std::vector<std::uint8_t> got;
        CHECK(b.core.takeFile(got) && got == x);
        CHECK(b.core.takeFile(got) && got == y);
        CHECK(!b.core.takeFile(got));
    }
}

// The operator hangs up and dials again before the station steps: X is still reported, once, and Y
// goes alone. A dial the station refuses reports it as well.
ULTRA_TEST(aRedialInTheSameStepStillReportsTheFirstBurst) {
    for (const char* next : {"W1AW", "VE2ABC"}) {
        Station a{autoSettings("VE2ABC", 1)};
        Station b{autoSettings("W1AW", 2)};
        const auto x = fileOf(60, 7);
        const auto y = fileOf(45, 8);
        CHECK(a.core.sendFile(x));
        Air air{0, 11, 22, kQuiet};
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(runUntil(a, b, air, 60, [&] { return dataSent(a) == 1; }) >= 0);
        a.deaf_to_peer = true;
        CHECK(runUntil(a, b, air, 30, [&] { return b.saw(StationEventKind::FileReceived); }) >= 0);
        CHECK(a.core.hangUp());
        CHECK(a.core.sendFile(y));
        CHECK(a.core.call(callsignOf(next)));
        a.deaf_to_peer = false;
        for (int i = 0; i < 10; ++i)
            step(a, b, air, air.level);
        CHECK((a.failed_why == std::vector{TransferEnd::LinkLost}));
        if (callsignOf(next) != callsignOf("W1AW")) continue;
        CHECK(runUntil(a, b, air, 120, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
        std::vector<std::uint8_t> got;
        CHECK(b.core.takeFile(got) && got == x);
        CHECK(b.core.takeFile(got) && got == y);
        CHECK(!b.core.takeFile(got) && a.failed_why.size() == 1);
    }
}

// A caller on a rung its operator chose declines the cap: frame 3 comes in the other chirp order,
// and the call goes on as a short one.
ULTRA_TEST(aCallerOnAChosenRungSendsFrame3InsteadOfABurst) {
    auto caller = autoSettings("VE2ABC", 1);
    caller.data_rung = RungCode{5};
    Station a{caller};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(60, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    CHECK((controlsOf(a) == std::vector{Job::CallSignature, Job::ShortConnect, Job::Disconnect}));
    CHECK((controlsOf(b) == std::vector{Job::AnswerSignature, Job::ShortConnectAck, Job::Ident}));
}

// The callee misses the closing Disconnect and still holds the finished call when the caller calls
// again at once with another file. A signature names no caller, so a station in a call leaves it
// unanswered: the first full Connect brings the new call up, and each file arrives once.
ULTRA_TEST(aRedialAfterALostDisconnectDeliversBothFiles) {
    Station a{autoSettings("VE2ABC", 31)};
    Station b{autoSettings("W1AW", 32)};
    const auto first = fileOf(60, 7);
    const auto second = fileOf(60, 8);
    CHECK(a.core.sendFile(first));
    Air air{0, 41, 42, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    // Period by period: the Disconnect keys right behind the last ACK.
    while (!a.saw(StationEventKind::FileSent) && air.at < samplesFromMs(60'000))
        step(a, b, air, kQuiet);
    CHECK(a.saw(StationEventKind::FileSent) && !a.controls_sent.empty());
    if (!a.saw(StationEventKind::FileSent) || a.controls_sent.empty()) return;
    b.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 60, [&] {
              return a.controls_sent.back().control == Job::Disconnect && !a.core.transmitting();
          }) >= 0);
    CHECK(!b.saw(StationEventKind::Disconnected));
    b.deaf_to_peer = false;
    const auto sent = [](const Station& station, Job kind) {
        return std::ranges::count(station.controls_sent, kind, &StationEvent::control);
    };
    CHECK(sent(a, Job::CallSignature) == 1 && sent(a, Job::Connect) == 0);
    CHECK(a.core.sendFile(second));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 120, [&] { return a.count(StationEventKind::FileSent) == 2; }) >= 0);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == first);
    CHECK(b.core.takeFile(got) && got == second);
    CHECK(!b.core.takeFile(got));
    CHECK(b.connected.size() == 2 && !b.connected.back().short_call);
    CHECK(sent(a, Job::CallSignature) == 2 && sent(a, Job::Connect) == 1);
    CHECK(sent(b, Job::AnswerSignature) == 1);
}

}  // namespace ultra::engine
