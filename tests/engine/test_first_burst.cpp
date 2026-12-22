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
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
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
    Station a{autoSettings("VE2ABC", 1)};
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

}  // namespace ultra::engine
