// A whole 500 Hz contact near the lowest rung's limit, each way in turn, with the path lost for a
// while in the middle of the data (README, M6's gate test).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "sim/if_filter.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr double kHeavy = 1.2;                       // the noise that steps data down to rung 1
constexpr SampleTime kFade = samplesFromMs(20'000);  // longer than a turn's burst or its ACK
constexpr double kLimitS = 1'200.0;

StationSettings narrow(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.band = Band::Narrow;
    settings.data_rung = kNoRung;
    settings.short_attempts = 1;
    return settings;
}

// Its radio passes 1250-1750 Hz.
void narrowRadio(Station& station, std::uint64_t seed) {
    const auto filter = sim::IfFilter::design({.low_hz = 1250.0, .high_hz = 1750.0});
    CHECK(filter.has_value());
    station.radio.emplace(sim::ReceiverConfig{.if_filter = filter}, sim::Random(seed));
}

std::size_t burstsAt(const Station& station, RungCode rung) {
    return static_cast<std::size_t>(std::ranges::count(station.rungs_sent, rung));
}

// `caller` sends `callee` a file. While it keys its second burst at rung 1 the path goes, both
// ways, for kFade; it comes back and the call ends as any does.
void contactThroughAFade(Station& caller, Station& callee, const char* called, Air& air) {
    const auto closes = caller.count(StationEventKind::Disconnected);
    const auto names = callee.identified.size();
    const auto caller_names = caller.identified.size();
    const std::size_t robust = burstsAt(caller, RungCode{1});
    const std::vector<std::uint8_t> file = fileOf(400, 7);
    CHECK(caller.core.sendFile(file) && caller.core.call(callsignOf(called)));
    const SampleTime limit = air.at + samplesFromMs(600'000);
    while ((burstsAt(caller, RungCode{1}) == robust || !caller.core.transmitting()) &&
           air.at < limit)
        step(caller, callee, air, air.level);
    CHECK(air.at < limit && caller.count(StationEventKind::FileSent) == 0);
    // The key-down the path is lost in: its report is the next.
    const auto faded = static_cast<std::size_t>(caller.sent);
    const SampleTime lost = air.at;
    caller.deaf_to_peer = callee.deaf_to_peer = true;
    for (const SampleTime back = air.at + kFade; air.at < back;)
        step(caller, callee, air, air.level);
    caller.deaf_to_peer = callee.deaf_to_peer = false;
    CHECK(runUntil(caller, callee, air, kLimitS, [&] {
              return caller.count(StationEventKind::Disconnected) == closes + 1 &&
                     callee.count(StationEventKind::Disconnected) == closes + 1;
          }) > 0.0);
    CHECK(caller.sent_at.size() > faded);
    if (caller.sent_at.size() <= faded) return;
    CHECK(caller.rungs_sent[faded] == RungCode{1});
    CHECK(caller.data_frames_sent[faded] > 0 && caller.sent_at[faded] > lost + kFade / 4);
    CHECK(caller.count(StationEventKind::FileSent) == 1);
    CHECK(callee.count(StationEventKind::FileReceived) == 1);
    CHECK(caller.failed_why.empty() && callee.failed_why.empty());
    std::vector<std::uint8_t> received;
    CHECK(callee.core.takeFile(received) && received == file);
    CHECK(callee.identified.size() == names + 1 && caller.identified.size() == caller_names + 1);
}

}  // namespace

ULTRA_TEST(aContactEachWayAt500HzOutlastsADeepFadeAtTheLowestRung) {
    Station a(narrow("VE2ABC", 1));
    Station b(narrow("W1AW", 2));
    narrowRadio(a, 1);
    narrowRadio(b, 2);
    Air there{0, 11, 22, kHeavy};
    contactThroughAFade(a, b, "W1AW", there);
    for (const SampleTime over = there.at + samplesFromMs(20'000); there.at < over;)
        step(a, b, there, there.level);  // past what the closing keeps for an Ident
    Air back{there.at, there.noise_b, there.noise_a, kHeavy};
    contactThroughAFade(b, a, "VE2ABC", back);
}

}  // namespace ultra::engine
