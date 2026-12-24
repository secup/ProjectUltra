// A transfer longer than the identification interval, on a robust and on an OFDM rung: each station
// names itself inside the call, in its own turn, and the file arrives whole.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "session/call_naming.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Job = session::ControlJob;

StationSettings naming(const char* name, std::uint64_t seed, RungCode rung) {
    StationSettings settings = ofdmSettingsFor(name, seed, rung);
    settings.identify_every = kMinIdentifyEvery;
    settings.receiver_commands = false;  // the rung holds: the transfer outlasts the interval
    return settings;
}

std::vector<Job> controlsOf(const Station& station) {
    std::vector<Job> jobs;
    jobs.reserve(station.controls_sent.size());
    for (const StationEvent& event : station.controls_sent)
        jobs.push_back(event.control);
    return jobs;
}

void longTransfer(RungCode rung, std::size_t bytes) {
    Station a(naming("VE2ABC", 21, rung));
    Station b(naming("W1AW", 22, rung));
    CHECK(a.core.sendFile(fileOf(bytes, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    const double seconds = run(a, b, 560);
    CHECK(seconds > 300);  // longer than the interval
    CHECK(a.count(StationEventKind::FileSent) == 1);
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    CHECK((controlsOf(a) == std::vector{Job::Connect, Job::Ident, Job::Disconnect}));
    CHECK((controlsOf(b) == std::vector{Job::ConnectAck, Job::Ident, Job::Ident}));
    if (a.controls_sent.size() != 3 || b.controls_sent.size() != 3) return;
    for (const Station* station : {&a, &b})
        CHECK(station->controls_sent[1].at - station->controls_sent[0].at < kMinIdentifyEvery);
    CHECK(simultaneous(a, b) == 0);
    CHECK(a.answered + 3 == a.sent);  // no burst was lost to the Idents
}

}  // namespace

ULTRA_TEST(bothStationsNameThemselvesInsideALongRobustTransfer) {
    longTransfer(RungCode{3}, 4'000);
}

ULTRA_TEST(bothStationsNameThemselvesInsideALongOfdmTransfer) {
    longTransfer(RungCode{5}, 26'000);
}

// On every rung of both bands, at the longest announced recovery: an Ident is no longer on the air
// than a burst, and the interval's turns fit. An unheard Ident exchange and two lost bursts, each
// at its longest, still leave the link-lost timer running.
ULTRA_TEST(anIdentExchangeFitsTheCallsClocks) {
    constexpr SampleTime kDeaf = session::kMaxDeafAfter;
    for (const Band band : kBands) {
        const SampleTime ident = session::CallControl::longFrameSamples(band);
        const auto window = link::replyWindow(ident, kDeaf);
        const SampleTime exchange = link::afterLatestAnswer(window, ident, kDeaf);
        for (const Rung& rung : kRungs) {
            if (!carries(band, rung)) continue;
            const SampleTime turn = missedTurnSamples(band, rung.code, kDeaf, kDeaf);
            CHECK(ident <= kMaxBurstSamples);
            CHECK(exchange + 2 * turn < kLinkLost);
            CHECK(3 * turn + session::kNamingAfter <= kMinIdentifyEvery);
        }
    }
}

ULTRA_TEST(anIntervalTooShortToMeetIsRefused) {
    StationSettings settings = settingsFor("VE2ABC", 1);
    settings.identify_every = kMinIdentifyEvery - 1;
    CHECK(!validStationSettings(settings));
    for (const SampleTime every : {SampleTime{0}, kMinIdentifyEvery}) {
        settings.identify_every = every;
        CHECK(validStationSettings(settings));
    }
}

}  // namespace ultra::engine
