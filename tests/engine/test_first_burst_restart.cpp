// A full Connect after an unanswered first burst and frame 3 starts the stream over (session.md, A
// first burst) while the callee may still hold what that burst carried.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

// With radios this slow to hear again, a caller that reads its peer at some 27 dB expects no rung
// whose full turns beat the first one's members: its first burst fills the window.
constexpr SampleTime kSlow = samplesFromMs(1000);
constexpr double kFullWindowNoise = 0.008;
constexpr std::uint32_t kFullWindow = 13;

StationSettings slowAuto(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    settings.keying.rx_recovery = kSlow;
    return settings;
}

std::vector<std::uint32_t> burstsOf(const Station& station) {
    std::vector<std::uint32_t> bursts;
    std::ranges::copy_if(station.data_frames_sent, std::back_inserter(bursts),
                         [](std::uint32_t frames) { return frames > 0; });
    return bursts;
}

bool connectSent(const Station& station) {
    return std::ranges::any_of(station.controls_sent, [](const StationEvent& sent) {
        return sent.control == session::ControlJob::Connect;
    });
}

// The callee hears the first burst until it has decoded `held` of its frames, then nothing; the
// caller hears no answer. The path then clears, and the caller, which now reads a faster rung,
// would open short.
void restartOver(int held) {
    Station a{slowAuto("VE2ABC", 1)};
    Station b{slowAuto("W1AW", 2)};
    const std::vector<std::uint8_t> file = fileOf(16'000, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kFullWindowNoise};
    CHECK(a.core.call(callsignOf("W1AW")));
    const auto until = [&](double seconds, auto done) {
        const SampleTime limit = air.at + static_cast<SampleTime>(seconds * kSampleRateHz);
        while (!done() && air.at < limit)
            step(a, b, air, air.level);
        CHECK(done());
    };
    until(60, [&] { return !b.controls_sent.empty() && a.core.transmitting(); });
    a.deaf_to_peer = true;
    const int before = b.decoded;
    until(60, [&] { return b.decoded >= before + held || !a.core.transmitting(); });
    if (held == 0) until(60, [&] { return b.saw(StationEventKind::Connected); });
    b.deaf_to_peer = true;
    until(120, [&] { return connectSent(a); });
    CHECK(b.decoded == before + held);
    CHECK((burstsOf(a) == std::vector<std::uint32_t>(1, kFullWindow)));
    a.deaf_to_peer = b.deaf_to_peer = false;
    air.level = kQuiet;
    CHECK(runUntil(a, b, air, 300, [&] {
              return a.saw(StationEventKind::FileSent) || a.saw(StationEventKind::TransferFailed);
          }) >= 0);
    std::vector<std::uint8_t> got;
    CHECK(a.saw(StationEventKind::FileSent));
    CHECK(b.core.takeFile(got) && got == file && !b.core.takeFile(got));
}

}  // namespace

ULTRA_TEST(aRestartedStreamPassesWhatTheCalleeHolds) {
    // An opening of two frames has no answer from a callee that holds more, and a transfer opened
    // so ends undelivered where it holds six or twelve.
    for (const int held : {0, 2, 6, 12})
        restartOver(held);
}

}  // namespace ultra::engine
