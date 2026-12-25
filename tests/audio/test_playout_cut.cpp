// Playout::cut(): the transmitter off the air in the middle of a key-down, and nothing keyed until
// the control thread has read every report and says so.

#include <algorithm>
#include <cstddef>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "playout_run.hpp"

namespace ultra::audio {

using namespace playout_run;  // NOLINT(google-build-using-namespace)

namespace {

constexpr std::size_t kCutPeriod = 10;
constexpr SampleTime kCutAt = kCutPeriod * kPeriod;

struct Cut {
    Run run;
    KeyDownReport first{};
    KeyDownReport waiting{};
};

// Two long key-downs, the first cut in its middle, the second waiting. Neither resumes, however
// long it runs.
Cut cutRun(Playout& playout) {
    CHECK(playout.submit(ones(0, 100 * kPeriod)));
    CHECK(playout.submit(ones(0, 100 * kPeriod)));
    Cut cut;
    cut.run = play(playout, 100, [&](SampleTime now) {
        if (now == kCutAt) CHECK(playout.cut() == 1);
    });
    CHECK(playout.takeReport(cut.first) && playout.takeReport(cut.waiting));
    CHECK(!playout.busy());
    const auto after = cut.run.air.begin() + kCutAt;
    CHECK(*(after - 1) == 1.0F);
    CHECK(std::all_of(after, cut.run.air.end(), [](float x) { return x == 0.0F; }));
    // Unfinished, and no fault of the render's.
    CHECK(!cut.first.skipped && !cut.first.first_missing);
    CHECK(cut.first.frame_end < cut.first.planned_end);
    CHECK(cut.waiting.skipped && cut.waiting.spent);
    return cut;
}

}  // namespace

ULTRA_TEST(aCutReleasesPttInThePeriodThatReadsIt) {
    KeyingTiming timing = kCat;
    timing.output_latency = 1920;  // the last of it still in the card
    Playout playout(timing, 2);
    const Cut cut = cutRun(playout);
    CHECK(cut.run.ptt.at(kCutAt - 1));
    CHECK(
        std::none_of(cut.run.ptt.begin() + kCutAt, cut.run.ptt.end(), [](bool up) { return up; }));
    CHECK(cut.first.released == kCutAt + timing.command_latency);
    CHECK(cut.first.on_air_end <= cut.first.released);
    CHECK(cut.first.hears_again == cut.first.released + timing.rx_recovery);
}

// The card has the whole key-down, and the radio is still sending the end of it, or its silent
// tail.
ULTRA_TEST(aCutReleasesPttInAKeyDownsTail) {
    KeyingTiming timing = kCat;
    timing.output_latency = 1920;
    timing.command_spread = 100;
    timing.ptt_tail = 2400;
    constexpr SampleTime kLast = 10 * kPeriod;  // the card position after its last sample
    const SampleTime whole = kLast + timing.output_latency;
    for (SampleTime at = kLast; at <= whole + 2 * static_cast<SampleTime>(kPeriod);
         at += static_cast<SampleTime>(kPeriod)) {
        Playout playout(timing, 2);
        CHECK(playout.submit(ones(0, static_cast<std::size_t>(kLast))));
        const Run run = play(playout, 100, [&](SampleTime now) {
            if (now == at) (void)playout.cut();
        });
        CHECK(run.ptt.at(static_cast<std::size_t>(at) - 1));
        CHECK(std::none_of(run.ptt.begin() + at, run.ptt.end(), [](bool up) { return up; }));
        KeyDownReport report{};
        CHECK(playout.takeReport(report) && !report.skipped && !report.first_missing);
        CHECK(report.released == at + timing.command_latency);
        CHECK(report.frame_end == std::min(whole, at + timing.command_latency - 100));
        CHECK((report.frame_end == report.planned_end) ==
              (at + timing.command_latency - 100 >= whole));
        CHECK(report.on_air_end == std::min(whole, at + timing.command_latency));
        CHECK(playout.onAir().end == report.on_air_end);
        CHECK(!playout.takeReport(report) && !playout.busy());
        CHECK(!playout.readyToKey(at) && playout.readyToKey(at + 1));
    }
}

ULTRA_TEST(aCutVoxRadioReleasesAfterItsHang) {
    KeyingTiming timing{};
    timing.method = KeyingMethod::Vox;
    timing.vox_hang = 4800;
    timing.output_latency = 960;
    Playout playout(timing, 2);
    const Cut cut = cutRun(playout);
    CHECK(cut.first.frame_end == kCutAt + 960);
    CHECK(cut.first.released == kCutAt + 960 + 4800);
}

ULTRA_TEST(onlyTheLatestCutsWordLetsTheTransmitterGo) {
    Playout playout(kCat, 1);
    CHECK(playout.cut() == 1 && playout.cut() == 2);
    KeyDownReport report{};
    playout.resume(1);
    CHECK(playout.submit(ones(0, 960)));
    CHECK(firstNonZero(play(playout, 20).air) == 20 * kPeriod);
    CHECK(playout.takeReport(report) && report.skipped);
    playout.resume(2);
    CHECK(playout.submit(ones(0, 960)));
    CHECK(firstNonZero(play(playout, 20).air) < 20 * kPeriod);
    CHECK(playout.takeReport(report) && !report.skipped);
}

}  // namespace ultra::audio
