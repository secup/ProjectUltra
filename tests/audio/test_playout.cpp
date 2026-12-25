#include <algorithm>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

#include "audio/playout.hpp"
#include "audio/playout_run.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::audio {

using playout_run::firstNonZero;
using playout_run::kCat;
using playout_run::kPeriod;
using playout_run::ones;
using playout_run::play;
using playout_run::Run;

ULTRA_TEST(anIdlePlayoutIsSilentUnkeyedAndHears) {
    Playout playout(kCat, 2);
    const Run run = play(playout, 3);
    CHECK(firstNonZero(run.air) == run.air.size());
    for (const bool ptt : run.ptt)
        CHECK(!ptt);
    CHECK(!playout.busy());
    CHECK(!playout.deaf(0) && !playout.deaf(1000));
}

ULTRA_TEST(pttKeysEarlyEnoughForTheFramesToStartOnTime) {
    // The frames may start at 1000 and need 720 of lead: waiting for the period at 480 would
    // start them at 1200, so PTT rises at 0 and the audio starts exactly at 1000.
    Playout playout(kCat, 2);
    CHECK(playout.submit(ones(1000, 2000)));
    const Run run = play(playout, 12);
    CHECK(run.ptt[0]);
    CHECK(firstNonZero(run.air) == 1000);
    // The last sample at 2999; PTT holds to 3100 and falls at the next period start, 3360; the
    // radio drops 240 later and hears again 960 after that.
    CHECK(run.air[2999] == 1.0F && run.air[3000] == 0.0F);
    CHECK(run.ptt[3359] && !run.ptt[3360]);
    KeyDownReport report;
    CHECK(playout.takeReport(report));
    CHECK(report.frame_start == 1000);
    CHECK(report.frame_end == 3000);
    CHECK(report.released == 3600);
    CHECK(report.hears_again == 4560);
    CHECK(report.spent && report.spent->size() == 2000);  // the buffer comes back to be freed
    CHECK(!report.first_missing);
    // Deaf from when the command reached the radio until it hears again.
    CHECK(!playout.deaf(239) && playout.deaf(240));
    CHECK(playout.deaf(4559) && !playout.deaf(4560));
}

// The output may be anywhere from 480 to 1440 late: the frames start late enough for the quickest
// and PTT comes ahead of it, while the end is held for the slowest.
ULTRA_TEST(anUncertainOutputNeitherStartsEarlyNorEndsCut) {
    KeyingTiming timing = kCat;
    timing.output_latency = 1440;
    timing.output_spread = 960;
    Playout playout(timing, 2);
    CHECK(playout.submit(ones(4000, 2000)));
    const Run run = play(playout, 24);
    const std::size_t first = firstNonZero(run.air);
    CHECK(first + 480 == 4000);
    std::size_t up = 0;
    while (up < run.ptt.size() && !run.ptt[up])
        ++up;
    CHECK(up + 240 + 480 <= first + 480);
    std::size_t down = up;
    while (down < run.ptt.size() && run.ptt[down])
        ++down;
    CHECK(down + 240 >= first + 2000 + 1440 + 100);
    KeyDownReport report;
    CHECK(playout.takeReport(report));
    CHECK(report.frame_end == static_cast<SampleTime>(first) + 2000 + 1440);
}

// The radiated audio as it plays (the duty meter's): its start from the key on, open until its
// last sample, then the report's span, kept until the next key-down keys. PTT with no lead-in:
// the frames' span.
// Handed over in the period at 480, its frames start at 1200 at the soonest: a limit there keys it,
// one sample less never touches the radio, and what follows keys as ever.
ULTRA_TEST(aKeyDownPastItsLatestStartIsNeverKeyed) {
    for (const SampleTime start_by : {SampleTime{1200}, SampleTime{1199}}) {
        Playout playout(kCat, 2);
        std::vector<float> period(480);
        CHECK(!playout.period(0, period));
        KeyDown late = ones(0, 2000);
        late.start_by = start_by;
        CHECK(playout.submit(std::move(late)));
        const bool keyed = playout.period(480, period);
        CHECK(keyed == (start_by == 1200));
        if (keyed) continue;
        CHECK(!playout.busy() && !playout.deaf(1200) && playout.onAir().start == -1);
        CHECK(!playout.period(960, period));
        KeyDownReport report;
        CHECK(playout.takeReport(report));
        CHECK(report.skipped && report.first_missing == std::optional<std::size_t>{0} &&
              report.spent);
        CHECK(report.frame_start == 1200 && report.frame_end == 1200 && report.planned_end == 3200);
        CHECK(playout.submit(ones(0, 100)) && playout.period(1440, period));
    }
}

ULTRA_TEST(theAudioOnAirFollowsTheKeyDown) {
    Playout playout(kCat, 2);
    CHECK(playout.onAir().start == -1);
    CHECK(playout.submit(ones(1000, 2000)));
    Playout::OnAir mid{};
    (void)play(playout, 12, [&](SampleTime now) {
        if (now == 1920) mid = playout.onAir();
    });
    CHECK(mid.start == 1000 && mid.end == std::numeric_limits<SampleTime>::max());
    KeyDownReport report;
    CHECK(playout.takeReport(report));
    CHECK(report.on_air_start == report.frame_start && report.on_air_end == report.frame_end);
    const Playout::OnAir done = playout.onAir();
    CHECK(done.start == report.on_air_start && done.end == report.on_air_end);
}

ULTRA_TEST(reportedTimesAreAirTimes) {
    // A card that delivers its output 960 samples late: the audio leaves the callback 960
    // earlier, the reported times are when it reaches the radio, and PTT needs no wait.
    KeyingTiming timing = kCat;
    timing.output_latency = 960;
    Playout playout(timing, 2);
    CHECK(playout.submit(ones(2000, 500)));
    const Run run = play(playout, 8);
    CHECK(firstNonZero(run.air) == 1040);  // 2000 - 960
    KeyDownReport report;
    CHECK(playout.takeReport(report));
    CHECK(report.frame_start == 2000);
    CHECK(report.frame_end == 2500);
}

ULTRA_TEST(aKeyDownHandedOverLateReportsItsLateKey) {
    // Decided at 0, the frames are scheduled at 720, the keying's lead: handed over then, they
    // start there and read no late key. Handed over two periods later, Playout keys at once and
    // they start at 960 + 720; the scheduled start stays 720, so the late key reads 960.
    for (const std::size_t late_periods : {std::size_t{0}, std::size_t{2}}) {
        Playout playout(kCat, 2);
        const auto handed =
            static_cast<SampleTime>(late_periods) * static_cast<SampleTime>(kPeriod);
        KeyDown key_down = ones(0, 1000);
        key_down.decided = 0;
        bool submitted = false;
        play(playout, 8, [&](SampleTime now) {
            if (submitted || now < handed) return;
            CHECK(playout.submit(std::move(key_down)));
            submitted = true;
        });
        KeyDownReport report;
        CHECK(playout.takeReport(report));
        CHECK(report.scheduled_start == 720);
        CHECK(report.frame_start == 720 + handed);
    }
}

ULTRA_TEST(pttCoversTheFrameAtTheRadioInput) {
    // The last sample leaves the callback at 1539 and reaches the radio at 2499; its 100-sample
    // tail ends at 2600. The release command takes 240, so PTT may fall from 2360: at the period
    // start 2400, and the radio drops at 2640.
    KeyingTiming timing = kCat;
    timing.output_latency = 960;
    Playout playout(timing, 2);
    CHECK(playout.submit(ones(2000, 500)));
    const Run run = play(playout, 10);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(report.frame_end == 2500);
    CHECK(run.ptt[2399] && !run.ptt[2400]);
    CHECK(report.released == 2640);
    CHECK(report.released >= report.frame_end + timing.ptt_tail);
    CHECK(report.hears_again == 3600);
}

namespace {

// Whether every key-down of 400..1359 samples keeps the line up until the soonest release still
// comes after its audio and tail, and reports the latest one.
bool releasesAfterItsAudio(const KeyingTiming& timing) {
    bool good = true;
    for (std::size_t samples = 400; samples < 400 + 2 * kPeriod; samples += 37) {
        Playout playout(timing, 2);
        CHECK(playout.submit(ones(7000, samples)));
        const Run run = play(playout, 40);
        KeyDownReport report{};
        CHECK(playout.takeReport(report));
        const auto fall = static_cast<SampleTime>(
            std::find(run.ptt.rbegin(), run.ptt.rend(), true).base() - run.ptt.begin());
        const SampleTime soonest = fall + timing.command_latency - timing.command_spread;
        good = good && soonest >= report.frame_end + timing.ptt_tail &&
               report.released == fall + timing.command_latency;
    }
    return good;
}

}  // namespace

ULTRA_TEST(aFastReleaseWaitsForTheAudio) {
    KeyingTiming timing = kCat;
    timing.command_latency = 960;
    for (const SampleTime output : {0, 1440}) {
        for (const SampleTime spread : {0, 100, 960}) {
            timing.output_latency = output;
            timing.command_spread = spread;
            CHECK(releasesAfterItsAudio(timing));
        }
    }
}

ULTRA_TEST(eachReportedPttReleaseHasAFallingEdge) {
    // Two key-downs back to back still release in between.
    Playout playout(kCat, 2);
    CHECK(playout.submit(ones(0, 600)));
    CHECK(playout.submit(ones(0, 100)));
    const Run run = play(playout, 12);
    KeyDownReport first{};
    CHECK(playout.takeReport(first));
    const SampleTime off = first.released - kCat.command_latency;
    CHECK(off > 0 && off < static_cast<SampleTime>(run.ptt.size()));
    if (off <= 0 || off >= static_cast<SampleTime>(run.ptt.size())) return;
    const auto edge = static_cast<std::size_t>(off);
    CHECK(run.ptt[edge - 1] && !run.ptt[edge]);
}

ULTRA_TEST(voxKeysOnItsLeadInAndHangs) {
    // VOX never asserts PTT. The lead-in precedes the frames, which start at not_before; the
    // radio hangs 2400 after the last sample.
    const KeyingTiming vox{.method = KeyingMethod::Vox,
                           .output_latency = 0,
                           .input_latency = 0,
                           .command_latency = 0,
                           .tx_delay = 0,
                           .ptt_tail = 0,
                           .vox_attack = 300,
                           .vox_hang = 2400,
                           .rx_recovery = 960};
    Playout playout(vox, 2);
    CHECK(playout.submit(ones(1200, 800, 500)));
    const Run run = play(playout, 12);
    for (const bool ptt : run.ptt)
        CHECK(!ptt);
    CHECK(firstNonZero(run.air) == 700);  // 1200 - 500 of lead-in
    KeyDownReport report;
    CHECK(playout.takeReport(report));
    CHECK(report.frame_start == 1200);
    CHECK(report.frame_end == 1500);
    CHECK(report.released == 3900);
    CHECK(report.hears_again == 4860);
    CHECK(playout.deaf(700) && playout.deaf(4859) && !playout.deaf(4860));
}

ULTRA_TEST(keyDownsGoOneAtATimeInOrder) {
    Playout playout(kCat, 2);
    CHECK(playout.submit(ones(0, 600)));
    CHECK(playout.submit({.not_before = 0,
                          .lead_in = 0,
                          .audio = std::make_unique<KeyDownAudio>(std::vector<float>(100, 0.5F))}));
    CHECK(!playout.submit(ones(0, 1)));  // the queue holds two
    CHECK(playout.busy());
    play(playout, 12);
    KeyDownReport first;
    KeyDownReport second;
    CHECK(playout.takeReport(first));
    CHECK(playout.takeReport(second));
    // The second keys in the period after the first's report, and waits out its lead.
    CHECK(first.frame_start == 720 && first.frame_end == 1320);
    CHECK(second.frame_start > first.released);
    CHECK(!playout.busy());
}

namespace {

// Runs `periods` card periods, and after each asks deaf() about the capture the engine reads in
// it: the period `delay` samples earlier, as a card with that input latency delivers it.
std::vector<bool> deafAsCaptured(Playout& playout, std::size_t periods, SampleTime delay) {
    std::vector<bool> deaf(periods * kPeriod, false);
    std::vector<float> played(kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        const auto now = static_cast<SampleTime>(p) * static_cast<SampleTime>(kPeriod);
        (void)playout.period(now, played);
        for (SampleTime t = now - delay; t < now - delay + static_cast<SampleTime>(kPeriod); ++t)
            if (t >= 0) deaf[static_cast<std::size_t>(t)] = playout.deaf(t);
    }
    return deaf;
}

// The first air time in [from, to) whose deafness is not `expected`, or `to`.
std::size_t firstOtherThan(const std::vector<bool>& deaf, std::size_t from, std::size_t to,
                           bool expected) {
    while (from < to && deaf[from] == expected)
        ++from;
    return from;
}

}  // namespace

ULTRA_TEST(aDelayedCaptureStaysMutedAcrossKeyDowns) {
    // Capture arrives 1440 samples late. The second key-down starts before the receiver recovered
    // from the first; a query for the first's own frame [720, 1320), made after the second keyed,
    // must still be deaf, and the two spans join without a gap.
    Playout playout(kCat, 2);
    CHECK(playout.submit(ones(0, 600)));
    CHECK(playout.submit(ones(0, 100)));
    const std::vector<bool> deaf = deafAsCaptured(playout, 20, 1440);
    KeyDownReport first{};
    KeyDownReport second{};
    CHECK(playout.takeReport(first) && playout.takeReport(second));
    const auto from = static_cast<std::size_t>(kCat.command_latency);
    const auto until = static_cast<std::size_t>(second.hears_again);
    CHECK(firstOtherThan(deaf, from, until, true) == until);
    CHECK(!deaf[from - 1] && !deaf[until]);
}

ULTRA_TEST(aDelayedCaptureHearsBetweenSeparateKeyDowns) {
    // A later second key-down leaves a real gap, which the delayed capture hears.
    Playout playout(kCat, 2);
    CHECK(playout.submit(ones(0, 600)));
    CHECK(playout.submit(ones(9600, 100)));
    const std::vector<bool> deaf = deafAsCaptured(playout, 40, 1440);
    KeyDownReport first{};
    KeyDownReport second{};
    CHECK(playout.takeReport(first) && playout.takeReport(second));
    const auto first_back = static_cast<std::size_t>(first.hears_again);
    const auto second_from = static_cast<std::size_t>(second.frame_start) - 720;  // keyed lead
    CHECK(firstOtherThan(deaf, 240, first_back, true) == first_back);
    CHECK(firstOtherThan(deaf, first_back, second_from, false) == second_from);
    const auto second_back = static_cast<std::size_t>(second.hears_again);
    CHECK(firstOtherThan(deaf, second_from, second_back, true) == second_back);
}

namespace {

// The largest hears_again - frame_end of key-downs 1..960 samples long (in steps of 37).
SampleTime worstDeafAfter(const KeyingTiming& timing) {
    SampleTime worst = 0;
    for (std::size_t samples = 1; samples <= 2 * kPeriod; samples += 37) {
        Playout playout(timing, 2);
        CHECK(playout.submit(ones(7000, samples)));
        (void)play(playout, 80);
        KeyDownReport report{};
        CHECK(playout.takeReport(report));
        worst = std::max(worst, report.hears_again - report.frame_end);
    }
    return worst;
}

}  // namespace

ULTRA_TEST(theDeafAfterBoundHoldsAndIsTight) {
    // Over latencies and tails, every report stays within the bound, and the worst comes within
    // the frame lengths' step of it.
    SampleTime closest = kPeriod;
    const auto check = [&](KeyingTiming timing) {
        for (const SampleTime tail : {0, 100, 2400}) {
            timing.ptt_tail = tail;
            const SampleTime gap = deafAfterBound(timing, kPeriod) - worstDeafAfter(timing);
            CHECK(gap >= 0);
            closest = std::min(closest, gap);
        }
    };
    for (const SampleTime output : {0, 480, 960, 4800}) {
        for (const SampleTime command : {0, 240, 4800}) {
            KeyingTiming timing = kCat;
            timing.output_latency = output;
            timing.command_latency = command;
            check(timing);
            timing.command_spread = command;
            check(timing);
            // The peer may have heard the end that much sooner than it was reported.
            const SampleTime known = deafAfterBound(timing, kPeriod);
            timing.output_spread = output;
            CHECK(deafAfterBound(timing, kPeriod) == known + output);
        }
    }
    CHECK(closest < 37);
    KeyingTiming vox = kCat;
    vox.method = KeyingMethod::Vox;
    vox.vox_hang = 2400;
    CHECK(deafAfterBound(vox, kPeriod) == 2400 + kCat.rx_recovery);
    vox.output_latency = 1440;
    vox.output_spread = 960;
    CHECK(deafAfterBound(vox, kPeriod) == 2400 + 960 + kCat.rx_recovery);
}

}  // namespace ultra::audio
