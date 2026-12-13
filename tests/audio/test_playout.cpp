#include <algorithm>
#include <cstddef>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::audio {

namespace {

constexpr std::size_t kPeriod = 480;

struct Run {
    std::vector<float> air;  // every sample played, by card position
    std::vector<bool> ptt;   // the PTT line, per sample
};

// Runs `periods` card periods from position 0.
Run play(Playout& playout, std::size_t periods) {
    Run run;
    std::vector<float> played(kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        const bool ptt =
            playout.period(static_cast<SampleTime>(p) * static_cast<SampleTime>(kPeriod), played);
        run.air.insert(run.air.end(), played.begin(), played.end());
        run.ptt.insert(run.ptt.end(), kPeriod, ptt);
    }
    return run;
}

KeyDown ones(SampleTime not_before, std::size_t samples, std::size_t lead_in = 0) {
    return {
        .not_before = not_before, .lead_in = lead_in, .audio = std::vector<float>(samples, 1.0F)};
}

std::size_t firstNonZero(const std::vector<float>& air) {
    std::size_t n = 0;
    while (n < air.size() && air[n] == 0.0F)
        ++n;
    return n;
}

// PTT by CAT: 240 samples to reach the radio, 480 more for its relay and PA; 960 to recover.
constexpr KeyingTiming kCat{.method = KeyingMethod::Ptt,
                            .output_latency = 0,
                            .input_latency = 0,
                            .command_latency = 240,
                            .tx_delay = 480,
                            .ptt_tail = 100,
                            .vox_attack = 0,
                            .vox_hang = 0,
                            .rx_recovery = 960};

}  // namespace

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
    CHECK(report.spent.size() == 2000);  // the buffer comes back to be freed
    // Deaf from when the command reached the radio until it hears again.
    CHECK(!playout.deaf(239) && playout.deaf(240));
    CHECK(playout.deaf(4559) && !playout.deaf(4560));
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

ULTRA_TEST(pttCoversTheFrameAtTheRadioInput) {
    // From Codex's review. The last sample leaves the callback at 1539 and reaches the radio at
    // 2499; its 100-sample tail ends at 2600. The release command takes 240, so PTT may fall from
    // 2360: at the period start 2400, and the radio drops at 2640.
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

ULTRA_TEST(eachReportedPttReleaseHasAFallingEdge) {
    // From Codex's review: two key-downs back to back still release in between.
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
    CHECK(playout.submit({.not_before = 0, .lead_in = 0, .audio = std::vector<float>(100, 0.5F)}));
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
    // From Codex's review: capture arrives 1440 samples late. The second key-down starts before
    // the receiver recovered from the first; a query for the first's own frame [720, 1320), made
    // after the second keyed, must still be deaf, and the two spans join without a gap.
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
    bool within = true;
    SampleTime closest = kPeriod;
    for (const SampleTime output : {0, 480, 960, 4800}) {
        for (const SampleTime command : {0, 240, 4800}) {
            for (const SampleTime tail : {0, 100, 2400}) {
                KeyingTiming timing = kCat;
                timing.output_latency = output;
                timing.command_latency = command;
                timing.ptt_tail = tail;
                const SampleTime gap = deafAfterBound(timing, kPeriod) - worstDeafAfter(timing);
                within = within && gap >= 0;
                closest = std::min(closest, gap);
            }
        }
    }
    CHECK(within);
    CHECK(closest < 37);
    KeyingTiming vox = kCat;
    vox.method = KeyingMethod::Vox;
    vox.vox_hang = 2400;
    CHECK(deafAfterBound(vox, kPeriod) == 2400 + kCat.rx_recovery);
}

ULTRA_TEST(aKeyDownStartingByItsLatestStartKeysAtIt) {
    // Due at once, but CAT needs 720 of lead: the frames start at 720, the latest it may.
    Playout playout(kCat, 2);
    KeyDown answer = ones(0, 500);
    answer.latest_start = 720;
    CHECK(playout.submit(std::move(answer)));
    const Run run = play(playout, 6);
    CHECK(run.ptt[0] && firstNonZero(run.air) == 720);
    KeyDownReport report{};
    CHECK(playout.takeReport(report) && !report.expired && report.frame_start == 720);
}

ULTRA_TEST(aKeyDownPastItsLatestStartExpiresUnkeyed) {
    // Codex on dc35f64b: one sample later it never keys - no audio, no PTT, no deafness, no
    // release - and comes back expired; the key-down after it goes as if it never was.
    Playout playout(kCat, 2);
    KeyDown answer = ones(0, 500);
    answer.latest_start = 719;
    CHECK(playout.submit(std::move(answer)));
    CHECK(playout.submit(ones(3000, 500)));
    const Run run = play(playout, 12);
    CHECK(firstNonZero(run.air) == 3000);
    CHECK(!run.ptt[0] && !run.ptt[1919] && run.ptt[1920]);  // keyed for 3000 only: 720 ahead
    CHECK(!playout.deaf(240) && !playout.deaf(1999));
    KeyDownReport report{};
    CHECK(playout.takeReport(report) && report.expired && report.spent.size() == 500);
    report = KeyDownReport{};
    CHECK(playout.takeReport(report) && !report.expired && report.frame_start == 3000 &&
          report.frame_end == 3500);
    CHECK(!playout.takeReport(report));
}

ULTRA_TEST(anAnswerHeldByAReleaseExpiresAtTheNextPeriod) {
    // Codex on f006fed6: PTT fell at 960, so the period there stays low; an answer whose latest
    // start is 960 + 720 could start at 1440 + 720 at the soonest and expires; one a period
    // later keys. Neither touches the earlier release or its deafness.
    Playout playout(kCat, 2);
    CHECK(playout.submit(ones(0, 1)));
    (void)play(playout, 2);  // keyed at 0, its sample at 720; PTT falls at 960
    CHECK(!playout.readyToKey(960) && playout.readyToKey(1440));
    KeyDown late = ones(0, 100);
    late.latest_start = 960 + 720;
    CHECK(playout.submit(std::move(late)));
    std::vector<float> played(kPeriod);
    CHECK(!playout.period(960, played));  // the low period: it waits
    KeyDownReport report{};
    CHECK(playout.takeReport(report) && !report.expired && report.released == 1200);
    CHECK(!playout.period(1440, played));  // expired: nothing keyed, nothing played
    CHECK(std::all_of(played.begin(), played.end(), [](float x) { return x == 0.0F; }));
    CHECK(playout.lastReleased() == 1200 && playout.deaf(2159) && !playout.deaf(2160));
    KeyDown on_time = ones(0, 100);
    on_time.latest_start = 1920 + 720;
    CHECK(playout.submit(std::move(on_time)));
    CHECK(playout.period(1920, played));  // keys at once for 1920 + 720
    report = KeyDownReport{};
    CHECK(playout.takeReport(report) && report.expired);
    for (SampleTime t = 2400; t < 4800; t += static_cast<SampleTime>(kPeriod))
        (void)playout.period(t, played);
    report = KeyDownReport{};
    CHECK(playout.takeReport(report) && !report.expired && report.frame_start == 1920 + 720);
}

ULTRA_TEST(aVoxAnswerExpiresWithItsLeadInUnplayed) {
    // VOX, the card 960 late, a 500-sample lead-in: due at once from 0, the frames could start
    // at 0 + 500 + 960 at the soonest; that keys, one sample less expires with nothing played.
    const KeyingTiming vox{.method = KeyingMethod::Vox,
                           .output_latency = 960,
                           .input_latency = 0,
                           .command_latency = 0,
                           .tx_delay = 0,
                           .ptt_tail = 0,
                           .vox_attack = 300,
                           .vox_hang = 2400,
                           .rx_recovery = 960};
    for (const SampleTime latest : {SampleTime{1460}, SampleTime{1459}}) {
        Playout playout(vox, 2);
        KeyDown answer = ones(0, 800, 500);
        answer.latest_start = latest;
        CHECK(playout.submit(std::move(answer)));
        const Run run = play(playout, 12);
        KeyDownReport report{};
        CHECK(playout.takeReport(report));
        if (latest == 1460) {
            CHECK(!report.expired && report.frame_start == 1460 && firstNonZero(run.air) == 0);
        } else {
            CHECK(report.expired && firstNonZero(run.air) == run.air.size());
            CHECK(!playout.deaf(960) && playout.lastReleased() == -1);
        }
    }
}

ULTRA_TEST(aReleaseHoldsTheLineLowThroughThePeriodAtIt) {
    // Never keyed: nothing holds it. A one-sample key-down on the CAT radio falls at 960, so
    // the period there is held low and the next is not.
    Playout playout(kCat, 2);
    CHECK(!playout.heldLowAt(0) && !playout.heldLowAt(960));
    CHECK(playout.submit(ones(0, 1)));
    (void)play(playout, 2);
    CHECK(playout.heldLowAt(960) && !playout.heldLowAt(1440));
    CHECK(!playout.readyToKey(960) && playout.readyToKey(1440));
}

ULTRA_TEST(aKeyDownWaitingToKeyIsBusyButHoldsNothingLow) {
    // Codex on 5895e121: popped but not yet keyed, Playout is busy and not ready, but no release
    // holds the line: busy and held low are different answers.
    Playout playout(kCat, 2);
    CHECK(playout.submit(ones(5000, 100)));
    (void)play(playout, 1);
    CHECK(playout.busy() && !playout.readyToKey(480));
    CHECK(!playout.heldLowAt(0) && !playout.heldLowAt(480));
}

ULTRA_TEST(theLineIsHeldOnTheCardsClockNotTheRadios) {
    // Codex on 5895e121: with the command a period or more late, the radio releases (lastReleased)
    // after the period the line is held through; the hold is judged on the card's fall.
    KeyingTiming slow = kCat;
    slow.command_latency = 960;
    Playout playout(slow, 2);
    CHECK(playout.submit(ones(0, 1)));
    (void)play(playout, 4);  // its sample at 1440; the line falls at 1920
    CHECK(playout.heldLowAt(1920) && !playout.heldLowAt(2400));
    CHECK(playout.lastReleased() >= 2400 && playout.lastReleased() == 1920 + 960);
}

}  // namespace ultra::audio
