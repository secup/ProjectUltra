// Playout's latest start (an answer past its turn is never keyed, link.md, ACK timing) and the
// release's low period the engine screens answers on (heldLowAt).

#include <algorithm>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "audio/playout_fixture.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::audio {

using namespace playout_test;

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
    // Codex on f006fed6: PTT fell at 960, so the period there stays low; an answer with latest
    // start 1680 is next looked at in the period at 1440, could start at 2160 at the soonest, and
    // expires there (at the next callback, not in the low one); its successor (latest start 2640)
    // keys at 1920 for 2640. Neither touches the earlier release or its deafness.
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

namespace {

KeyDown answerBy(SampleTime latest_start, std::size_t samples) {
    KeyDown answer = ones(0, samples);
    answer.latest_start = latest_start;
    return answer;
}

}  // namespace

ULTRA_TEST(aFullReportQueueHoldsTheNextAnswerBackUntilControlTakesAReport) {
    // Codex on cf1d0280, the readiness caveat: one report slot, CAT. A expires at 0 (its frames
    // could start at 720 at the soonest), B at 480 (1200 > 1199) while A's report goes out. With
    // A unread, B's report cannot: readyToKey(960) still says yes (it is conditional on report
    // space), but C is not popped at 960; once A is taken, B goes out at 1440 and C, now able to
    // start at 2160 at the soonest, expires. Reports in order, one each, nothing on the air.
    Playout playout(kCat, 1);
    std::vector<float> played(kPeriod);
    bool any_audio = false;
    bool any_ptt = false;
    const auto callback = [&](SampleTime now) {
        any_ptt = playout.period(now, played) || any_ptt;
        any_audio = any_audio ||
                    std::any_of(played.begin(), played.end(), [](float x) { return x != 0.0F; });
    };
    CHECK(playout.submit(answerBy(719, 100)));
    callback(0);
    CHECK(playout.submit(answerBy(1199, 200)));
    callback(480);
    CHECK(playout.readyToKey(960));  // report space aside: nothing holds the transmitter
    CHECK(playout.submit(answerBy(1680, 300)));
    callback(960);
    CHECK(playout.busy());  // C still waits: B's report holds the pop back
    KeyDownReport report{};
    CHECK(playout.takeReport(report) && report.expired && report.spent.size() == 100);
    CHECK(!playout.takeReport(report));
    callback(1440);
    report = KeyDownReport{};
    CHECK(playout.takeReport(report) && report.expired && report.spent.size() == 200);
    callback(1920);
    report = KeyDownReport{};
    CHECK(playout.takeReport(report) && report.expired && report.spent.size() == 300);
    CHECK(!playout.takeReport(report) && !playout.busy());
    CHECK(!any_audio && !any_ptt && playout.lastReleased() == -1);
    for (SampleTime t = 0; t < 4800; t += 120)
        CHECK(!playout.deaf(t));
}

}  // namespace ultra::audio
