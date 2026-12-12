#include <cstddef>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::audio {

namespace {

constexpr std::size_t kPeriod = 480;

struct Run {
    std::vector<float> air;  // every sample played
    std::vector<bool> ptt;   // the PTT line, per sample
};

// Runs `periods` card periods from sample 0.
Run play(Playout& playout, std::size_t periods) {
    Run run;
    std::vector<float> played(kPeriod);
    for (std::size_t p = 0; p < periods; ++p) {
        const bool ptt = playout.period(static_cast<SampleTime>(p * kPeriod), played);
        run.air.insert(run.air.end(), played.begin(), played.end());
        run.ptt.insert(run.ptt.end(), kPeriod, ptt);
    }
    return run;
}

KeyDown ones(SampleTime not_before, std::size_t samples) {
    return {.not_before = not_before, .audio = std::vector<float>(samples, 1.0F)};
}

std::size_t firstNonZero(const std::vector<float>& air) {
    std::size_t n = 0;
    while (n < air.size() && air[n] == 0.0F)
        ++n;
    return n;
}

}  // namespace

ULTRA_TEST(anIdlePlayoutIsSilentAndUnkeyed) {
    Playout playout({}, 2);
    const Run run = play(playout, 3);
    CHECK(firstNonZero(run.air) == run.air.size());
    for (const bool ptt : run.ptt)
        CHECK(!ptt);
    CHECK(!playout.busy());
}

ULTRA_TEST(pttLeadsTheAudioAndTrailsIt) {
    // The key-down may start at 1000; PTT must lead by 720 (1.5 periods), so it rises at the
    // period starting at 480 and the audio starts at 480 + 720 = 1200.
    Playout playout({.method = KeyingMethod::Ptt, .ptt_lead = 720, .ptt_tail = 100}, 2);
    CHECK(playout.submit(ones(1000, 2000)));
    const Run run = play(playout, 12);
    CHECK(firstNonZero(run.air) == 1200);
    CHECK(!run.ptt[479] && run.ptt[480]);
    // The last sample at 3199; PTT holds to 3300 and falls at the next period start, 3360.
    CHECK(run.air[3199] == 1.0F && run.air[3200] == 0.0F);
    CHECK(run.ptt[3359] && !run.ptt[3360]);
    KeyDownReport report;
    CHECK(playout.takeReport(report));
    CHECK(report.first_audio == 1200);
    CHECK(report.last_audio == 3199);
    CHECK(report.released == 3360);
    CHECK(report.spent.size() == 2000);  // the buffer comes back to be freed
}

ULTRA_TEST(voxNeverAssertsPtt) {
    Playout playout({.method = KeyingMethod::Vox}, 2);
    CHECK(playout.submit(ones(700, 300)));
    const Run run = play(playout, 4);
    CHECK(firstNonZero(run.air) == 700);
    for (const bool ptt : run.ptt)
        CHECK(!ptt);
    KeyDownReport report;
    CHECK(playout.takeReport(report));
    CHECK(report.first_audio == 700);
    CHECK(report.last_audio == 999);
    CHECK(report.released == 1000);
}

ULTRA_TEST(keyDownsGoOneAtATimeInOrder) {
    Playout playout({.method = KeyingMethod::Vox}, 2);
    CHECK(playout.submit(ones(0, 600)));
    CHECK(playout.submit({.not_before = 0, .audio = std::vector<float>(100, 0.5F)}));
    CHECK(!playout.submit(ones(0, 1)));  // the queue holds two
    CHECK(playout.busy());
    const Run run = play(playout, 4);
    KeyDownReport first;
    KeyDownReport second;
    CHECK(playout.takeReport(first));
    CHECK(playout.takeReport(second));
    // The second starts at the period after the first finished.
    CHECK(first.first_audio == 0 && first.last_audio == 599);
    CHECK(second.first_audio == 960 && run.air[960] == 0.5F);
    CHECK(!playout.busy());
}

ULTRA_TEST(aLateKeyDownStartsAtTheNextPeriod) {
    // not_before already past: the audio starts as soon as PTT has led it.
    Playout playout({.method = KeyingMethod::Ptt, .ptt_lead = 240, .ptt_tail = 0}, 1);
    std::vector<float> played(kPeriod);
    playout.period(0, played);
    playout.period(480, played);
    CHECK(playout.submit(ones(100, 10)));
    const bool ptt = playout.period(960, played);
    CHECK(ptt);
    CHECK(played[239] == 0.0F && played[240] == 1.0F);
}

}  // namespace ultra::audio
