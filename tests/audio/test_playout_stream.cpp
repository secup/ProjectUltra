// Playout's appended key-down and its render wait (docs/design/audio.md, Appending a key-down):
// audio published while it plays, a prefix missing when due, the frames' readiness under PTT and
// VOX, and a report queue with no room.

#include <algorithm>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <utility>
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

namespace {

// 1, 2, 3, ...: a sample's value tells its index.
std::vector<float> counting(std::size_t samples) {
    std::vector<float> audio(samples);
    for (std::size_t n = 0; n < samples; ++n)
        audio[n] = static_cast<float>(n + 1);
    return audio;
}

}  // namespace

ULTRA_TEST(pttRaisesTheLineAtItsEdgeAndTheFramesWaitForTheirRender) {
    // Due at 1000 with 720 of lead, PTT rises at 0 as before; the frames are ready only at 1920
    // (a callback start), and zeros fill the wait. The tail and release follow the frames.
    Playout playout(kCat, 2);
    KeyDown key_down = ones(1000, 2000);
    key_down.frames_ready = 1920;
    CHECK(playout.submit(std::move(key_down)));
    const Run run = play(playout, 14);
    CHECK(run.ptt[0]);
    CHECK(firstNonZero(run.air) == 1920);
    CHECK(run.air[3919] == 1.0F && run.air[3920] == 0.0F);
    CHECK(run.ptt[4319] && !run.ptt[4320]);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(report.frame_start == 1920 && report.frame_end == 3920);
    CHECK(report.released == 4560 && report.hears_again == 5520);
    CHECK(playout.deaf(240) && playout.deaf(5519) && !playout.deaf(5520));
}

ULTRA_TEST(aRenderReadyBeforeTheKeyUpHoldsNothingBack) {
    // Ready before the key lead allows the frames (720), or exactly at not_before: the frames
    // start at 1000 as they would have.
    for (const SampleTime ready : {SampleTime{0}, SampleTime{720}, SampleTime{1000}}) {
        Playout playout(kCat, 2);
        KeyDown key_down = ones(1000, 2000);
        key_down.frames_ready = ready;
        CHECK(playout.submit(std::move(key_down)));
        const Run run = play(playout, 12);
        CHECK(firstNonZero(run.air) == 1000);
    }
    // One sample later, they start one sample later.
    Playout playout(kCat, 2);
    KeyDown key_down = ones(1000, 2000);
    key_down.frames_ready = 1001;
    CHECK(playout.submit(std::move(key_down)));
    CHECK(firstNonZero(play(playout, 12).air) == 1001);
}

ULTRA_TEST(aVoxLeadInGrowsToFillTheRenderWait) {
    const KeyingTiming vox{.method = KeyingMethod::Vox,
                           .output_latency = 0,
                           .input_latency = 0,
                           .command_latency = 0,
                           .tx_delay = 0,
                           .ptt_tail = 0,
                           .vox_attack = 300,
                           .vox_hang = 2400,
                           .rx_recovery = 960};
    // Without a render wait the lead-in keeps its length.
    CHECK(voxLeadFor(vox, 1200, 500, 0, 480) == 500);
    CHECK(voxLeadFor(vox, 1200, 500, 1200, 480) == 500);
    // Frames due at 1200 but ready at 2400: keyed at 700 as before, the tone lasts to 2400.
    const std::size_t lead = voxLeadFor(vox, 1200, 500, 2400, 480);
    CHECK(lead == 1700);
    std::vector<float> audio(lead, 0.25F);
    audio.resize(lead + 800, 1.0F);
    Playout playout(vox, 2);
    CHECK(playout.submit({.not_before = 1200,
                          .frames_ready = 2400,
                          .lead_in = lead,
                          .audio = std::make_unique<KeyDownAudio>(std::move(audio))}));
    const Run run = play(playout, 16);
    CHECK(firstNonZero(run.air) == 700);
    CHECK(std::all_of(run.air.begin() + 700, run.air.begin() + 2400,
                      [](float x) { return x == 0.25F; }));
    CHECK(run.air[2400] == 1.0F && run.air[3199] == 1.0F && run.air[3200] == 0.0F);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(report.frame_start == 2400 && report.frame_end == 3200);
    // The VOX keys 300 after the tone starts: the rest of the tone, the render wait's included,
    // is radiated, and the live span agrees with the report.
    CHECK(report.on_air_start == 1000 && report.on_air_end == 3200);
    CHECK(playout.onAir().start == 1000 && playout.onAir().end == 3200);
    CHECK(report.released == 5600 && report.hears_again == 6560);
    CHECK(playout.deaf(700) && playout.deaf(6559) && !playout.deaf(6560));
}

ULTRA_TEST(audioAppendedAheadOfEachCallbackPlaysAsIfWhole) {
    // The producer publishes, before each callback, just what that callback plays: the air is
    // the whole key-down's, sample for sample, including a join inside a period.
    const std::vector<float> whole = counting(2000);
    auto audio = std::make_unique<KeyDownAudio>(whole.size());
    KeyDownAudio* writer = audio.get();
    Playout playout(kCat, 2);
    CHECK(playout.submit({.not_before = 1000, .lead_in = 0, .audio = std::move(audio)}));
    std::size_t appended = 0;
    const Run run = play(playout, 12, [&](SampleTime now) {
        const SampleTime through = now + static_cast<SampleTime>(kPeriod) - 1000;
        const auto due = static_cast<std::size_t>(
            std::clamp<SampleTime>(through, 0, static_cast<SampleTime>(whole.size())));
        // In two appends, the second ending inside the period's audio.
        for (const std::size_t to : {appended + (due - appended) / 2, due}) {
            CHECK(writer->append(std::span<const float>(whole).subspan(appended, to - appended)));
            appended = to;
        }
    });
    CHECK(std::equal(whole.begin(), whole.end(), run.air.begin() + 1000));
    CHECK(run.air[3000] == 0.0F);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(!report.first_missing && report.frame_end == 3000);
    CHECK(!writer->append(std::vector<float>(1, 1.0F)));  // the buffer is full: nothing passes it
}

ULTRA_TEST(aPrefixPublishedOneCallbackLateEndsTheKeyDownWithAFault) {
    // 500 samples published at the start; the rest comes a callback after it was due. The
    // key-down ends at its first missing sample and never resumes; PTT falls with the usual tail
    // after the audio actually sent, and the receiver recovers as usual.
    const std::vector<float> whole = counting(2000);
    auto audio = std::make_unique<KeyDownAudio>(whole.size());
    KeyDownAudio* writer = audio.get();
    CHECK(writer->append(std::span<const float>(whole).first(500)));
    Playout playout(kCat, 2);
    CHECK(playout.submit({.not_before = 1000, .lead_in = 0, .audio = std::move(audio)}));
    const Run run = play(playout, 24, [&](SampleTime now) {
        if (now == 1920) CHECK(writer->append(std::span<const float>(whole).subspan(500)));
        if (now == 4800) CHECK(playout.submit(ones(7000, 100)));  // the next key-down
    });
    CHECK(run.air[1499] == 500.0F && run.air[1500] == 0.0F);
    CHECK(firstNonZero(std::vector<float>(run.air.begin() + 1500, run.air.end())) == 7000 - 1500);
    // The tail would end at 1600 less the command's 240: PTT falls at the period end 1920 and
    // stays low the period after.
    CHECK(run.ptt[1919] && !run.ptt[1920] && !run.ptt[2399]);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(report.first_missing == std::optional<std::size_t>{500});
    CHECK(report.frame_end == 1500);
    CHECK(report.released == 2160 && report.hears_again == 3120);
    CHECK(playout.deaf(3119) && !playout.deaf(3120));
    // The next key-down plays whole.
    KeyDownReport next{};
    CHECK(playout.takeReport(next));
    CHECK(!next.first_missing && next.frame_start == 7000 && next.frame_end == 7100);
}

ULTRA_TEST(aClosedKeyDownEndsCleanlyAtWhatWasPublished) {
    // A streamed burst stopped early: 500 samples published, then closed. The key-down ends
    // there as a whole one does (no missing sample), PTT falls with the usual tail after it, and
    // the report keeps the announced end: the 2000 samples it was made for.
    const std::vector<float> whole = counting(2000);
    auto audio = std::make_unique<KeyDownAudio>(whole.size());
    KeyDownAudio* writer = audio.get();
    CHECK(writer->append(std::span<const float>(whole).first(500)));
    writer->close();
    CHECK(writer->size() == 500 && writer->capacity() == 2000);
    CHECK(!writer->append(std::span<const float>(whole).subspan(500, 1)));
    Playout playout(kCat, 2);
    CHECK(playout.submit({.not_before = 1000, .lead_in = 0, .audio = std::move(audio)}));
    const Run run = play(playout, 12, [](SampleTime) {});
    CHECK(run.air[1499] == 500.0F && run.air[1500] == 0.0F);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(!report.first_missing);
    CHECK(report.frame_start == 1000 && report.frame_end == 1500);
    CHECK(report.planned_end == 3000);
    CHECK(report.released == 2160);
}

ULTRA_TEST(aKeyDownClosedEmptyEndsCleanlyWithAnEmptySpan) {
    // A streamed burst stopped before its first core: closed with nothing published. Nothing
    // reaches the air, but no sample is missing either; the report keeps the announced end.
    auto audio = std::make_unique<KeyDownAudio>(std::size_t{2000});
    audio->close();
    Playout playout(kCat, 2);
    CHECK(playout.submit({.not_before = 1000, .lead_in = 0, .audio = std::move(audio)}));
    const Run run = play(playout, 8);
    CHECK(firstNonZero(run.air) == run.air.size());
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(!report.first_missing);
    CHECK(report.frame_start == 1000 && report.frame_end == 1000);
    CHECK(report.planned_end == 3000);
}

ULTRA_TEST(aVoxKeyDownClosedAfterItsLeadInSendsTheToneAndNoFrame) {
    // A streamed burst under VOX stopped before its first core: its whole 500-sample lead-in
    // published, then closed. The tone keys the radio and ends cleanly where the frames would
    // start: an empty frame span, no sample missing, the radio hanging from the tone's end.
    const KeyingTiming vox{.method = KeyingMethod::Vox,
                           .output_latency = 0,
                           .input_latency = 0,
                           .command_latency = 0,
                           .tx_delay = 0,
                           .ptt_tail = 0,
                           .vox_attack = 300,
                           .vox_hang = 2400,
                           .rx_recovery = 960};
    auto audio = std::make_unique<KeyDownAudio>(std::size_t{1300});
    KeyDownAudio* writer = audio.get();
    CHECK(writer->append(std::vector<float>(500, 0.25F)));
    writer->close();
    CHECK(writer->size() == 500);
    Playout playout(vox, 2);
    CHECK(playout.submit({.not_before = 1200, .lead_in = 500, .audio = std::move(audio)}));
    const Run run = play(playout, 12);
    CHECK(firstNonZero(run.air) == 700 && run.air[1199] == 0.25F && run.air[1200] == 0.0F);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(!report.first_missing);
    CHECK(report.frame_start == 1200 && report.frame_end == 1200);
    CHECK(report.on_air_start == 1000 && report.on_air_end == 1200);  // the tone past the attack
    CHECK(report.planned_end == 1200 + 800);
    CHECK(report.released == 1200 + 2400 && report.hears_again == 1200 + 2400 + 960);
}

ULTRA_TEST(aFirstPrefixMissingWhenDueSendsNothing) {
    // Nothing published when the frames are due: no sample reaches the air, and the release
    // follows from the key-down's start.
    Playout playout(kCat, 2);
    CHECK(playout.submit({.not_before = 1000,
                          .lead_in = 0,
                          .audio = std::make_unique<KeyDownAudio>(std::size_t{2000})}));
    const Run run = play(playout, 8);
    CHECK(firstNonZero(run.air) == run.air.size());
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(report.first_missing == std::optional<std::size_t>{0});
    CHECK(report.frame_end == 1000);
    CHECK(report.released == 1440 + kCat.command_latency);
    CHECK(run.ptt[1439] && !run.ptt[1440]);
}

ULTRA_TEST(aFullReportQueueKeepsTheBufferAndTheNextKeyDown) {
    // Room for one report: the second key-down's waits, holding its buffer, and the third does
    // not key until it has gone.
    Playout playout(kCat, 1);
    KeyDownReport report{};
    (void)play(playout, 36, [&](SampleTime now) {
        const SampleTime p = now / static_cast<SampleTime>(kPeriod);
        if (p == 0) CHECK(playout.submit(ones(0, 100)));
        if (p == 8) CHECK(playout.submit(ones(0, 200)));
        if (p == 16) CHECK(playout.submit(ones(0, 300)));
        if (p == 24) {
            CHECK(playout.busy());  // the third is still waiting
            CHECK(playout.takeReport(report) && report.spent && report.spent->size() == 100);
            CHECK(!playout.takeReport(report));
        }
        if (p == 26)
            CHECK(playout.takeReport(report) && report.spent && report.spent->size() == 200);
    });
    CHECK(playout.takeReport(report) && report.spent && report.spent->size() == 300);
}

ULTRA_TEST(aPrefixMissingAtAPeriodStartReleasesAsAWholeJobWould) {
    // From Codex's review: 480 of 960 samples published, the audio from 960 (a period start).
    // The first missing sample falls at the next period start, 1440: PTT falls there, as it does
    // for a whole 480-sample key-down, never a period later, and the deaf-after stays within the
    // announced bound.
    for (const bool whole : {true, false}) {
        // The whole job is the 480 samples; the faulting one is 960 long with 480 published.
        auto audio = std::make_unique<KeyDownAudio>(std::size_t{whole ? 480U : 960U});
        CHECK(audio->append(std::vector<float>(480, 1.0F)));
        Playout playout(kCat, 2);
        CHECK(playout.submit({.not_before = 960, .lead_in = 0, .audio = std::move(audio)}));
        const Run run = play(playout, 20, [&](SampleTime now) {
            if (now == 4800) CHECK(playout.submit(ones(7000, 100)));  // the next key-down
        });
        CHECK(run.ptt[1439] && !run.ptt[1440] && !run.ptt[1919]);
        KeyDownReport report{};
        CHECK(playout.takeReport(report));
        CHECK(report.first_missing ==
              (whole ? std::optional<std::size_t>{} : std::optional<std::size_t>{480}));
        CHECK(report.frame_end == 1440);
        CHECK(report.released == 1440 + kCat.command_latency);
        CHECK(report.hears_again - report.frame_end <= deafAfterBound(kCat, kPeriod));
        CHECK(playout.deaf(report.hears_again - 1) && !playout.deaf(report.hears_again));
        KeyDownReport next{};
        CHECK(playout.takeReport(next) && !next.first_missing && next.frame_start == 7000);
    }
}

ULTRA_TEST(aFaultInsideTheVoxLeadInSendsNoFrame) {
    // 100 of a 500-sample lead-in published: no frame sample went out, so the frames' span is
    // empty, and the radio hangs from the last tone sample it was given.
    const KeyingTiming vox{.method = KeyingMethod::Vox,
                           .output_latency = 0,
                           .input_latency = 0,
                           .command_latency = 0,
                           .tx_delay = 0,
                           .ptt_tail = 0,
                           .vox_attack = 300,
                           .vox_hang = 2400,
                           .rx_recovery = 960};
    auto audio = std::make_unique<KeyDownAudio>(std::size_t{1300});
    KeyDownAudio* writer = audio.get();
    CHECK(writer->append(std::vector<float>(100, 0.25F)));
    Playout playout(vox, 2);
    CHECK(playout.submit({.not_before = 1200, .lead_in = 500, .audio = std::move(audio)}));
    const Run run = play(playout, 12);
    CHECK(firstNonZero(run.air) == 700 && run.air[799] == 0.25F && run.air[800] == 0.0F);
    KeyDownReport report{};
    CHECK(playout.takeReport(report));
    CHECK(report.first_missing == std::optional<std::size_t>{100});
    CHECK(report.frame_start == 1200 && report.frame_end == 1200);
    // The tone ended at 800, before the VOX's attack ran out at 1000: nothing radiated.
    CHECK(report.on_air_start == 1000 && report.on_air_end == 1000);
    CHECK(report.released == 800 + 2400 && report.hears_again == 800 + 2400 + 960);
}

}  // namespace ultra::audio
