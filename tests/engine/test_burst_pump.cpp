// The streamed burst's pump (engine.md, Streaming a burst): rendered a frame at a time, it puts
// the batch burst on the air bit for bit when nothing is late; a card that would outrun the next
// render ends the burst with its armed stop, so the card never finds a sample missing; and the
// frames' start is the latest that keeps every core ahead of the card.

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/burst_pump.hpp"
#include "engine/data_geometry.hpp"
#include "engine/ofdm_job.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "sync/chirp.hpp"
#include "tx/burst_stream.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/ofdm_render_cache.hpp"
#include "tx/stop_tail.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

namespace {

constexpr double kPeak = 0.5;
constexpr SampleTime kSecond = 48'000;
constexpr SampleTime kPeriod = 480;
constexpr SampleTime kFrameBound = 12'000;
constexpr SampleTime kMargin = 2 * kPeriod;

struct Pumped {
    std::vector<float> audio;
    bool stopped;
};

PumpTiming timingOf(SampleTime audio_start, SampleTime frame_cost,
                    std::optional<FrameStall> stall = std::nullopt) {
    return {.audio_start = audio_start,
            .lead_in = 0,
            .frame_bound = kFrameBound,
            .frame_cost = frame_cost,
            .stall = stall,
            .margin = kMargin,
            .period = kPeriod};
}

// Pumps `job` Inline (the render modelled) into a key-down whose frames start at `audio_start` (no
// lead-in), a control step a period from `now` until it is done, a frame declared to render in
// kFrameBound and costing `frame_cost`. The key-down is Playout's (committed): a missed deadline
// stops it.
Pumped pumped(const tx::TxJob& job, SampleTime audio_start, SampleTime now,
              SampleTime frame_cost = kFrameBound) {
    tx::OfdmRenderCache cache(kPeak);
    tx::OfdmJobFeed feed(job, cache);
    audio::KeyDownAudio audio(feed.samples());
    BurstPump pump(std::move(feed), &audio, timingOf(audio_start, frame_cost), nullptr);
    pump.commit();
    for (SampleTime step = now; !pump.done() && step < now + 600 * kSecond; step += kPeriod)
        pump.pump(step);
    CHECK(pump.done());
    const std::span<const float> out = audio.prefix();
    return {.audio = {out.begin(), out.end()}, .stopped = pump.stopped()};
}

std::vector<float> batch(const tx::TxJob& job) {
    tx::OfdmRenderCache cache(kPeak);
    return tx::renderJob(job, 0, cache);
}

}  // namespace

// Nothing late: the pumped burst is the batch burst, sample for sample, at two rungs.
ULTRA_TEST(aPumpedBurstIsTheBatchBurst) {
    for (const RungCode rung : {RungCode{4}, RungCode{9}}) {
        const tx::TxJob job = ofdmJob(rung, 6, 17);
        const Pumped p = pumped(job, 10 * kSecond, 0);
        CHECK(!p.stopped);
        CHECK(p.audio == batch(job));
    }
}

// Every head a burst can carry streams as the batch renders it and at the length the engine
// sizes it at (dataBurstSamples, the station's assertion): the Full anchor, the Short one, none.
// A cache warmed by the Full burst renders the Short one as a fresh cache does.
ULTRA_TEST(aPumpedBurstIsTheBatchBurstBehindEveryHead) {
    struct Head {
        bool anchored;
        sync::ChirpLength chirp;
    };
    constexpr std::array<Head, 3> kHeads{{{true, sync::ChirpLength::Full},
                                          {true, sync::ChirpLength::Short},
                                          {false, sync::ChirpLength::Full}}};
    const RungCode rung{9};
    tx::OfdmRenderCache warm(kPeak);
    for (const Head& head : kHeads) {
        tx::TxJob job = ofdmJob(rung, 5, 19);
        job.anchored = head.anchored;
        job.chirp = head.chirp;
        const Pumped p = pumped(job, 10 * kSecond, 0);
        const std::vector<float> fresh = batch(job);
        CHECK(!p.stopped && p.audio == fresh);
        CHECK(static_cast<SampleTime>(fresh.size()) ==
              dataBurstSamples(Band::Wide, rung, 5, head.anchored, head.chirp));
        CHECK(tx::renderJob(job, 0, warm) == fresh);
    }
}

// A machine rendering slower than it declares, its frames started where the declaration allows:
// the card catches up mid-burst, so the pump stops with the armed stop at the last released core
// (stopTail of the batch burst there): the key-down ends early but whole, never on a missing
// sample.
ULTRA_TEST(aLateRenderEndsTheBurstWithItsStopAndNoGap) {
    const tx::TxJob job = ofdmJob(RungCode{4}, 6, 18);
    const std::vector<float> whole = batch(job);
    tx::OfdmRenderCache cache(kPeak);
    const tx::OfdmJobFeed feed(job, cache);
    const SampleTime decision = 0;
    const SampleTime start = streamedFramesReady(
        decision, feed.frameEnds(), tx::streamLookahead(tx::ofdmBurstTaps(phy::kWideOfdm).size()),
        kFrameBound, kMargin);
    const Pumped p = pumped(job, start, decision, 8 * kFrameBound);
    CHECK(p.stopped);
    const std::size_t released = (p.audio.size() / tx::kCertifiedCore) * tx::kCertifiedCore;
    CHECK(released > 0 && p.audio.size() < whole.size());
    const auto head = [](const std::vector<float>& v, std::size_t n) {
        return std::vector<float>(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(n));
    };
    CHECK(head(p.audio, released) == head(whole, released));
    const std::vector<float> stop =
        tx::stopTail(whole, released, tx::ofdmBurstTaps(phy::kWideOfdm));
    CHECK(std::vector<float>(p.audio.begin() + static_cast<std::ptrdiff_t>(released),
                             p.audio.end()) == stop);
}

// streamedFramesReady's start keeps every core ahead of the card, Inline: from it the burst goes
// out whole. A start one sample short of the first render and its margin sends nothing: the pump
// stops before its first frame.
ULTRA_TEST(theStreamedStartKeepsEveryCoreAheadOfTheCard) {
    const tx::TxJob job = ofdmJob(RungCode{4}, 6, 19);
    tx::OfdmRenderCache cache(kPeak);
    const tx::OfdmJobFeed feed(job, cache);
    const SampleTime decision = 1000;
    const SampleTime ready = streamedFramesReady(
        decision, feed.frameEnds(), tx::streamLookahead(tx::ofdmBurstTaps(phy::kWideOfdm).size()),
        kFrameBound, kMargin);
    CHECK(ready >= decision + kFrameBound + kMargin);
    const Pumped on_time = pumped(job, ready, decision);
    CHECK(!on_time.stopped);
    CHECK(on_time.audio == batch(job));
    const Pumped early = pumped(job, decision + kFrameBound + kMargin - 1, decision);
    CHECK(early.stopped && early.audio.empty());
}

// A step renders only its own period's worth: the first returns with the burst's first cores out
// (the station then hands the key-down to Playout), and the later steps carry the render on from
// the modelled clock, so the burst is the batch burst.
ULTRA_TEST(theFirstStepHandsTheKeyDownOverWithItsFirstCores) {
    const tx::TxJob job = ofdmJob(RungCode{4}, 6, 20);
    tx::OfdmRenderCache cache(kPeak);
    tx::OfdmJobFeed feed(job, cache);
    audio::KeyDownAudio audio(feed.samples());
    BurstPump pump(std::move(feed), &audio, timingOf(10 * kSecond, kFrameBound), nullptr);
    pump.commit();
    pump.pump(0);
    CHECK(!pump.done() && audio.published() > 0 && audio.published() < audio.capacity());
    for (SampleTime step = kPeriod; !pump.done(); step += kPeriod)
        pump.pump(step);
    CHECK(!pump.stopped() &&
          std::vector<float>(audio.prefix().begin(), audio.prefix().end()) == batch(job));
}

// Before the key-down is Playout's, a head that misses its deadline is reported, not stopped:
// nothing is published or rendered, and the burst replanned from where it was missed goes out
// whole. Committed, the same miss stops it at its lead-in.
ULTRA_TEST(aMissedHeadBeforeTheHandOverIsReplannedNotStopped) {
    const tx::TxJob job = ofdmJob(RungCode{4}, 6, 21);
    tx::OfdmRenderCache cache(kPeak);
    tx::OfdmJobFeed feed(job, cache);
    const SampleTime decision = 1000;
    const std::size_t lookahead = tx::streamLookahead(tx::ofdmBurstTaps(phy::kWideOfdm).size());
    audio::KeyDownAudio first(feed.samples());
    BurstPump pump(std::move(feed), &first,
                   timingOf(decision + kFrameBound + kMargin - 1, kFrameBound), nullptr);
    pump.pump(decision);
    const std::optional<SampleTime> missed = pump.missedStart();
    CHECK(missed == std::optional<SampleTime>{decision});
    CHECK(!pump.done() && first.published() == 0);
    if (!missed) return;
    const SampleTime start =
        streamedFramesReady(*missed, pump.feed().frameEnds(), lookahead, kFrameBound, kMargin);
    audio::KeyDownAudio second(pump.feed().samples());
    pump.replan(&second, start);
    pump.commit();
    for (SampleTime step = decision; !pump.done(); step += kPeriod)
        pump.pump(step);
    CHECK(!pump.missedStart() && !pump.stopped());
    CHECK(std::vector<float>(second.prefix().begin(), second.prefix().end()) == batch(job));
}

// Withhold the next control step. Playout ends the key-down at the first missing sample and
// returns the original buffer. An earlier key-down's report must leave this pump alone.
ULTRA_TEST(anUnderrunRetiresThePumpBeforeItsNextControlStep) {
    const auto job = ofdmJob(RungCode{4}, 3, 22);
    tx::OfdmRenderCache cache(kPeak);
    tx::OfdmJobFeed feed(job, cache);
    const auto full = static_cast<SampleTime>(feed.samples());
    audio::KeyDown down{};
    down.frames_ready = kFrameBound + kMargin;
    down.audio = std::make_unique<audio::KeyDownAudio>(feed.samples());
    BurstPump pump(std::move(feed), down.audio.get(), timingOf(down.frames_ready, kFrameBound),
                   nullptr);
    pump.pump(0);
    pump.commit();
    const auto released = down.audio->published();
    CHECK(released > 0 && released < down.audio->capacity());
    CHECK(!pump.done() && !pump.aheadTime(0));
    audio::KeyDownReport report{};
    report.spent = std::make_unique<audio::KeyDownAudio>(1);
    pump.retire(report, kPeriod);
    CHECK(!pump.done());
    audio::Playout playout({}, 1);
    CHECK(playout.submit(std::move(down)));
    std::vector<float> period(kPeriod);
    SampleTime at = 0;
    while (at < full + kSecond && !playout.takeReport(report)) {
        (void)playout.period(at, period);
        at += kPeriod;
    }
    CHECK(report.first_missing == released);
    CHECK(report.frame_end - report.frame_start == static_cast<SampleTime>(released));
    CHECK(report.planned_end - report.frame_start == full);
    pump.retire(report, at);
    CHECK(pump.done() && pump.stopped() && !pump.aheadTime(at));
    CHECK(pump.slowestRender() == std::max(kFrameBound, at - kFrameBound));
    CHECK(report.spent && report.spent->published() == released);
    report.spent.reset();  // takeReports returns before the next control step pumps
    const auto rendered = cache.renders();
    pump.pump(at);
    CHECK(cache.renders() == rendered);
}

ULTRA_TEST(onlyAWholeBurstOffersItsRemainingCardTime) {
    const auto job = ofdmJob(RungCode{5}, 2, 23);
    tx::OfdmRenderCache cache(kPeak);
    tx::OfdmJobFeed feed(job, cache);
    constexpr SampleTime kStart = 5 * kSecond;
    constexpr std::size_t kLead = 2400;
    audio::KeyDownAudio audio(feed.samples() + kLead);
    const auto until = kStart + static_cast<SampleTime>(audio.capacity()) - kMargin;
    CHECK(audio.append(std::vector<float>(kLead)));
    auto timing = timingOf(kStart, kFrameBound + kPeriod);
    timing.lead_in = kLead;
    BurstPump pump(std::move(feed), &audio, timing, nullptr);
    pump.commit();
    for (SampleTime now = 0; !pump.done() && now < kStart; now += kPeriod) {
        CHECK(!pump.aheadTime(now));
        pump.pump(now);
    }
    const auto room = pump.aheadTime(0);
    CHECK(room && room->from == kStart + static_cast<SampleTime>(kLead) && room->until == until);
    CHECK(room && room->frame_bound == timing.frame_cost);
    const auto later = pump.aheadTime(until - 1);
    CHECK(later && later->from == until - 1 && !pump.aheadTime(until));
}

}  // namespace ultra::engine
