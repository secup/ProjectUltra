// Streaming a burst (docs/design/engine.md, Streaming a burst): a data burst's key-down, an OFDM
// one rendered frame by frame by the BurstPump while it plays, the schedule its frames start at,
// and what the station measured of its own render.

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>

#include "audio/playout.hpp"
#include "engine/burst_pump.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "tx/burst_stream.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

namespace {

// The modelled stall of the station's streamed burst `burst`, if the harness set one there.
std::optional<FrameStall> stallOf(const RenderCosts& costs, std::size_t burst) {
    if (!costs.stall || costs.stall->burst != burst) return std::nullopt;
    return FrameStall{.frame = costs.stall->frame, .cost = costs.stall->cost};
}

}  // namespace

// A key-down for frames due at `not_before`, keyed in the period ending at `take_until`. The
// decision is that period's callback start, take_until - period (RxItem's `at` is an end
// coordinate). Inline models the render as it models decoding (engine.md, Turn timing): the frames
// wait for the decision plus render_bound, rounded up to the callback that copies them, and a VOX
// lead-in grows to fill the wait. Threaded, the render is real. A streamed burst's frames wait
// for `streamed` (streamedFramesReady), rounded up the same way, in both: they are published as
// they are rendered, so Playout must not start them sooner.
audio::KeyDown StationCore::Impl::keyDownAt(SampleTime not_before, SampleTime take_until,
                                            std::optional<SampleTime> streamed) const {
    audio::KeyDown key_down{};
    key_down.not_before = not_before;
    const SampleTime decision = take_until - period_size;
    // The first period Playout can key it in, the one the card plays next: Inline plays the step's
    // own period after the step (take_until is its end), Threads hands a job over up to two periods
    // before it keys (controlThreaded). A key-down keyed there reads no late key.
    const SampleTime periods_ahead = settings.threading == Threading::Threads ? 2 : 1;
    key_down.decided = take_until - periods_ahead * period_size;
    if (streamed || settings.threading == Threading::Inline) {
        const SampleTime render = streamed ? *streamed - decision : settings.render_bound;
        const SampleTime periods = (render + period_size - 1) / period_size;
        key_down.frames_ready = decision + periods * period_size;
    }
    if (settings.keying.method == audio::KeyingMethod::Vox)
        key_down.lead_in = audio::voxLeadFor(settings.keying, not_before,
                                             static_cast<std::size_t>(leadInOf(settings.keying)),
                                             key_down.frames_ready, decision);
    return key_down;
}

// A streamed burst's plan from `from`: its frames wait until every core can be ready a control step
// and a period before the card reaches it (streamedFramesReady), held within the answer envelope
// from the decision (streamedStart), its key-down made for the burst's announced length with its
// lead-in published.
StationCore::Impl::StreamPlan StationCore::Impl::streamPlan(const tx::TxJob& job,
                                                            const tx::OfdmJobFeed& feed,
                                                            SampleTime take_until, SampleTime from,
                                                            const RenderRoom& room) {
    const SampleTime decision = take_until - period_size;
    const SampleTime ready = streamedFramesReady(
        from, feed.frameEnds(), tx::streamLookahead(tx::ofdmBurstTaps(feed.geometry()).size()),
        room.frame_bound, room.margin);
    StreamPlan plan{};
    plan.late = ready > decision + room.allowance;
    plan.key_down = keyDownAt(job.not_before, take_until, streamedStart(decision, ready));
    plan.key_down.audio =
        std::make_unique<audio::KeyDownAudio>(plan.key_down.lead_in + feed.samples());
    const bool led =
        plan.key_down.audio->append(tx::voxLeadIn(plan.key_down.lead_in, settings.peak));
    assert(led);
    (void)led;
    plan.audio_start = audio::audioStart(settings.keying, job.not_before, plan.key_down.lead_in,
                                         plan.key_down.frames_ready, decision);
    return plan;
}

// A data burst's key-down. An OFDM burst streams (docs/design/engine.md, Streaming a burst): the
// pump renders its frames and hands it the cores tx::BurstStream releases, now and at every control
// step until it is all out or stopped, at a frame's render bound: the declared
// frame_render_bound, or the longest render the last burst measured if longer. Until Playout has
// the key-down nothing is on the air: a head that cannot be ready in time moves the burst's start
// to where it can be, from the position it was missed at, within the answer envelope; past it the
// burst stops at its lead-in (RenderLate).
audio::KeyDown StationCore::Impl::dataKeyDown(const tx::TxJob& job, SampleTime take_until) {
    if (job.shape != tx::TxShape::OfdmBurst) {
        audio::KeyDown key_down = keyDownAt(job.not_before, take_until);
        key_down.audio = std::make_unique<audio::KeyDownAudio>(
            tx::renderJob(job, key_down.lead_in, render_cache));
        return key_down;
    }
    tx::OfdmJobFeed feed(job, render_cache);
    // The ACK window opens at the key-down's capacity less its lead-in (KeyDownReport::
    // planned_end): it must be the burst the descriptor announced.
    assert(static_cast<SampleTime>(feed.samples()) ==
           dataBurstSamples(job.band, job.rung, job.frames.size(), job.anchored, job.chirp));
    const SampleTime decision = take_until - period_size;
    const RenderRoom room = renderRoom();
    StreamPlan plan = streamPlan(job, feed, take_until, decision, room);
    const PumpTiming timing{.audio_start = plan.audio_start,
                            .lead_in = plan.key_down.lead_in,
                            .frame_bound = room.frame_bound,
                            .frame_cost = settings.render_costs.frame,
                            .stall = stallOf(settings.render_costs, streamed_bursts++),
                            .margin = room.margin,
                            .period = period_size};
    const bool threads = settings.threading == Threading::Threads;
    BurstPump& pump = burst_pump.emplace(std::move(feed), plan.key_down.audio.get(), timing,
                                         threads ? &card_now : nullptr, &stopping);
    pump.pump(decision);
    while (const std::optional<SampleTime> missed = pump.missedStart()) {
        if (plan.late) break;
        plan = streamPlan(job, pump.feed(), take_until, *missed, room);
        pump.replan(plan.key_down.audio.get(), plan.audio_start);
        pump.pump(decision);
    }
    const bool missed = pump.missedStart().has_value();
    pump.commit();
    if (missed) pump.pump(decision);  // past the envelope: it stops at its lead-in
    return std::move(plan.key_down);
}

// A streamed burst's frames' start: `ready`, its schedule's, unless that passes the render the
// protocol's answer envelope allows from `decision` (renderAllowance). Then the latest legal
// start, the burst stopping where its render falls behind, and the fault reported.
SampleTime StationCore::Impl::streamedStart(SampleTime decision, SampleTime ready) {
    const SampleTime latest = decision + renderAllowance(settings, period_size);
    if (ready <= latest) return ready;
    underruns.fetch_add(1, std::memory_order_relaxed);
    StationEvent late{};
    late.kind = StationEventKind::RenderLate;
    late.at = decision;
    emit(late);
    return latest;
}

RenderRoom StationCore::Impl::renderRoom() const {
    return {.frame_bound = std::max(settings.frame_render_bound,
                                    measured_render.load(std::memory_order_relaxed)),
            .margin = 2 * period_size,
            .allowance = renderAllowance(settings, period_size)};
}

SampleTime StationCore::streamedFrameBound() const {
    return impl_->renderRoom().frame_bound;
}

std::uint64_t StationCore::underruns() const {
    return impl_->underruns.load(std::memory_order_relaxed);
}

}  // namespace ultra::engine
