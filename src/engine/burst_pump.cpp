#include "engine/burst_pump.hpp"

#include <algorithm>
#include <cassert>
#include <thread>
#include <utility>
#include <vector>

#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"

namespace ultra::engine {

BurstPump::BurstPump(tx::OfdmJobFeed feed, audio::KeyDownAudio* audio, PumpTiming timing,
                     const std::atomic<SampleTime>* card, const std::atomic<bool>* stopping)
    : feed_(std::move(feed)),
      stream_(feed_.peak(), feed_.geometry(), tx::ofdmBurstTaps(feed_.geometry())),
      audio_(audio),
      timing_(timing),
      card_(card),
      stopping_(stopping) {
    assert(audio_ != nullptr && audio_->published() == timing_.lead_in);
    assert(audio_->capacity() == timing_.lead_in + feed_.samples());
}

// Renders the next frame into the stream, timing it on the card's clock under Threads (the
// modem's clock is the sample count), at the model's cost Inline (which also advances the
// modelled card). A stalled frame (RenderStall) takes its cost on either clock.
void BurstPump::renderNext() {
    const bool stalled = timing_.stall && timing_.stall->frame == rendered_;
    ++rendered_;
    if (card_ == nullptr) {
        stream_.add(feed_.next());
        const SampleTime cost = stalled ? timing_.stall->cost : timing_.frame_cost;
        modelled_ += cost;
        slowest_ = std::max(slowest_, cost);
        return;
    }
    // The card's position moves a period at a time: the render took less than the span it saw
    // plus a period. A harness's stall holds the render until the card has moved its cost.
    const SampleTime began = card_->load(std::memory_order_acquire);
    stream_.add(feed_.next());
    while (stalled && card_->load(std::memory_order_acquire) - began < timing_.stall->cost &&
           (stopping_ == nullptr || !stopping_->load(std::memory_order_acquire)))
        std::this_thread::yield();
    const SampleTime took = card_->load(std::memory_order_acquire) - began + timing_.period;
    slowest_ = std::max(slowest_, took);
}

SampleTime BurstPump::position() const {
    if (card_ == nullptr) return modelled_;
    return card_->load(std::memory_order_acquire) + timing_.period;
}

void BurstPump::replan(audio::KeyDownAudio* audio, SampleTime audio_start) {
    assert(!committed_ && rendered_ == 0 &&
           audio->published() == audio->capacity() - feed_.samples());
    audio_ = audio;
    timing_.lead_in = audio->published();
    timing_.audio_start = audio_start;
    missed_.reset();
}

void BurstPump::end(bool stopped) {
    audio_->close();
    done_ = true;
    stopped_ = stopped;
}

// A callback that reached an unpublished sample has already ended the key-down. Leave the
// published prefix and the report's announced end alone. Charge the missed deadline as on Stop.
void BurstPump::retire(const audio::KeyDownReport& report, SampleTime now) {
    if (!audio_ || report.spent.get() != audio_) return;
    if (!done_) {
        slowest_ = std::max(slowest_, std::max(now, position()) - last_end_);
        stopped_ = true;
        done_ = true;
    }
    audio_ = nullptr;
}

std::optional<AheadTime> BurstPump::aheadTime(SampleTime now) const {
    if (!committed_ || !done_ || stopped_ || !audio_) return std::nullopt;
    const SampleTime start = timing_.audio_start + static_cast<SampleTime>(timing_.lead_in);
    const SampleTime until = start + static_cast<SampleTime>(feed_.samples()) - timing_.margin;
    const SampleTime from = std::max({start, now, position()});
    if (until <= from) return std::nullopt;
    return AheadTime{from, until, std::max(timing_.frame_bound, slowest_)};
}

// With the stream waiting for a frame. The card plays the released audio's end at runs_out: the
// next frame's render, and the margin, must be done before it, or the burst stops (before commit,
// a head not begun is reported missed instead). Else it renders while this step's time lasts
// (Inline: the modelled clock carries over, so the renders follow one another as in one call), and
// the head whatever the step.
BurstPump::Action BurstPump::nextAction() const {
    const SampleTime runs_out = timing_.audio_start + static_cast<SampleTime>(audio_->published());
    if (position() + timing_.frame_bound + timing_.margin > runs_out)
        return !committed_ && rendered_ == 0 ? Action::Missed : Action::Stop;
    return position() < step_end_ || rendered_ == 0 ? Action::Render : Action::Yield;
}

void BurstPump::pump(SampleTime now) {
    modelled_ = std::max(modelled_, now);
    step_end_ = now + timing_.period;
    if (rendered_ == 0) last_end_ = now;
    missed_.reset();
    while (!done_) {
        tx::BurstStream::Next next = stream_.next();
        if (next.step == tx::BurstStream::Step::Wait) {
            if (feed_.done()) {
                stream_.finish();
                continue;
            }
            switch (nextAction()) {
                case Action::Render:
                    renderNext();
                    last_end_ = position();
                    continue;
                case Action::Yield:  // the render goes on at the next step, from where it is
                    return;
                case Action::Missed:
                    missed_ = position();
                    return;
                case Action::Stop:
                    slowest_ = std::max(slowest_, position() - last_end_);
                    next = {.step = tx::BurstStream::Step::Stop, .samples = stream_.stop()};
                    break;
            }
        }
        const bool appended = audio_->append(next.samples);
        assert(appended);
        (void)appended;
        if (next.step == tx::BurstStream::Step::Release) continue;
        assert(next.step == tx::BurstStream::Step::Stop ||
               audio_->published() == audio_->capacity());
        end(next.step == tx::BurstStream::Step::Stop);
    }
}

SampleTime streamedFramesReady(SampleTime decision, std::span<const std::size_t> frame_ends,
                               std::size_t lookahead, SampleTime frame_bound, SampleTime margin) {
    assert(!frame_ends.empty());
    const std::size_t total = frame_ends.back();
    SampleTime ready = decision;
    std::size_t frames = 0;
    for (std::size_t core = 0; core * tx::kCertifiedCore < total; ++core) {
        const std::size_t needed = std::min(total, (core + 1) * tx::kCertifiedCore + lookahead);
        while (frame_ends[frames] < needed)
            ++frames;
        const auto released = decision + static_cast<SampleTime>(frames + 1) * frame_bound;
        const auto at = static_cast<SampleTime>(core * tx::kCertifiedCore);
        ready = std::max(ready, released + margin - at);
    }
    return ready;
}

bool rendersInTime(const phy::OfdmShape& member, std::size_t members, sync::ChirpLength anchor,
                   const RenderRoom& room) {
    const tx::OfdmBurstLayout layout = tx::ofdmBurstLayout(member, members, true, true, anchor);
    const std::size_t lookahead = tx::streamLookahead(tx::ofdmBurstTaps(member.geometry).size());
    return streamedFramesReady(0, tx::ofdmFrameEnds(layout, members, true), lookahead,
                               room.frame_bound, room.margin) <= room.allowance;
}

}  // namespace ultra::engine
