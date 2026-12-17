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
    const bool stalled = timing_.stall && timing_.stall->frame == rendered_++;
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

void BurstPump::end(bool stopped) {
    audio_->close();
    done_ = true;
    stopped_ = stopped;
}

void BurstPump::pump(SampleTime now) {
    modelled_ = std::max(modelled_, now);
    step_end_ = now + timing_.period;
    while (!done_) {
        tx::BurstStream::Next next = stream_.next();
        if (next.step == tx::BurstStream::Step::Wait) {
            if (feed_.done()) {
                stream_.finish();
                continue;
            }
            // The card plays the released audio's end here: the next frame's render, and the
            // margin, must be done before it.
            const SampleTime runs_out =
                timing_.audio_start + static_cast<SampleTime>(audio_->published());
            if (position() + timing_.frame_bound + timing_.margin > runs_out) {
                next = {.step = tx::BurstStream::Step::Stop, .samples = stream_.stop()};
            } else if (position() < step_end_) {
                renderNext();
                continue;
            } else {
                // This step's time is spent: the render goes on at the next, from where it is
                // (Inline: the modelled clock carries over), so the renders follow one another
                // as in one call and the first step hands the key-down to Playout.
                return;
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

}  // namespace ultra::engine
