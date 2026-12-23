#include "rate/robust_rate.hpp"

#include <algorithm>
#include <cassert>
#include <optional>
#include <utility>

#include "base/rung.hpp"
#include "rate/frame_sends.hpp"

namespace ultra::rate {

RobustRate::RobustRate(Band band, RungCode first, const LadderRate& full_rate)
    : band_(band), current_(first), previous_(first), full_rate_(full_rate) {
    assert(robustCurves(band_, first));
}

// The next rung the call carries (its full rate above 0: 500 Hz has no DQPSK rung) below or above
// `rung`: a robust one, or up from the top robust one the first OFDM one, whose carrier curve reads
// it (rate.md, The crossing and the connect pick: the rung across the boundary is a neighbour).
std::optional<RungCode> RobustRate::neighbour(RungCode rung, Step step) const {
    const int by = step == Step::Up ? 1 : -1;
    for (int code = rung.value + by; code >= 1 && code <= kMaxRungCode; code += by) {
        const RungCode next{static_cast<std::uint8_t>(code)};
        const std::size_t index = ladderIndex(next);
        if (index == kLadderRungs || full_rate_[index] <= 0.0) continue;
        if (robustCurves(band_, next) ||
            (next == kOfdmRungCodes.front() && carrierCurve(band_, next)))
            return next;
        return std::nullopt;
    }
    return std::nullopt;
}

double RobustRate::goodput(RungCode rung) const {
    double odds = 0.0;
    std::size_t frames = 0;
    for (const std::vector<FrameReading>& burst : window_) {
        for (const FrameReading& frame : burst) {
            odds += decodeOdds(frame, rung);
            ++frames;
        }
    }
    const std::size_t index = ladderIndex(rung);
    assert(index < kLadderRungs);
    if (frames == 0 || index == kLadderRungs) return 0.0;
    return full_rate_[index] * odds / static_cast<double>(frames);
}

double RobustRate::joinedGoodput(RungCode rung) const {
    std::vector<FrameReading> frames;
    for (const std::vector<FrameReading>& burst : window_)
        frames.insert(frames.end(), burst.begin(), burst.end());
    const std::size_t index = ladderIndex(rung);
    assert(index < kLadderRungs);
    if (frames.empty() || index == kLadderRungs) return 0.0;
    double once = 0.0;
    double twice = 0.0;  // each frame's pair with a second copy like it included
    for (std::size_t a = 0; a < frames.size(); ++a) {
        once += decodeOdds(frames[a], rung);
        for (std::size_t b = a; b < frames.size(); ++b)
            twice += joinedOdds(frames[a], frames[b], rung);
    }
    const auto n = static_cast<double>(frames.size());
    return full_rate_[index] / frameSends(1.0 - once / n, 1.0 - twice / (n * (n + 1.0) / 2.0)).mean;
}

// A burst at a rung other than the one before: an up step that carried nothing doubles that
// rung's wait; a burst that carried frames at a rung clears it.
void RobustRate::noteStep(RungCode rung, bool carried) {
    if (carried) {
        hold_[rung.value] = 0;
        return;
    }
    if (rung.value > previous_.value) wait(rung);
}

void RobustRate::wait(RungCode rung) {
    int& hold = hold_[rung.value];
    hold = std::clamp(2 * hold, 1, kMaxHoldBursts);
    held_until_[rung.value] = bursts_ + hold;
}

bool RobustRate::mayStepUpTo(RungCode rung) const {
    return bursts_ >= held_until_[rung.value];
}

std::int64_t RobustRate::waitBefore(RungCode rung) const {
    return std::max<std::int64_t>(0, held_until_[rung.value] - bursts_ - 1);
}

void RobustRate::enter(RungCode rung) {
    assert(robustCurves(band_, rung));
    current_ = rung;
    previous_ = rung;
    window_.clear();
}

void RobustRate::crossingFailed() {
    // The OFDM side's bursts were never counted here: the wait starts at the return burst.
    const RungCode rung = kOfdmRungCodes.front();
    wait(rung);
    held_until_[rung.value] += 1;
}

void RobustRate::crossingHeld() {
    hold_[kOfdmRungCodes.front().value] = 0;
}

RungCode RobustRate::burst(RungCode rung, std::span<const FrameReading> frames) {
    assert(robustCurves(band_, rung));
    ++bursts_;
    const bool carried = std::ranges::any_of(
        frames, [&](const FrameReading& f) { return f.decoded && f.rung == rung; });
    if (rung.value != previous_.value || carried) noteStep(rung, carried);
    previous_ = rung;
    current_ = rung;
    if (frames.empty()) return current_;
    window_.emplace_back(frames.begin(), frames.end());
    if (window_.size() > kWindowBursts) window_.erase(window_.begin());

    // Down to the best rung below, however far: a fade that kills the rung above a usable one would
    // otherwise cost a dead burst per rung on the way down.
    RungCode best = current_;
    double best_goodput = goodput(current_);
    for (std::optional<RungCode> down = neighbour(current_, Step::Down); down;
         down = neighbour(*down, Step::Down)) {
        if (goodput(*down) > best_goodput) {
            best = *down;
            best_goodput = goodput(*down);
        }
    }
    const std::optional<RungCode> up = neighbour(current_, Step::Up);
    if (!up || !carried || !mayStepUpTo(*up)) return best;
    // Across to OFDM a frame's failed copies are weighed as that side weighs them, joined, on both
    // sides of the comparison (rate.md, The controller). A step down stands before it.
    if (robustCurves(band_, *up)) return goodput(*up) > best_goodput ? *up : best;
    return best == current_ && joinedGoodput(*up) > joinedGoodput(current_) ? *up : best;
}

}  // namespace ultra::rate
