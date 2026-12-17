#include "tx/burst_stream.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include "tx/envelope_detail.hpp"
#include "tx/stop_tail.hpp"

namespace ultra::tx {

namespace {

std::size_t saturatingLess(std::size_t a, std::size_t b) {
    return a > b ? a - b : 0;
}

// stopTail reads x through 3 D + 2 K past its boundary (D the taps' half, K their length).
std::size_t stopNeed(std::size_t taps) {
    return 3 * ((taps - 1) / 2) + 2 * taps;
}

}  // namespace

std::size_t streamLookahead(std::size_t taps) {
    const std::size_t half = (taps - 1) / 2;
    const std::size_t reach = taps - 1;  // the analytic taps' half (detail::analyticTaps: 2K - 1)
    // A join is at most the filter's support long; its stretch adds two reaches either side.
    const std::size_t stretch = (taps - 1) + 4 * reach;
    return std::max(kCertifiedGuard, stopNeed(taps)) + half + stretch +
           std::max(detail::kJoinReadGuard, 2 * reach);
}

BurstStream::BurstStream(double peak, const phy::OfdmGeometry& geometry,
                         std::span<const float> taps)
    : peak_(peak),
      level_(limitLevel(geometry, peak)),
      taps_(taps.begin(), taps.end()),
      htaps_(detail::analyticTaps(taps)),
      reach_((htaps_.size() - 1) / 2),
      stop_need_(stopNeed(taps.size())),
      bound_(peak) {
    assert(!taps.empty() && taps.size() % 2 == 1);
    assert(reach_ == taps.size() - 1);  // streamLookahead's reach
    // A stop is at most one core long, so its certified read covers it (armStop).
    assert(stop_need_ <= kCertifiedCore);
}

void BurstStream::add(const OfdmFrameOnAir& frame) {
    assert(!finished_);
    if (!started_) {
        at_ = frame.frame_start;
        started_ = true;
    }
    assert(frame.frame_start <= at_);
    const std::size_t first = at_ - frame.frame_start;
    // Where this frame's precursor lies on the previous one's tail (assembleMembers' joins).
    if (original_.size() > first)
        joins_.push_back({.start = first, .length = original_.size() - first});
    if (original_.size() < first + frame.samples.size()) {
        original_.resize(first + frame.samples.size(), 0.0F);
        audio_.resize(original_.size(), 0.0F);
    }
    for (std::size_t n = 0; n < frame.samples.size(); ++n) {
        original_[first + n] += frame.samples[n];
        audio_[first + n] += frame.samples[n];
    }
    references_.push_back({.start = at_, .length = frame.lts_samples});
    at_ += frame.frame_samples;
}

void BurstStream::finish() {
    finished_ = true;
}

// The frames' sum is final before the next frame's precursor, which starts the filter's half
// before the next frame (every frame after the first has no chirp).
std::size_t BurstStream::sumFinalThrough() const {
    if (finished_) return original_.size();
    return saturatingLess(at_, (taps_.size() - 1) / 2);
}

// The audio is final before the first stretch not yet limited, and before any stretch a join still
// to come could open (its join starts no earlier than the sum's final point).
std::size_t BurstStream::audioFinalThrough(std::size_t stretches) const {
    std::size_t final_through = sumFinalThrough();
    if (!finished_) final_through = saturatingLess(final_through, 2 * reach_);
    if (limited_ < stretches) {
        const std::vector<detail::Stretch> s =
            detail::joinStretches(original_.size(), joins_, reach_);
        final_through = std::min(final_through, s[limited_].start);
    }
    return final_through;
}

// Limits every stretch whose read is whole and that no later join can merge with: the same
// stretches, in the same order, on the same original, as limitJoins. Returns how many there are.
std::size_t BurstStream::limitReadyJoins() {
    const std::vector<detail::Stretch> stretches =
        detail::joinStretches(original_.size(), joins_, reach_);
    const std::size_t final_sum = sumFinalThrough();
    while (limited_ < stretches.size()) {
        const detail::Stretch& s = stretches[limited_];
        const bool closed = limited_ + 1 < stretches.size() || finished_ ||
                            s.end <= saturatingLess(final_sum, 2 * reach_);
        const bool whole = finished_ || s.end + detail::kJoinReadGuard <= final_sum;
        if (!closed || !whole) break;
        const std::vector<bool> reference = detail::referenceMask(original_.size(), references_);
        (void)detail::limitStretch(
            {.original = original_, .reference = reference, .htaps = htaps_, .level = level_}, s,
            audio_);
        ++limited_;
    }
    return stretches.size();
}

// The stop at the end of the core [start, start + length): read in double on the stopped burst (the
// released audio, the stop, then silence) are the core, the stop and, when the core is shorter than
// a guard, the core before it, whose right guard the stop then replaces; and B with the stop
// appended, within what every read allows. Ready in pending_stop_.
bool BurstStream::armStop(std::size_t start, std::size_t length, const ReleaseBound& bound) {
    const std::size_t boundary = start + length;
    pending_stop_ = stopTail(audio_, boundary, taps_);
    const bool reaches_previous = length < kCertifiedGuard && start >= kCertifiedCore;
    const std::size_t first = reaches_previous ? start - kCertifiedCore : start;
    const std::size_t from = saturatingLess(first, kCertifiedGuard);
    std::vector<float> stopped(audio_.begin() + static_cast<std::ptrdiff_t>(from),
                               audio_.begin() + static_cast<std::ptrdiff_t>(boundary));
    stopped.insert(stopped.end(), pending_stop_.begin(), pending_stop_.end());
    std::vector<std::pair<std::size_t, std::size_t>> reads{{start, length},
                                                           {boundary, pending_stop_.size()}};
    if (reaches_previous) reads.emplace_back(first, kCertifiedCore);
    ReleaseBound with_stop = bound;
    for (const auto& [at, span] : reads) {
        const CoreRead read = readCore(stopped, at - from, span, peak_);
        with_stop.noteCore(read.peak, certifiedFactor(), read.error);
    }
    return with_stop.admits(pending_stop_);
}

BurstStream::Next BurstStream::ending(Step step) {
    ended_ = true;
    return {.step = step, .samples = step == Step::Stop ? armed_ : std::vector<float>{}};
}

// The next core's length: kCertifiedCore, or what is left once every frame is in. A stop must end
// inside the burst, whose announced length is the key-down's (the peer answers after it): while
// frames arrive the lookahead leaves stop_need_ past every core, but once they are all in a core
// whose stop would reach past the end is shortened so its stop ends there, and the rest goes as the
// natural end. A stop is no longer than a core, so a shortened core is never empty.
std::size_t BurstStream::coreLength(bool all_final) const {
    if (!all_final) return kCertifiedCore;
    const std::size_t left = audio_.size() - released_;
    const std::size_t stop = stopTailSamples(taps_.size());
    if (left <= kCertifiedCore) return left;
    return kCertifiedCore + stop > left ? left - stop : kCertifiedCore;
}

BurstStream::Next BurstStream::next() {
    if (ended_) return {.step = Step::End, .samples = {}};
    const std::size_t stretches = limitReadyJoins();
    const bool all_final = finished_ && limited_ == stretches;
    if (all_final && released_ == audio_.size()) return ending(Step::End);
    const std::size_t length = coreLength(all_final);
    const std::size_t boundary = released_ + length;
    const bool natural_end = all_final && boundary == audio_.size();
    if (!all_final &&
        audioFinalThrough(stretches) < boundary + std::max(kCertifiedGuard, stop_need_))
        return {.step = Step::Wait, .samples = {}};
    const std::span<const float> core = std::span<const float>(audio_).subspan(released_, length);
    const CoreRead read = readCore(audio_, released_, length, peak_);
    ReleaseBound bound = bound_;
    bound.noteCore(read.peak, certifiedFactor(), read.error);
    if (!bound.append(core)) return ending(Step::Stop);
    if (natural_end) {
        pending_stop_.clear();
    } else if (!armStop(released_, length, bound)) {
        return ending(Step::Stop);
    }
    bound_ = bound;
    armed_ = std::move(pending_stop_);
    pending_stop_.clear();
    released_ = boundary;
    return {.step = Step::Release, .samples = std::vector<float>(core.begin(), core.end())};
}

std::vector<float> BurstStream::stop() {
    ended_ = true;
    return armed_;
}

}  // namespace ultra::tx
