// The robust receiver's burst members (docs/design/rx.md, Bursts).

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "rx/frame_span.hpp"
#include "rx/member_timing.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/clock_tracker.hpp"

namespace ultra::rx {

// After the chirp's own frame: a burst's later members follow a first frame read as the burst's
// shape, or as no shape (a lost first member, v1's continuation); a first frame decoded as another
// shape (a control frame) stands alone.
void RobustReceiver::openBurst(Candidate& candidate, const RxEvent* decoded) {
    candidate.held.clear();
    candidate.next_member = 1;
    const std::optional<BurstExpectation>& burst = candidate.expected.burst;
    if (!burst) return;
    if (decoded != nullptr &&
        !sameShape({.modulation = decoded->modulation, .code = decoded->code}, burst->member))
        return;
    const auto found = std::ranges::find_if(
        shapes_, [&burst](const RobustShape& shape) { return sameShape(shape, burst->member); });
    assert(found != shapes_.end());  // link names a burst in a shape the receiver was built with
    if (found == shapes_.end()) return;
    candidate.member_shape = static_cast<std::size_t>(found - shapes_.begin());
    candidate.members = burst->members;
}

// Each later member once it has arrived, as the burst's shape at its place: the chirp's end plus
// the members before it, at the session's clock ratio (never re-timed on its own). A member that
// fails does not end the burst: the next one is read at its place all the same.
bool RobustReceiver::advanceMembers(Candidate& candidate, bool ended,
                                    std::vector<RxEvent>& events) {
    while (candidate.next_member < candidate.members) {
        const double first = memberFirst(candidate);
        const auto span = static_cast<double>(memberSpan(candidate));
        if (!ended && first + span + 1.0 > static_cast<double>(history_.size())) return false;
        selectKnown(candidate, candidate.member_shape);
        RxEvent event = attempt(candidate, candidate.member_shape);
        event.member = candidate.next_member;
        if (event.kind == RxEventKind::FrameDecoded) {
            const auto start = history_start_ + static_cast<SampleTime>(std::floor(first)) -
                               static_cast<SampleTime>(analytic_.delaySamples());
            occupied_.push_back({.start = start, .end = start + memberSpan(candidate)});
            timeMember(candidate, event, candidate.next_member);
        }
        combiner_.confirm(candidate.held);  // a member has one shape: its hold is final
        candidate.held.clear();
        ++candidate.next_member;
        events.push_back(std::move(event));
    }
    if (candidate.members > 1) clock_.addBurst(candidate.timed);
    return true;
}

// A decoded member's place, for the drift model: its decoded bits modulated again and found in
// the history (docs/design/rx.md, Drift). The search reaches past where it was read by the longest
// delay spread the earliest-path chirp timing may leave (3 ms) and by the drift of the steepest
// clock pair (sync::ClockTracker::kMaxPlausibleSlope) over the burst up to its end.
void RobustReceiver::timeMember(Candidate& candidate, const RxEvent& decoded, std::size_t member) {
    constexpr double kDelaySpreadSamples = 0.003 * kSampleRateHz;
    const RobustShape& shape = shapes_[candidate.member_shape];
    std::vector<std::uint8_t> air((shape.code.air_bits + 7) / 8);
    codecs_[candidate.member_shape].encode(decoded.info, air);
    reference_.clear();
    phy::robustModulate(shape.modulation, air, shape.code.air_bits, 1.0, reference_);
    const SampleTime before = static_cast<SampleTime>(member) * frameSamples(shape);
    const double reach =
        kDelaySpreadSamples + sync::ClockTracker::kMaxPlausibleSlope *
                                  static_cast<double>(before + frameSamples(shape));
    const std::optional<FrameTiming> timing = measureFrame(
        history_, reference_,
        {.first = frameFirst(candidate.chirp) + heard(before, candidate.clock_ratio),
         .stride = heard(static_cast<SampleTime>(phy::kRobustSymbolSamples), candidate.clock_ratio),
         .cfo_hz = candidate.chirp.cfo_hz,
         .reach = reach});
    if (!timing) return;
    const double nominal = static_cast<double>(before) + timing->at;
    candidate.timed.push_back(
        {.nominal = nominal, .offset = (candidate.clock_ratio - 1.0) * nominal + timing->lag});
}

// The next member's first symbol in history_: the chirp's end plus the members before it, each a
// burst frame long on the sender's clock.
double RobustReceiver::memberFirst(const Candidate& candidate) const {
    const SampleTime before = static_cast<SampleTime>(candidate.next_member) *
                              frameSamples(shapes_[candidate.member_shape]);
    return frameFirst(candidate.chirp) + heard(before, candidate.clock_ratio);
}

SampleTime RobustReceiver::memberSpan(const Candidate& candidate) const {
    return static_cast<SampleTime>(std::ceil(
        heard(frameSamples(shapes_[candidate.member_shape]), candidate.clock_ratio)));
}

}  // namespace ultra::rx
