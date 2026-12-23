// The robust receiver's burst members (docs/design/rx.md, Bursts).

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "rx/frame_span.hpp"
#include "rx/member_timing.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/clock_tracker.hpp"

namespace ultra::rx {

namespace {

// A lock error's bound in its spreads: a two-sided 0.27 % normal tail, the convention the drift
// model's significance and the residual CFO's take.
constexpr double kLockSigmas = 3.0;

}  // namespace

// The burst the candidate's expectation names for its chirp's order, if any.
const std::optional<BurstExpectation>& RobustReceiver::namedBurst(const Candidate& candidate) {
    return candidate.chirp.order == sync::ChirpOrder::DownUp ? candidate.expected.down_up_burst
                                                             : candidate.expected.burst;
}

// The burst the candidate's expectation names, if any: its member shape in shapes_ and its most
// members; a lone frame's defaults first, so an expectation set again re-derives them whole.
void RobustReceiver::expectBurst(Candidate& candidate) const {
    candidate.member_shape = 0;
    candidate.burst_members = 1;
    const std::optional<BurstExpectation>& burst = namedBurst(candidate);
    if (!burst) return;
    const auto found = std::ranges::find_if(
        shapes_, [&burst](const RobustShape& shape) { return sameShape(shape, burst->member); });
    assert(found != shapes_.end());  // link names a burst in a shape the receiver was built with
    if (found == shapes_.end()) return;
    candidate.member_shape = static_cast<std::size_t>(found - shapes_.begin());
    candidate.burst_members = burst->members;
}

// The burst's last event waits past its last place only for what comes later: its first frame's
// longest shape (tried before the frame is refused), and the step that takes the chirp's report
// (within its detector's lag of its start). Both bounded over every clock ratio the drift model
// accepts, plus the chirp's own stretch and the rounding of a place's span, then decided within
// decisionLag(); the longer over the chirp lengths the receiver finds.
SampleTime RobustReceiver::closureLag(const BurstExpectation& burst) const {
    SampleTime lag = closureLag(burst, sync::ChirpLength::Full);
    if (short_detector_) lag = std::max(lag, closureLag(burst, sync::ChirpLength::Short));
    return lag;
}

SampleTime RobustReceiver::closureLag(const BurstExpectation& burst,
                                      sync::ChirpLength length) const {
    const SampleTime chirp = 2 * sync::sweepSpacingSamples(geometryOf(length));
    const SampleTime report = reportLagOf(length);
    const SampleTime span =
        chirp + static_cast<SampleTime>(burst.members) * frameSamples(band_, burst.member);
    const SampleTime longest = frameSamples(band_, shapes_.back());
    constexpr double kSlope = sync::ClockTracker::kMaxPlausibleSlope;
    const auto for_longest = static_cast<SampleTime>(
        std::ceil(static_cast<double>(chirp + longest - span) * (1.0 + kSlope)));
    const auto for_report =
        report + kStepSamples -
        static_cast<SampleTime>(std::floor(static_cast<double>(span) * (1.0 - kSlope)));
    // rx lays the members from the chirp's nominal span, so through a slow card they end up to C (1
    // - ratio) later than s + (C + W m) ratio, and a place's last sample is needed up to 2 samples
    // past its real end (its start's fraction, its span's ceiling).
    const auto chirp_stretch =
        static_cast<SampleTime>(std::ceil(static_cast<double>(chirp) * kSlope));
    // A shape whose read searches takes its tail past its frame's end (frameRead's spans).
    const auto tail = static_cast<SampleTime>(std::ceil(widestTail(burst)));
    return std::max({SampleTime{0}, for_longest, for_report}) + tail + chirp_stretch + 2 +
           decisionLag();
}

// The longest tail any shape's read takes in such a burst: every span at its bound (either chirp
// length's), the clocks the steepest pair, the timing span grown over the whole burst.
double RobustReceiver::widestTail(const BurstExpectation& burst) const {
    constexpr double kRatio = 1.0 + sync::ClockTracker::kMaxPlausibleSlope;
    const SampleTime span =
        static_cast<SampleTime>(burst.members) * frameSamples(band_, burst.member);
    double lock_spread = geometry_.lock_spread_samples;
    double cfo_span = sync::phantomBoundHz(geometry_);
    if (short_geometry_) {
        lock_spread = std::max(lock_spread, short_geometry_->lock_spread_samples);
        cfo_span = std::max(cfo_span, sync::phantomBoundHz(*short_geometry_));
    }
    const phy::RobustFrameRead widest{
        .stride = heard(static_cast<SampleTime>(phy::kRobustSymbolSamples), kRatio),
        .timing_span_samples = kLockSigmas * lock_spread +
                               sync::ClockTracker::kMaxPlausibleSlope * heard(span, kRatio),
        .cfo_span_hz = cfo_span,
        .drift_span_ppm = ppmFromFraction(sync::ClockTracker::kMaxPlausibleSlope)};
    double tail = 0.0;
    for (const std::unique_ptr<phy::RobustReader>& reader : readers_)
        tail = std::max(tail, reader->tailSamples(widest));
    return tail;
}

// The burst a first frame decoded as `shape` heads, if the expectation lists one of that shape:
// the one its chirp's order names, one of other_bursts, or the other order's.
std::optional<BurstExpectation> RobustReceiver::burstShaped(const Candidate& candidate,
                                                            const RobustShape& shape) const {
    const auto shaped = [&shape](const BurstExpectation& burst) {
        return sameShape(burst.member, shape);
    };
    const std::optional<BurstExpectation>& named = namedBurst(candidate);
    if (named && shaped(*named)) return named;
    const auto other = std::ranges::find_if(candidate.expected.other_bursts, shaped);
    if (other != candidate.expected.other_bursts.end()) return *other;
    const std::optional<BurstExpectation>& other_order =
        candidate.chirp.order == sync::ChirpOrder::DownUp ? candidate.expected.burst
                                                          : candidate.expected.down_up_burst;
    if (other_order && shaped(*other_order)) return other_order;
    return std::nullopt;
}

// After the chirp's own frame: a burst's later members follow a first frame read as no shape (a
// lost first member, v1's continuation), as the named burst's; or one decoded as the shape of a
// burst the expectation lists (burstShaped), as that burst's, whatever the mark named: the sender
// may have stepped without a command (docs/design/link.md). Members read ahead at the named
// burst's places are then dropped with their holds, and read again at this burst's. A first
// frame decoded as another shape (a control frame) stands alone.
void RobustReceiver::openBurst(Candidate& candidate, const RxEvent* decoded) {
    candidate.held.clear();
    if (decoded == nullptr) {
        candidate.members = candidate.burst_members;
        return;
    }
    const RobustShape shape{.modulation = decoded->modulation, .code = decoded->code};
    const std::optional<BurstExpectation> burst = burstShaped(candidate, shape);
    if (!burst) return;
    const auto index = static_cast<std::size_t>(
        std::ranges::find_if(shapes_, [&](const RobustShape& s) { return sameShape(s, shape); }) -
        shapes_.begin());
    if (index != candidate.member_shape) {
        combiner_.forget(candidate.member_held);
        candidate.member_held.clear();
        candidate.ahead.clear();
        candidate.next_member = 1;
        candidate.member_shape = index;
    }
    candidate.burst_members = burst->members;
    candidate.burst_proven = true;
    candidate.members = candidate.burst_members;
}

// Each later member once it has arrived, as the burst's shape at its place: the chirp's end plus
// the members before it, at the session's clock ratio (never re-timed on its own). A member that
// fails does not end the burst: the next one is read at its place all the same.
bool RobustReceiver::advanceMembers(Candidate& candidate, bool ended,
                                    std::vector<RxEvent>& events) {
    while (candidate.next_member < candidate.members) {
        std::optional<RxEvent> event = readMember(candidate, ended);
        if (!event) return false;
        combiner_.confirm(candidate.member_held);  // a member has one shape: its hold is final
        candidate.member_held.clear();
        events.push_back(std::move(*event));
    }
    if (candidate.members > 1 && candidate.chirp.start >= session_from_)
        clock_.addBurst(candidate.timed);  // an earlier session's peer teaches this one nothing
    return true;
}

// The chirp's own frame, refused: its reported attempt, carrying every shape's reading.
void RobustReceiver::reportFirstFailed(Candidate& candidate, std::vector<RxEvent>& events) {
    if (!candidate.best) return;
    // No shape passed its block check. Its carrier reading still ranks the attempts, but its
    // payload cannot establish a correction to the chirp's frequency.
    candidate.best->evidence.cfo_hz = candidate.chirp.cfo_hz;
    candidate.best->tried = std::move(candidate.tried);
    candidate.tried.clear();
    events.push_back(std::move(*candidate.best));
    candidate.best.reset();
}

// While the chirp's own frame, refused as the burst's shape, waits for a longer shape (a long
// spread control frame lasts 288 symbol times, two rung-3 members 242), the later members are
// read as they arrive. One that decodes shows the burst on the air, inside any longer frame's
// span: the first frame is reported lost at once, and the members follow it. Until one does,
// they wait for the first frame's verdict.
bool RobustReceiver::readAhead(Candidate& candidate, bool ended, std::vector<RxEvent>& events) {
    if (candidate.burst_members < 2 || candidate.next_shape <= candidate.member_shape) return false;
    while (candidate.next_member < candidate.burst_members) {
        std::optional<RxEvent> event = readMember(candidate, ended);
        if (!event) return false;
        const bool decoded = event->kind == RxEventKind::FrameDecoded;
        candidate.ahead.push_back(std::move(*event));
        if (!decoded) continue;
        combiner_.confirm(candidate.held);
        candidate.first_decided = true;
        openBurst(candidate, nullptr);
        reportFirstFailed(candidate, events);
        releaseAhead(candidate, events);
        return advanceMembers(candidate, ended, events);
    }
    return false;
}

// The members read ahead, once the first frame has had its event: they follow it in the burst,
// or, when it decoded as a frame of another shape, they lay inside it and go with their holds.
void RobustReceiver::releaseAhead(Candidate& candidate, std::vector<RxEvent>& events) {
    if (candidate.members > 1) {
        combiner_.confirm(candidate.member_held);
        for (RxEvent& event : candidate.ahead)
            events.push_back(std::move(event));
    } else {
        combiner_.forget(candidate.member_held);
    }
    candidate.member_held.clear();
    candidate.ahead.clear();
}

// The candidate's next member, once it has arrived (any time once the stream has ended).
std::optional<RxEvent> RobustReceiver::readMember(Candidate& candidate, bool ended) {
    const std::size_t member = candidate.next_member;
    const double first = memberFirst(candidate, member);
    const double end = first + static_cast<double>(memberSpan(candidate)) +
                       readTail(candidate, candidate.member_shape, member);
    if (!ended && end + 1.0 > static_cast<double>(history_.size())) return std::nullopt;
    selectKnown(candidate, candidate.member_shape);
    RxEvent event = attempt(candidate, candidate.member_shape, member);
    event.member = member;
    if (event.kind == RxEventKind::FrameDecoded) {
        candidate.burst_proven = true;
        const auto start = history_start_ + static_cast<SampleTime>(std::floor(first)) -
                           static_cast<SampleTime>(analytic_.delaySamples());
        occupied_.push_back({.start = start, .end = start + memberSpan(candidate)});
        timeMember(candidate, event, member);
    }
    ++candidate.next_member;
    return event;
}

// A decoded member's place, for the drift model: its decoded bits modulated again and found in
// the history (docs/design/rx.md, Drift). The search reaches past where it was read by the longest
// delay spread the earliest-path chirp timing may leave (3 ms) and by the drift of the steepest
// clock pair (sync::ClockTracker::kMaxPlausibleSlope) over the burst up to its end.
void RobustReceiver::timeMember(Candidate& candidate, const RxEvent& decoded, std::size_t member) {
    constexpr double kDelaySpreadSamples = 0.003 * kSampleRateHz;
    const RobustShape& shape = shapes_[candidate.member_shape];
    std::vector<std::uint8_t> air(fec::airBytes(shape.code));
    codecs_[candidate.member_shape].encode(decoded.info, air);
    reference_.clear();
    phy::robustModem(band_, shape.modulation).modulate(air, shape.code.air_bits, 1.0, reference_);
    const SampleTime before = static_cast<SampleTime>(member) * frameSamples(band_, shape);
    const double reach =
        kDelaySpreadSamples + sync::ClockTracker::kMaxPlausibleSlope *
                                  static_cast<double>(before + frameSamples(band_, shape));
    const std::optional<FrameTiming> timing = measureFrame(
        history_, reference_,
        {.first = frameFirst(candidate) + heard(before, candidate.clock_ratio),
         .stride = heard(static_cast<SampleTime>(phy::kRobustSymbolSamples), candidate.clock_ratio),
         .cfo_hz = candidate.chirp.cfo_hz,
         .reach = reach});
    if (!timing) return;
    const double nominal = static_cast<double>(before) + timing->at;
    candidate.timed.push_back(
        {.nominal = nominal, .offset = (candidate.clock_ratio - 1.0) * nominal + timing->lag});
}

// Member k's first symbol in history_: the chirp's end plus the k members before it, each a burst
// frame long on the sender's clock.
double RobustReceiver::memberFirst(const Candidate& candidate, std::size_t member) const {
    const SampleTime before =
        static_cast<SampleTime>(member) * frameSamples(band_, shapes_[candidate.member_shape]);
    return frameFirst(candidate) + heard(before, candidate.clock_ratio);
}

// Member k's read: its place, the chirp's CFO, the stride at the candidate's clock ratio, and the
// spans a search takes: the chirp's lock error (kLockSigmas of its spread) and the drift model's
// reach over the members before it, the chirp's phantom CFO, the drift model's ratio span.
phy::RobustFrameRead RobustReceiver::frameRead(const Candidate& candidate, std::size_t member,
                                               phy::ResidualCfo residual) const {
    const SampleTime before =
        static_cast<SampleTime>(member) * frameSamples(band_, shapes_[candidate.member_shape]);
    return {
        .first = memberFirst(candidate, member),
        .cfo_hz = candidate.chirp.cfo_hz,
        .residual = residual,
        .stride = heard(static_cast<SampleTime>(phy::kRobustSymbolSamples), candidate.clock_ratio),
        .timing_span_samples = kLockSigmas * geometryOf(candidate.length).lock_spread_samples +
                               candidate.clock_span * heard(before, candidate.clock_ratio),
        .cfo_span_hz = candidate.cfo_span_hz,
        .drift_span_ppm = ppmFromFraction(candidate.clock_span)};
}

double RobustReceiver::readTail(const Candidate& candidate, std::size_t shape,
                                std::size_t member) const {
    return readers_[shape]->tailSamples(
        frameRead(candidate, member, phy::ResidualCfo::Significant));
}

SampleTime RobustReceiver::memberSpan(const Candidate& candidate) const {
    return static_cast<SampleTime>(std::ceil(
        heard(frameSamples(band_, shapes_[candidate.member_shape]), candidate.clock_ratio)));
}

}  // namespace ultra::rx
