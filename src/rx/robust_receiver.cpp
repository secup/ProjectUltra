#include "rx/robust_receiver.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <utility>

#include "base/units.hpp"
#include "phy/soft_bits.hpp"
#include "rx/frame_span.hpp"
#include "sync/chirp_level.hpp"

namespace ultra::rx {

namespace {

// The receiver decides at the end of every step of the stream, counted from its first sample, so
// its events do not depend on how the stream is cut into pushes.
constexpr SampleTime kStepSamples = 1024;

// Noise may pass for one chirp sweep an hour; a false chirp costs one decode attempt per shape,
// never a false frame (the InfoCheck refuses it).
constexpr double kFalseSweepsPerHour = 1.0;

// Image rejection far below any noise floor, with a transition below the chirp's 300 Hz edge.
constexpr dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

bool acceptsBlock(std::span<const std::uint8_t> info, const void* accepts) {
    return (*static_cast<const Acceptance*>(accepts))(info);
}

// A job's frames go back to back (tx::renderJob), so the next frame's chirp starts at this one's
// end; its timing errs by the paths' spread and filter tails, which kGapGuardSamples bounds.
constexpr auto kNextChirpSlack = static_cast<SampleTime>(sync::kGapGuardSamples);

}  // namespace

RobustReceiver::RobustReceiver(const sync::ChirpGeometry& geometry,
                               std::span<const RobustShape> shapes, Acceptance accepts)
    : geometry_(geometry),
      shapes_(shapes.begin(), shapes.end()),
      check_{.accepts = acceptsBlock, .context = nullptr},
      acceptances_{{.from = std::numeric_limits<SampleTime>::min(),
                    .expected = {.accepts = std::move(accepts), .known = {}},
                    .epoch = 0}},
      detector_(geometry, kFalseSweepsPerHour),
      analytic_(kAnalytic, kSampleRateHz),
      keep_(0),
      detection_span_(0) {
    std::stable_sort(shapes_.begin(), shapes_.end(),
                     [](const RobustShape& a, const RobustShape& b) {
                         return frameSamples(a) < frameSamples(b);
                     });
    SampleTime longest = 0;
    std::vector<double> related;
    for (const RobustShape& shape : shapes_) {
        assert(fec::isValid(shape.code));
        codecs_.emplace_back(shape.code);
        related.push_back(
            relatedAgreement(codecs_.back().systematicAirBits(), shape.code.air_bits));
        longest = std::max(longest, frameSamples(shape));
    }
    combiner_ = CopyCombiner(std::move(related));
    // A chirp is reported within the detector's lag of its start, and its frame follows it.
    detection_span_ = detector_.reportLag();
    keep_ = detection_span_ + longest + kStepSamples +
            static_cast<SampleTime>(analytic_.delaySamples());
}

void RobustReceiver::setExpectation(Expectation expected, SampleTime from) {
    // A new epoch: a reception refused under the earlier acceptance belongs to an exchange that
    // ended, and joined with a frame of the next it adds only what their structure shares
    // (docs/design/rx.md). Receptions join only within an epoch.
    // A burst keeps kHeldCopies per place of its window, under either chirp order and at any shape
    // it may come in (Codex on #133: a DownUp burst sized by the UpDown one pushed each member's
    // copy out before its retry).
    const std::size_t epoch = next_epoch_++;
    std::size_t members = 1;
    for (const std::optional<BurstExpectation>& burst : {expected.burst, expected.down_up_burst})
        if (burst) members = std::max(members, burst->members);
    for (const BurstExpectation& burst : expected.other_bursts)
        members = std::max(members, burst.members);
    if (members > 1) combiner_.setCapacity(epoch, CopyCombiner::kHeldCopies * members);
    std::erase_if(expected.known, [](const KnownBlock& known) {
        return std::ranges::all_of(known.mask, [](std::uint8_t byte) { return byte == 0xFF; });
    });
    for (Candidate& candidate : candidates_) {
        if (candidate.chirp.start >= from && candidate.next_shape == 0) {
            candidate.expected = expected;
            candidate.epoch = epoch;
            expectBurst(candidate);  // link names the burst after its chirp was found (Codex P1)
        }
    }
    std::erase_if(acceptances_, [&](const ScheduledAcceptance& s) { return s.from >= from; });
    acceptances_.push_back({.from = from, .expected = std::move(expected), .epoch = epoch});
}

void RobustReceiver::newSession(SampleTime from) {
    clock_ = {};
    session_from_ = from;
    Expectation in_force = acceptanceAt(from).expected;  // a copy: setExpectation replaces it
    setExpectation(std::move(in_force), from);
}

SampleTime RobustReceiver::decisionLag() const {
    return static_cast<SampleTime>(analytic_.delaySamples()) + kStepSamples + 1;
}

// The burst's last event waits past its last place only for what comes later: its first frame's
// longest shape (tried before the frame is refused), and the step that takes the chirp's report
// (within detection_span_ of its start). Both bounded over every clock ratio the drift model
// accepts, then decided within decisionLag().
SampleTime RobustReceiver::closureLag(const BurstExpectation& burst) const {
    const SampleTime chirp = 2 * sync::sweepSpacingSamples(geometry_);
    const SampleTime span =
        chirp + static_cast<SampleTime>(burst.members) * frameSamples(burst.member);
    const SampleTime longest = frameSamples(shapes_.back());
    constexpr double kSlope = sync::ClockTracker::kMaxPlausibleSlope;
    const auto for_longest = static_cast<SampleTime>(
        std::ceil(static_cast<double>(chirp + longest - span) * (1.0 + kSlope)));
    const auto for_report =
        detection_span_ + kStepSamples -
        static_cast<SampleTime>(std::floor(static_cast<double>(span) * (1.0 - kSlope)));
    return std::max({SampleTime{0}, for_longest, for_report}) + decisionLag();
}

const RobustReceiver::ScheduledAcceptance& RobustReceiver::acceptanceAt(SampleTime start) const {
    auto in_force = acceptances_.begin();
    for (auto it = acceptances_.begin(); it != acceptances_.end() && it->from <= start; ++it)
        in_force = it;
    return *in_force;
}

// The detector reports a chirp within its report lag of its start, at the step it completes in;
// the detections of a step not yet taken are still to come.
SampleTime RobustReceiver::undetectedFrom() const {
    SampleTime from = historyEnd() - historyEnd() % kStepSamples - detection_span_;
    for (const sync::ChirpDetection& chirp : found_)
        from = std::min(from, chirp.start);
    return from;
}

SampleTime RobustReceiver::decidedThrough() const {
    SampleTime through = undetectedFrom();
    for (const Candidate& candidate : candidates_)
        through = std::min(through, candidate.chirp.start);
    return through;
}

void RobustReceiver::push(std::span<const float> audio, std::vector<RxEvent>& events) {
    while (!audio.empty()) {
        const SampleTime end = historyEnd();
        const SampleTime to_step = kStepSamples - end % kStepSamples;
        const auto take = std::min(audio.size(), static_cast<std::size_t>(to_step));
        const std::span<const float> piece = audio.first(take);
        audio = audio.subspan(take);
        block_.resize(take);
        analytic_.process(piece, block_);
        history_.insert(history_.end(), block_.begin(), block_.end());
        detector_.push(piece, found_);
        if (historyEnd() % kStepSamples != 0) continue;
        takeChirps();
        std::erase_if(candidates_, [&](Candidate& c) { return advanceClosing(c, false, events); });
        trimHistory();
    }
}

void RobustReceiver::finish(std::vector<RxEvent>& events) {
    detector_.finish(found_);
    takeChirps();
    for (Candidate& candidate : candidates_)
        advanceClosing(candidate, true, events);
    candidates_.clear();
}

void RobustReceiver::takeChirps() {
    for (const sync::ChirpDetection& chirp : found_) {
        const ScheduledAcceptance& in_force = acceptanceAt(chirp.start);
        candidates_.push_back({.chirp = chirp,
                               .expected = in_force.expected,
                               .epoch = in_force.epoch,
                               .next_shape = 0,
                               .best = {},
                               .held = {},
                               .clock_ratio = clock_.ratio()});
        expectBurst(candidates_.back());
    }
    found_.clear();
    // Acceptances no future frame can start under: all but the last one in force by then.
    const SampleTime earliest = undetectedFrom();
    while (acceptances_.size() > 1 && acceptances_[1].from <= earliest)
        acceptances_.erase(acceptances_.begin());
}

// A decoded frame or burst member holds the channel for its span: a chirp found inside it is its
// own payload (a strong 16-FSK payload passes the detector's noise threshold now and then: its
// statistic is not noise's), never a frame. Such a candidate ends without an event. It is still
// pending when its host decodes, since no frame outlasts the longest shape, and a burst's shape is
// one of the shapes.
bool RobustReceiver::insideDecodedFrame(SampleTime start) const {
    return std::ranges::any_of(occupied_, [start](const Occupied& span) {
        return start > span.start && start + kNextChirpSlack < span.end;
    });
}

// The candidate's frames in turn: true once every one has had its event.
// advance, marking the chirp's last event: the call that completes the candidate gives it (every
// path that completes one reports its final event in the same call).
bool RobustReceiver::advanceClosing(Candidate& candidate, bool ended,
                                    std::vector<RxEvent>& events) {
    const std::size_t before = events.size();
    const bool done = advance(candidate, ended, events);
    if (done && events.size() > before) {
        events.back().last = true;
        // Only a burst proven its shape ages that shape's holds (Codex on #140): a chirp whose
        // frame decoded as a control frame, or that nothing decoded under, carried no copy anyone
        // can count on.
        if (candidate.burst_proven) combiner_.noteBurst(candidate.member_shape);
    }
    return done;
}

bool RobustReceiver::advance(Candidate& candidate, bool ended, std::vector<RxEvent>& events) {
    if (!candidate.first_decided && !advanceFirst(candidate, ended, events))
        return readAhead(candidate, ended, events);
    return advanceMembers(candidate, ended, events);
}

// Tries each shape whose frame has arrived (every shape once the stream has ended); true once the
// chirp's own frame has its event. A frame no shape decodes is reported as the member shape of
// the burst its chirp names, if any: link expects that shape there, and rate counts every refused
// frame at the marked rung (Codex on the rate branch). The shape it most resembles tells
// modulations apart (measured: DQPSK and 16-FSK each reported as itself down to -15 dB), but not
// two rungs of one modulation: 16-FSK R1/4 and R1/2 read alike, so it named either, and rate,
// reading only the marked shape, dropped a random share of the failures (an optimistic window).
// Otherwise as the shape whose used bins stood highest over its noise bins.
bool RobustReceiver::advanceFirst(Candidate& candidate, bool ended, std::vector<RxEvent>& events) {
    if (insideDecodedFrame(candidate.chirp.start)) {
        combiner_.forget(candidate.held);
        candidate.held.clear();
        candidate.first_decided = true;
        releaseAhead(candidate, events);  // a frame of one shape: its members are dropped
        return true;
    }
    const double first = frameFirst(candidate.chirp);
    while (candidate.next_shape < shapes_.size()) {
        const RobustShape& shape = shapes_[candidate.next_shape];
        const double length = heard(frameSamples(shape), candidate.clock_ratio);
        if (!ended && first + length + 1.0 > static_cast<double>(history_.size())) return false;
        selectKnown(candidate, candidate.next_shape);
        RxEvent event = attempt(candidate, candidate.next_shape, 0);
        const std::size_t tried = candidate.next_shape++;
        if (event.kind == RxEventKind::FrameDecoded) {
            occupied_.push_back({.start = candidate.chirp.start,
                                 .end = candidate.chirp.start +
                                        2 * sync::sweepSpacingSamples(geometry_) +
                                        static_cast<SampleTime>(std::ceil(length))});
            combiner_.forget(candidate.held);
            candidate.first_decided = true;
            openBurst(candidate, &event);
            if (candidate.members > 1) timeMember(candidate, event, 0);
            events.push_back(std::move(event));
            releaseAhead(candidate, events);
            return true;
        }
        const bool resembles_more = !candidate.best || event.evidence.carrier_snr_db >
                                                           candidate.best->evidence.carrier_snr_db;
        if (namedBurst(candidate) ? tried == candidate.member_shape : resembles_more)
            candidate.best = std::move(event);
    }
    // Refused as every shape: its readings stay for later copies. A frame that decodes, or lies
    // inside one that did, withdraws them (above): they are another shape's misreadings, and kept
    // they would push real copies out of the combiner.
    combiner_.confirm(candidate.held);
    candidate.first_decided = true;
    openBurst(candidate, nullptr);
    if (candidate.best) events.push_back(std::move(*candidate.best));
    releaseAhead(candidate, events);
    return true;
}

void RobustReceiver::selectKnown(const Candidate& candidate, std::size_t shape) {
    check_.context = &candidate.expected.accepts;
    known_ = nullptr;
    for (const KnownBlock& known : candidate.expected.known) {
        if (known.info_bits == shapes_[shape].code.info_bits) known_ = &known;
    }
}

// The block in llrs_: with the frame's known bits pinned first when it has some for this shape,
// then free, for a frame that is not the expected one.
fec::DecodeOutcome RobustReceiver::decodeBlock(std::size_t shape, std::span<std::uint8_t> info) {
    if (known_ != nullptr) {
        assert(known_->values.size() == info.size() && known_->mask.size() == info.size());
        const fec::DecodeOutcome pinned = codecs_[shape].decode(
            llrs_, check_, info, {.values = known_->values, .mask = known_->mask});
        if (pinned.stop == fec::DecodeStop::Accepted) return pinned;
    }
    return codecs_[shape].decode(llrs_, check_, info);
}

// One of the candidate's frames (0: its chirp's own; k: its member k) as one shape.
RxEvent RobustReceiver::decodeAt(const Candidate& candidate, std::size_t shape,
                                 phy::ResidualCfo residual, std::size_t member) {
    const sync::ChirpDetection& chirp = candidate.chirp;
    const RobustShape& expected = shapes_[shape];
    llrs_.assign(expected.code.air_bits, 0.0F);
    const double first = member == 0 ? frameFirst(chirp) : memberFirst(candidate, member);
    const phy::FrameQuality quality =
        demodulator_.demodulate({.modulation = expected.modulation,
                                 .first = first,
                                 .cfo_hz = chirp.cfo_hz,
                                 .residual = residual,
                                 .stride = heard(static_cast<SampleTime>(phy::kRobustSymbolSamples),
                                                 candidate.clock_ratio)},
                                history_, llrs_);
    quality_ = quality;
    const double information = phy::bitInformation(llrs_);
    std::vector<std::uint8_t> info(expected.code.info_bits / 8);
    const fec::DecodeOutcome outcome = decodeBlock(shape, info);
    const bool decoded = outcome.stop == fec::DecodeStop::Accepted;
    if (!decoded) info.clear();
    const double end = first + heard(frameSamples(expected), candidate.clock_ratio);
    return {.kind = decoded ? RxEventKind::FrameDecoded : RxEventKind::FrameFailed,
            .modulation = expected.modulation,
            .code = expected.code,
            .info = std::move(info),
            .evidence = measure(candidate, quality, end, information),
            .outcome = outcome};
}

namespace {

// The frame's signal over its noise per used bin. A payload with no energy at all (digital silence:
// a receiver fed zeros while its station keyed) carries no carrier: -inf, never 0/0.
double carrierSnrDb(const phy::FrameQuality& quality) {
    if (quality.noise_per_bin <= 0.0) return -std::numeric_limits<double>::infinity();
    return dbFromPowerRatio(std::max(0.0, quality.signal_per_bin) / quality.noise_per_bin);
}

}  // namespace

// `end`: one past the frame's last symbol in history_; `information`: its soft bits' as read.
FrameEvidence RobustReceiver::measure(const Candidate& candidate, const phy::FrameQuality& quality,
                                      double end, double information) {
    const sync::ChirpDetection& chirp = candidate.chirp;
    // The channel's noise, from the chirp's silent gaps: the frame's noise bins also hold the
    // transmitter's own distortion (peak control, PA). An FFT bin of N samples holds N times the
    // noise variance of one sample.
    const sync::ChirpPlace place{
        .start =
            frameFirst(chirp) - 2.0 * static_cast<double>(sync::sweepSpacingSamples(geometry_)),
        .cfo_hz = chirp.cfo_hz,
        .order = chirp.order};
    double noise = sync::chirpGapNoise(history_, place, geometry_);
    if (noise <= 0.0)
        noise = quality.noise_per_bin / static_cast<double>(phy::kRobustSymbolSamples);
    const double power = sync::chirpPower(history_, place, geometry_, noise);
    const double noise_in_scale = noise * kSnrNoiseBandwidthHz / kSampleRateHz;
    return {.start = chirp.start,
            .end = history_start_ + static_cast<SampleTime>(std::ceil(end)) -
                   static_cast<SampleTime>(analytic_.delaySamples()),
            .cfo_hz = chirp.cfo_hz + quality.residual_cfo_hz,
            .channel_snr_db = dbFromPowerRatio(power / noise_in_scale),
            .carrier_snr_db = carrierSnrDb(quality),
            .chirp_strength = chirp.strength,
            .chirp_order = chirp.order,
            .bit_information = information,
            .clock_ratio = candidate.clock_ratio};
}

// The frame's first symbol in history_: where the dual chirp ends, two sweep spacings after its
// first sweep, delayed by the analytic filter.
double RobustReceiver::frameFirst(const sync::ChirpDetection& chirp) const {
    const SampleTime start = chirp.start + 2 * sync::sweepSpacingSamples(geometry_) +
                             static_cast<SampleTime>(analytic_.delaySamples()) - history_start_;
    return static_cast<double>(start) + chirp.start_fraction;
}

SampleTime RobustReceiver::historyEnd() const {
    return history_start_ + static_cast<SampleTime>(history_.size());
}

// Drops what no frame can need any more, a step's worth of samples at least at a time.
void RobustReceiver::trimHistory() {
    // Held receptions of an epoch no pending or future frame can belong to join nothing more.
    std::size_t live_epoch = acceptances_.front().epoch;
    for (const Candidate& candidate : candidates_)
        live_epoch = std::min(live_epoch, candidate.epoch);
    combiner_.forgetEpochsBefore(live_epoch);
    const SampleTime decided = decidedThrough();
    std::erase_if(occupied_, [decided](const Occupied& span) { return span.end <= decided; });
    SampleTime oldest = historyEnd() - keep_;
    for (const Candidate& candidate : candidates_)
        oldest = std::min(oldest, candidate.chirp.start);
    const SampleTime drop = oldest - history_start_;
    if (drop < keep_) return;
    history_.erase(history_.begin(), history_.begin() + static_cast<std::ptrdiff_t>(drop));
    history_start_ += drop;
}

}  // namespace ultra::rx
