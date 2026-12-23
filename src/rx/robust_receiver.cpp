#include "rx/robust_receiver.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <span>
#include <utility>

#include "base/units.hpp"
#include "phy/robust_family.hpp"
#include "phy/soft_bits.hpp"
#include "rx/analytic_design.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/ofdm_burst_decoder.hpp"
#include "sync/chirp_level.hpp"
#include "sync/lts_placement.hpp"

namespace ultra::rx {

namespace {

// Noise may pass for one chirp sweep an hour; a false chirp costs one decode attempt per shape,
// never a false frame (the InfoCheck refuses it).
constexpr double kFalseSweepsPerHour = 1.0;

// A job's frames go back to back (tx::renderJob), so the next frame's chirp starts at this one's
// end; its timing errs by the paths' spread and filter tails, which kGapGuardSamples bounds.
constexpr auto kNextChirpSlack = static_cast<SampleTime>(sync::kGapGuardSamples);

}  // namespace

RobustReceiver::RobustReceiver(const sync::ChirpGeometry& geometry,
                               std::span<const RobustShape> shapes, Acceptance accepts,
                               std::optional<SampleTime> max_report_lag,
                               std::optional<sync::ChirpGeometry> short_chirp)
    : geometry_(geometry),
      short_geometry_(short_chirp),
      shapes_(shapes.begin(), shapes.end()),
      acceptances_{{.from = std::numeric_limits<SampleTime>::min(),
                    .expected = {.accepts = std::move(accepts), .known = {}},
                    .epoch = 0}},
      detector_(geometry, kFalseSweepsPerHour, max_report_lag),
      analytic_(kReceiverAnalytic, kSampleRateHz),
      keep_(0),
      detection_span_(0),
      formats_(std::make_shared<FormatCache>()) {
    std::stable_sort(shapes_.begin(), shapes_.end(),
                     [](const RobustShape& a, const RobustShape& b) {
                         return frameSamples(a) < frameSamples(b);
                     });
    SampleTime longest = 0;
    std::vector<double> related;
    for (const RobustShape& shape : shapes_) {
        assert(fec::isValid(shape.code));
        codecs_.emplace_back(shape.code);
        readers_.push_back(phy::robustModem(shape.modulation).make_reader(shape.code.air_bits));
        related.push_back(
            relatedAgreement(codecs_.back().systematicAirBits(), shape.code.air_bits));
        longest = std::max(longest, frameSamples(shape));
    }
    combiner_ = CopyCombiner(std::move(related));
    reserveDemapping();
    // A chirp is reported within its detector's lag of its start, and its frame follows it. The
    // short chirp's detector runs on every sample, so a window it is named in needs no warm-up;
    // its chirps outside such windows are dropped as they are found (takeChirps). A lag the full
    // chirp reaches the shorter one reaches too.
    detection_span_ = detector_.reportLag();
    if (short_geometry_) {
        short_detector_.emplace(*short_geometry_, kFalseSweepsPerHour, max_report_lag);
        detection_span_ = std::max(detection_span_, short_detector_->reportLag());
    }
    keep_ = detection_span_ + longest + kStepSamples +
            static_cast<SampleTime>(analytic_.delaySamples());
}

void RobustReceiver::newSession(SampleTime from, FirstBurstId first) {
    clock_ = {};
    pools_.newCall(first);
    session_from_ = from;
    Expectation in_force = acceptanceAt(from).expected;  // a copy: setExpectation replaces it
    setExpectation(std::move(in_force), from);
}

SampleTime RobustReceiver::decisionLag() const {
    return static_cast<SampleTime>(analytic_.delaySamples()) + kStepSamples + 1;
}

bool RobustReceiver::burstsAreShapes(const Expectation& expected) const {
    const auto known = [this](const BurstExpectation& burst) {
        return std::ranges::any_of(
            shapes_, [&burst](const RobustShape& shape) { return sameShape(shape, burst.member); });
    };
    return (!expected.burst || known(*expected.burst)) &&
           (!expected.down_up_burst || known(*expected.down_up_burst)) &&
           std::ranges::all_of(expected.other_bursts, known);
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
    for (const sync::ChirpDetection& chirp : short_found_)
        from = std::min(from, chirp.start);
    return from;
}

SampleTime RobustReceiver::decidedThrough() const {
    SampleTime through = undetectedFrom();
    for (const Candidate& candidate : candidates_)
        through = std::min(through, candidate.chirp.start);
    // A burst's place can lie before its chirp's: by the clock ratio, then by its first arrival.
    through -= sync::furthestClockMove(geometry_) + sync::LtsPlacement::kFurthestMove;
    for (const ChirplessBurst& burst : chirpless_)
        through = std::min(through, burst.pendingFrom());
    return through;
}

void RobustReceiver::push(std::span<const float> audio, std::vector<RxEvent>& events) {
    work_.clear();
    while (!audio.empty()) {
        const SampleTime end = historyEnd();
        const SampleTime to_step = kStepSamples - end % kStepSamples;
        const auto take = std::min(audio.size(), static_cast<std::size_t>(to_step));
        const std::span<const float> piece = audio.first(take);
        audio = audio.subspan(take);
        block_.resize(take);
        analytic_.process(piece, block_);
        history_.insert(history_.end(), block_.begin(), block_.end());
        const auto before = found_.size() + short_found_.size();
        detector_.push(piece, found_);
        if (short_detector_) short_detector_->push(piece, short_found_);
        work_.chirps += found_.size() + short_found_.size() - before;
        if (historyEnd() % kStepSamples != 0) continue;
        takeChirps();
        std::erase_if(candidates_, [&](Candidate& c) { return advanceClosing(c, false, events); });
        advanceChirpless(false, events);
        trimHistory();
    }
}

void RobustReceiver::finish(std::vector<RxEvent>& events) {
    work_.clear();
    const auto before = found_.size() + short_found_.size();
    detector_.finish(found_);
    if (short_detector_) short_detector_->finish(short_found_);
    work_.chirps += found_.size() + short_found_.size() - before;
    takeChirps();
    for (Candidate& candidate : candidates_)
        advanceClosing(candidate, true, events);
    candidates_.clear();
    advanceChirpless(true, events);
    chirpless_.clear();
}

// A decoded frame or burst member holds the channel for its span: a chirp found inside it is its
// own payload, never a frame. Such a candidate ends without an event. It is still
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
    if (candidate.ledger) candidate.ledger->arrive(historyEnd());
    const bool done = advance(candidate, ended, events);
    // An event leaves once every read of this push has ended, another shape's or the anchor's too.
    if (candidate.ledger)
        for (RxEvent& event : std::span(events).subspan(before))
            if (phy::robustModemRow(event.modulation)) event.read_delay = candidate.ledger->delay();
    if (done && events.size() > before) {
        events.back().last = true;
        if (candidate.ofdm) events.back().path_cfo = candidate.ofdm->pathCfo();  // taught by now
        // Only a burst proven its shape ages that shape's holds: a chirp whose frame decoded as a
        // control frame, or that nothing decoded under, carried no copy anyone can count on.
        if (candidate.burst_proven) combiner_.noteBurst(candidate.member_shape);
    }
    return done;
}

bool RobustReceiver::advance(Candidate& candidate, bool ended, std::vector<RxEvent>& events) {
    readOfdm(candidate, ended);
    if (!candidate.first_decided && !advanceFirst(candidate, ended, events)) {
        if (!candidate.ofdm) return readAhead(candidate, ended, events);
    }
    if (candidate.robust_hypothesis && !weighHypotheses(candidate, ended, events)) return false;
    if (candidate.ofdm) return advanceOfdm(candidate, events);
    return advanceMembers(candidate, ended, events);
}

// Tries each shape whose frame has arrived (every shape once the stream has ended); true once the
// chirp's own frame has its event. A frame no shape decodes is reported as the member shape of the
// burst its chirp names, if any: link expects that shape there, and rate counts every refused frame
// at the marked rung. A carrier reading cannot distinguish the two spread rungs reliably. Dropping
// failures attributed to the other rung would bias the window. Outside a named burst report the
// strongest carrier reading.
bool RobustReceiver::advanceFirst(Candidate& candidate, bool ended, std::vector<RxEvent>& events) {
    if (insideDecodedFrame(candidate.chirp.start)) {
        combiner_.forget(candidate.held);
        candidate.held.clear();
        candidate.first_decided = true;
        candidate.ofdm.reset();
        releaseAhead(candidate, events);  // a frame of one shape: its members are dropped
        return true;
    }
    const double first = frameFirst(candidate);
    while (candidate.next_shape < shapes_.size()) {
        const RobustShape& shape = shapes_[candidate.next_shape];
        // Under an OFDM anchor a DATA shape waits for the descriptor's verdict (advance reads the
        // burst first, to the stream's end when it has ended).
        if (candidate.ofdm && isDataShape(shape.modulation, shape.code) &&
            candidate.ahead.empty() && !ended)
            return false;
        if (!decodable(candidate.expected, shape.code) || !readableUnderAnchor(candidate, shape)) {
            ++candidate.next_shape;
            continue;
        }
        const double length = heard(frameSamples(shape), candidate.clock_ratio);
        const double end = first + length + readTail(candidate, candidate.next_shape, 0);
        if (!ended && end + 1.0 > static_cast<double>(history_.size())) return false;
        const std::size_t arrived = candidate.next_shape;
        if (postpones(candidate, arrived)) {
            ++candidate.next_shape;
            candidate.postponed.push_back(arrived);
            continue;
        }
        tryFirstShape(candidate, arrived, events);
        if (candidate.first_decided || tryPostponed(candidate, events)) return true;
    }
    if (tryPostponed(candidate, events)) return true;
    candidate.first_decided = true;
    // A shared chirp alone cannot rule out a weak control. Its copies stay provisional
    // while the OFDM members are being read, and the robust burst the chirp's order names may
    // still be on the air with its first member lost.
    if (candidate.ofdm) {
        holdRobustHypothesis(candidate);
        return true;
    }
    // Refused as every shape: its readings stay for later copies. A frame that decodes, or lies
    // inside one that did, withdraws them (above): they are another shape's misreadings, and kept
    // they would push real copies out of the combiner.
    combiner_.confirm(candidate.held);
    openBurst(candidate, nullptr);
    reportFirstFailed(candidate, events);
    releaseAhead(candidate, events);
    return true;
}

// One complete robust hypothesis. A successful control check supersedes all
// provisional OFDM reads. A refused control is never a DATA measurement.
void RobustReceiver::tryFirstShape(Candidate& candidate, std::size_t tried,
                                   std::vector<RxEvent>& events) {
    ++work_.candidates;
    selectKnown(candidate, tried);
    RxEvent event = attempt(candidate, tried, 0);
    candidate.next_shape = std::max(candidate.next_shape, tried + 1);
    if (event.kind == RxEventKind::FrameDecoded) {
        occupied_.push_back({.start = candidate.chirp.start,
                             .end = candidate.chirp.start +
                                    2 * sync::sweepSpacingSamples(geometryOf(candidate.length)) +
                                    static_cast<SampleTime>(std::ceil(heard(
                                        frameSamples(shapes_[tried]), candidate.clock_ratio)))});
        combiner_.forget(candidate.held);
        candidate.first_decided = true;
        if (candidate.ofdm) {
            // A robust CRC wins over every provisional OFDM reading: a control's, or the first
            // frame of a robust burst headed in the OFDM order (robustUnderAnchor).
            candidate.ofdm.reset();
            candidate.ahead.clear();
        }
        openBurst(candidate, &event);
        if (candidate.members > 1) timeMember(candidate, event, 0);
        events.push_back(std::move(event));
        releaseAhead(candidate, events);
        return;
    }
    // Kept under an anchor too: reported only if a member of the robust burst decodes
    // (weighHypotheses).
    candidate.tried.push_back({.modulation = event.modulation,
                               .code = event.code,
                               .carrier_snr_db = event.evidence.carrier_snr_db,
                               .bit_information = event.evidence.bit_information});
    const bool resembles_more =
        !candidate.best || event.evidence.carrier_snr_db > candidate.best->evidence.carrier_snr_db;
    const std::optional<BurstExpectation>& named = namedBurst(candidate);
    if (named ? sameShape(shapes_[tried], named->member) : resembles_more)
        candidate.best = std::move(event);
}

// One of the candidate's frames (0: its chirp's own; k: its member k) as one shape.
RxEvent RobustReceiver::decodeAt(const Candidate& candidate, std::size_t shape,
                                 phy::ResidualCfo residual, std::size_t member) {
    const RobustShape& expected = shapes_[shape];
    llrs_.assign(expected.code.air_bits, 0.0F);
    const phy::RobustFrameRead read = frameRead(candidate, member, residual);
    const double first = read.first;
    phy::RobustReader& reader = *readers_[shape];
    const phy::FrameQuality quality = reader.read(read, history_, llrs_);
    quality_ = quality;
    const double information = phy::bitInformation(llrs_);
    std::vector<std::uint8_t> info(fec::infoBytes(expected.code));
    // Where earlier copies wait, its later passes leave time for their sum (tryShape's join).
    const bool copies = passesOf(shape) > 1 && residual == phy::ResidualCfo::Significant &&
                        combiner_.holdsCopyOf(shape, candidate.epoch, llrs_);
    join_reserve_ = copies ? costs_.pass : 0;
    const fec::DecodeOutcome outcome = decodeBlock(shape, reader, info);
    join_reserve_ = 0;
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

// `end`: one past the frame's last symbol in history_; `information`: its soft bits' as read.
FrameEvidence RobustReceiver::measure(const Candidate& candidate, const phy::FrameQuality& quality,
                                      double end, double information) {
    const sync::ChirpDetection& chirp = candidate.chirp;
    const sync::ChirpGeometry& geometry = geometryOf(candidate.length);
    // The channel SNR on its one scale, from the chirp's own level and silent gaps: the frame's
    // noise bins also hold the transmitter's own distortion (peak control, PA).
    const sync::ChirpPlace place{
        .start =
            frameFirst(candidate) - 2.0 * static_cast<double>(sync::sweepSpacingSamples(geometry)),
        .cfo_hz = chirp.cfo_hz,
        .order = chirp.order};
    return {.start = chirp.start,
            .end = history_start_ + static_cast<SampleTime>(std::ceil(end)) -
                   static_cast<SampleTime>(analytic_.delaySamples()),
            .cfo_hz = chirp.cfo_hz + quality.residual_cfo_hz,
            .channel_snr_db = sync::chirpChannelSnrDb(history_, place, geometry),
            .carrier_snr_db = phy::carrierSnrDb(quality.signal_per_bin, quality.noise_per_bin),
            .chirp_strength = chirp.strength,
            .chirp_order = chirp.order,
            .bit_information = information,
            .clock_ratio = candidate.clock_ratio,
            .chirp_length = candidate.length,
            .cfo_span_hz = sync::boundAtGrid(quality.residual_cfo_hz, quality.residual_bound_hz,
                                             0.0, candidate.cfo_span_hz)};
}

// The frame's first symbol in history_: where the dual chirp ends, two sweep spacings after its
// first sweep, delayed by the analytic filter.
double RobustReceiver::frameFirst(const Candidate& candidate) const {
    const sync::ChirpDetection& chirp = candidate.chirp;
    const SampleTime start = chirp.start +
                             2 * sync::sweepSpacingSamples(geometryOf(candidate.length)) +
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
        oldest =
            std::min(oldest, candidate.ofdm && candidate.first_decided ? candidate.ofdm->keepFrom()
                                                                       : candidate.chirp.start);
    for (const ChirplessBurst& burst : chirpless_)
        oldest = std::min(oldest, burst.keepFrom());
    const SampleTime drop = oldest - history_start_;
    if (drop < keep_) return;
    history_.erase(history_.begin(), history_.begin() + static_cast<std::ptrdiff_t>(drop));
    history_start_ += drop;
}

}  // namespace ultra::rx
