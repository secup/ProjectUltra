#include "rx/ofdm_burst_reader.hpp"

#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <utility>

#include "base/units.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/copy_combiner.hpp"
#include "rx/ofdm_burst_decoder.hpp"
#include "rx/ofdm_cfo_reading.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp_level.hpp"

namespace ultra::rx {

namespace {

// The burst's places after an anchor of `length`: a short anchor only on a decoder that has them
// (RobustReceiver::armBurst checks).
const sync::OfdmBurstPlaces* anchoredPlaces(const OfdmBurstDecoder& decoder,
                                            sync::ChirpLength length) {
    if (length == sync::ChirpLength::Short && decoder.short_places) return &*decoder.short_places;
    assert(length == sync::ChirpLength::Full);
    return &decoder.places;
}

// What an anchor's frames are read at: its CFO, within the span it was read over, else its
// chirp's phantom bound.
sync::CfoPrior anchorPrior(const OfdmAnchor& anchor, const sync::ChirpGeometry& chirp) {
    return {.hz = anchor.chirp.cfo_hz,
            .bound_hz = anchor.cfo_span_hz.value_or(sync::phantomBoundHz(chirp)),
            .certified = false};
}

}  // namespace

OfdmBurstReader::OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder,
                                 const OfdmAnchor& anchor, AnchorClock clock,
                                 std::size_t filter_delay, std::shared_ptr<ReadLedger> ledger)
    : decoder_(std::move(decoder)),
      pool_(decoder_->pool),
      layout_(anchoredPlaces(*decoder_, anchor.length)),
      anchor_(anchor.chirp),
      anchor_length_(anchor.length),
      prior_(anchorPrior(anchor, anchorChirp())),
      order_(anchor.chirp.order),
      start_(sync::chirpStartAtRatio(anchor.chirp, anchorChirp(), clock.ratio)),
      ratio_(clock.ratio),
      advance_(clock.significant ? phy::centredAdvance(decoder_->front.geometry())
                                 : phy::defaultOfdmAdvance(decoder_->front.geometry())),
      delay_(filter_delay),
      ledger_(decoder_->budget ? std::move(ledger) : nullptr) {
    if (decoder_->placement && !clock.significant) line_.emplace(static_cast<double>(advance_));
    if (decoder_->placement)
        placed_ = false;
    else
        startFrame();
}

// The candidate's origin is in analytic samples; the places count from the burst's first sample,
// one descriptor before member 0 under the second hypothesis.
OfdmBurstReader::OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder,
                                 const StructureOrigin& origin, AnchorClock clock,
                                 std::size_t filter_delay, std::shared_ptr<ReadLedger> ledger)
    : decoder_(std::move(decoder)),
      pool_(decoder_->pool),
      layout_(&decoder_->chirpless),
      prior_(origin.prior),
      order_(decoder_->expected.order),
      start_(
          static_cast<double>(origin.first) - static_cast<double>(filter_delay) -
          (origin.member_zero ? clock.ratio * static_cast<double>(layout_->memberStart(0)) : 0.0)),
      ratio_(clock.ratio),
      advance_(clock.significant ? phy::centredAdvance(decoder_->front.geometry())
                                 : phy::defaultOfdmAdvance(decoder_->front.geometry())),
      delay_(filter_delay),
      ledger_(decoder_->budget ? std::move(ledger) : nullptr) {
    if (origin.member_zero) {
        rung_ = decoder_->expected.settled_rung;
        accepts_ = decoder_->expected.accepts;
    }
    startFrame();
}

bool OfdmBurstReader::done() const {
    return member_ == members_;
}

double OfdmBurstReader::place(std::size_t samples) const {
    // Convert each absolute place once. A lost frame cannot move later slots.
    return start_ + ratio_ * static_cast<double>(samples);
}

SampleTime OfdmBurstReader::frameEnd() const {
    return static_cast<SampleTime>(std::ceil(place(layout_->memberStart(rung_ ? member_ + 1 : 0))));
}

// rx.md, Read budget: what this frame's reads may spend after its last sample, when the answer
// needs the burst's last member read by its end + decode_bound: the decoded descriptor's last
// member, or the window's last place when the descriptor was lost.
std::optional<SampleTime> OfdmBurstReader::readBudget() const {
    const std::optional<ReadBudget>& budget = decoder_->budget;
    if (!budget) return std::nullopt;
    return frameBudget(*budget, burstEnd() - frameHeard());
}

// The primaries of frame `frame` on (0 the descriptor, k + 1 member k), each one read at its
// frame's end, and the burst's deadline: its last place's end plus decode_bound.
Reservation OfdmBurstReader::primariesFrom(std::size_t frame) const {
    const std::optional<ReadBudget>& budget = decoder_->budget;
    if (!budget) return {};
    const SampleTime deadline = burstEnd() + budget->decode_bound;
    Reservation reserved;
    for (std::size_t k = frame; k <= members_; ++k)
        reserved.push_back({.ready = heardBy(layout_->memberStart(k)),
                            .cost = budget->ofdm.read,
                            .deadline = deadline});
    return reserved;
}

Reservation OfdmBurstReader::pending() const {
    if (!ledger_ || done()) return {};
    const std::size_t frame = rung_ ? member_ + 1 : 0;
    const bool waiting = !placed_ || (reader_ && reader_->awaitingPrimary());
    return primariesFrom(waiting ? frame : frame + 1);
}

bool OfdmBurstReader::settlePlace(const sync::LtsPlacement& placement,
                                  std::span<const dsp::Complex> stream, std::size_t offset,
                                  bool finish) {
    const double predicted = heardFirst();
    const auto from = static_cast<SampleTime>(offset);
    if (!finish && from + static_cast<SampleTime>(stream.size()) < placement.readyAt(predicted))
        return false;
    // The window absorbs a start up to its advance late; one later moves to its first arrival.
    if (const auto arrival = placement.firstArrival(stream, from, predicted, prior_.hz)) {
        const double heard = static_cast<double>(*arrival);
        if (!rung_ && predicted - heard > static_cast<double>(advance_))
            start_ += heard - predicted;
        const double nominal = place(frameFirst()) + static_cast<double>(delay_);
        if (line_) line_->add(static_cast<double>(frameFirst()), heard - nominal);
    }
    placed_ = true;
    startFrame();
    return true;
}

std::size_t OfdmBurstReader::frameFirst() const {
    return rung_ ? layout_->memberStart(member_) : layout_->anchor_samples;
}

double OfdmBurstReader::heardFirst() const {
    const double nominal = place(frameFirst()) + static_cast<double>(delay_);
    return line_ ? nominal + line_->at(static_cast<double>(frameFirst())) : nominal;
}

SampleTime OfdmBurstReader::frameHeard() const {
    return heardBy(layout_->memberStart(rung_ ? member_ + 1 : 0));
}

SampleTime OfdmBurstReader::heardBy(std::size_t samples) const {
    const double late = line_ ? std::max(0.0, line_->at(static_cast<double>(samples))) : 0.0;
    return static_cast<SampleTime>(std::ceil(place(samples) + late));
}

void OfdmBurstReader::startFrame() {
    const auto& g = decoder_->front.geometry();
    if (rung_ && pool_ && !copies_)
        copies_ = std::make_unique<BurstCopies>(pool_->copies(),
                                                FrameCut{.rung = *rung_, .epoch = epoch_});
    if (copies_) copies_->begin({static_cast<SampleTime>(place(frameFirst())), frameEnd()});
    const double ratio = ratio_ + (line_ ? line_->slope() : 0.0);
    const OfdmOrigin origin{.first = heardFirst(),
                            .stride = ratio * static_cast<double>(phy::symbolSamples(g)),
                            .chirp_cfo_hz = prior_.hz,
                            .phantom_bound_hz = prior_.bound_hz,
                            .advance = static_cast<double>(advance_)};
    auto& format = decoder_->format(rung_);
    OfdmCandidate candidate{.tables = &format.tables,
                            .codec = &format.codec,
                            .data_rung = format.rung,
                            .reducer = decoder_->expected.reducer};
    frame_start_ = origin.first;
    const OfdmReadCosts costs = decoder_->budget ? decoder_->budget->ofdm : OfdmReadCosts{};
    first_access_ = ledger_ && (costs.read > 0 || costs.reread > 0);
    const std::optional<phy::PriorEvidence> pooled =
        pool_ ? std::optional(pool_->before(origin.first)) : std::nullopt;
    std::optional<LedgerEntry> entry;
    if (ledger_)
        entry = LedgerEntry{.ledger = ledger_,
                            .ready = frameHeard(),
                            .reserved = primariesFrom(rung_ ? member_ + 2 : 1)};
    if (rung_) {
        reader_.emplace(decoder_->front, std::span(&candidate, 1), origin, accepts_,
                        OfdmReaderOptions{.pooled = pooled,
                                          .budget = readBudget(),
                                          .costs = costs,
                                          .copies = copies_.get(),
                                          .ledger = entry});
    } else {
        candidate.known = {.values = decoder_->head.values, .mask = decoder_->head.mask};
        const auto accepts = [burst = decoder_.get(), anchored = anchor_.has_value()](
                                 std::span<const std::uint8_t> info, const fec::CodeSpec&) {
            return burst->parse(info, anchored).has_value();
        };
        reader_.emplace(
            decoder_->front, std::span(&candidate, 1), origin, accepts,
            OfdmReaderOptions{
                .pooled = pooled, .budget = readBudget(), .costs = costs, .ledger = entry});
    }
}

SampleTime OfdmBurstReader::keepFrom() const {
    if (!rung_ && anchor_) return anchor_->start;  // the descriptor's meter needs the raw anchor
    if (!placed_ && decoder_->placement) return decoder_->placement->needFrom(heardFirst());
    if (reader_) {
        if (const auto first = reader_->earliestNeeded()) return static_cast<SampleTime>(*first);
    }
    if (line_ && decoder_->placement) {
        // The next frame's arrival is searched from before its place on the line.
        const std::size_t next = layout_->memberStart(rung_ ? member_ + 1 : 0);
        const double heard = place(next) + line_->at(static_cast<double>(next));
        return std::min(frameEnd(),
                        decoder_->placement->needFrom(heard + static_cast<double>(delay_)));
    }
    return frameEnd();
}

std::optional<RxEvent> OfdmBurstReader::next(std::span<const dsp::Complex> stream,
                                             std::size_t offset, bool finish) {
    if (done()) return std::nullopt;
    if (!placed_ && decoder_->placement &&
        !settlePlace(*decoder_->placement, stream, offset, finish))
        return std::nullopt;
    // A late chirp report can leave a whole descriptor in the buffer. Its
    // samples are already here, but no work could start before placement.
    // Keep the frame ends and reservations on their original input clock.
    if (first_access_) {
        const auto input = static_cast<SampleTime>(offset) +
                           static_cast<SampleTime>(stream.size()) - static_cast<SampleTime>(delay_);
        ledger_->run(input, 0);
        first_access_ = false;
    }
    if (reader_) {
        decision_ = finish ? reader_->finish(stream, offset) : reader_->advance(stream, offset);
        if (!decision_) return std::nullopt;
        reader_.reset();
    }
    if (!decision_) return std::nullopt;
    if (!finish &&
        static_cast<SampleTime>(offset) + static_cast<SampleTime>(stream.size()) < frameEnd())
        return std::nullopt;
    if (!rung_ && anchor_) {
        const sync::ChirpPlace anchor{
            .start = static_cast<double>(anchor_->start) - static_cast<double>(offset) +
                     anchor_->start_fraction + static_cast<double>(delay_),
            .cfo_hz = anchor_->cfo_hz,
            .order = anchor_->order};
        channel_snr_db_ = sync::chirpChannelSnrDb(stream, anchor, anchorChirp());
    }
    auto event = takeDecision(std::move(*decision_));
    decision_.reset();
    if (done()) return event;
    if (line_)
        placed_ = false;
    else
        startFrame();
    return event;
}

const sync::ChirpGeometry& OfdmBurstReader::anchorChirp() const {
    return sync::ofdmChirp(decoder_->front.geometry(), anchor_length_);
}

SampleTime OfdmBurstReader::burstStart() const {
    return static_cast<SampleTime>(std::floor(start_));
}

SampleTime OfdmBurstReader::burstEnd() const {
    return static_cast<SampleTime>(std::ceil(place(layout_->memberStart(members_))));
}

// A decoded frame's own CFO reading: the CFO its accepted decode was read at (the prior's grid, or
// the corrected one when only that passed its CRC), with its LTS residual's sigma
// (sync::CfoTracker). The prior plus the residual would teach a grid no CRC passed on (frames
// decoded at 7.3 Hz certified 7.33). A frame without a reading adds none.
void OfdmBurstReader::noteCfo(const OfdmDecision& decision) {
    decided_any_ = decided_any_ || (decision.accepted && decision.decode != OfdmDecode::Joined);
    last_attempts_ = decision.fec_attempts;
    if (const std::optional<sync::CfoReading> reading = cfoReading(decision))
        cfo_reads_.push_back(*reading);
}

std::optional<sync::CfoTracker> OfdmBurstReader::pathCfo() const {
    return pool_ ? std::optional(pool_->cfo()) : std::nullopt;
}

void OfdmBurstReader::teachCfo() const {
    if (!decided_any_) return;
    sync::CfoTracker& tracker = pool_->cfo();
    const SampleTime at = burstStart();
    // A short anchor was read at the tracker's own prior: it is no new evidence of where the
    // sender stood, and its phantom bound is four times the full chirp's.
    if (anchor_ && anchor_length_ == sync::ChirpLength::Full)
        tracker.chirp(anchor_->cfo_hz, sync::phantomBoundHz(anchorChirp()), at);
    tracker.accepted(cfo_reads_, at);
}

void OfdmBurstReader::commitPrior(const OfdmDecision& decision, bool accepted) const {
    // A frame's evidence joins the call's pool when the frame was on the air: decoded, or a
    // member the decoded descriptor announced. A failed one counts (left out, the frames a too
    // narrow prior lost could never refute it); a read nothing shows was sent does not (a slot
    // past the burst's end, a chirp that headed another frame: its cells are not this path's).
    if (!pool_ || !decision.prior) return;
    if (!accepted && !(rung_ && member_ < sent_)) return;
    pool_->add(frame_start_, decision.prior->evidence);
}

// A failed member waits for its resend; a decoded one's earlier copies are done. A slot past an
// announced burst's end held no frame.
void OfdmBurstReader::keepCopy(OfdmDecision& decision, std::span<const std::uint8_t> info) {
    if (!copies_) return;
    if (decision.accepted) {
        const fec::Codec& codec = decoder_->format(rung_).codec;
        copies_->decoded(codewordLlrs(codec, info),
                         relatedAgreement(codec.systematicAirBits(), codec.spec().air_bits));
    } else if (!decision.member_llrs.empty() && (sent_ == 0 || member_ < sent_)) {
        copies_->failed(std::move(decision.member_llrs));
    }
    if (member_ + 1 == members_) pool_->copies().offer(*copies_);
}

void OfdmBurstReader::close() {
    if (!pool_ || !rung_) return;
    teachCfo();
    if (copies_) pool_->copies().close(proven_, std::move(*copies_));
    copies_.reset();
}

RxEvent OfdmBurstReader::takeDecision(OfdmDecision decision) {
    const auto& format = decoder_->format(rung_);
    noteCfo(decision);
    const FrameEvidence evidence{.start = burstStart(),
                                 .end = frameEnd(),
                                 .cfo_hz = decision.read_cfo_hz,
                                 .channel_snr_db = channel_snr_db_,
                                 .carrier_snr_db = decision.carrier_snr_db,
                                 .chirp_strength = anchor_ ? anchor_->strength : kOfdmNaN,
                                 .chirp_order = order_,
                                 .bit_information = decision.bit_information,
                                 .clock_ratio = ratio_,
                                 .data_evidence = decision.data_evidence,
                                 .reread_attempted = rung_ && decision.reread_attempted,
                                 .reread_accepted = rung_ && decision.reread_accepted,
                                 .acquired = anchor_ ? Acquired::Chirp : Acquired::Structure,
                                 .chirp_length = anchor_length_,
                                 .cfo_span_hz = cfoSpanHz(decision, prior_)};
    RxEvent event{.kind = decision.accepted ? RxEventKind::FrameDecoded : RxEventKind::FrameFailed,
                  .modulation = format.tables.shape.modulation,
                  .code = format.codec.spec(),
                  .info = std::move(decision.info),
                  .evidence = evidence,
                  .outcome = decision.outcome,
                  .copies = decision.copies,
                  .member = member_};
    if (rung_) {
        commitPrior(decision, decision.accepted.has_value());
        keepCopy(decision, event.info);
        ++member_;
    } else {
        std::optional<FirstBurst> burst;
        if (decision.accepted) burst = decoder_->parse(event.info, anchor_.has_value());
        if (burst) event.descriptor = burst->descriptor;
        if (burst && decoder_->expected.first_contact)
            pool_ = first_pool_ = decoder_->firstPool(burst->from);
        accepts_ = burst ? std::move(burst->accepts) : decoder_->expected.accepts;
        commitPrior(decision, event.descriptor.has_value());
        sent_ = event.descriptor ? event.descriptor->frames : 0;
        // An unknown caller's members open only under its descriptor's key.
        members_ = event.descriptor || !accepts_ ? sent_ : layout_->members;
        event.kind =
            event.descriptor ? RxEventKind::DescriptorDecoded : RxEventKind::DescriptorLost;
        event.burst_end = burstEnd();
        rung_ = event.descriptor ? event.descriptor->rung : decoder_->expected.settled_rung;
        if (event.descriptor) epoch_ = event.descriptor->move_epoch;
    }
    proven_ = proven_ || event.kind == RxEventKind::DescriptorDecoded ||
              event.kind == RxEventKind::FrameDecoded;
    return event;
}

}  // namespace ultra::rx
