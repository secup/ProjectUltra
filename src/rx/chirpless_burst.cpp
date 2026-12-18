#include "rx/chirpless_burst.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "phy/ofdm.hpp"

namespace ultra::rx {

namespace {

bool inside(StreamSpan span, SampleTime at) {
    return at >= span.start && at < span.end;
}

}  // namespace

ChirplessBurst::ChirplessBurst(ChirplessPlan plan, sync::CfoPrior prior, AnchorClock clock,
                               std::size_t filter_delay, std::shared_ptr<ReadLedger> ledger)
    : plan_(std::move(plan)),
      prior_(prior),
      clock_(clock),
      delay_(filter_delay),
      ledger_(std::move(ledger)),
      searched_(plan_.window.from + static_cast<SampleTime>(filter_delay) - 1) {}

SampleTime ChirplessBurst::analytic(SampleTime at) const {
    return at + static_cast<SampleTime>(delay_);
}

SampleTime ChirplessBurst::input(SampleTime at) const {
    return at - static_cast<SampleTime>(delay_);
}

bool ChirplessBurst::searched() const {
    return searched_ >= analytic(plan_.window.to);
}

OfdmBurstReader ChirplessBurst::reader(SampleTime origin, bool member_zero) const {
    return {plan_.decoder,
            StructureOrigin{.first = origin, .prior = prior_, .member_zero = member_zero}, clock_,
            delay_, ledger_};
}

bool ChirplessBurst::advance(std::span<const dsp::Complex> history, SampleTime history_start,
                             SampleTime chirps_through, bool ended, std::vector<RxEvent>& events) {
    if (done_) return true;
    search(history, history_start, ended);
    if (!burst_) readCandidates(history, history_start, ended, events);
    // The hypotheses once every candidate was refused as the descriptor, and once a chirp that
    // would head the earliest has been reported (and its burst dropped here).
    if (!burst_ && searched() && !reading_ && next_ >= found_.size()) {
        if (found_.empty()) {
            done_ = true;
            return true;
        }
        if (!ended && chirps_through <= input(found_.front().origin)) return false;
        if (!weighHypotheses(history, history_start, ended, events)) return false;
    }
    if (burst_) readBurst(*burst_, history, history_start, ended, events);
    return done_;
}

// The window searched block by block: each call re-reads two pairs before what the last decided,
// so a cluster or its ghost across the boundary is judged whole, and keeps only the peaks past it.
void ChirplessBurst::search(std::span<const dsp::Complex> history, SampleTime history_start,
                            bool ended) {
    if (searched()) return;
    const SampleTime context = 2 * static_cast<SampleTime>(plan_.search->pairSamples());
    const SampleTime from = analytic(plan_.window.from);
    const SampleTime begin = std::max(history_start, std::max(from, searched_ + 1) - context);
    const SampleTime end = history_start + static_cast<SampleTime>(history.size());
    if (begin < end) {
        const sync::LtsFind find =
            plan_.search->find(history.subspan(static_cast<std::size_t>(begin - history_start)),
                               begin, prior_.hz, from, analytic(plan_.window.to));
        for (const sync::LtsCandidate& candidate : find.candidates) {
            const bool chirped = std::ranges::any_of(
                dropped_, [&](StreamSpan span) { return inside(span, input(candidate.origin)); });
            if (candidate.peak > searched_ && !chirped) found_.push_back(candidate);
        }
        searched_ = std::max(searched_, find.decided_through);
    }
    if (ended) searched_ = std::max(searched_, analytic(plan_.window.to));
}

// Each candidate in turn as the descriptor; the first accepted places the burst. The earliest's
// reader stays, its descriptor refused, for the first hypothesis.
void ChirplessBurst::readCandidates(std::span<const dsp::Complex> history, SampleTime history_start,
                                    bool ended, std::vector<RxEvent>& events) {
    while (next_ < found_.size()) {
        if (!reading_) reading_.emplace(reader(found_[next_].origin, false));
        auto verdict = reading_->next(history, static_cast<std::size_t>(history_start), ended);
        if (!verdict) return;
        if (verdict->kind == RxEventKind::DescriptorDecoded) {
            burst_ = std::move(reading_);
            reading_.reset();
            lost_ = {};
            emit(std::move(*verdict), events);
            return;
        }
        if (next_ == 0)
            lost_ = {.first = std::move(reading_),
                     .lost = std::move(verdict),
                     .zero = std::nullopt,
                     .first_zero = std::nullopt,
                     .zero_zero = std::nullopt,
                     .origin = found_.front().origin};
        reading_.reset();
        ++next_;
    }
}

// Member 0 under both hypotheses: the second wins only on its CRC alone. The descriptor's event
// then takes the winner's start and end, so every event of the burst names one burst.
bool ChirplessBurst::weighHypotheses(std::span<const dsp::Complex> history,
                                     SampleTime history_start, bool ended,
                                     std::vector<RxEvent>& events) {
    const SampleTime origin = found_.front().origin;
    const auto offset = static_cast<std::size_t>(history_start);
    if (!lost_.first || lost_.origin != origin) {  // the earliest was dropped since it was read
        lost_ = Hypotheses{};
        lost_.first.emplace(reader(origin, false));
        lost_.origin = origin;
    }
    OfdmBurstReader& first = *lost_.first;
    if (!lost_.lost) lost_.lost = first.next(history, offset, ended);
    if (!lost_.lost) return false;
    if (lost_.lost->kind == RxEventKind::DescriptorDecoded) {  // only a re-read that ended
        burst_ = std::move(lost_.first);
        emit(std::move(*lost_.lost), events);
        lost_ = {};
        return true;
    }
    if (!lost_.zero) lost_.zero.emplace(reader(origin, true));
    OfdmBurstReader& zero = *lost_.zero;
    if (!lost_.first_zero) lost_.first_zero = first.next(history, offset, ended);
    if (!lost_.zero_zero) lost_.zero_zero = zero.next(history, offset, ended);
    if (!lost_.first_zero || !lost_.zero_zero) return false;
    const bool second = lost_.zero_zero->kind == RxEventKind::FrameDecoded &&
                        lost_.first_zero->kind != RxEventKind::FrameDecoded;
    const OfdmBurstReader& winner = burst_.emplace(std::move(second ? zero : first));
    RxEvent descriptor = std::move(*lost_.lost);
    const SampleTime shift = winner.burstStart() - descriptor.evidence.start;
    descriptor.evidence.start += shift;
    descriptor.evidence.end += shift;
    descriptor.burst_end = winner.burstEnd();
    RxEvent member_zero = std::move(second ? *lost_.zero_zero : *lost_.first_zero);
    lost_ = {};
    emit(std::move(descriptor), events);
    emit(std::move(member_zero), events);
    return true;
}

void ChirplessBurst::readBurst(OfdmBurstReader& burst, std::span<const dsp::Complex> history,
                               SampleTime history_start, bool ended, std::vector<RxEvent>& events) {
    while (!burst.done()) {
        auto event = burst.next(history, static_cast<std::size_t>(history_start), ended);
        if (!event) return;
        emit(std::move(*event), events);
    }
    events.back().last = true;  // the burst's last event, emitted in this call
    burst.teachCfo();
    done_ = true;
}

void ChirplessBurst::emit(RxEvent event, std::vector<RxEvent>& events) {
    if (event.kind == RxEventKind::FrameDecoded || event.kind == RxEventKind::DescriptorDecoded)
        placed_ = true;
    events.push_back(std::move(event));
}

void ChirplessBurst::dropInside(StreamSpan span) {
    if (burst_) return;  // placed by its own descriptor or member 0: a chirp inside is payload
    dropped_.push_back(span);
    const auto before = found_.begin() + static_cast<std::ptrdiff_t>(next_);
    const auto gone = [&](const sync::LtsCandidate& c) { return inside(span, input(c.origin)); };
    next_ -= static_cast<std::size_t>(std::count_if(found_.begin(), before, gone));
    if (reading_ && next_ < found_.size() && gone(found_[next_])) reading_.reset();
    std::erase_if(found_, gone);
}

std::optional<StreamSpan> ChirplessBurst::takeDecodedSpan() {
    if (!placed_ || span_taken_ || !burst_) return std::nullopt;
    span_taken_ = true;
    return StreamSpan{.start = burst_->burstStart(), .end = burst_->burstEnd()};
}

// Until it is placed, the second hypothesis may put the burst's start a descriptor before the
// window's.
SampleTime ChirplessBurst::pendingFrom() const {
    if (done_) return std::numeric_limits<SampleTime>::max();
    if (burst_) return burst_->burstStart();
    const double descriptor = clock_.ratio * static_cast<double>(plan_.places.memberStart(0));
    return plan_.window.from - static_cast<SampleTime>(std::ceil(descriptor));
}

SampleTime ChirplessBurst::keepFrom() const {
    SampleTime oldest = std::numeric_limits<SampleTime>::max();
    if (done_) return oldest;
    if (burst_) return burst_->keepFrom();
    if (!searched())
        oldest = std::max(analytic(plan_.window.from), searched_ + 1) -
                 static_cast<SampleTime>(2 * plan_.search->pairSamples());
    // Both hypotheses start at the earliest candidate, read from a symbol before it at most.
    if (!found_.empty())
        oldest = std::min(oldest, found_.front().origin -
                                      static_cast<SampleTime>(phy::symbolSamples(*plan_.geometry)));
    for (const auto* read : {&reading_, &lost_.first, &lost_.zero})
        if (*read) oldest = std::min(oldest, (*read)->keepFrom());
    return oldest;
}

}  // namespace ultra::rx
