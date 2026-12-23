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

bool held(const ChirpClaims& claims, SampleTime at) {
    return std::ranges::any_of(claims.held, [at](StreamSpan span) { return inside(span, at); });
}

}  // namespace

ChirplessBurst::ChirplessBurst(ChirplessPlan plan, sync::CfoPrior prior, AnchorClock clock,
                               std::size_t filter_delay, std::shared_ptr<ReadLedger> ledger)
    : plan_(std::move(plan)),
      prior_(prior),
      clock_(clock),
      delay_(filter_delay),
      ledger_(std::move(ledger)),
      scan_(*plan_.search, analytic(plan_.window.from), analytic(plan_.window.to)) {}

SampleTime ChirplessBurst::analytic(SampleTime at) const {
    return at + static_cast<SampleTime>(delay_);
}

SampleTime ChirplessBurst::input(SampleTime at) const {
    return at - static_cast<SampleTime>(delay_);
}

bool ChirplessBurst::unheaded(const Found& found, const ChirpClaims& claims, bool ended) const {
    const SampleTime at = input(found.candidate.origin);
    return ended || (claims.through > at && !held(claims, at));
}

// The second hypothesis puts the descriptor one descriptor before the candidate: the window's start
// is the earliest a descriptor may start, so that one must start inside it too (member 0 near the
// window's start backdated the burst before it).
bool ChirplessBurst::zeroInWindow(SampleTime origin) const {
    const double descriptor = clock_.ratio * static_cast<double>(plan_.places.memberStart(0));
    return static_cast<double>(input(origin)) - descriptor >=
           static_cast<double>(plan_.window.from);
}

OfdmBurstReader ChirplessBurst::reader(SampleTime origin, bool member_zero) const {
    return {plan_.decoder,
            StructureOrigin{.first = origin, .prior = prior_, .member_zero = member_zero}, clock_,
            delay_, ledger_};
}

bool ChirplessBurst::advance(std::span<const dsp::Complex> history, SampleTime history_start,
                             const ChirpClaims& claims, bool ended, std::vector<RxEvent>& events) {
    if (done_) return true;
    if (!burst_) {  // once placed, the burst is read and the window no longer searched
        search(history, history_start, ended);
        readCandidates(history, history_start, claims, ended, events);
    }
    // The hypotheses once the window is searched and every candidate was refused as the
    // descriptor, and once a chirp that would head the earliest has been reported (and its burst
    // dropped here).
    const bool refused = std::ranges::all_of(found_, [](const Found& found) {
        return found.verdict && found.verdict->kind != RxEventKind::DescriptorDecoded;
    });
    if (!burst_ && scan_.complete() && refused) {
        if (found_.empty()) {
            done_ = true;
            return true;
        }
        if (!unheaded(found_.front(), claims, ended)) return false;
        if (!weighHypotheses(history, history_start, ended, events)) return false;
    }
    if (burst_) readBurst(*burst_, history, history_start, ended, events);
    return done_;
}

// The window searched block by block (sync::LtsWindowScan); a candidate inside a chirp-found
// burst is that burst's.
void ChirplessBurst::search(std::span<const dsp::Complex> history, SampleTime history_start,
                            bool ended) {
    std::vector<sync::LtsCandidate> fresh;
    scan_.advance(history, history_start, prior_.hz, fresh);
    if (ended) scan_.finish();
    for (const sync::LtsCandidate& candidate : fresh) {
        const bool chirped = std::ranges::any_of(
            dropped_, [&](StreamSpan span) { return inside(span, input(candidate.origin)); });
        if (chirped) continue;
        found_.push_back({.candidate = candidate, .reader = std::nullopt, .verdict = std::nullopt});
        ++work_.structure_candidates;
    }
}

// Each candidate in turn, read once as the descriptor (its reader kept, so a refusal is never read
// again). The first accepted places the burst once no chirp can head it (a burst a chirp also found
// was read twice). A candidate in a span a chirp holds waits unread, and every later one with it.
void ChirplessBurst::readCandidates(std::span<const dsp::Complex> history, SampleTime history_start,
                                    const ChirpClaims& claims, bool ended,
                                    std::vector<RxEvent>& events) {
    const auto offset = static_cast<std::size_t>(history_start);
    for (Found& found : found_) {
        if (held(claims, input(found.candidate.origin))) return;
        if (!found.verdict) {
            if (!found.reader) ++work_.structure_reads;
            OfdmBurstReader& read =
                found.reader ? *found.reader
                             : found.reader.emplace(reader(found.candidate.origin, false));
            found.verdict = read.next(history, offset, ended);
            if (!found.verdict) return;  // its samples are still to come
            const std::size_t attempts = read.lastAttempts();
            work_.structure_primaries += attempts > 0 ? 1 : 0;
            work_.structure_retries += attempts > 0 ? attempts - 1 : 0;
        }
        if (!found.reader || found.verdict->kind != RxEventKind::DescriptorDecoded) continue;
        if (!unheaded(found, claims, ended)) return;
        RxEvent descriptor = std::move(*found.verdict);
        place(std::move(*found.reader));
        emit(std::move(descriptor), events);
        return;
    }
}

// Member 0 under both hypotheses: the second wins only on its CRC alone, and only with its
// descriptor inside the window. The descriptor's event then takes the winner's start and end, so
// every event of the burst names one burst.
bool ChirplessBurst::weighHypotheses(std::span<const dsp::Complex> history,
                                     SampleTime history_start, bool ended,
                                     std::vector<RxEvent>& events) {
    Found& front = found_.front();
    if (!front.reader || !front.verdict) return false;  // read and refused before any hypothesis
    OfdmBurstReader& first = *front.reader;
    RxEvent& refused = *front.verdict;
    const SampleTime origin = front.candidate.origin;
    const auto offset = static_cast<std::size_t>(history_start);
    if (lost_.origin != origin) {  // the earliest was dropped since: its own hypotheses
        lost_ = {};
        lost_.origin = origin;
    }
    const bool zero_possible = zeroInWindow(origin);
    if (!lost_.first_zero) lost_.first_zero = first.next(history, offset, ended);
    if (zero_possible && !lost_.zero) {
        lost_.zero.emplace(reader(origin, true));
        ++work_.structure_hypotheses;
    }
    if (lost_.zero && !lost_.zero_zero) lost_.zero_zero = lost_.zero->next(history, offset, ended);
    if (!lost_.first_zero || (zero_possible && !lost_.zero_zero)) return false;
    OfdmBurstReader* winner = &first;
    RxEvent* zero_event = &*lost_.first_zero;
    if (lost_.zero && lost_.zero_zero && lost_.zero_zero->kind == RxEventKind::FrameDecoded &&
        lost_.first_zero->kind != RxEventKind::FrameDecoded) {
        winner = &*lost_.zero;
        zero_event = &*lost_.zero_zero;
    }
    RxEvent descriptor = std::move(refused);
    RxEvent member_zero = std::move(*zero_event);
    const OfdmBurstReader& placed = place(std::move(*winner));
    const SampleTime shift = placed.burstStart() - descriptor.evidence.start;
    descriptor.evidence.start += shift;
    descriptor.evidence.end += shift;
    descriptor.burst_end = placed.burstEnd();
    emit(std::move(descriptor), events);
    emit(std::move(member_zero), events);
    return true;
}

OfdmBurstReader& ChirplessBurst::place(OfdmBurstReader&& burst) {
    OfdmBurstReader& placed = burst_.emplace(std::move(burst));
    found_.clear();
    lost_ = {};
    return placed;
}

void ChirplessBurst::readBurst(OfdmBurstReader& burst, std::span<const dsp::Complex> history,
                               SampleTime history_start, bool ended, std::vector<RxEvent>& events) {
    while (!burst.done()) {
        auto event = burst.next(history, static_cast<std::size_t>(history_start), ended);
        if (!event) return;
        emit(std::move(*event), events);
    }
    events.back().last = true;  // the burst's last event, emitted in this call
    burst.close();
    events.back().path_cfo = burst.pathCfo();
    done_ = true;
}

void ChirplessBurst::emit(RxEvent event, std::vector<RxEvent>& events) {
    if (event.kind == RxEventKind::FrameDecoded || event.kind == RxEventKind::DescriptorDecoded)
        placed_ = true;
    events.push_back(std::move(event));
}

void ChirplessBurst::dropInside(StreamSpan span) {
    if (burst_) return;  // placed after every chirp before it: a chirp inside is its payload
    dropped_.push_back(span);
    std::erase_if(found_,
                  [&](const Found& found) { return inside(span, input(found.candidate.origin)); });
    dropLost();
}

bool ChirplessBurst::mayRead(StreamSpan span) const {
    return !done_ && !burst_ && span.start <= plan_.window.to && span.end > plan_.window.from;
}

bool ChirplessBurst::holdsCandidateIn(StreamSpan span) const {
    return !burst_ && std::ranges::any_of(found_, [&](const Found& found) {
        return inside(span, input(found.candidate.origin));
    });
}

void ChirplessBurst::endBefore(SampleTime at) {
    if (burst_) return;
    plan_.window.to = std::min(plan_.window.to, at - 1);
    scan_.endBefore(analytic(at));
    // Pending candidates take the scan's rule for future ones (sync::beforeCut).
    std::erase_if(found_, [&](const Found& found) {
        return !sync::beforeCut(found.candidate, analytic(at));
    });
    dropLost();
}

// The hypotheses of a candidate no longer in the window end with it, and the copies they offered.
void ChirplessBurst::dropLost() {
    if (found_.empty() || lost_.origin != found_.front().candidate.origin) lost_ = {};
}

std::optional<StreamSpan> ChirplessBurst::takeDecodedSpan() {
    if (!placed_ || span_taken_ || !burst_) return std::nullopt;
    span_taken_ = true;
    return StreamSpan{.start = burst_->burstStart(), .end = burst_->burstEnd()};
}

// The window's start is the earliest a descriptor may start, under either hypothesis.
SampleTime ChirplessBurst::pendingFrom() const {
    if (done_) return std::numeric_limits<SampleTime>::max();
    if (burst_) return burst_->burstStart();
    return plan_.window.from;
}

SampleTime ChirplessBurst::keepFrom() const {
    SampleTime oldest = std::numeric_limits<SampleTime>::max();
    if (done_) return oldest;
    if (burst_) return burst_->keepFrom();
    if (!scan_.complete()) oldest = scan_.keepFrom();
    // Both hypotheses start at the earliest candidate, read from a symbol before it at most.
    if (!found_.empty())
        oldest = std::min(oldest, found_.front().candidate.origin -
                                      static_cast<SampleTime>(phy::symbolSamples(*plan_.geometry)));
    for (const Found& found : found_)
        if (found.reader) oldest = std::min(oldest, found.reader->keepFrom());
    if (lost_.zero) oldest = std::min(oldest, lost_.zero->keepFrom());
    return oldest;
}

void ChirplessBurst::drainWork(DecodeWork& work) {
    work += work_;
    work_ = {};
}

}  // namespace ultra::rx
