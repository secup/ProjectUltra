#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <utility>

#include "phy/ofdm.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/ofdm_burst_decoder.hpp"
#include "rx/prior_pool.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/cfo_tracker.hpp"

namespace ultra::rx {

namespace {

// A candidate whose chirp starts at or after `from` and whose frame has had no read yet: what an
// expectation set at `from` takes over (RobustReceiver's private Candidate).
template <typename Candidate>
bool unreadSince(const Candidate& candidate, SampleTime from) {
    return candidate.chirp.start >= from && candidate.next_shape == 0 && !candidate.first_decided;
}

}  // namespace

void RobustReceiver::noteAck(const AckEvent& event) {
    if (event.decoded) occupied_.push_back({.start = event.start, .end = event.end});
}

void RobustReceiver::setExpectation(Expectation expected, SampleTime from) {
    // A new epoch: a reception refused under the earlier acceptance belongs to an exchange that
    // ended, and joined with a frame of the next it adds only what their structure shares
    // (docs/design/rx.md). Receptions join only within an epoch.
    // A burst keeps kHeldCopies per place of its window, under either chirp order and at any shape
    // it may come in (Codex on #133: a DownUp burst sized by the UpDown one pushed each member's
    // copy out before its retry).
    assert(burstsAreShapes(expected));  // a burst of no shape the receiver reads is never read
    const auto ofdm = prepareOfdmBurst(expected.ofdm_burst, geometry_, priorPool(expected),
                                       expected.read_budget, formats_.get());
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
    const auto unread = [from](const Candidate& candidate) { return unreadSince(candidate, from); };
    // A short chirp the new expectation no longer names goes, as one found unnamed would.
    if (!expected.short_chirp)
        std::erase_if(candidates_, [&unread](const Candidate& candidate) {
            return unread(candidate) && candidate.length == sync::ChirpLength::Short;
        });
    for (Candidate& candidate : candidates_) {
        if (!unread(candidate)) continue;
        // A short one is read at the new expectation's prior (readShortAt names it: it stayed).
        if (candidate.length == sync::ChirpLength::Short) (void)readShortAt(candidate, expected);
        candidate.expected = expected;
        candidate.epoch = epoch;
        armBurst(candidate, ofdm);  // link may name it after its chirp was found
    }
    // A window keeps only the origins before the new acceptance; the new one's start there
    // (Codex on #360: a window across a call change read the new call's burst at the old key).
    std::erase_if(chirpless_, [from](const ChirplessBurst& burst) {
        return !burst.placed() && burst.window().from >= from;
    });
    for (ChirplessBurst& burst : chirpless_)
        burst.endBefore(from);
    armChirpless(ofdm, expected, from);
    std::erase_if(acceptances_, [&](const ScheduledAcceptance& s) { return s.from >= from; });
    acceptances_.push_back(
        {.from = from, .expected = std::move(expected), .epoch = epoch, .ofdm = ofdm});
}

void RobustReceiver::nameShortChirp(std::optional<sync::CfoPrior> prior, SampleTime from) {
    const auto next = std::ranges::find_if(
        acceptances_, [from](const ScheduledAcceptance& s) { return s.from > from; });
    // Every acceptance retained starts after `from`: the ones in force there were dropped once no
    // chirp could start under them (takeChirps), so the naming's span has passed. The schedule
    // stays: the first retained acceptance is a later exchange's, not the one named.
    if (next == acceptances_.begin()) return;
    const auto in_force = std::prev(next);
    ScheduledAcceptance named = *in_force;  // its epoch and OFDM decoder: the same exchange
    named.from = from;
    named.expected.short_chirp = prior;
    const SampleTime until =
        next == acceptances_.end() ? std::numeric_limits<SampleTime>::max() : next->from;
    const auto taken = [from, until](const Candidate& candidate) {
        return unreadSince(candidate, from) && candidate.chirp.start < until;
    };
    if (!prior)
        std::erase_if(candidates_, [&taken](const Candidate& candidate) {
            return taken(candidate) && candidate.length == sync::ChirpLength::Short;
        });
    for (Candidate& candidate : candidates_) {
        if (!taken(candidate)) continue;
        candidate.expected.short_chirp = prior;
        if (candidate.length != sync::ChirpLength::Short) continue;
        (void)readShortAt(candidate, named.expected);
        armBurst(candidate, named.ofdm);  // its anchor at the new reading
    }
    if (in_force->from == from)
        *in_force = std::move(named);
    else
        acceptances_.insert(next, std::move(named));
}

bool chirplessEligible(const Expectation& expected, const sync::CfoTracker& path_cfo) {
    // Only a window the receiver will search (Codex on #360): what prepareOfdmBurst refuses is
    // never searched.
    if (!expected.ofdm_burst || !isPreparable(*expected.ofdm_burst) ||
        !expected.ofdm_burst->reply_window || *expected.ofdm_burst->geometry != phy::kWideOfdm)
        return false;
    const std::optional<sync::CfoPrior> prior =
        path_cfo.prior(expected.ofdm_burst->reply_window->to);
    return prior && prior->bound_hz <= sync::kChirplessPriorBoundHz;
}

bool RobustReceiver::chirplessEligible(const Expectation& expected) const {
    if (!expected.ofdm_burst || !expected.ofdm_burst->geometry) return false;
    const OfdmBurstExpectation& burst = *expected.ofdm_burst;
    const PriorPath path{.from = burst.from, .to = burst.to, .carriers = burst.geometry->carriers};
    for (const std::shared_ptr<PriorPool>& pool : prior_pools_)
        if (pool && pool->path() == path) return rx::chirplessEligible(expected, pool->cfo());
    return false;
}

std::shared_ptr<PriorPool> RobustReceiver::priorPool(const Expectation& expected) {
    // One pool per call and geometry (prior_pool.hpp): a new path starts a new one.
    if (!expected.ofdm_burst || !expected.ofdm_burst->geometry) return nullptr;
    const OfdmBurstExpectation& burst = *expected.ofdm_burst;
    const PriorPath path{.from = burst.from, .to = burst.to, .carriers = burst.geometry->carriers};
    // A monitor hears a call's two ends, each its own path: the two latest paths keep their pools.
    if (prior_pools_[1] && prior_pools_[1]->path() == path)
        std::swap(prior_pools_[0], prior_pools_[1]);
    if (!prior_pools_[0] || prior_pools_[0]->path() != path) {
        prior_pools_[1] = std::move(prior_pools_[0]);
        prior_pools_[0] = std::make_shared<PriorPool>(path);
    }
    return prior_pools_[0];
}

void RobustReceiver::armBurst(Candidate& candidate,
                              const std::shared_ptr<OfdmBurstDecoder>& decoder) const {
    if (candidate.ofdm) candidate.ahead.clear();
    candidate.ofdm.reset();
    candidate.span_settled = false;
    if (!candidate.ledger && candidate.expected.read_budget)
        candidate.ledger = std::make_shared<ReadLedger>();
    const auto& expected = candidate.expected.ofdm_burst;
    // A short chirp anchors a burst only where the burst's band has one (its places).
    const bool anchors = candidate.length == sync::ChirpLength::Full ||
                         (decoder && decoder->short_places.has_value());
    if (decoder && expected && expected->order == candidate.chirp.order && anchors) {
        candidate.ledger_limits = true;
        candidate.ofdm.emplace(
            decoder,
            OfdmAnchor{.chirp = candidate.chirp,
                       .length = candidate.length,
                       .cfo_span_hz = candidate.cfo_span_hz},
            AnchorClock{.ratio = candidate.clock_ratio, .significant = candidate.clock_significant},
            analytic_.delaySamples(), candidate.ledger);
        return;
    }
    expectBurst(candidate);
}

// A frame shape the chirp's own frame is read as: every shape, but under an OFDM anchor a DATA
// shape only once the descriptor is lost, and only one the expectation lists. A Connect retry or
// Disconnect can have the very same chirp and order as the expected burst; a sender that stepped
// down across the boundary unheard flipped its mark twice (4 -> 3 -> 2) and heads its robust burst
// in the OFDM order (rate.md, The crossing and the connect pick). A heard OFDM burst costs no
// robust DATA read.
bool RobustReceiver::readableUnderAnchor(const Candidate& candidate,
                                         const RobustShape& shape) const {
    if (!candidate.ofdm || !isDataShape(shape.modulation, shape.code)) return true;
    return !candidate.ahead.empty() &&
           candidate.ahead.front().kind == RxEventKind::DescriptorLost &&
           burstShaped(candidate, shape).has_value();
}

// The anchored burst's decisions so far, held until the chirp's own frame is decided: keeps pace
// with the stream while a longer control frame is possible.
void RobustReceiver::readOfdm(Candidate& candidate, bool ended) {
    if (!candidate.ofdm) return;
    // Held against the members' further reads alone: the descriptor's settle whether the chirp
    // heads a control frame at all, and a decoded one saves the whole burst.
    if (candidate.ledger)
        candidate.ledger->expectControls(candidate.ahead.empty()
                                             ? Reservation{}
                                             : controlReads(candidate, candidate.next_shape));
    while (auto event =
               candidate.ofdm->next(history_, static_cast<std::size_t>(history_start_), ended)) {
        candidate.ahead.push_back(std::move(*event));
        decideBurst(candidate);
    }
}

// A decoded frame of the burst (its descriptor or a member) proves the chirp heads it, so no
// control frame or robust burst shares the chirp: its own frame is decided without waiting out
// the longest control (rx.md, Control arbitration), as a robust burst's decoded member decides
// it (readAhead), and the readings held so far were the burst's.
void RobustReceiver::decideBurst(Candidate& candidate) {
    const RxEventKind kind = candidate.ahead.back().kind;
    const bool proven = kind == RxEventKind::DescriptorDecoded || kind == RxEventKind::FrameDecoded;
    if (candidate.ledger && !proven)
        candidate.ledger->expectControls(controlReads(candidate, candidate.next_shape));
    if (candidate.first_decided || !proven) return;
    combiner_.forget(candidate.held);
    candidate.held.clear();
    candidate.first_decided = true;
    if (candidate.ledger) candidate.ledger->expectControls({});
}

// The chirp's own frame refused under an anchor whose descriptor was lost: the robust burst the
// chirp's order names may be on the air with its first member lost (a sender that stepped down
// unheard). Its later members are read at its places beside the anchor's, as a named burst outside
// an anchor follows a lost first member (openBurst).
void RobustReceiver::holdRobustHypothesis(Candidate& candidate) const {
    const std::optional<BurstExpectation>& named = namedBurst(candidate);
    if (!named || named->members < 2 ||
        !isDataShape(named->member.modulation, named->member.code) ||
        !readableUnderAnchor(candidate, named->member))
        return;
    expectBurst(candidate);
    candidate.members = candidate.burst_members;
    candidate.robust_hypothesis = true;
}

// The two readings of the burst until one is proven: an OFDM member decoded drops the robust one
// and its holds; a robust member decoded drops the anchor's readings and opens the robust burst,
// its first frame reported lost as the named shape, then its members as read. A robust burst read
// to its last place with none decoded leaves the anchor's readings. True once decided.
bool RobustReceiver::weighHypotheses(Candidate& candidate, bool ended,
                                     std::vector<RxEvent>& events) {
    const auto decoded = [](const RxEvent& event) {
        return event.kind == RxEventKind::FrameDecoded;
    };
    while (!std::ranges::any_of(candidate.ahead, decoded) &&
           candidate.next_member < candidate.members) {
        std::optional<RxEvent> event = readMember(candidate, ended);
        if (!event) return false;
        const bool proven = decoded(*event);
        candidate.robust_ahead.push_back(std::move(*event));
        if (!proven) continue;
        candidate.robust_hypothesis = false;
        candidate.ofdm.reset();
        candidate.ahead = std::move(candidate.robust_ahead);
        candidate.robust_ahead.clear();
        combiner_.confirm(candidate.held);
        openBurst(candidate, nullptr);
        reportFirstFailed(candidate, events);
        releaseAhead(candidate, events);
        return true;
    }
    dropRobustHypothesis(candidate);
    return true;
}

void RobustReceiver::dropRobustHypothesis(Candidate& candidate) {
    combiner_.forget(candidate.member_held);
    candidate.member_held.clear();
    candidate.robust_ahead.clear();
    candidate.robust_hypothesis = false;
    candidate.members = 1;
}

bool RobustReceiver::advanceOfdm(Candidate& candidate, std::vector<RxEvent>& events) {
    // Until the chirp's own frame is decided (a control's CRC known), neither an event nor a
    // channel reservation may escape.
    if (!candidate.ofdm) return true;  // advance() reads the burst and calls this only when armed
    auto& burst = *candidate.ofdm;
    if (!candidate.first_decided) return false;
    switch (settleSpan(candidate)) {
        case SpanOwner::Undecided:
            return false;
        case SpanOwner::Window:  // read to its end with none decoded: the window reports the span
            candidate.ahead.clear();
            combiner_.confirm(candidate.held);
            return true;
        case SpanOwner::Chirp:
            break;
    }
    for (RxEvent& event : candidate.ahead) {
        if (event.kind == RxEventKind::FrameDecoded ||
            event.kind == RxEventKind::DescriptorDecoded) {
            // A valid descriptor or DATA member rules out the competing control readings.
            if (!candidate.held.empty()) {
                combiner_.forget(candidate.held);
                candidate.held.clear();
            }
            occupied_.push_back({.start = candidate.chirp.start, .end = event.evidence.end});
        }
        events.push_back(std::move(event));
    }
    candidate.ahead.clear();
    if (!burst.done()) return false;
    burst.close();
    combiner_.confirm(candidate.held);  // only a wholly unproven burst has holds left
    return true;
}

// rx.md, OFDM bursts without the anchor: the expectation's reply window searched at the path's
// CFO, from a chirp of the call on (none before: no burst is warm yet), and only from `from`, the
// acceptance's own start.
void RobustReceiver::armChirpless(const std::shared_ptr<OfdmBurstDecoder>& decoder,
                                  const Expectation& expected, SampleTime from) {
    std::optional<ChirplessPlan> plan = chirplessPlan(decoder);
    if (!plan) return;
    plan->window.from = std::max(plan->window.from, from);
    if (plan->window.from > plan->window.to) return;
    const std::optional<sync::CfoPrior> prior = plan->pool->cfo().prior(plan->window.from);
    if (!prior) return;
    chirpless_.emplace_back(
        *plan, *prior, AnchorClock{.ratio = clock_.ratio(), .significant = clock_.significant()},
        analytic_.delaySamples(), expected.read_budget ? std::make_shared<ReadLedger>() : nullptr);
    for (const Candidate& candidate : candidates_)
        if (candidate.ofdm && candidate.span_settled)
            chirpless_.back().dropInside(chirpSpan(candidate));
}

StreamSpan RobustReceiver::chirpSpan(const Candidate& candidate) {
    const SampleTime start = candidate.chirp.start;
    return {.start = start, .end = candidate.ofdm ? candidate.ofdm->burstEnd() : start};
}

// A chirp armed as an OFDM burst and a reply window's structure search may claim one span, and
// neither settles it before a reading is proven (Codex on #360: dropped at the chirp's detection,
// the warm burst behind a chirp later decoded as a control was lost). A frame decoded under the
// chirp proves its burst: the span is the chirp's and every window drops its candidates there.
// Unproven while a window may still read the span, the chirp's events wait (and the window waits
// on the span, ChirpClaims). Read to its end with none decoded, the span is the window's if it
// holds a candidate there (the chirp's events are not reported: no frame is reported twice), else
// the chirp's. A chirp decoded as a robust frame cancels its burst, and the span with it.
RobustReceiver::SpanOwner RobustReceiver::settleSpan(Candidate& candidate) {
    if (candidate.span_settled || !candidate.ofdm) return SpanOwner::Chirp;
    const OfdmBurstReader& anchored = *candidate.ofdm;
    const StreamSpan span = chirpSpan(candidate);
    const bool proven = std::ranges::any_of(candidate.ahead, [](const RxEvent& event) {
        return event.kind == RxEventKind::FrameDecoded ||
               event.kind == RxEventKind::DescriptorDecoded;
    });
    if (!proven) {
        const auto window = [&](auto&& test) { return std::ranges::any_of(chirpless_, test); };
        if (!anchored.done() &&
            window([&](const ChirplessBurst& burst) { return burst.mayRead(span); }))
            return SpanOwner::Undecided;
        if (window([&](const ChirplessBurst& burst) { return burst.holdsCandidateIn(span); }))
            return SpanOwner::Window;
    }
    candidate.span_settled = true;
    for (ChirplessBurst& burst : chirpless_)
        burst.dropInside(span);
    return SpanOwner::Chirp;
}

// Each window's search and reads, after the chirps of this step were taken; a burst's span joins
// the decoded frames once a frame of it decodes (a chirp inside is its payload), and no other
// window reads it (two windows meet only across a cut: an in-flight burst stays the old one's).
void RobustReceiver::advanceChirpless(bool ended, std::vector<RxEvent>& events) {
    std::vector<StreamSpan> held;
    for (const Candidate& candidate : candidates_)
        if (candidate.ofdm && !candidate.span_settled) held.push_back(chirpSpan(candidate));
    const ChirpClaims claims{.through = undetectedFrom(), .held = held};
    std::vector<bool> done(chirpless_.size(), false);
    for (std::size_t i = 0; i < chirpless_.size(); ++i) {
        ChirplessBurst& burst = chirpless_[i];
        done[i] = burst.advance(history_, history_start_, claims, ended, events);
        burst.drainWork(work_);
        const std::optional<StreamSpan> span = burst.takeDecodedSpan();
        if (!span) continue;
        occupied_.push_back({.start = span->start, .end = span->end});
        for (ChirplessBurst& other : chirpless_)
            if (&other != &burst) other.dropInside(*span);
    }
    std::size_t next = 0;
    std::erase_if(chirpless_, [&](const ChirplessBurst&) { return done[next++]; });
}

}  // namespace ultra::rx
