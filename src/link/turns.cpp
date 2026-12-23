#include "link/turns.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <utility>

#include "wire/reply_timing.hpp"

namespace ultra::link {

namespace {

struct TailPlan {
    std::size_t slots;
    SampleTime retry;
};

// Another round after a burst: a burst at its `floor`, its ACK, both turnarounds and the receiver's
// answer envelope.
SampleTime retryCost(RungCode rung, const TailCosts& costs, PeerTiming timing, std::size_t floor) {
    return costs.burst(rung, floor) + costs.ack(rung) + timing.my_deaf_after +
           timing.peer_deaf_after + 2 * wire::kReplyGuard + wire::kMaxAnswerLateness;
}

// The sender and the receiver pricing its first turn share the same choice.
TailPlan planTail(RungCode rung, const TailCosts& costs, PeerTiming timing, TailBounds bounds,
                  LossChain loss) {
    const auto burst = [&costs, rung](std::size_t n) { return costs.burst(rung, n); };
    // A lost burst goes again behind the Full chirp, whatever heads this one.
    const std::size_t again = std::min(costs.floor(rung, bounds.due, false), bounds.window);
    const SampleTime retry = retryCost(rung, costs, timing, again);
    return {.slots = tailSlots(bounds, loss, burst, retry), .retry = retry};
}

}  // namespace

DeliveryCost deliveryCost(std::size_t stream_bytes, const SenderRungs& rungs, std::size_t window,
                          PeerTiming timing, DeliveryInputs inputs) {
    assert(stream_bytes > 0 && window >= 1 && window <= kMaxWindow);
    const MemberOdds member = inputs.member;
    assert(member.loss >= 0.0 && member.loss <= 1.0 && member.resends >= 1.0);
    const RungCode rung = rungs.first;
    const TailCosts& costs = rungs.tail;
    const std::size_t capacity = rungs.capacity(rung);
    assert(capacity > 0);
    // Leave the final frame in the tail even when the stream fills an exact number of windows.
    const std::size_t before_last = (stream_bytes - 1) / capacity;
    const std::size_t full = before_last / window;
    const std::size_t due = before_last % window + 1;
    const TailPlan tail = planTail(
        rung, costs, timing, {.due = due, .window = window, .floor = costs.floor(rung, due, false)},
        MemberLoss{}.chain(window));
    // The caller chooses slots at its own prior. The receiver prices that exact burst using
    // its independent member loss estimate. Only preceding bursts wait for the next turn.
    const LossChain loss{.p = member.loss, .q = member.loss};
    const double retry = member.resends * static_cast<double>(tail.retry);
    // A burst lost whole is taken to have lost its descriptor: a receiver without its count answers
    // from W's end, and the sender waits that out before the resend (DataSender::lateBy).
    const double lost_whole = std::pow(member.loss, static_cast<double>(tail.slots));
    const auto late =
        static_cast<double>(costs.burst(rung, window) - costs.burst(rung, tail.slots));
    double samples = static_cast<double>(costs.burst(rung, tail.slots)) +
                     tailLoss(due, tail.slots, loss) * retry + lost_whole * late;
    // A full burst's retry is its own, whatever the last burst owes.
    const SampleTime full_retry =
        retryCost(rung, costs, timing, std::min(costs.floor(rung, window, false), window));
    if (full > 0)
        samples += static_cast<double>(full) * (static_cast<double>(inputs.full_turn) +
                                                tailLoss(window, window, loss) * member.resends *
                                                    static_cast<double>(full_retry));
    return {.rounds = full + 1, .last_slots = tail.slots, .samples = samples};
}

bool crossesUp(RungCode from, RungCode to) {
    return !isOfdm(from) && isOfdm(to);
}

SenderTurns::SenderTurns(ArqSender& arq, PeerTiming timing, SenderRungs rungs,
                         WindowRule window_for, SampleTime peer_free_at)
    : arq_(arq),
      timing_(timing),
      rung_(rungs.first),
      capacity_(std::move(rungs.capacity)),
      tail_(std::move(rungs.tail)),
      window_for_(std::move(window_for)),
      opening_(rungs.opening),
      free_at_(peer_free_at) {
    arq_.setWindow(window_for_(rung_));
}

std::optional<BurstPlan> SenderTurns::next(SampleTime now, bool alone_short) {
    if (arq_.awaitingAck() || arq_.done() || arq_.failed()) return std::nullopt;
    std::vector<std::uint16_t> seqs = arq_.nextBurst(slotsOfNext(short_chirp_ && alone_short));
    if (seqs.empty()) return std::nullopt;
    in_flight_ = seqs;
    in_flight_epoch_ = arq_.epoch();
    in_flight_whole_ = true;
    window_.reset();
    late_.reset();
    return BurstPlan{.seqs = std::move(seqs),
                     .not_before = std::max(now, free_at_),
                     .rung = rung_,
                     .mark = mark_,
                     .anchor_optional = anchor_optional_,
                     .anchor_deadline = anchor_deadline_,
                     .short_chirp = short_chirp_};
}

std::size_t SenderTurns::slotsOfNext(bool short_chirp) const {
    const std::size_t window = arq_.window();
    const std::optional<std::size_t> due = arq_.tailDue();
    if (!tail_.burst) return window;
    if (!due) return answered_ || !isOfdm(rung_) ? window : std::min(window, opening_);
    const TailBounds bounds{
        .due = *due, .window = window, .floor = tail_.floor(rung_, *due, short_chirp)};
    return planTail(rung_, tail_, timing_, bounds, loss_.chain(window)).slots;
}

void SenderTurns::countLoss(const wire::AckWord& word) {
    // A word of another epoch cannot name the burst's seqs (their members may sit staged), and a
    // burst cut short left members off the air: neither answer measures the air.
    if (word.move_epoch != in_flight_epoch_ || !in_flight_whole_) {
        unsettle();
        return;
    }
    std::vector<bool> known(in_flight_.size());
    std::vector<bool> lost(in_flight_.size());
    for (std::size_t j = 0; j < in_flight_.size(); ++j) {
        const std::uint16_t seq = in_flight_[j];
        // A copied member's outcome is its pieces', not its own, a seq with an unsettled earlier
        // send may have arrived by that one, and one past the word's mask may have arrived: only a
        // seq sent once, and first heard of here, is read.
        known[j] = !arq_.unreported(seq) &&
                   std::count(in_flight_.begin(), in_flight_.end(), seq) == 1 &&
                   std::find(unsettled_.begin(), unsettled_.end(), seq) == unsettled_.end();
        lost[j] = known[j] && arq_.owes(seq);
    }
    loss_.count(known, lost);
    // A seq the word reaches and still owed lost every send so far, one it retired is done: only
    // the sends past its mask stay unsettled.
    unsettle();
    std::erase_if(unsettled_, [this](std::uint16_t seq) { return !arq_.unreported(seq); });
}

void SenderTurns::unsettle() {
    for (const std::uint16_t seq : in_flight_)
        if (std::find(unsettled_.begin(), unsettled_.end(), seq) == unsettled_.end())
            unsettled_.push_back(seq);
}

SampleTime SenderTurns::peerFreeBound(SampleTime ack_samples) const {
    if (!arq_.awaitingAck()) return free_at_;
    // Sent but its end not yet known: the answer cannot start before the window would open.
    if (!window_) return free_at_;
    return std::max(free_at_,
                    afterLatestAnswer(latestOf(*window_), ack_samples, timing_.peer_deaf_after));
}

std::optional<SampleTime> SenderTurns::readyAt() const {
    if (arq_.awaitingAck() || arq_.done() || arq_.failed()) return std::nullopt;
    return free_at_;
}

ReplyWindow SenderTurns::sent(SampleTime end, std::optional<SampleTime> w_end) {
    assert(arq_.awaitingAck());
    assert(!w_end || *w_end > end);
    window_ = replyWindow(end, timing_.my_deaf_after);
    if (w_end) late_ = replyWindow(*w_end, timing_.my_deaf_after);
    return *window_;
}

bool SenderTurns::acked(const wire::AckWord& word, SampleTime ack_end) {
    if (!arq_.awaitingAck()) {
        fate_ = AckFate::NoWindow;
        return false;  // no window open: another window's event, or a duplicate
    }
    free_at_ = replyNotBefore(ack_end, timing_.peer_deaf_after);
    // Only an applied answer speaks for the next burst's acquisition.
    anchor_optional_ = false;
    short_chirp_ = false;
    if (!arq_.onAck(word)) {
        fate_ = AckFate::Unusable;
        unsettle();
        arq_.onNoAck();  // unusable: the window is closed all the same
        unheard();
        return false;
    }
    countLoss(word);  // a usable mask: before a rung change resets the count
    if (word.rung == rung_) {
        // Our own rung commanded: the receiver holds us at another rung (a tracking receiver never
        // commands the sender's rung), keyed this word from that rung's end, and it landed in our
        // window by the overlap of two rungs' windows. As unheard; its mask still counted.
        fate_ = AckFate::OwnRung;
        unheard();
        return true;
    }
    answered_ = true;
    fate_ = AckFate::Applied;
    anchor_optional_ = word.anchor_optional;
    short_chirp_ = word.next_short;
    anchor_deadline_ = replyNotBefore(ack_end, timing_.peer_deaf_after) + wire::kMaxAnswerLateness;
    unheard_ = 0;
    stepped_unheard_ = false;
    probation_.reset();
    // The peer heard us and moved the call (a fade at an up step ends in a command back).
    if (word.rung != kNoRung) (void)changeRung(word.rung, MoveCause::Command);
    if (arq_.sendsSpent()) {
        // Answered, yet a frame never arrived: the rung does not carry, and bursts that bring a
        // frame or two never make two unheard turns. The answer named the next burst's
        // acquisition and chirp for a rung this one leaves.
        anchor_optional_ = false;
        short_chirp_ = false;
        stepDown(MoveCause::SendsSpent);
    }
    return true;
}

bool SenderTurns::changeRung(RungCode rung, MoveCause cause) {
    const std::size_t window = window_for_(rung);
    move_ = RungMove{
        .cause = cause, .requested = rung, .accepted = false, .rung = rung_, .epoch = arq_.epoch()};
    if (capacity_ && capacity_(rung) != capacity_(rung_)) {
        if (!arq_.recut(capacity_(rung), window)) return false;
    } else {
        arq_.setWindow(window);
    }
    // The mark is the robust rungs' (link.md, Rung changes): between OFDM rungs the burst's
    // descriptor names the rung, and the chirp's order stays.
    if (!isOfdm(rung_) || !isOfdm(rung)) mark_ = !mark_;
    probation_ = crossesUp(rung_, rung) ? std::optional<RungCode>(rung_) : std::nullopt;
    rung_ = rung;
    unheard_ = 0;
    // The frames' sends at the old rung say nothing about the new one, nor its member loss.
    arq_.freshSends();
    loss_.reset();
    move_->accepted = true;
    move_->rung = rung_;
    move_->epoch = arq_.epoch();
    return true;
}

void SenderTurns::unheard() {
    // No usable answer twice in a row: no command can reach this sender, so it steps down one
    // rung on its own (link.md, Timeouts and failure), from the lowest OFDM rung across to rung 3
    // and on to the slowest. Its flipped mark tells the receiver, which tries every robust data
    // shape. On probation one window is enough, and the step goes back to the rung it left.
    ++unheard_;
    if (probation_) {
        (void)changeRung(*probation_, MoveCause::Unheard);
        return;
    }
    if (unheard_ >= kUnheardTurnsToStepDown)
        stepDownUnheard();
    else if (arq_.sendsSpent())
        stepDown(MoveCause::SendsSpent);
}

// The first step is one rung. Unheard there as well, the OFDM rungs below it are not tried one by
// one: each costs two whole turns, and the epoch bound refuses a fourth unconfirmed change. The
// last change that bound allows goes to the robust rungs too, whatever used the others.
void SenderTurns::stepDownUnheard() {
    const bool last_change = arq_.openEpochs() + 1 == kMaxOpenEpochs;
    if (isOfdm(rung_) && (stepped_unheard_ || last_change))
        (void)changeRung(kRobustRungCodes.back(), MoveCause::Unheard);
    else
        stepDown(MoveCause::Unheard);
    stepped_unheard_ = true;
}

void SenderTurns::stepDown(MoveCause cause) {
    if (rung_ == kRungs.front().code) return;
    (void)changeRung(RungCode{static_cast<std::uint8_t>(rung_.value - 1)}, cause);
}

void SenderTurns::missed(SampleTime ack_samples) {
    assert(window_.has_value());  // sent() reported the burst's end first
    if (!window_ || !arq_.awaitingAck()) return;
    const ReplyWindow window = latestOf(*window_);
    anchor_optional_ = false;
    short_chirp_ = false;
    unsettle();
    arq_.onNoAck();
    unheard();
    // An ACK keyed at the window's latest start may have failed its check: its sender is deaf
    // until its announced deaf-after past that ACK's end.
    free_at_ = afterLatestAnswer(window, ack_samples, timing_.peer_deaf_after);
}

AckPlan planAck(const ArqReceiver& arq, SampleTime burst_end, const PeerTiming& timing,
                RungCode rung, wire::DriveAdvice drive) {
    return AckPlan{.word = arq.ack(rung, drive),
                   .not_before = replyNotBefore(burst_end, timing.peer_deaf_after)};
}

}  // namespace ultra::link
