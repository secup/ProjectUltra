#include "link/turns.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

namespace ultra::link {

SenderTurns::SenderTurns(ArqSender& arq, PeerTiming timing, RungCode first, RungShapes shapes,
                         SampleTime peer_free_at)
    : arq_(arq), timing_(timing), rung_(first), shapes_(std::move(shapes)), free_at_(peer_free_at) {
    arq_.setWindow(shapes_.window(rung_));
}

std::optional<BurstPlan> SenderTurns::next(SampleTime now) {
    if (arq_.awaitingAck() || arq_.done() || arq_.failed()) return std::nullopt;
    std::vector<std::uint16_t> seqs = arq_.nextBurst();
    if (seqs.empty()) return std::nullopt;
    window_.reset();
    return BurstPlan{.seqs = std::move(seqs),
                     .not_before = std::max(now, free_at_),
                     .rung = rung_,
                     .mark = mark_};
}

ReplyWindow SenderTurns::sent(SampleTime end) {
    assert(arq_.awaitingAck());
    window_ = replyWindow(end, timing_.my_deaf_after);
    if (unconfirmed_from_) {
        const SampleTime start = end - shapes_.length(rung_);
        const SampleTime old_end = start + shapes_.length(*unconfirmed_from_);
        window_->latest =
            std::max(window_->latest, replyWindow(old_end, timing_.my_deaf_after).latest);
    }
    return *window_;
}

void SenderTurns::acked(const wire::AckWord& word, SampleTime ack_end) {
    if (!arq_.awaitingAck()) return;  // no window open: another window's event, or a duplicate
    free_at_ = replyNotBefore(ack_end, timing_.peer_deaf_after);
    if (!arq_.onAck(word)) {
        arq_.onNoAck();  // unusable: the window is closed all the same
        return;
    }
    // The receiver repeats a command until a member decodes at it: a word that no longer
    // carries the rung we switched to confirms the switch.
    if (unconfirmed_from_ && word.rung != rung_) unconfirmed_from_.reset();
    if (word.rung != kNoRung && word.rung != rung_) {
        unconfirmed_from_ = rung_;
        rung_ = word.rung;
        mark_ = !mark_;
        arq_.setWindow(shapes_.window(rung_));
    }
}

void SenderTurns::missed(SampleTime ack_samples) {
    assert(window_.has_value());  // sent() reported the burst's end first
    if (!window_ || !arq_.awaitingAck()) return;
    arq_.onNoAck();
    // An ACK keyed at the window's latest start may have failed its check: its sender is deaf
    // until its announced deaf-after past that ACK's end.
    free_at_ = replyNotBefore(window_->latest + ack_samples, timing_.peer_deaf_after);
}

AckPlan planAck(const ArqReceiver& arq, SampleTime burst_end, const PeerTiming& timing,
                RungCode rung, wire::DriveAdvice drive) {
    return AckPlan{.word = arq.ack(rung, drive),
                   .not_before = replyNotBefore(burst_end, timing.peer_deaf_after)};
}

}  // namespace ultra::link
