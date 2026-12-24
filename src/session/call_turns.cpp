// The turn hand-over's frames and setups (docs/design/link.md, Turn hand-over). Whose turn it is:
// TurnKeeper. What a turn carries, and when: the engine.

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <limits>
#include <variant>

#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "session/turn_keeper.hpp"
#include "wire/control_frame.hpp"

namespace ultra::session {

link::GrantTiming CallControl::grantTiming(SampleTime granter, SampleTime grantee) const {
    return settings_.grant_timing(band_, turn_rung_, granter, grantee);
}

// While the peer sends it asks for this station's Ident as it names itself; a turn it does not take
// asks for nothing.
bool CallControl::namesBeforeGrant(SampleTime next, SampleTime poll) {
    const link::GrantTiming timing =
        settings_.grant_timing(band_, peerRung(), announced_, peer_deaf_after_);
    const SampleTime attempt = longFrameSamples(band_) + link::grantFence(0, timing);
    // The peer answered the last turn. Its callsign, not heard yet, is asked for once a turn.
    const bool again = asked_turn_ != turns_.turn();
    if (!nameDue(next, TurnKeeper::kMaxAttempts * attempt + poll, again)) return false;
    asked_turn_ = turns_.turn();
    nameInCall(next);
    return true;
}

void CallControl::queueWord(wire::TurnWord word, RungCode rung) {
    assert(setup_published_ && settings_.grant_timing);
    const TurnKeeper::Grant grant = word == wire::TurnWord::Grant
                                        ? turns_.nextGrant()
                                        : TurnKeeper::Grant{turns_.turn(), turns_.attempt()};
    const wire::TurnOver body{word, grant.turn, grant.attempt, rung,
                              static_cast<std::uint16_t>(announced_ / kSamplesPerMs)};
    if (queue(ControlJob::TurnOver, {body}, peer_free_at_)) {
        jobs_.back().word = body;
        if (word == wire::TurnWord::Empty) jobs_.back().job.start_by = turns_.replyBy();
    }
}

bool CallControl::wordQueued() const {
    return std::ranges::any_of(jobs_, [](const QueuedJob& q) { return q.word.has_value(); });
}

void CallControl::dropWord() {
    std::erase_if(jobs_, [](const QueuedJob& q) { return q.word.has_value(); });
}

RungCode CallControl::peerRung() const {
    Heard latest{};
    latest.band = band_;
    latest.channel_snr_db = last_peer_snr_db_;
    return connectRung(latest, catalogWaveformMask(band_), kNoRung, 0);
}

// The word is on its way: from here the peer may key, so this station listens under the setup of
// the turn it may key in.
void CallControl::turnTaken(const wire::TurnOver& word) {
    turn_rung_ = word.rung;
    if (word.word == wire::TurnWord::Grant) {
        turns_.grantTaken();
        taken_.back().grant = grantTiming(announced_, peer_deaf_after_);
        publishTurn(DataRole::Receiver, turns_.turn(), word.rung);
    } else {
        turns_.emptyTaken();
        // Behind the last number no turn follows: only another attempt of this one, or the end.
        if (turns_.turn() == std::numeric_limits<std::uint16_t>::max()) return;
        publishTurn(DataRole::Receiver, static_cast<std::uint16_t>(turns_.turn() + 1), word.rung);
    }
}

// Nothing radiated, so nothing is owed for it. The Disconnect that answers a Grant: its peer grants
// the turn again until its attempts run out, and this station stays off all that air. An Empty: the
// grant's next attempt asks again.
void CallControl::skipped(const TakenJob& taken, const Sent& sent) {
    if (taken.kind != ControlJob::Disconnect) return;
    const link::GrantTiming timing = grantTiming(kMaxDeafAfter, announced_);
    const SampleTime attempt = longFrameSamples(taken.band) + link::grantFence(0, timing);
    holdJobsUntil(sent.planned_end + TurnKeeper::kMaxAttempts * attempt);
    identifyIfOwed();
}

// Its report. A call that ended since still owes the grantee the air it was promised.
void CallControl::turnSent(const TakenJob& taken, const Sent& sent) {
    if (!taken.grant) return;  // an Empty
    const SampleTime end = std::max(sent.frame_end, sent.planned_end);
    if (taken.exchange != exchange_)
        holdJobsUntil(link::grantFence(end, *taken.grant));
    else
        turns_.grantSent(end, *taken.grant);
}

void CallControl::onTurnOver(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (state_ != CallState::Connected || frame.from != peer_ || frame.seq != seq_ ||
        !setup_published_ || !settings_.grant_timing ||
        lacks(band_, std::get<wire::TurnOver>(frame.body).rung))
        return;
    const auto& word = std::get<wire::TurnOver>(frame.body);
    const RungCode before = turn_rung_;
    turn_rung_ = word.rung;
    const link::GrantTiming timing = grantTiming(samplesFromMs(word.deaf_after_ms), announced_);
    if (!turns_.heard(word, heard.start + heard.samples, timing)) {
        turn_rung_ = before;
        return;
    }
    dropWord();  // an answer to an earlier attempt
    notePeer(heard, word.deaf_after_ms);
}

void CallControl::takeTurn() {
    if (turns_.maySendNext()) turns_.sendNext();
    publishTurn(DataRole::Sender, turns_.turn(), turn_rung_);
}

// A turn's setup is the call's with the roles as they now are: a stream of unknown length from its
// own first byte, its first burst behind the Full chirp.
void CallControl::publishTurn(DataRole role, std::uint16_t turn, RungCode rung) {
    setup_ = DataSetup{.role = role,
                       .peer = peer_,
                       .seq = seq_,
                       .generation = ++generation_,
                       .band = band_,
                       .first_rung = rung,
                       .deaf_after = announced_,
                       .peer_deaf_after = peer_deaf_after_,
                       .peer_free_at = peer_free_at_,
                       .peer_frame_start = last_peer_start_,
                       .peer_snr_db = last_peer_snr_db_,
                       .keys = keys(),
                       .turn = turn};
}

}  // namespace ultra::session
