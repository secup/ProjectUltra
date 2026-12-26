// A call kept open (docs/design/link.md, Turn hand-over): what this station does with the turn.
// When the turn may pass, and what may be on the air meanwhile: session::TurnKeeper.

#include <algorithm>
#include <cstdint>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "rx/frame_lag.hpp"
#include "session/turn_keeper.hpp"
#include "wire/control_frame.hpp"

namespace ultra::engine {

namespace {

// With no content either way for this long the holder closes the call.
constexpr SampleTime kIdleClose = samplesFromMs(600'000);
// The longest wait between two polls: with a lost exchange after it, inside the peer's link-lost
// time.
constexpr SampleTime kLongestPoll = kLinkLostSamples / 3;

}  // namespace

// As long as the call has been idle, counted in turns, each a Grant and an Empty. Not by a clock:
// the ends start theirs at different frames, and the other end must know when the holder listens.
SampleTime pollAfter(Band band, int idle_turns) {
    SampleTime idle = 0;
    for (int turn = 0; turn < idle_turns && idle < kLongestPoll; ++turn)
        idle = 2 * (idle + session::CallControl::wordFrameSamples(band));
    return std::min(idle, kLongestPoll);
}

// Items for the call's peer, once it has proven the callsign they are queued under.
bool StationCore::Impl::itemsForPeer() const {
    const auto& peer = calls->peerCallsign();
    return peer && calls->peerIdentified() &&
           std::ranges::find(queues, *peer, &PeerQueue::peer) != queues.end();
}

// This station's batch is received whole. True when the call stays open: the turn is its own.
bool StationCore::Impl::batchOver() {
    if (data_turn == 0 && !calls->keepsOpen()) return false;
    calls->peerBusyUntil(std::max(peer_ready, data_tx->peerFreeAt()));
    data_tx.reset();
    turn_batch.reset();
    poll_at.reset();
    calls->turns().batchDone();
    return true;
}

// Each control step, once the step's frames are in: the word or the batch this station's place in
// the call asks for.
void StationCore::Impl::driveTurn(SampleTime from) {
    if (closing || !data_generation || calls->setupGeneration() != data_generation) return;
    session::TurnKeeper& turns = calls->turns();
    turns.advance(turn_decided);
    // A word not yet taken stands only while the turn is still this station's to give or refuse.
    if (!turns.holds() && turns.state() != session::TurnState::Granted) calls->dropWord();
    // Called with nothing to send yet.
    if (!data_tx && calls->keepsOpen() && turns.state() == session::TurnState::Sending)
        turns.batchDone();
    if (turns.state() == session::TurnState::Granted) answerGrant(from);
    if (turns.state() == session::TurnState::Holding) holdTurn(from);
    if (turns.state() == session::TurnState::Granting) grantAgain();
}

// The grantee: its items, frozen at the turn's first attempt, or Empty while a reply may start.
void StationCore::Impl::answerGrant(SampleTime from) {
    const session::TurnKeeper& turns = calls->turns();
    if (data_tx && data_turn == turns.turn() && taken_attempt == turns.attempt()) return;
    if ((turn_batch && data_turn == turns.turn()) || itemsForPeer()) {
        calls->dropWord();
        taken_attempt = turns.attempt();
        calls->takeTurn();
        installSetups(from);
        return;
    }
    if (!turns.mayDecline(std::max(from, calls->peerFreeAt())))
        calls->dropWord();
    else if (!calls->wordQueued())
        calls->queueWord(wire::TurnWord::Empty, calls->peerRung());
}

// Behind its Empty the peer keys nothing but its Disconnect, and its Ident behind that.
bool StationCore::Impl::peerMayBeClosing(SampleTime from) {
    const SampleTime closing_key_down = session::CallControl::disconnectKeyDownEnd(
        data_band, session::CallControl::wordFrameSamples(data_band));
    return idle_listening.waits(receiving, from, rx::chirpShownAfter(data_band), closing_key_down);
}

// The holder: its items at once behind the peer's Empty; else a Grant, at once behind its own
// batch, or at the poll's time.
void StationCore::Impl::holdTurn(SampleTime from) {
    const session::TurnKeeper& turns = calls->turns();
    if (turns.maySendNext() && peerMayBeClosing(from)) return;
    if (turns.maySendNext() && itemsForPeer()) {
        calls->dropWord();
        poll_at.reset();
        calls->takeTurn();
        installSetups(from);
        return;
    }
    if (calls->wordQueued()) return;
    if (turns.maySendNext() && !poll_at) poll_at = from + pollAfter(data_band, turns.idleTurns());
    if (poll_at && from < *poll_at) return;
    if (from - content_at > kIdleClose) {
        hangUpCall(false);
        return;
    }
    if (!turns.mayGrant(turn_decided)) return;
    const SampleTime next = std::max(from, calls->peerFreeAt());
    if (from < calls->namingOver() || calls->namesBeforeGrant(next, kLongestPoll)) return;
    poll_at.reset();
    calls->queueWord(wire::TurnWord::Grant, calls->peerRung());
}

// Nothing heard of the turn it gave: the next attempt names one rung slower than the last; after
// the last attempt the call closes.
void StationCore::Impl::grantAgain() {
    const session::TurnKeeper& turns = calls->turns();
    if (calls->wordQueued() || !turns.mayStart(turn_decided)) return;
    if (!turns.mayGrant(turn_decided)) {
        hangUpCall(false);
        return;
    }
    const RungCode last = calls->turnRung();
    calls->queueWord(wire::TurnWord::Grant, rungBelow(data_band, last).value_or(last));
}

// Both ends of a call may lose it and owe an Ident. The grantee's place comes first, its link-lost
// time after the Grant; missed, it is gone. The other station's follows the latest end of that one,
// and a redial waits as long.
session::CallClose StationCore::Impl::lostCallClose() {
    using Ending = session::CallClose::Ending;
    const session::TurnKeeper& turns = calls->turns();
    if (!link_lost || turns.turn() == 0 || turns.holds()) return {};
    if (turns.state() != session::TurnState::Granted &&
        turns.state() != session::TurnState::Silent) {
        calls->holdJobsUntil(step_from + calls->closingIdentRoom(kLinkLostSamples));
        return {};
    }
    const SampleTime place_ends = calls->closingIdentBy(data_band, last_evidence, kLinkLostSamples);
    if (step_from > place_ends) return {.ending = Ending::Unnamed};
    return {.ending = Ending::Plain, .start_by = place_ends};
}

// Whether a DATA burst reaching the air by `on_air` keeps to the turn: the holder's any time, a
// grantee's only with its answer inside the span.
bool StationCore::Impl::mayKeyBurst(SampleTime on_air) const {
    const session::TurnKeeper& turns = calls->turns();
    return turns.holds() || turns.mayBurst(on_air + grantedBurst());
}

// The longest burst it may be: a retry can go at a slower rung.
SampleTime StationCore::Impl::grantedBurst() const {
    return grantTiming(data_band, data_tx->rung(), 0, 0).burst;
}

}  // namespace ultra::engine
