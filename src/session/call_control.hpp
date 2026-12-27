#pragma once

// The CONNECT exchange as a pure step machine (docs/design/session.md): no audio, no threads, no
// clock of its own. The engine's control step feeds it and carries out the key-downs it asks for.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <limits>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "session/air_holds.hpp"
#include "session/call_naming.hpp"
#include "session/call_records.hpp"
#include "session/call_settings.hpp"
#include "session/call_types.hpp"
#include "session/chirp_naming.hpp"
#include "session/control_check.hpp"
#include "session/turn_keeper.hpp"
#include "sync/chirp.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/reply_timing.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::session {

// Reports arrive in the order jobs were taken, exactly once each (audio::Playout's order). A report
// of an ended exchange still determines identification and the peer's possible reply turn.
class CallControl {
   public:
    explicit CallControl(const CallSettings& settings);

    // A change ends every incoming call still waiting for the operator.
    void takeCalls(Answering answering);
    Answering answering() const { return answering_; }
    // The operator's word on the IncomingCall of this caller, seq and band, if it waits.
    void acceptCall(const wire::Callsign& caller, std::uint16_t seq, Band band);
    void refuseCall(const wire::Callsign& caller, std::uint16_t seq, Band band);
    // True when an idle station starts a call to a distinct address and queues its first job. Its
    // exact encoded byte count, before any callsign item, zero if unknown.
    // `dial`, never 0, comes back on every event of this call.
    // `keep_open`: its end does not follow its batch; the turn passes instead (call_turns.cpp).
    // `continued`: the interrupted stream its content goes on with, in a long call.
    bool call(const wire::Callsign& peer, std::size_t stream_bytes = 0, std::uint32_t dial = 1,
              bool keep_open = false,
              const std::optional<wire::ContinuedStream>& continued = std::nullopt);
    // Ends the call: if connected, a Disconnect once the peer hears again, this station's Ident
    // behind it; else an Ident if owed (session.md, Identification). Work not yet taken is dropped.
    void hangUp(CallClose close = {});
    // Ends the call and keys nothing by itself again: an Ident it owes stays owed, and no call is
    // taken until takeCalls().
    void abort();
    // An Ident is owed and nothing will key it: sendOwedIdent() queues it.
    bool owesIdent() const {
        return state_ == CallState::Idle && naming_.owed() && jobs_.empty() && taken_.empty();
    }
    void sendOwedIdent();
    // Whether an Ident is owed; nothing while one is queued or on the air.
    std::optional<bool> identSettled() const;
    // The frequency stayed in use: the call fails; a lone Ident next to key is owed again.
    void giveUp(CallFailure why);
    void putIdentBack();
    // What a hang-up left queued (the Disconnect, or the closing Ident where it keys none) keys no
    // earlier than `not_before`. The engine holds it while a DATA burst it committed is on the air
    // and its end unknown, then sets the peer's latest possible answer's end. Jobs behind it wait.
    void retimeDisconnect(SampleTime not_before);
    // The held Disconnect answers the Grant that `turns` just heard.
    void answerWithDisconnect(SampleTime not_before, const TurnKeeper& turns);
    // The queued Disconnect is not needed (`peer_ended`, by the peer's own Disconnect or new call,
    // or the peer gave the call up): its Ident goes alone if this station still owes one. A call
    // begun and cancelled since does not change whom it names, or its band.
    void dropDisconnect(bool peer_ended, SampleTime start_by = kNoLatest);
    // The held Disconnect goes now, and once more in answer to a Grant that shows it was missed.
    void sendDisconnectEarly(SampleTime not_before);
    bool disconnectQueued() const;
    // A key-down of the engine's (DATA, an ACK) reached the air: it carried no callsign.
    void keyedWithoutCallsign(SampleTime frame_end) { naming_.keyed(false, frame_end); }
    // The DATA's sender in a long call (CallNaming): whether its Ident goes before the burst due at
    // `next`, that Ident, and when the callee's in answer is over.
    bool nameDue(SampleTime next, SampleTime room, bool answered) const;
    void nameInCall(SampleTime next);
    // The holder, about to grant the turn at `next`: true, its Ident queued, if its callsign could
    // come too late behind that grant's attempts and a poll `poll` later.
    bool namesBeforeGrant(SampleTime next, SampleTime poll);
    // Two ends that both lost the call (link.md): the grantee's place for its closing Ident,
    // counted from the Grant heard at `heard`, and what the other station adds to its own wait for
    // it.
    SampleTime closingIdentBy(Band band, SampleTime heard, SampleTime waited) const;
    SampleTime closingIdentRoom(SampleTime waited) const;
    SampleTime namingOver() const { return naming_.over(); }
    AirHolds& air() { return holds_; }  // what a previous turn is owed, even across a redial
    void holdJobsUntil(SampleTime free_at) { holds_.hold(free_at); }
    SampleTime airFreeAt() const { return holds_.freeAt(); }
    bool callUnsent() const;  // Calling: its first frame is still queued
    // A held Disconnect never keys, but dropping it may release an Ident or a redial.
    bool closingWork() const;

    void heard(const Heard& heard);
    // A call addressed to this station (rx expects one while takesSignatureCalls()), or the
    // answer inside answerWindow().
    void heardSignature(const HeardSignature& heard);
    // A new caller's first burst while offeredBurst(): the call is up at once (call_burst.cpp).
    void heardFirstBurst(const HeardFirstBurst& heard);
    void sent(const Sent& sent);  // the report of the oldest job taken and not yet reported
    void advance(SampleTime decided_through);

    // The next job's not_before, if one waits. A job stays revocable (hang-up, an answer, a new
    // exchange) until taken, so the engine takes it only when its transmitter would key it.
    std::optional<SampleTime> nextJobAt() const;
    // On `band`'s air: a long frame (Connect, ConnectAck, Ident), and a TurnOver or Disconnect.
    static SampleTime longFrameSamples(Band band);
    static SampleTime wordFrameSamples(Band band);
    // Frame 3's or 4's, at the longer code behind the Full chirp.
    static SampleTime shortFrameSamples(Band band);
    // When the key-down of a Disconnect heard ending at `end` ends: its sender's Ident follows it.
    static SampleTime disconnectKeyDownEnd(Band band, SampleTime end) {
        return end + longFrameSamples(band);
    }
    const std::optional<wire::Callsign>& peerCallsign() const { return peer_callsign_; }
    // When the peer hears again after the latest frame heard from it (its end, its announced
    // deaf-after, the guard): link's first data burst after Connected keys no earlier.
    SampleTime peerFreeAt() const { return peer_free_at_; }
    // The air start of the latest frame accepted from the peer this exchange (a Connect's retry
    // included, ignored controls not); -1 before any.
    SampleTime lastPeerStart() const { return last_peer_start_; }
    // Bind the parsed callsign item to the live short answer's setup (session.md, Identification).
    // Repeated proof of the same name succeeds and counts once.
    bool identifyCaller(std::uint32_t generation, const wire::Callsign& caller);
    // A received file is delivered only once the exchange's peer has proven its callsign.
    bool peerIdentified() const { return identified_; }
    std::uint32_t identifications() const { return identifications_; }  // once per exchange
    // The data path's ACK turns. For a short caller without a callsign item the callee keys no
    // DATA ACK before it identified this station, so a heard one confirms the Ident, and an
    // unanswered turn before any keys the Ident again ahead of the next burst. A first burst's
    // answer connects the call. Its window empty, asksAfterBurst keys frame 3 once the peer hears
    // again after an ACK this station missed (`peer_free_at`) and is true: the turn stays open and
    // no DATA goes. The window behind frame 3 empty too (dataUnanswered), the full Connect follows.
    void dataAnswered();
    void dataUnanswered(SampleTime peer_free_at);
    bool asksAfterBurst(SampleTime peer_free_at);
    bool askingAfterBurst() const { return short_ == ShortStep::Requesting && by_burst_; }
    // The caller asked with frame 3 for this callee's last ACK: true once, for the engine to key it
    // again from peerFreeAt().
    bool takeAckRequest();
    // The request it still answers so, none once asked: a hang-up passes it on to the closing call,
    // which answers with Close.
    std::optional<AwaitedAsk> awaitedAsk() const {
        if (!may_be_asked_) return std::nullopt;
        return AwaitedAsk{peer_, seq_, accepted_bytes_, last_peer_start_};
    }
    // This callee read more DATA after its caller's first burst: the caller had its answer.
    void callerWentOn() { may_be_asked_ = false; }
    // This call sends anew the stream of the first burst of `generation`, whose callee held none of
    // it: that setup was replaced, not ended.
    bool resumes(std::uint32_t generation) const { return resumes_ == generation; }
    // The turn hand-over (call_turns.cpp; link.md): whether this station keeps the call open, and
    // whose turn it is, meaningful from the first setup on. The engine notes its bursts and answers
    // there.
    bool keepsOpen() const { return keep_open_ && dial_ != 0; }
    std::uint32_t dialNumber() const { return dial_; }  // call()'s; 0 on a call that came in
    TurnKeeper& turns() { return turns_; }
    // A Grant (keeper: mayGrant) or the Empty that answers one (mayDecline), once the peer hears
    // again; `rung`: the peer's next first burst's. Taken, it publishes the setup this station
    // then listens under.
    void queueWord(wire::TurnWord word, RungCode rung);
    bool wordQueued() const;  // not yet taken
    void dropWord();
    RungCode peerRung() const;  // a word sent now names it: picked on the peer's latest chirp
    RungCode turnRung() const { return turn_rung_; }  // the latest word's, either way
    // This station's batch goes in the turn it was granted, or in the next one behind the peer's
    // Empty: its setup, at the rung that word named.
    void takeTurn();
    // The peer is deaf until `free_at` (learned outside session: a data turn's ACK, its sender's
    // announced deaf-after and the guard); a Disconnect waits for it.
    void peerBusyUntil(SampleTime free_at) { peer_free_at_ = std::max(peer_free_at_, free_at); }
    std::optional<ControlJobInfo> nextJob() const;  // the one takeJob gives next
    std::optional<tx::TxJob> takeJob();
    std::optional<CallEvent> takeEvent();
    std::optional<DataSetup> takeSetup();
    // The generation of the setup this exchange published, while it stands: nullopt once the
    // exchange ends (a hang-up, a failure, a Disconnect, a renewed call - which can end one without
    // a Disconnected event while Answered) and until the next publication. The engine compares it
    // after every step and drops a setup it installed that is no longer current, with its windows,
    // jobs and expectation.
    std::optional<std::uint32_t> setupGeneration() const;

    CallState state() const { return state_; }
    // The band of the call, and after it until the next: every frame of it is on this one.
    Band band() const { return band_; }
    Acceptance acceptance() const;
    // The short call's frame awaited, at its code: frame 3 (with FirstContact) or frame 4 (with
    // FromPeer). ControlCheck admits a short kind only at it.
    std::optional<wire::ControlCode> acceptanceCode() const { return short_code_; }
    // That frame's chirp as this station named it (wire.md, Chirp length requests): rx searches
    // for the Short one only while it is named, and the Full one always (a request, not a promise).
    sync::ChirpLength acceptanceChirp() const {
        return short_code_ ? awaited_chirp_ : sync::ChirpLength::Full;
    }
    // The cap this station's answer signature named: a new caller's first burst may come behind
    // the chirp acceptanceChirp() names, frame 3 behind the other chirp order.
    std::optional<RungCode> offeredBurst() const {
        return answering_ == Answering::Automatic && acceptance() == Acceptance::FirstContact
                   ? offered_burst_
                   : std::nullopt;
    }
    // Whether rx should expect a call signature to this station (it pins this station's hash).
    bool takesSignatureCalls() const;
    // A short caller waiting for the answer signature.
    std::optional<AnswerWindow> answerWindow() const { return answer_window_; }
    wire::StationHash peer() const { return peer_; }
    // The keys its checks seal and read under: this station's callsign key, and the call's
    // callee's (this station's own when it answered, the called station's when it called).
    CallKeys keys() const { return {own_key_, callee_key_}; }
    // The call's seq (meaningful while acceptance() is FromPeer): with the peer, the call's
    // identity. A renewed call (the peer called anew while connected) keeps all but the seq.
    std::uint16_t callSeq() const { return seq_; }

   private:
    void endExchange();
    void onTurnOver(const Heard& heard);
    void skipped(const TakenJob& taken);
    void turnTaken(const wire::TurnOver& word);
    void turnSent(const TakenJob& taken, const Sent& sent);
    void publishTurn(DataRole role, std::uint16_t turn, RungCode rung);
    link::GrantTiming grantTiming(SampleTime granter, SampleTime grantee) const;
    void sendConnect(SampleTime not_before);
    void onConnect(const Heard& heard);
    // Whether an idle station answers this Connect, due at `due`; if asking, once accepted.
    bool answersCall(const Heard& heard, SampleTime due);
    WaitingCall* waitingFor(const wire::Callsign& caller);
    void emitWaiting(CallEventKind kind, const WaitingCall& waiting);
    void tellGone(const WaitingCall& waiting);  // unless refused
    void endWaiting();
    void expireWaiting(SampleTime through);
    NextConnect nextConnect(Band b, SampleTime heard_end, SampleTime deaf, SampleTime held) const;
    bool canAnswerCrossed(const Heard& heard) const;
    // Whether an answer may start at `due`, its first legal moment: every reservation of the air is
    // over, and nothing committed goes first or, on the air, may still extend one. An answer that
    // `names_me` takes a closing Ident's place (queue).
    bool airFreeBy(SampleTime due, bool names_me) const;
    void waitForCrossedAnswer(const Heard& heard);
    void answerAgain(const Heard& heard);
    void queueAck();
    // The offered waveforms (a caller's mask) that the band it called on carries.
    static std::uint8_t servable(Band band, std::uint8_t mask) {
        return static_cast<std::uint8_t>(mask & catalogWaveformMask(band));
    }
    // The call's first data rung, long or short (call_pick.cpp): `offered` the caller's servable
    // mask, `forced` its forced rung (kNoRung: none).
    RungCode connectRung(const Heard& heard, std::uint8_t offered, RungCode forced,
                         std::uint16_t payload_bytes) const;
    // data_rung, or kFirstDataRung where the operator left the pick to the answerer.
    RungCode configuredRung() const {
        return settings_.data_rung == kNoRung ? kFirstDataRung : settings_.data_rung;
    }
    void onConnectAck(const Heard& heard);
    void onDisconnect(const Heard& heard);
    void onIdent(const Heard& heard);
    void notePeer(const Heard& heard, std::uint16_t deaf_after_ms);
    void timeOut(SampleTime deadline, SampleTime decided_through);  // the deadline that ran out
    void emit(CallEventKind kind);
    void publishSetup(DataRole role, std::uint16_t payload_bytes);
    void encodingFailed();
    bool queue(  // `bodies`' frames, in order, on one key-down; false ends the exchange
        ControlJob kind, std::initializer_list<wire::FrameBody> bodies, SampleTime not_before,
        std::optional<wire::ControlCode> code = std::nullopt,
        sync::ChirpLength chirp = sync::ChirpLength::Full);
    // The chirp named for the peer's next short-call frame (call_short.cpp): Short where rate's
    // verdict on this station's reading of the peer pays at what a missed frame costs the call.
    sync::ChirpLength nameChirp(wire::ControlCode code, PeerReading reading) const;
    // The same verdict for the first DATA burst's anchor, at its rung's modulation and what a lost
    // first burst costs (CallSettings::first_burst_retry).
    sync::ChirpLength nameDataChirp(RungCode rung, PeerReading reading) const;
    // The call ended: this station identifies from `not_before` on if it owes its callsign,
    // `in_place` (as `start_by` always is) where the peer keeps the air free for it, else alone.
    bool identOwed() const;
    AirUse airUseOf(const QueuedJob& job) const;
    static QueuedJob identBehind(const QueuedJob& disconnect, bool answerable);
    void identifyAtEnd(SampleTime not_before, SampleTime start_by = kNoLatest,
                       bool in_place = false);
    // The short call (call_short.cpp).
    void sendCallSignature(SampleTime not_before);
    std::uint16_t shortPayloadBytes() const;
    void onCallSignature(const HeardSignature& heard);
    void onAnswerSignature(const HeardSignature& heard);
    void queueSignature(ControlJob kind, const wire::Signature& signature, SampleTime not_before);
    void offerBurst(const HeardSignature& heard);
    bool startFirstBurst(const HeardSignature& heard);
    void replaceFirstBurst(SampleTime not_before);
    void requestShort(const HeardSignature& heard, sync::ChirpLength reply);
    void askedAfterBurst(const Heard& heard);
    SampleTime firstBurstPatience(Band band, std::optional<RungCode> cap) const;
    void onShortConnect(const Heard& heard);
    void onShortConnectAck(const Heard& heard);
    void endShort();
    void becomeAnswerer(Band band);
    void identify(const wire::Callsign& peer);
    SampleTime namingAnswerOver(SampleTime latest) const;
    wire::Ident ident() const { return wire::Ident{settings_.me, peer_callsign_}; }
    void drawSeq();
    void shortSent(const TakenJob& taken, const Sent& sent);
    SampleTime connectPatience(Band band, SampleTime caller_deaf, SampleTime callee_deaf) const;
    SampleTime calleeIdentOver(Band band, SampleTime answer_end, SampleTime deaf_after,
                               std::optional<RungCode> cap) const;
    void leaveReplyTurn();
    // The latest start of the peer's reply to a frame this station sent (link::replyWindow).
    SampleTime replyLatest(const Sent& sent, SampleTime announced) const;
    void shortTimeOut(SampleTime deadline, SampleTime decided_through);
    std::uint8_t deafClass() const;
    bool ackWaiting() const;
    bool onAir(ControlJob kind) const;  // a job of this exchange taken, not yet reported
    // A retry's back-off slots, each one exchange long at the caller's announced deaf-after.
    static constexpr std::uint64_t kBackoffSlots = 2;
    SampleTime exchangeSamples(Band band, SampleTime deaf_after) const;
    void withholdCrossedAnswer(SampleTime heard_end, SampleTime envelope);
    // When the peer, heard ending at `heard_end`, hears again (link::replyNotBefore).
    SampleTime peerFreeAfter(SampleTime heard_end) const;
    // When an answer missed, started by `deadline`, has surely ended and its sender hears again.
    SampleTime missedAnswerOver(Band band, SampleTime deadline) const;

    CallSettings settings_;
    wire::StationHash me_;
    std::uint32_t own_key_;                 // callsignKey(settings.me)
    std::uint32_t callee_key_;              // the call's callee: set by call() and by every answer
    std::optional<wire::Callsign> called_;  // the callsign this station called, while it calls
    std::uint32_t dial_ = 0;                // call()'s number, until this station answers a call
    std::size_t stream_bytes_ = 0;          // frozen at dial, before any callsign item
    std::uint16_t accepted_bytes_ = 0;      // the first request this answerer accepted
    Continued continued_;                   // this exchange's Connect's, and its answer
    CallNaming naming_;                     // the callsign this station owes the air
    // The name dialled or heard. A public Ident can constrain a required callsign item.
    std::optional<wire::Callsign> peer_callsign_;
    SampleTime announced_;  // the deaf-after as the frames carry it (whole 10 ms)
    std::uint64_t rng_;
    Answering answering_ = Answering::Off;
    std::vector<WaitingCall> waiting_;
    // The peer has met this exchange's identification requirement.
    bool identified_ = false;
    std::uint32_t identifications_ = 0;
    Band band_;  // the call's, the last one's after it: the operator's, or the one its caller chose
    CallState state_ = CallState::Idle;
    std::uint32_t generation_ = 0;  // the latest setup's: a call has one for each turn
    std::uint32_t exchange_ = 0;    // a call or an answer; reports of earlier ones change nothing
    wire::StationHash peer_ = wire::kNoStation;
    std::uint16_t seq_ = 0;                 // the exchange's, ours or the peer's
    std::optional<std::uint16_t> own_seq_;  // the last this station drew
    int attempt_ = 0;
    std::optional<SampleTime> deadline_;  // Calling: the ConnectAck's chirp starts by then
    std::optional<SampleTime> retry_at_;  // Calling: the back-off's retry, not yet queued
    SampleTime last_peer_start_ = -1;     // the latest frame heard from the peer this exchange
    double last_peer_snr_db_ =
        -std::numeric_limits<double>::infinity();  // and its chirp's channel SNR
    SampleTime peer_free_at_ = 0;   // the peer hears again (its last frame + deaf-after)
    std::uint16_t asked_turn_ = 0;  // the last turn it named itself behind, ahead of its Grant
    AirHolds holds_;                // independent of the current peer, exchange and queue
    bool peer_in_call_ = false;     // this station ended its last call: the peer may still be in it
    SampleTime callee_ident_until_ = 0;      // only if abandoning a short attempt
    SampleTime peer_deaf_after_ = 0;         // as the peer's latest frame announced it
    bool setup_published_ = false;           // this exchange's DataSetup
    std::optional<SampleTime> connect_end_;  // Calling: our latest Connect's end on the air
    ShortStep short_ = ShortStep::None;
    int short_attempt_ = 0;
    bool callsign_item_ = false;             // the short caller identifies in the stream
    std::optional<RungCode> offered_burst_;  // this answerer's cap, until frame 3 or a burst comes
    // The call's first burst opened it, or went unanswered before this Connect series: its stream
    // begins with the caller's callsign item, and its seq stays.
    bool by_burst_ = false;
    // The answer signature a first burst rests on, until frame 3's ACK window has closed too.
    std::optional<HeardSignature> burst_answer_;
    bool may_be_asked_ = false;  // a first burst's callee, until its caller asked with frame 3
    bool ack_asked_ = false;     // it did, not yet taken (takeAckRequest)
    std::optional<std::uint32_t> resumes_;
    bool ident_unconfirmed_ = false;  // a short caller's Ident, until a DATA ACK is heard
    std::optional<wire::ControlCode> short_code_;  // the short frame awaited, at its code
    sync::ChirpLength awaited_chirp_ = sync::ChirpLength::Full;  // and its chirp, as named
    std::optional<wire::ControlCode> setup_code_;  // a short call's frame 4 code, once named
    std::optional<AnswerWindow> answer_window_;
    RungCode first_rung_{1};  // the first DATA rung agreed during setup
    sync::ChirpLength first_chirp_ = sync::ChirpLength::Full;  // and its first burst's anchor
    std::deque<QueuedJob> jobs_;                               // to take
    std::optional<QueuedJob> closing_ident_;  // the last call's, until another keys something
    bool aborted_ = false;        // no closing Ident by itself, until the next job is taken
    std::deque<TakenJob> taken_;  // taken, awaiting their report
    std::deque<CallEvent> events_;
    bool keep_open_ = false;                // this call's caller, its operator's wish
    TurnKeeper turns_{DataRole::Receiver};  // the call's, from its first setup on
    RungCode turn_rung_ = kFirstDataRung;   // the latest word's, either way
    std::optional<DataSetup> setup_;        // published, not yet taken: a later one replaces it
};

}  // namespace ultra::session
