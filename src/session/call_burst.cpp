// A call's first burst (docs/design/session.md, A first burst): on a strong link the answer
// signature names a rung cap, and the caller sends its DATA at once, headed by a CallBurst
// (wire.md) in place of frames 3 and 4. Its answer connects the call; unanswered, frame 3 asks
// after it, then the full Connect series, all at the same seq, so a callee that read the burst
// keeps what it holds.

#include <algorithm>
#include <optional>
#include <utility>
#include <variant>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "session/call_control.hpp"
#include "session/call_settings.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::session {

// The answer names a cap where rate's pick on the call's chirp has one, unless the operator chose
// the rung. Frame 3 is then the declining caller's, at its one code, and the chirp named is the
// burst's: the call's most robust OFDM rung stands for the caller's choice under the cap.
void CallControl::offerBurst(const HeardSignature& heard) {
    offered_burst_.reset();
    if (!settings_.first_burst_cap || settings_.data_rung != kNoRung) return;
    const auto cap = settings_.first_burst_cap(heard.channel_snr_db, peer_deaf_after_);
    if (cap) offered_burst_ = wire::namedFirstBurstCap(*cap);
    if (!offered_burst_) return;
    short_code_ = wire::kDecliningCode;
    awaited_chirp_ =
        nameDataChirp(wire::kFirstBurstCaps.front(), {heard.channel_snr_db, heard.prior_bound_hz});
}

// How much later the caller's frame 3 may come when the answer named a cap: behind one lost burst,
// the wait for its answer and a full burst. The caller
// may send at any OFDM rung up to the cap, and a slower one's ACK can be the longer. It knows this
// station's deaf-after only as the signature's class, so each of its waits is longer by that
// rounding. The caller that heard the `cap` counts the same: a lost burst adds both
// deaf-afters whichever station's they are.
SampleTime CallControl::firstBurstPatience(std::optional<RungCode> cap) const {
    if (!cap || !settings_.first_burst_retry) return 0;
    SampleTime retry = 0;
    for (const RungCode rung : kOfdmRungCodes)
        if (rung.value <= cap->value)
            retry = std::max(retry, settings_.first_burst_retry(rung, peer_deaf_after_));
    const SampleTime rounding = samplesFromMs(wire::deafAfterClassMs(deafClass())) - announced_;
    return retry + rounding + settings_.reply_slack;
}

// False where this station sends none: no content of a known size, a rung the operator chose, or a
// burst not worth its risk.
bool CallControl::startFirstBurst(const HeardSignature& heard) {
    const std::uint16_t bytes = shortPayloadBytes();
    if (!settings_.first_burst_rung || settings_.data_rung != kNoRung || bytes == 0) return false;
    const std::optional<RungCode> rung = settings_.first_burst_rung(
        {.cap = heard.signature.first_burst_cap.value_or(wire::kFirstBurstCaps.front()),
         .bytes = bytes,
         .channel_snr_db = heard.channel_snr_db,
         .callee_deaf_after = peer_deaf_after_});
    if (!rung) return false;
    short_ = ShortStep::Bursting;
    burst_answer_ = heard;
    by_burst_ = true;
    callsign_item_ = true;
    first_rung_ = *rung;
    first_chirp_ = requested(heard.signature.reply_short);
    publishSetup(CallRole::Caller, bytes);
    return true;
}

void CallControl::heardFirstBurst(const HeardFirstBurst& heard) {
    const auto* burst = std::get_if<wire::CallBurst>(&heard.frame.body);
    const std::optional<RungCode> cap = offeredBurst();
    if (!cap || !burst || burst->rung.value > cap->value) return;
    peer_ = heard.frame.from;
    seq_ = heard.frame.seq;
    last_peer_start_ = heard.start;
    peer_deaf_after_ = samplesFromMs(burst->deaf_after_ms);
    peer_free_at_ = peerFreeAfter(heard.burst_end);
    endShort();
    deadline_.reset();
    short_ = ShortStep::Accepting;
    by_burst_ = true;
    may_be_asked_ = true;
    callsign_item_ = true;
    accepted_bytes_ = burst->payload_bytes;
    first_rung_ = burst->rung;
    state_ = CallState::Connected;
    publishSetup(CallRole::Answerer, accepted_bytes_);
    emit(CallEventKind::Connected);
}

void CallControl::dataAnswered() {
    ident_unconfirmed_ = false;
    if (short_ != ShortStep::Bursting && !askingAfterBurst()) return;
    callee_ident_until_ = 0;  // the callee is in the call: it owes no Ident of a failed attempt
    deadline_.reset();
    short_code_.reset();
    short_ = ShortStep::None;
    state_ = CallState::Connected;
    emit(CallEventKind::Connected);
}

// Frame 3 rests on no reading newer than the answer signature's: frame 4 behind the Full chirp.
bool CallControl::asksAfterBurst(SampleTime peer_free_at) {
    if (short_ != ShortStep::Bursting || !burst_answer_) return false;
    const HeardSignature answer = *burst_answer_;
    peer_free_at_ = std::max(peer_free_at_, peer_free_at);
    requestShort(answer, sync::ChirpLength::Full);
    return true;
}

void CallControl::dataUnanswered(SampleTime peer_free_at) {
    if (short_ == ShortStep::Bursting) {
        replaceFirstBurst(peer_free_at);  // an answer this station cannot use
        return;
    }
    if (askingAfterBurst()) {
        burst_answer_.reset();
        return;
    }
    if (!ident_unconfirmed_ || state_ != CallState::Connected) return;
    const bool queued =
        std::ranges::any_of(jobs_, [](const Queued& q) { return q.kind == ControlJob::Ident; });
    if (!queued) queue(ControlJob::Ident, {ident()}, peer_free_at_);
}

// The callee of a first burst whose ACK was lost: its caller asks with frame 3, and the engine keys
// that ACK again. Once: the caller asks no second time.
void CallControl::askedAfterBurst(const Heard& heard) {
    const auto& request = std::get<wire::ShortConnect>(heard.frame.body);
    const bool same_call = state_ == CallState::Connected && by_burst_ &&
                           heard.frame.from == peer_ && heard.frame.seq == seq_ &&
                           request.payload_bytes == accepted_bytes_;
    if (!same_call || !may_be_asked_ || heard.start <= last_peer_start_) return;
    may_be_asked_ = false;
    notePeer(heard, request.deaf_after_ms);
    ack_asked_ = true;
}

bool CallControl::takeAckRequest() {
    return std::exchange(ack_asked_, false);
}

// The full Connect takes over, at the first burst's seq and with its stream: a callee that read
// one answers it as a retry and keeps its session, one that read none starts a call. The setup
// published for the bursts ends; the ConnectAck publishes the call's.
void CallControl::replaceFirstBurst(SampleTime not_before) {
    ++exchange_;
    setup_published_ = false;
    setup_.reset();
    endShort();
    sendConnect(not_before);
}

}  // namespace ultra::session
