// The short call (docs/design/session.md, A short call): the call signature, the answer
// signature, then frames 3 (ShortConnect) and 4 (ShortConnectAck) at the codes the signatures
// named. Any step that fails goes to the full Connect series (call_control.cpp).

#include <algorithm>
#include <cassert>
#include <optional>
#include <variant>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/callsign_item.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "session/chirp_naming.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"

namespace ultra::session {

namespace {

SampleTime classSamples(std::uint8_t deaf_after_class) {
    return samplesFromMs(wire::deafAfterClassMs(deaf_after_class));
}

}  // namespace

std::uint8_t CallControl::deafClass() const {
    return wire::deafAfterClass(
        static_cast<std::uint8_t>(announced_ / samplesFromMs(wire::kDeafTickMs)));
}

// A named frame missed costs the call its sender's wait for the reply that never comes (the
// latest start past its deaf-after, then that reply and its sender's deaf-after), then
// the full Connect series' first exchange, which gets the call where that frame would have
// (session.md, A short call: every failed step goes to the full Connect).
sync::ChirpLength CallControl::nameChirp(wire::ControlCode code, PeerReading reading) const {
    if (settings_.named_chirp) return requested(*settings_.named_chirp == sync::ChirpLength::Short);
    const std::optional<fec::CodeSpec> spec = tx::shortCallCode(code);
    if (!spec) return sync::ChirpLength::Full;
    const SampleTime latest = link::replyWindow(0, peer_deaf_after_, settings_.reply_slack).latest;
    const SampleTime retry = link::replyNotBefore(latest + shortFrameSamples(band_), announced_) +
                             exchangeSamples(std::max(announced_, peer_deaf_after_));
    // Frames 3 and 4 are control frames at their named code: the shape the chirp heads.
    return chirpFor(band_, {tx::kControlModulation, *spec}, reading, retry);
}

// A lost first burst costs the sender's ACK wait and the burst again (the engine's turn), and the
// Short anchor saves it the two chirps' difference, as on any frame it heads (dataChirpFor).
sync::ChirpLength CallControl::nameDataChirp(RungCode rung, PeerReading reading) const {
    if (!settings_.first_burst_retry) return sync::ChirpLength::Full;
    return dataChirpFor(band_, rung, reading,
                        settings_.first_burst_retry(band_, rung, peer_deaf_after_));
}

// A peer's request for the Short chirp, honoured where the call's band has one: the wire carries
// the bit on every band, and a 500 Hz call has only the Full chirp (sync::hasShortChirp).
sync::ChirpLength CallControl::requested(bool named_short) const {
    return named_short && sync::hasShortChirp(band_) ? sync::ChirpLength::Short
                                                     : sync::ChirpLength::Full;
}

bool CallControl::takesSignatureCalls() const {
    return settings_.short_attempts > 0 && taking_calls_ && state_ == CallState::Idle;
}

void CallControl::queueSignature(ControlJob kind, const wire::Signature& signature,
                                 SampleTime not_before) {
    tx::TxJob job;
    job.band = band_;
    job.not_before = not_before;
    std::optional<tx::TxFrame> frame = tx::signatureTxFrame(signature);
    assert(frame.has_value());  // session's own fields: a valid signature
    if (!frame) {
        encodingFailed();
        return;
    }
    job.frames.push_back(std::move(*frame));
    jobs_.push_back(Queued{kind, exchange_, std::move(job), std::nullopt, peer_});
}

void CallControl::sendCallSignature(SampleTime not_before) {
    short_ = ShortStep::Calling;
    ++short_attempt_;
    queueSignature(ControlJob::CallSignature,
                   {wire::SignatureKind::Call, peer_, deafClass(), std::nullopt}, not_before);
}

void CallControl::heardSignature(const HeardSignature& heard) {
    if (heard.signature.kind == wire::SignatureKind::Call)
        onCallSignature(heard);
    else
        onAnswerSignature(heard);
}

// The callee answers a call to it at once: the caller is unknown until frame 3.
void CallControl::onCallSignature(const HeardSignature& heard) {
    if (!takesSignatureCalls() || heard.signature.station != me_) return;
    // Its caller takes no late answer, and is no known peer whose awaited Ident it could replace.
    if (!airFreeBy(link::replyNotBefore(heard.start + heard.samples,
                                        classSamples(heard.signature.deaf_after_class)),
                   false))
        return;
    endExchange();
    becomeAnswerer(heard.band);
    short_ = ShortStep::Answering;
    peer_ = wire::kNoStation;
    last_peer_start_ = heard.start;
    last_peer_snr_db_ = heard.channel_snr_db;
    peer_deaf_after_ = classSamples(heard.signature.deaf_after_class);
    peer_free_at_ = peerFreeAfter(heard.start + heard.samples);
    short_code_ = heard.named;
    // Frame 3's chirp.
    awaited_chirp_ = nameChirp(heard.named, {heard.channel_snr_db, heard.prior_bound_hz});
    offerBurst(heard);
    queueSignature(ControlJob::AnswerSignature,
                   {wire::SignatureKind::Answer, me_, deafClass(), short_code_,
                    awaited_chirp_ == sync::ChirpLength::Short, offered_burst_},
                   peer_free_at_);
}

// call() allows a short attempt only if this entire stream fits.
std::uint16_t CallControl::shortPayloadBytes() const {
    const auto bytes = stream_bytes_ == 0 ? 0 : stream_bytes_ + link::kCallsignItemBytes;
    return wire::announcedPayloadBytes(bytes);
}

void CallControl::onAnswerSignature(const HeardSignature& heard) {
    if (short_ != ShortStep::Calling || !answer_window_) return;
    const AnswerWindow window = *answer_window_;
    if (heard.signature.station != window.callee || heard.start < window.from ||
        heard.start > window.to || !heard.signature.reply_code)
        return;
    answer_window_.reset();
    deadline_.reset();
    last_peer_start_ = heard.start;
    last_peer_snr_db_ = heard.channel_snr_db;
    peer_deaf_after_ = classSamples(heard.signature.deaf_after_class);
    peer_free_at_ = peerFreeAfter(heard.start + heard.samples);
    callee_ident_until_ = calleeIdentOver(band_, heard.start + heard.samples, peer_deaf_after_,
                                          heard.signature.first_burst_cap);
    if (heard.signature.first_burst_cap && startFirstBurst(heard)) return;
    requestShort(heard, nameChirp(heard.named, {heard.channel_snr_db, heard.prior_bound_hz}));
}

// Frame 3, at the chirp the answer named: its code's and its chirp's request alike. An answer that
// named a cap expects a burst behind that chirp, so frame 3 goes behind the Full one in the other
// order, where the callee reads no OFDM burst. `reply` is frame 4's chirp.
void CallControl::requestShort(const HeardSignature& heard, sync::ChirpLength reply) {
    short_ = ShortStep::Requesting;
    short_code_ = heard.named;  // frame 4's
    awaited_chirp_ = reply;
    const wire::ShortConnect request{
        .waveform_mask = catalogWaveformMask(band_),  // as the long Connect
        .forced_rung = settings_.data_rung,           // as the Connect: kNoRung, the answerer picks
        .forced_codewords = 0,
        .deaf_after_ms = static_cast<std::uint16_t>(announced_ / kSamplesPerMs),
        .answer_code = heard.named,
        .payload_bytes = shortPayloadBytes(),
        .reply_short = awaited_chirp_ == sync::ChirpLength::Short};
    const bool declines = heard.signature.first_burst_cap.has_value();
    if (queue(ControlJob::ShortConnect, {request}, peer_free_at_, heard.signature.reply_code,
              requested(!declines && heard.signature.reply_short)) &&
        declines)
        jobs_.back().job.order = sync::ChirpOrder::DownUp;
}

// Frame 3: the caller names itself; the answer's DATA rung is the long call's pick (connectRung)
// on frame 3's reading, its chirp's channel SNR.
void CallControl::onShortConnect(const Heard& heard) {
    if (short_ != ShortStep::Answering || !short_code_) {
        askedAfterBurst(heard);
        return;
    }
    if (!taking_calls_) return;  // switched off since the answer: no new call
    const wire::ControlFrame& frame = heard.frame;
    const auto& request = std::get<wire::ShortConnect>(frame.body);
    const std::uint8_t offered = servable(band_, request.waveform_mask);
    if (!mostRobustHeld(offered)) return;                 // no rung offered: as the Connect
    assert(tx::shortCallCode(*short_code_).has_value());  // frame 3's code, as the answer named
    peer_ = frame.from;
    seq_ = frame.seq;
    deadline_.reset();
    notePeer(heard, request.deaf_after_ms);
    first_rung_ = connectRung(heard, offered, request.forced_rung, request.payload_bytes);
    short_ = ShortStep::Accepting;
    accepted_bytes_ = request.payload_bytes;
    callsign_item_ = request.payload_bytes != 0;
    short_code_.reset();
    offered_burst_.reset();
    awaited_chirp_ = sync::ChirpLength::Full;
    setup_code_ = request.answer_code;
    // The first DATA burst's anchor, on frame 3's reading, as the rung.
    first_chirp_ = nameDataChirp(first_rung_, {heard.channel_snr_db, heard.prior_bound_hz});
    wire::ShortConnectAck ack{};
    ack.rung = first_rung_;
    ack.data_short = first_chirp_ == sync::ChirpLength::Short;
    ack.deaf_after_ms = static_cast<std::uint16_t>(announced_ / kSamplesPerMs);
    queue(ControlJob::ShortConnectAck, {ack}, peer_free_at_, request.answer_code,
          requested(request.reply_short));
}

// Frame 4: connected at the answer's rung. Only a caller without content keys a separate Ident.
void CallControl::onShortConnectAck(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (short_ != ShortStep::Requesting || frame.from != peer_ || frame.seq != seq_) return;
    const auto& ack = std::get<wire::ShortConnectAck>(frame.body);
    if (lacks(band_, ack.rung)) return;
    // The answer signature chose a code, but a queued frame 3 cannot have a reply.
    // Its report opens the deadline. Until then only a taken request can be answered.
    if (!deadline_) {
        const auto request = std::ranges::find_if(taken_, [this](const Taken& job) {
            return job.kind == ControlJob::ShortConnect && job.exchange == exchange_;
        });
        if (request == taken_.end()) return;
        request->answered = true;
    }
    const std::optional<wire::ControlCode> frame4_code = short_code_;
    const auto bytes = shortPayloadBytes();
    // Behind a first burst the callee read no header, so this call's stream is that burst's anew.
    const std::optional<std::uint32_t> resumed =
        by_burst_ ? std::optional(exchange_) : std::nullopt;
    endExchange();
    resumes_ = resumed;
    notePeer(heard, ack.deaf_after_ms);
    first_rung_ = ack.rung;
    first_chirp_ = requested(ack.data_short);
    setup_code_ = frame4_code;
    callsign_item_ = bytes != 0;
    if (!callsign_item_ && !queue(ControlJob::Ident, {ident()}, peer_free_at_)) return;
    state_ = CallState::Connected;
    publishSetup(CallRole::Caller, bytes);
    emit(CallEventKind::Connected);
    ident_unconfirmed_ = !callsign_item_;
}

void CallControl::endShort() {
    short_ = ShortStep::None;
    short_code_.reset();
    awaited_chirp_ = sync::ChirpLength::Full;
    setup_code_.reset();
    offered_burst_.reset();
    burst_answer_.reset();
    may_be_asked_ = false;
    ack_asked_ = false;
    answer_window_.reset();
    first_rung_ = configuredRung();
    first_chirp_ = sync::ChirpLength::Full;
    callsign_item_ = false;
    ident_unconfirmed_ = false;
}

// A short frame's report opens the wait for the peer's reply: it starts by the class (a
// signature's) or the announced deaf-after (frame 3's) past our frame's end, 2 G + slack at most.
void CallControl::shortSent(const Taken& taken, const Sent& sent) {
    // sent() still accounts for identification. The actual answer already set peer_free_at_.
    if (taken.answered) return;
    const ControlJob kind = taken.kind;
    const bool signature = kind == ControlJob::CallSignature || kind == ControlJob::AnswerSignature;
    const SampleTime announced = signature ? classSamples(deafClass()) : announced_;
    const SampleTime deadline = replyLatest(sent, announced);
    // Even a missed answer may have put the callee on the air. Until we hear it, use the
    // latest possible answer start and the longest class for its wait for frame 3.
    const SampleTime closing =
        kind == ControlJob::CallSignature
            ? calleeIdentOver(
                  taken.band,
                  deadline + tx::signatureSamples(taken.band, wire::SignatureKind::Answer),
                  kMaxDeafAfter, std::nullopt)  // its offer, if any, is unknown
            : 0;
    if (taken.exchange != exchange_) {
        if (signature || kind == ControlJob::ShortConnect)
            holdJobsUntil(std::max(closing, missedAnswerOver(taken.band, deadline)));
        return;
    }
    if (kind == ControlJob::CallSignature && short_ == ShortStep::Calling) {
        callee_ident_until_ = closing;
        answer_window_ = AnswerWindow{sent.frame_end + announced, deadline, peer_};
        deadline_ = deadline;
    }
    if (kind == ControlJob::AnswerSignature && short_ == ShortStep::Answering)
        deadline_ = deadline + firstBurstPatience(taken.band, offered_burst_) +
                    connectPatience(taken.band, peer_deaf_after_, announced);
    if (kind == ControlJob::ShortConnect && short_ == ShortStep::Requesting) deadline_ = deadline;
    if (kind == ControlJob::ShortConnectAck && state_ == CallState::Answered) {
        state_ = CallState::Connected;
        emit(CallEventKind::Connected);
    }
}

// A short step's deadline ran out. The callee identifies; the caller tries again while its
// short attempts allow, then the full Connect series - never before a reply it missed could have
// ended and its sender heard again. The first full Connect waits only for the reply it missed: a
// callee still in the attempt listens for it (connectPatience). Another short call, or a Connect
// after that one, also waits out the callee's Ident.
void CallControl::shortTimeOut(SampleTime deadline, SampleTime decided_through) {
    const bool unanswered = short_ == ShortStep::Calling;
    if (short_ == ShortStep::Answering || (unanswered && short_attempt_ < settings_.short_attempts))
        leaveReplyTurn();
    deadline_.reset();
    answer_window_.reset();
    if (short_ == ShortStep::Answering) {
        endExchange();
        state_ = CallState::Idle;
        identifyAtEnd(std::max(decided_through, missedAnswerOver(band_, deadline)));
        return;
    }
    if (unanswered && short_attempt_ < settings_.short_attempts) {
        sendCallSignature(std::max(decided_through, missedAnswerOver(band_, deadline)));
        return;
    }
    const SampleTime missed = unanswered ? tx::signatureSamples(band_, wire::SignatureKind::Answer)
                                         : shortFrameSamples(band_);
    const SampleTime hears_again =
        link::replyNotBefore(deadline + missed, unanswered ? kMaxDeafAfter : peer_deaf_after_);
    if (by_burst_) {
        replaceFirstBurst(std::max(decided_through, hears_again));
        return;
    }
    // The full series is a new exchange under a new seq: a callee that sent frame 4 (lost here)
    // takes it as a renewed call, identifying this station and publishing the full setup, never
    // as a retry of the short one; and a late frame 4 opens nothing.
    endShort();
    drawSeq();
    sendConnect(std::max(decided_through, hears_again));
}

}  // namespace ultra::session
