// Dispatch rx's events to the call or its data path (docs/design/engine.md), queue the ACKs
// they leave to key and hand a received file to the frontend.

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "engine/closed_burst.hpp"
#include "engine/data_geometry.hpp"
#include "engine/first_burst.hpp"
#include "engine/station_impl.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/signature.hpp"

namespace ultra::engine {

namespace {

// The signature kind whose code rx decoded `event` at: a call's or an answer's, none for any other
// frame. The one test of whether a frame is a signature.
std::optional<wire::SignatureKind> signatureKindOf(const rx::RxEvent& event) {
    if (event.kind != rx::RxEventKind::FrameDecoded || event.modulation != tx::kControlModulation)
        return std::nullopt;
    for (const wire::SignatureKind kind : {wire::SignatureKind::Call, wire::SignatureKind::Answer})
        if (event.code == tx::signatureCode(kind)) return kind;
    return std::nullopt;
}

// A decoded call or answer signature: its fields, or none for any other frame or one wire refuses.
std::optional<wire::Signature> decodedSignature(const rx::RxEvent& event) {
    const std::optional<wire::SignatureKind> kind = signatureKindOf(event);
    if (!kind) return std::nullopt;
    return wire::openSignature(event.info, *kind);
}

// The code a decoded short-call frame names for the next one: an answer signature's reply
// code, a ShortConnect's answer code. None for any other frame.
std::optional<wire::ControlCode> namedBy(const rx::RxEvent& event,
                                         const std::optional<wire::Signature>& signature) {
    if (event.kind != rx::RxEventKind::FrameDecoded) return std::nullopt;
    if (signature) return signature->reply_code;
    const std::optional<wire::ControlFrame> frame = decodedControl(event);
    if (!frame || !std::holds_alternative<wire::ShortConnect>(frame->body)) return std::nullopt;
    return std::get<wire::ShortConnect>(frame->body).answer_code;
}

// A robust frame's span from the code rx decoded it at, never assumed from its kind
// (call_control.hpp).
SampleTime spanOf(const HeardChirp& chirp, const rx::RxEvent& event) {
    return tx::robustFrameSamples(chirp.band, event.modulation, event.code.air_bits,
                                  event.evidence.chirp_length);
}

// What a monitor or a sweep reads of a frame rx reports, decoded or lost.
StationEvent frameHeard(const rx::RxEvent& event, SampleTime at) {
    StationEvent heard_event{};
    heard_event.kind = StationEventKind::FrameHeard;
    heard_event.at = at;
    heard_event.frame_kind = event.kind;
    heard_event.modulation = event.modulation;
    heard_event.evidence = event.evidence;
    heard_event.code = event.code;
    heard_event.signature = decodedSignature(event);
    heard_event.named = namedBy(event, heard_event.signature);
    if (event.descriptor) {
        heard_event.data_rung = event.descriptor->rung;
        heard_event.data_frames = event.descriptor->frames;
    }
    return heard_event;
}

}  // namespace

std::optional<wire::ControlFrame> decodedControl(const rx::RxEvent& event) {
    if (event.kind != rx::RxEventKind::FrameDecoded || event.modulation != tx::kControlModulation)
        return std::nullopt;
    // A DATA block on spread can also pass the peer's key: openControl opens control lengths only.
    return wire::openControl(event.info);
}

void StationCore::Impl::deliver(const rx::RxEvent& event, SampleTime at) {
    const StationEvent heard_event = frameHeard(event, at);
    emit(heard_event);
    if (!data_rx && deliverFirstBurst(event)) return deliverData(event, at);
    if (data_rx && DataReceiver::isData(event)) {
        // Heard (above), but a read that began before this receiver's setup is no DATA of it, but
        // for the first burst that made the call. Nor is another first burst, whoever sent it.
        const SampleTime start = event.evidence.start;
        if (event.first_burst != rx::kNoFirstBurst) foreign_burst_at = start;
        if (start != foreign_burst_at && (start >= data_rx_from || start == first_burst_at))
            deliverData(event, at);
        return;
    }
    if (deliverSignature(event, heard_event.signature)) return;
    const auto frame = decodedControl(event);
    if (!frame) return;
    const HeardChirp chirp = heardChirpOf(event);
    noteControlCfo(chirp);
    const SampleTime samples = spanOf(chirp, event);
    const session::Heard heard{*frame,
                               chirp.band,
                               chirp.start,
                               samples,
                               event.evidence.channel_snr_db,
                               namedPriorBound(chirp, samples)};
    if (closingHeard(heard)) return;
    const std::uint32_t identified = calls->identifications();
    calls->heard(heard);
    emitIdentification(identified, at);
    // A control session accepted from the peer (a Connect's retry the answer did not reach) is the
    // call's evidence too; a renewed exchange drops the data first. A frame that ended the call
    // under a live transfer ends the transfer too.
    deliverIdentified(at);
    peerEndedTransfer(at);
    dropStaleData();
    if (!data_generation) return;
    noteEvidence(calls->lastPeerStart());
    std::erase_if(acks_due,
                  [&](const AckJob& ack) { return ack.burst_at < calls->lastPeerStart(); });
    if (calls->takeAckRequest()) repeatAck(calls->lastPeerStart(), calls->peerFreeAt());
}

// The caller of a first burst asks for its ACK again: the same claims, for what it holds has not
// changed. What the first one said of the next burst's chirp has expired: it comes behind the Full
// one. A callee with no ACK of that burst stays silent, and the full Connect follows. A closing
// call answers with Close.
void StationCore::Impl::repeatAck(SampleTime asked_at, SampleTime not_before) {
    if (!first_burst_ack) return;
    AckJob again = *first_burst_ack;
    again.again = true;
    again.word.anchor_optional = false;
    again.word.next_short = false;
    again.named_from.reset();
    again.not_before = not_before;
    again.burst_at = asked_at;
    if (data_rx->mustClose()) closeAck(again);
    peer_ready = std::max(peer_ready, again.not_before);
    acks_due.push_back(again);
}

// A short call's signature (rx accepted it at its code under SignatureCheck): session hears it
// with the code it names for the peer's next frame, rate's pick from the signature's reading.
bool StationCore::Impl::deliverSignature(const rx::RxEvent& event,
                                         const std::optional<wire::Signature>& signature) {
    if (!signatureKindOf(event)) return false;
    if (!signature) return true;  // a signature's code, but wire refuses its fields
    const HeardChirp chirp = heardChirpOf(event);
    noteControlCfo(chirp);
    const SampleTime samples = spanOf(chirp, event);
    calls->heardSignature({*signature, chirp.band, chirp.start, samples,
                           shortCodeAt(chirp.band, event.evidence.bit_information).choice,
                           event.evidence.channel_snr_db, namedPriorBound(chirp, samples)});
    return true;
}

// A new caller's first burst, its header read behind this station's answer signature: the call and
// its data receiver stand before the members come.
bool StationCore::Impl::deliverFirstBurst(const rx::RxEvent& event) {
    if (event.first_burst == rx::kNoFirstBurst) return false;
    const auto frame = wire::openCallBurst(event.info, {me, calls->keys().own});
    if (!frame) return false;
    const auto& head = std::get<wire::CallBurst>(frame->body);
    const HeardChirp chirp = heardChirpOf(event);
    noteControlCfo(chirp);
    calls->heardFirstBurst(
        {*frame, chirp.start,
         chirp.start + heardChirpToEnd(chirp.band, head.rung, head.frames,
                                       event.evidence.clock_ratio, event.evidence.chirp_length)});
    installSetups(step_from, event.first_burst);
    if (!data_rx) return false;
    first_burst_at = event.evidence.start;
    emitCallEvents(step_from);
    return true;
}

HeardChirp StationCore::Impl::heardChirpOf(const rx::RxEvent& event) const {
    return {event.evidence.band, airOf(event.evidence.start), event.evidence.cfo_hz,
            event.evidence.cfo_span_hz};
}

// The bound of the prior a Short chirp named from this frame is read at (session's
// Heard::prior_bound_hz): namedChirpPrior from the frame's end, `samples` after its start, which
// counts this station's own frame and deaf-after before the named one, as shortChirpPrior reads
// it.
double StationCore::Impl::namedPriorBound(const HeardChirp& frame, SampleTime samples) const {
    return namedChirpPrior(frame, frame.start + samples).bound_hz;
}

// A Short chirp this station named is read at the CFO of the peer frame it named it from (rx's
// Expectation::short_chirp): the latest control frame heard, for frames 3 and 4.
std::optional<sync::CfoPrior> StationCore::Impl::shortChirpPrior(SampleTime from) const {
    if (calls->acceptanceChirp() != sync::ChirpLength::Short || control_cfo.empty())
        return std::nullopt;
    return namedChirpPrior(control_cfo.back(), from);
}

void StationCore::Impl::emitIdentification(std::uint32_t before, SampleTime at) {
    if (calls->identifications() == before) return;
    StationEvent event{};
    event.kind = StationEventKind::PeerIdentified;
    event.at = at;
    event.peer = calls->peer();
    event.seq = calls->callSeq();
    event.callsign = calls->peerCallsign();
    emit(event);
}

// Link has checked the prefix bytes and hash. Session also knows the call's generation and
// any full name already heard. A disagreement rejects this burst before its answer can key.
void StationCore::Impl::identifyPrefix(DataOutcome& outcome, SampleTime at) {
    if (closing || calls->peerIdentified() || !data_generation) return;
    const auto caller = data_rx->caller();
    if (!caller) return;
    const auto before = calls->identifications();
    if (calls->identifyCaller(*data_generation, *caller)) {
        emitIdentification(before, at);
        return;
    }
    data_rx->closeCall();
    if (outcome.ack) closeAck(*outcome.ack);
}

// The call's evidence, and whose turn it is: a burst read, or one an answer is due to.
void StationCore::Impl::noteBurst(const DataOutcome& outcome, SampleTime air) {
    if (outcome.evidence || outcome.ack) calls->turns().burstHeard();
    if (!outcome.evidence) return;
    noteEvidence(air);
    data_heard = true;
    content_at = std::max(content_at, air);
}

void StationCore::Impl::deliverData(const rx::RxEvent& event, SampleTime at) {
    // Past the deadline it is no evidence and has no effect: an earlier burst rx has not yet
    // decided may still refresh the timer, so only decided progress ends the call (a failed late
    // chirp tore it down while that burst was open). A closing call has no live transfer to revive:
    // a DATA event within its lifetime is answered with Close, past the live call's 180 s bound
    // too; none extends it.
    const SampleTime air = airOf(event.evidence.start);
    if (closing ? air > closing_until : pastLinkLost(air)) return;
    DataOutcome outcome = data_rx->event(event, settings.keying.input_latency);
    if (data_rx->callerWentOn()) {
        calls->callerWentOn();
        first_burst_ack.reset();
        closing_ask.reset();
        std::erase_if(acks_due, [](const AckJob& ack) { return ack.again; });
    }
    identifyPrefix(outcome, at);
    // Timed when control decided it, as FrameHeard and FileReceived are: `air` is the burst's
    // anchor, which Settled carries apart as chirp_at.
    traceReceived(outcome, at);
    noteBurst(outcome, air);
    // A stream that names its caller owes its offset zero until that arrived, so its ACK claims no
    // identification and asks for the name again. A separate Ident has only the ACK to confirm it.
    // A Close proves nothing and ends the peer's transfer: it always goes (a hang-up has already
    // ended the exchange whose identification it would wait for).
    const bool close = outcome.ack && outcome.ack->word.type == wire::AckType::Close;
    // A control frame the peer sent since the burst ended its wait for this answer.
    const bool awaited = air >= calls->lastPeerStart();
    if (outcome.ack && awaited && (close || calls->peerIdentified() || data_rx->namesCaller())) {
        outcome.ack->burst_at = air;
        acks_due.push_back(*outcome.ack);
        if (!data_rx->callerWentOn()) first_burst_ack = *outcome.ack;
        peer_ready = std::max(peer_ready, outcome.ack->not_before);
    }
    if (outcome.expectation_changed) {
        requestDataExpectation(step_from);
    }
    if (closing) return;
    if (data_rx->status() != link::FileAssembler::Status::Complete) file_received = false;
    if (data_rx->mustClose()) {
        failTransfer(at, TransferEnd::FileCorrupt);
    } else if (event.last) {
        auto group = data_rx->finishBurst();
        if (!group.empty()) file_unidentified = std::move(group);
        deliverIdentified(at);
    }
}

// A completed group goes to the operator only after the sender's callsign is known.
void StationCore::Impl::deliverIdentified(SampleTime at) {
    // Only its own call's identification releases it: a later call's Connect proves another
    // exchange.
    const bool own_call = data_generation && calls->setupGeneration() == data_generation;
    const std::optional<wire::Callsign>& from = calls->peerCallsign();
    if (!file_unidentified || !own_call || !calls->peerIdentified() || !from) return;
    // Kept until the frontend's queue has room: FileReceived means takeFile() has it.
    for (auto& item : *file_unidentified)
        files_waiting.push_back({.peer = data_peer,
                                 .seq = calls->callSeq(),
                                 .content = std::move(item),
                                 .turn = data_turn,
                                 .from = *from});
    file_unidentified.reset();
    file_received = data_rx->status() == link::FileAssembler::Status::Complete;
    flushFiles(at);
}

void StationCore::Impl::flushFiles(SampleTime at) {
    while (!files_waiting.empty()) {
        StationEvent event{};
        event.kind = StationEventKind::FileReceived;
        event.at = at;
        event.peer = files_waiting.front().peer;
        event.seq = files_waiting.front().seq;
        event.turn = files_waiting.front().turn;
        event.item_end = files_waiting.front().content.end;
        if (!files_out.tryPush(std::move(files_waiting.front()))) return;
        emit(event);
        files_waiting.pop_front();
    }
}

}  // namespace ultra::engine
