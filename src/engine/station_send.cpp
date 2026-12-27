// The data path's sending side (docs/design/engine.md, The data path): each burst's report opens
// its ACK window, the window's one event answers it through DataSender, and the transfer ends when
// the file is acknowledged whole or its limits are spent.

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <utility>

#include "engine/station_impl.hpp"
#include "link/callsign_item.hpp"

namespace ultra::engine {

void StationCore::Impl::installSender(const session::DataSetup& setup, SampleTime at) {
    const bool later = setup.turn != 0;
    const std::optional<wire::Callsign>& named = calls->peerCallsign();
    if (later ? !named : !dialled) return;
    std::optional<link::PreparedBatch>& kept = later ? turn_batch : dialled->batch;
    std::size_t taken = 0;
    if (!kept) {
        const auto queue =
            std::ranges::find(queues, later ? *named : dialled->peer, &PeerQueue::peer);
        if (queue == queues.end()) return;
        taken = later ? queue->items.plannedItems() : dialled->items;
        kept = queue->items.take(taken);
        if (queue->items.empty()) queues.erase(queue);
    }
    link::CallsignItem item{};
    std::span<const std::uint8_t> prefix;
    if (setup.callsign_item) {
        item = link::encodeCallsignItem(settings.callsign);
        prefix = item;
    }
    // Only the call's first transfer can go on in another.
    const link::PreparedBatch batch =
        later ? *kept
              : continuing.started(setup, dialled->peer, *kept, {prefix.begin(), prefix.end()});
    data_tx =
        std::make_unique<DataSender>(setup, me, batch.stream, settings.chirpless_floor_db, prefix);
    data_tx->trackItems(batch.ends);
    // A first burst may still give way to a Connect, whose sender sends it all again.
    if (!later && !setup.by_burst) dialled.reset();
    outcome_due = true;
    if (taken == 0) return;  // a full call sends its first burst's batch again
    StationEvent event{};
    event.kind = StationEventKind::ItemsTaken;
    event.at = at;
    event.peer = setup.peer;
    event.seq = setup.seq;
    event.dial = data_dial;
    event.turn = setup.turn;
    event.items = static_cast<std::uint32_t>(taken);
    emit(event);
    emitReceipts(at);
}

// The transfer's failure, naming its own peer even if a different call has since started.
void StationCore::Impl::reportFailure(SampleTime at, TransferEnd why) {
    StationEvent event{};
    event.kind = StationEventKind::TransferFailed;
    event.transfer_end = why;
    event.at = at;
    event.peer = data_peer;
    event.seq = data_seq;
    event.dial = data_dial;
    event.turn = data_turn;
    emit(event);
    if (!data_tx) return;
    if (data_turn == 0) continuing.interrupted(data_tx->acknowledged());
    turn_batch.reset();
    dialled.reset();  // a first burst's batch: reported
    outcome_due = false;
}

// The sender goes: items it took and nobody spoke for end here, this station having ended the
// call. A first burst's batch is still the dial's, for the Connect that may follow (abandonDial).
void StationCore::Impl::dropSender() {
    if (data_tx && outcome_due && !(dialled && dialled->batch))
        reportFailure(step_from, TransferEnd::HungUp);
    data_tx.reset();
}

// The dial is over. A batch it still holds went out in a first burst nobody answered, and perhaps
// arrived: it is never sent again, and its end is reported.
void StationCore::Impl::abandonDial(SampleTime at, TransferEnd why) {
    if (dialled && dialled->batch) {
        StationEvent event{};
        event.kind = StationEventKind::TransferFailed;
        event.transfer_end = why;
        event.at = at;
        event.peer = wire::hashCallsign(dialled->peer);
        event.dial = dialled->number;
        emit(event);
        outcome_due = false;
    }
    dialled.reset();
}

namespace {

StationEvent ackHeard(const rx::AckEvent& event, wire::StationHash peer, SampleTime at) {
    StationEvent heard{};
    heard.kind = StationEventKind::AckHeard;
    heard.at = at;
    heard.peer = peer;
    heard.frame_kind = event.decoded ? rx::RxEventKind::FrameDecoded : rx::RxEventKind::FrameFailed;
    heard.evidence.start = event.start;
    heard.evidence.carrier_snr_db = event.carrier_snr_db;
    heard.evidence.chirp_strength = event.sync;
    heard.ack_early = event.early;
    heard.ack_attempts = static_cast<std::uint32_t>(event.attempts);
    return heard;
}

}  // namespace

// The window's one event: only the open window's turn closes it (an event of a dropped call, or of
// a window set too late and already answered, is no answer).
void StationCore::Impl::deliverAck(const rx::AckEvent& event, std::uint32_t turn, SampleTime at) {
    if (!data_tx) return;
    if (open_turn != turn) {
        traceLateAck(event, at);
        return;
    }
    StationEvent heard = ackHeard(event, data_peer, at);
    // A first burst's turn stays open while frame 3 asks for its answer (reportAsk).
    if (!event.decoded && calls->asksAfterBurst(data_tx->peerFreeBound())) {
        emit(heard);
        return;
    }
    open_turn.reset();
    if (closing) {
        closingAnswered(event, turn, at);
        return;
    }
    if (event.decoded && pastLinkLost(airOf(event.start))) {
        traceAnswer(turn, at, TraceDisposition::Expired, event);
        emit(heard);
        linkLost(at);
        return;
    }
    if (DataSender::closedBy(event)) {
        traceAnswer(turn, at, TraceDisposition::Closed, event);
        emit(heard);
        noteEvidence(airOf(event.start));
        calls->turns().acknowledged();
        failTransfer(at, TransferEnd::PeerClosed);
        return;
    }
    heard.ack_answered = data_tx->answered(event, settings.keying.input_latency);
    // For a short call with content ARQ retries the unacknowledged prefix with its frame.
    // Only a separate Ident can be re-keyed by session.
    if (heard.ack_answered) {
        dialled.reset();
        calls->dataAnswered();
        calls->turns().acknowledged();
        content_at = std::max(content_at, airOf(event.start));
        emitCallEvents(at);
    } else {
        calls->dataUnanswered(data_tx->peerFreeAt());
    }
    traceAnswer(turn, at, data_tx->lastDisposition(), event);
    emit(heard);
    emitReceipts(at);
    if (heard.ack_answered) noteEvidence(airOf(event.start));
    peer_ready = std::max(peer_ready, data_tx->peerFreeAt());
    (void)senderEnded(at);
}

// The answer to the last burst of a sender that hung up in the peer's grant. The peer read the
// burst: it waits for this station, whose Disconnect may go. The batch's end is already reported.
void StationCore::Impl::closingAnswered(const rx::AckEvent& event, std::uint32_t turn,
                                        SampleTime at) {
    StationEvent heard = ackHeard(event, data_peer, at);
    const bool late = event.decoded && airOf(event.start) > closing_until;
    const bool closed = !late && DataSender::closedBy(event);
    const SampleTime latest = data_tx->peerFreeBound();
    const bool answered =
        !late && !closed && data_tx->answered(event, settings.keying.input_latency);
    heard.ack_answered = answered;
    traceAnswer(turn, at,
                late     ? TraceDisposition::Expired
                : closed ? TraceDisposition::Closed
                         : data_tx->lastDisposition(),
                event);
    emit(heard);
    if (!closed && !answered) return;
    calls->retimeDisconnect(closed ? latest : data_tx->peerFreeAt());
    endClosing();
}

void StationCore::Impl::emitReceipts(SampleTime at) {
    for (const auto end : data_tx->newlyReceived()) {
        StationEvent receipt{};
        receipt.kind = StationEventKind::FileSent;
        receipt.at = at;
        receipt.peer = data_peer;
        receipt.seq = data_seq;
        receipt.dial = data_dial;
        receipt.turn = data_turn;
        receipt.item_end = end;
        emit(receipt);
    }
}

// The sender's transfer is over: acknowledged whole, or failed (on an answer, or when planning the
// next burst finds a frame's sends spent).
bool StationCore::Impl::senderEnded(SampleTime at) {
    if (data_tx->done()) {
        outcome_due = false;
        if (data_turn == 0) continuing.delivered();
        if (batchOver()) return true;
        hangUpCall(false);  // each item already has its own receipt
        return true;
    }
    if (!data_tx->failed()) return false;
    failTransfer(at,
                 data_tx->withoutProgress() ? TransferEnd::NoProgress : TransferEnd::SendsSpent);
    return true;
}

namespace {

// An ACK window opens where this station hears again (before that its stream is silence): a peer
// whose sound path is quicker than its settings say answers before link's window, and the word's
// key says whose answer it is.
void openFromHearing(rx::AckWindow& window, const audio::KeyDownReport& report,
                     SampleTime input_latency) {
    const SampleTime hears = report.planned_end + report.hears_again - report.frame_end;
    window.from = std::min(window.from, tx::ackSyncOfAudioStart(hears) + input_latency);
}

}  // namespace

// Every reported DATA burst owns a turn. Only a live sender opens an ACK window.
void StationCore::Impl::reportData(const KeyedJob& job, const audio::KeyDownReport& report) {
    const auto turn = ++ack_turn;
    if (!data_tx || job.generation != data_generation) {
        if (job.retired) {
            traceBurst(*job.retired, report, job.generation, turn);
            traceCancelled(job.generation, turn, report.frame_end);
        }
        return;
    }
    ReceiverRequest next{};
    next.kind = ReceiverRequest::Kind::AckWindow;
    // The announced end, not the audio's: a burst stopped early (or cut by a fault) is answered
    // where its descriptor said it ends.
    if (report.first_missing || report.frame_end != report.planned_end) data_tx->partlyAired();
    next.window = data_tx->sent(report.planned_end, settings.keying.input_latency, data_cfo_hz);
    openFromHearing(next.window, report, settings.keying.input_latency);
    turn_held_until = std::max(turn_held_until, report.planned_end);
    open_turn = turn;
    next.turn = turn;
    // Inline may answer a late window inside request().
    traceBurst(data_tx->lastBurst(), report, job.generation, turn);
    if (report.skipped) {  // nothing to answer: the window closes empty at once
        rx::AckEvent none{};
        none.carrier_snr_db = -std::numeric_limits<double>::infinity();
        deliverAck(none, turn, step_from);
        return;
    }
    request(std::move(next));
}

// Frame 3 left the air behind an unanswered first burst: a callee that read the burst keys its ACK
// again in frame 4's place, for the turn still open.
void StationCore::Impl::reportAsk(const audio::KeyDownReport& report) {
    if (!data_tx || !open_turn || !calls->askingAfterBurst()) return;
    ReceiverRequest next{};
    next.kind = ReceiverRequest::Kind::AckWindow;
    next.window = data_tx->asked(report.planned_end, settings.keying.input_latency, data_cfo_hz);
    openFromHearing(next.window, report, settings.keying.input_latency);
    next.turn = *open_turn;
    request(std::move(next));
}

// An ACK left the air. One that named the next burst's chirp Short: the receiver reads a short
// chirp at the prior of the frame it was named from, from the ACK's end; any other ACK names it no
// more. The naming opens no epoch, so a resend still joins its first copy. One that said
// anchor_optional: the next burst may come without its anchor, in the ACK's reply window, which
// the receiver searches from now on (rx.md, OFDM bursts without the anchor), under a new
// expectation that carries the name too.
void StationCore::Impl::reportAck(const KeyedJob& job, const audio::KeyDownReport& report) {
    if (job.kind != KeyedJob::Kind::Ack || !data_rx || job.generation != data_generation) return;
    const bool was_named = named_data_short.has_value();
    named_data_short.reset();
    if (job.named_from) named_data_short = namedChirpPrior(*job.named_from, report.planned_end);
    if (job.word.anchor_optional) {
        data_rx->ackSent(report.planned_end, settings.keying.input_latency);
        requestDataExpectation(step_from);
    } else if (was_named || named_data_short) {
        ReceiverRequest next{};
        next.kind = ReceiverRequest::Kind::ShortChirp;
        next.short_chirp = named_data_short;
        next.from = step_from;
        request(std::move(next));
    }
}

}  // namespace ultra::engine
