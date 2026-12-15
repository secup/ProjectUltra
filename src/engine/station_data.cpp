// The data path's control side (docs/design/engine.md, The data path): the call's DataSetup
// installed and dropped by generation, rx's data and ACK events through DataReceiver and
// DataSender, their key-downs to Playout in order, and the link-lost timer. M3 sends one way: the
// caller sends the file queued by sendFile(), the answerer receives.

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "link/turn_timing.hpp"
#include "tx/ack_tx.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kControlCfoKept = 8;

}  // namespace

bool applyRequest(rx::RobustReceiver& receiver, rx::AckReceiver& acks,
                  const ReceiverRequest& request, wire::StationHash me, SampleTime consumed) {
    switch (request.kind) {
        case ReceiverRequest::Kind::Acceptance:
            applyAcceptance(receiver, request.acceptance, me);
            break;
        case ReceiverRequest::Kind::Expectation:
            receiver.setExpectation(request.expectation, request.from);
            break;
        case ReceiverRequest::Kind::AckWindow:
            if (consumed > request.window.from + rx::AckReceiver::kIdleHistory) return false;
            acks.expect(request.window);
            break;
    }
    return true;
}

// The receiver side's half (the receiver thread's, or control's Inline): a window set tags the ACK
// events after it; one set too late answers its turn with a miss.
std::optional<RxItem> StationCore::Impl::receiverApply(const ReceiverRequest& request) {
    const bool set = applyRequest(receiver, acks, request, me, rx_consumed);
    if (request.kind != ReceiverRequest::Kind::AckWindow) return std::nullopt;
    if (set) {
        rx_ack_turn = request.turn;
        return std::nullopt;
    }
    RxItem miss{std::nullopt, rx::AckEvent{}, 0, 0, 0};
    miss.ack->carrier_snr_db = -std::numeric_limits<double>::infinity();  // no reading
    miss.ack_turn = request.turn;
    return miss;
}

// Inline applies it now; Threads queues it, in order, for the receiver's next push.
void StationCore::Impl::request(ReceiverRequest&& next) {
    if (settings.threading == Threading::Inline) {
        const std::optional<RxItem> miss = receiverApply(next);
        if (miss && miss->ack) deliverAck(*miss->ack, miss->ack_turn, step_from);
        return;
    }
    requests_waiting.push_back(std::move(next));
    flushRequests();
}

// Threads: what waits goes to the receiver in order as room frees, every step (Codex on 90b2681a:
// pumped only by a new request, the last one could wait forever).
void StationCore::Impl::flushRequests() {
    while (!requests_waiting.empty() && requests_out.tryPush(std::move(requests_waiting.front())))
        requests_waiting.pop_front();
}

void StationCore::Impl::noteControlCfo(SampleTime air_start, double cfo_hz) {
    control_cfo.emplace_back(air_start, cfo_hz);
    if (control_cfo.size() > kControlCfoKept) control_cfo.pop_front();
}

// Every setup session published: the call's generation, peer and side of the transfer, the CFO rx
// measured on the peer frame it rests on. The answerer's expectation holds from the next
// unconsumed sample: its ConnectAck was just taken, so no DATA can have started yet.
void StationCore::Impl::installSetups(SampleTime from) {
    while (std::optional<session::DataSetup> setup = calls->takeSetup()) {
        if (closing) endClosing();  // a new call: the closing one is over
        data_tx.reset();
        data_rx.reset();
        acks_due.clear();
        open_turn.reset();
        data_generation = setup->generation;
        data_peer = setup->peer;
        file_received = false;
        data_heard = false;
        peer_ready = setup->peer_free_at;
        // Heard (and noted) in this step or an earlier one; a control step sees far fewer than
        // kControlCfoKept frames, so a miss is a fault.
        const auto frame = std::find_if(control_cfo.begin(), control_cfo.end(), [&](const auto& c) {
            return c.first == setup->peer_frame_start;
        });
        assert(frame != control_cfo.end());
        data_cfo_hz = frame != control_cfo.end() ? frame->second : 0.0;
        last_evidence = setup->peer_frame_start;
        if (setup->role == session::CallRole::Caller) {
            if (file_to_send) data_tx = std::make_unique<DataSender>(*setup, me, *file_to_send);
            file_to_send.reset();
            continue;
        }
        data_rx =
            std::make_unique<DataReceiver>(*setup, me, reducers.reducerFor(kDataOfdmGeometry));
        ReceiverRequest next{};
        next.kind = ReceiverRequest::Kind::Expectation;
        next.expectation = data_rx->expectation();
        next.from = from;
        request(std::move(next));
    }
}

// The call's setup no longer stands (session ended or renewed its exchange): its data state goes
// before any later result is read, and the receiver goes back to session's acceptance.
void StationCore::Impl::dropStaleData() {
    if (closing || !data_generation || calls->setupGeneration() == data_generation) return;
    reapply_acceptance = reapply_acceptance || data_rx != nullptr;
    data_tx.reset();
    data_rx.reset();
    acks_due.clear();
    data_generation.reset();
    open_turn.reset();
}

// A control frame just ended the call under a live transfer (the peer's Disconnect, or its new
// Connect): the transfer failed, the peer's doing. A transfer is under way as link loss judges it:
// a sender's, or a receiver's once it heard DATA of the call and until it holds the whole file
// (every answerer holds a receiver from the setup on); one closing reported its own end.
void StationCore::Impl::peerEndedTransfer(SampleTime at) {
    if (closing || !data_generation || calls->setupGeneration() == data_generation) return;
    if (!data_tx && !(data_rx && data_heard && !file_received)) return;
    StationEvent event{};
    event.kind = StationEventKind::TransferFailed;
    event.transfer_end = TransferEnd::PeerClosed;
    event.at = at;
    event.peer = data_peer;
    emit(event);
}

// The transfer's end (FileSent, TransferFailed), named for its own peer: the call ends, once the
// peer hears again. (A received file keeps the call: a lost final ACK's resend is answered again.)
void StationCore::Impl::endTransfer(StationEventKind kind, SampleTime at, TransferEnd why) {
    StationEvent event{};
    event.kind = kind;
    event.transfer_end = why;
    event.at = at;
    event.peer = data_peer;
    emit(event);
    hangUpCall(false);
}

// Every hang-up (the operator's, a transfer's end, link loss): the call's Disconnect waits until
// the peer surely hears again, an answer still on its way included (Codex on 2af05a14). A
// transfer's end hangs up only its own call; the operator's ends whatever call session holds.
void StationCore::Impl::hangUpCall(bool operator_command) {
    if (closing) {
        if (operator_command) calls->hangUp();  // a call begun since; the closing one is over
        return;
    }
    const bool own_call = data_generation && calls->setupGeneration() == data_generation;
    // A receiver is heard only in its ACK turn: its teardown rides there (link.md, Close).
    if (operator_command && own_call && data_rx) {
        enterClosing();
        return;
    }
    const bool hold = own_call && data_tx && data_tx->awaitingEnd();
    if (own_call) {
        SampleTime ready = peer_ready;
        if (data_tx) ready = std::max(ready, data_tx->peerFreeBound());
        if (data_rx)
            ready = std::max(ready, data_rx->openBurstAnswerBound(settings.keying.input_latency));
        calls->peerBusyUntil(ready);
    }
    if (hold) held_teardown = HeldTeardown{*data_generation, data_tx->timing()};
    if (own_call || operator_command) calls->hangUp();
    // The burst on the air ends we know not when: its report sets the Disconnect's time.
    if (hold) calls->retimeDisconnect(kHeldJob);
    dropStaleData();
}

// The key-downs Playout reported: each to its owner (session or the data sender), then FrameSent.
void StationCore::Impl::takeReports(SampleTime from) {
    audio::KeyDownReport report{};
    while (playout.takeReport(report)) {
        assert(!keyed.empty());
        const KeyedJob job = keyed.front();
        keyed.pop_front();
        if (job.kind == KeyedJob::Kind::Control)
            calls->sent(session::Sent{report.frame_end, report.hears_again});
        else {
            releaseTeardown(job, report);
            reportData(job, report, from);
        }
        StationEvent sent_event{};
        sent_event.kind = StationEventKind::FrameSent;
        sent_event.at = report.frame_end;
        emit(sent_event);
    }
}

// The held burst's report: the Disconnect waits for its latest possible answer's end, plus the
// peer's deaf-after and the guard (as SenderTurns::peerFreeBound, from the report's end).
void StationCore::Impl::releaseTeardown(const KeyedJob& job, const audio::KeyDownReport& report) {
    if (!held_teardown || job.kind != KeyedJob::Kind::Data ||
        job.generation != held_teardown->generation)
        return;
    const link::ReplyWindow window =
        link::replyWindow(report.frame_end, held_teardown->timing.my_deaf_after);
    calls->retimeDisconnect(link::replyNotBefore(window.latest + tx::renderedAckSamples(),
                                                 held_teardown->timing.peer_deaf_after));
    held_teardown.reset();
}

// Link lost at `air` (docs/design/link.md: 180 s with nothing qualifying from the peer): evidence
// starting later revives nothing, whatever window it fell in (Codex on 2af05a14).
bool StationCore::Impl::pastLinkLost(SampleTime air) const {
    return data_generation && air > last_evidence + kLinkLostSamples;
}

void StationCore::Impl::noteEvidence(SampleTime air) {
    if (!pastLinkLost(air)) last_evidence = std::max(last_evidence, air);
}

void StationCore::Impl::deliverData(const rx::RxEvent& event, SampleTime at) {
    // Past the deadline it is no evidence and has no effect: an earlier burst rx has not yet
    // decided may still refresh the timer, so only decided progress ends the call (Codex on
    // f6541dd6: a failed late chirp tore it down while that burst was open).
    // A closing call has no live transfer to revive: a DATA event within its lifetime is answered
    // with Close (Codex on 0794985f), past the live call's 180 s bound too; none extends it.
    const SampleTime air = airOf(event.evidence.start);
    if (closing ? air > closing_until : pastLinkLost(air)) return;
    const link::FileAssembler::Status before = data_rx->status();
    const DataOutcome outcome = data_rx->event(event, settings.keying.input_latency);
    if (outcome.evidence) {
        noteEvidence(air);
        data_heard = true;
    }
    if (outcome.ack) {
        acks_due.push_back(*outcome.ack);
        peer_ready = std::max(peer_ready, outcome.ack->not_before);
    }
    if (outcome.expectation_changed) {
        ReceiverRequest next{};
        next.kind = ReceiverRequest::Kind::Expectation;
        next.expectation = data_rx->expectation();
        next.from = step_from;
        request(std::move(next));
    }
    const link::FileAssembler::Status status = data_rx->status();
    if (status == before || closing) return;  // a closed call delivers and fails nothing
    if (status == link::FileAssembler::Status::Complete) {
        // Kept until the frontend's queue has room: FileReceived means takeFile() has it.
        const std::span<const std::uint8_t> file = data_rx->file();
        files_waiting.emplace_back(data_peer, std::vector<std::uint8_t>(file.begin(), file.end()));
        file_received = true;
        flushFiles(at);
    } else if (status == link::FileAssembler::Status::Corrupt) {
        endTransfer(StationEventKind::TransferFailed, at, TransferEnd::FileCorrupt);
    }
}

void StationCore::Impl::flushFiles(SampleTime at) {
    while (!files_waiting.empty()) {
        if (!files_out.tryPush(std::move(files_waiting.front().second))) return;
        StationEvent event{};
        event.kind = StationEventKind::FileReceived;
        event.at = at;
        event.peer = files_waiting.front().first;
        emit(event);
        files_waiting.pop_front();
    }
}

// The window's one event: only the open window's turn closes it (an event of a dropped call, or of
// a window set too late and already answered, is no answer).
void StationCore::Impl::deliverAck(const rx::AckEvent& event, std::uint32_t turn, SampleTime at) {
    if (!data_tx || open_turn != turn) return;
    open_turn.reset();
    StationEvent heard{};
    heard.kind = StationEventKind::AckHeard;
    heard.at = at;
    heard.peer = data_peer;
    heard.frame_kind = event.decoded ? rx::RxEventKind::FrameDecoded : rx::RxEventKind::FrameFailed;
    heard.evidence.start = event.start;
    heard.evidence.carrier_snr_db = event.carrier_snr_db;
    heard.evidence.chirp_strength = event.sync;
    if (event.decoded && pastLinkLost(airOf(event.start))) {
        emit(heard);
        linkLost(at);
        return;
    }
    if (DataSender::closedBy(event)) {
        emit(heard);
        noteEvidence(airOf(event.start));
        endTransfer(StationEventKind::TransferFailed, at, TransferEnd::PeerClosed);
        return;
    }
    heard.ack_answered = data_tx->answered(event, settings.keying.input_latency);
    emit(heard);
    if (heard.ack_answered) noteEvidence(airOf(event.start));
    peer_ready = std::max(peer_ready, data_tx->peerFreeAt());
    (void)senderEnded(at);
}

// The sender's transfer is over: acknowledged whole, or failed (on an answer, or when planning the
// next burst finds a frame's sends spent).
bool StationCore::Impl::senderEnded(SampleTime at) {
    if (data_tx->done()) {
        endTransfer(StationEventKind::FileSent, at);
        return true;
    }
    if (!data_tx->failed()) return false;
    endTransfer(StationEventKind::TransferFailed, at,
                data_tx->withoutProgress() ? TransferEnd::NoProgress : TransferEnd::SendsSpent);
    return true;
}

// A data burst's report opens its ACK window, under the next turn.
void StationCore::Impl::reportData(const KeyedJob& job, const audio::KeyDownReport& report,
                                   SampleTime /*from*/) {
    if (job.kind != KeyedJob::Kind::Data || !data_tx || job.generation != data_generation) return;
    ReceiverRequest next{};
    next.kind = ReceiverRequest::Kind::AckWindow;
    next.window = data_tx->sent(report.frame_end, settings.keying.input_latency, data_cfo_hz);
    open_turn = ++ack_turn;
    next.turn = *open_turn;
    request(std::move(next));
}

// After session's jobs: the answerer's ACKs, then the sender's next burst, each when Playout would
// key it (nextJob charges sends, so it is planned only then).
void StationCore::Impl::submitData(SampleTime from, SampleTime take_until, std::size_t lead_in) {
    if (!data_generation) return;
    // The call's generation as the loop began: an iteration that ended the call (its sender's
    // limits spent) keys nothing more.
    const std::uint32_t generation = *data_generation;
    while (data_generation == generation && playout.readyToKey(take_until - period_size)) {
        audio::KeyDown key_down{};
        key_down.lead_in = lead_in;
        KeyedJob keyed_job{KeyedJob::Kind::Ack, generation};
        if (!acks_due.empty()) {
            const AckJob& ack = acks_due.front();
            if (!keysNow(ack.not_before, take_until)) return;
            key_down.not_before = ack.not_before;
            key_down.audio = tx::voxLeadIn(lead_in, settings.peak);
            const std::vector<float> audio = tx::renderAck(ack.word, ack.key, settings.peak);
            key_down.audio.insert(key_down.audio.end(), audio.begin(), audio.end());
            acks_due.pop_front();
        } else if (data_tx) {
            if (senderEnded(from)) return;
            const std::optional<SampleTime> ready = data_tx->readyAt();
            if (!ready || !keysNow(std::max(*ready, from), take_until)) return;
            const std::optional<tx::TxJob> job = data_tx->nextJob(from);
            if (!job) {
                (void)senderEnded(from);  // planning found a frame's sends spent
                return;
            }
            key_down.not_before = job->not_before;
            key_down.audio = tx::renderJob(*job, lead_in, render_cache);
            keyed_job.kind = KeyedJob::Kind::Data;
        } else {
            return;
        }
        const bool queued = playout.submit(std::move(key_down));
        assert(queued);
        (void)queued;
        keyed.push_back(keyed_job);
        if (keyed_job.kind == KeyedJob::Kind::Data) renderAhead();
    }
}

// Link lost (docs/design/link.md): nothing of the call from the peer for 180 s of decided air,
// judged once no ACK window is still to decide (its sync may sit just before the deadline; one
// after it is link loss all the same, deliverAck).
void StationCore::Impl::checkLinkLost(SampleTime decided_through) {
    if (!data_generation || open_turn || closingHolds(decided_through)) return;
    if (pastLinkLost(decided_through)) linkLost(decided_through);
}

// A transfer under way fails: the sender's, or the receiver's once it heard DATA of the call and
// its file is not whole. Any other call just ends (a received file, a caller with nothing to send:
// the answerer cannot tell from the handshake whether a file was meant).
void StationCore::Impl::linkLost(SampleTime at) {
    if (data_tx || (data_rx && data_heard && !file_received)) {
        endTransfer(StationEventKind::TransferFailed, at, TransferEnd::LinkLost);
        return;
    }
    hangUpCall(false);
}

}  // namespace ultra::engine
