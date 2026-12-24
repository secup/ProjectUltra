// The data path's control side (docs/design/engine.md, The data path): the call's DataSetup
// installed and dropped by generation, the receiver's requests, the key-downs of both sides to
// Playout in order, and the link-lost timer (station_send.cpp and station_receive.cpp hold each
// side's events). M3 sends one way: the caller sends the file queued by sendFile().

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "engine/burst_pump.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "link/turn_timing.hpp"
#include "phy/ofdm.hpp"
#include "tx/ack_tx.hpp"
#include "tx/burst_stream.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"
#include "tx/tx_job.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kControlCfoKept = 8;

}  // namespace

// The receiver side's half (the receiver thread's, or control's Inline): a window set tags the ACK
// events after it; one set too late answers its turn with a miss.
std::optional<RxItem> StationCore::Impl::receiverApply(const ReceiverRequest& request) {
    const Band band = request.band.value_or(settings.band);
    rx_in_call = request.band.has_value();
    const bool set = applyRequest(receiver, acks[indexOf(band)], request,
                                  {.me = me,
                                   .budget = readBudget(settings),
                                   .band = band,
                                   .reducer = reducers.reducerFor(phy::ofdmOf(band))},
                                  rx_consumed);
    if (request.kind != ReceiverRequest::Kind::AckWindow) return std::nullopt;
    if (set) {
        rx_ack_turn = request.turn;
        rx_ack_band = band;
        return std::nullopt;
    }
    RxItem miss{std::nullopt, rx::AckEvent{}, 0, 0, 0};
    miss.ack->carrier_snr_db = -std::numeric_limits<double>::infinity();  // no reading
    miss.ack_turn = request.turn;
    return miss;
}

// The band the receiver follows: the call's, from the frame that made it to the end of its closing.
// A redial queued behind that closing has its own already.
std::optional<Band> StationCore::Impl::callBand() const {
    if (data_rx || data_tx) return data_band;
    if (calls->state() == session::CallState::Idle) return std::nullopt;
    return calls->band();
}

// Inline applies it now; Threads queues it, in order, for the receiver's next push.
void StationCore::Impl::request(ReceiverRequest&& next) {
    next.band = callBand();
    if (settings.threading == Threading::Inline) {
        const std::optional<RxItem> miss = receiverApply(next);
        if (miss && miss->ack) deliverAck(*miss->ack, miss->ack_turn, step_from);
        return;
    }
    requests_waiting.push_back(std::move(next));
    flushRequests();
}

// Threads: what waits goes to the receiver in order as room frees, every step (pumped only by a new
// request, the last one could wait forever).
void StationCore::Impl::flushRequests() {
    while (!requests_waiting.empty() && requests_out.tryPush(std::move(requests_waiting.front())))
        requests_waiting.pop_front();
}

void StationCore::Impl::noteControlCfo(const HeardChirp& frame) {
    control_cfo.push_back(frame);
    if (control_cfo.size() > kControlCfoKept) control_cfo.pop_front();
}

// Every setup session published: the call's generation, peer and side of the transfer, the CFO rx
// measured on the peer frame it rests on. The answerer's expectation holds from the next
// unconsumed sample: its ConnectAck was just taken, so no DATA can have started yet.
void StationCore::Impl::installSetups(SampleTime from, rx::FirstBurstId first) {
    while (const std::optional<session::DataSetup> setup = calls->takeSetup()) {
        if (closing) endClosing();  // a new call: the closing one is over
        traceRetirement();
        data_tx.reset();
        data_rx.reset();
        acks_due.clear();
        first_burst_ack.reset();
        open_turn.reset();
        data_generation = setup->generation;
        data_band = setup->band;
        data_peer = setup->peer;
        data_dial = setup->role == session::CallRole::Caller && dialled ? dialled->number : 0;
        file_received = false;
        file_unidentified.reset();
        data_heard = false;
        peer_ready = setup->peer_free_at;
        // Heard (and noted) in this step or an earlier one; a control step sees far fewer than
        // kControlCfoKept frames, so a miss is a fault.
        const auto frame = std::find_if(control_cfo.begin(), control_cfo.end(), [&](const auto& c) {
            return c.start == setup->peer_frame_start;
        });
        assert(frame != control_cfo.end());
        data_cfo_hz = frame != control_cfo.end() ? frame->cfo_hz : 0.0;
        named_data_short.reset();
        if (setup->first_chirp == sync::ChirpLength::Short && frame != control_cfo.end())
            named_data_short = namedChirpPrior(*frame, from);
        last_evidence = setup->peer_frame_start;
        if (setup->role == session::CallRole::Caller) {
            installSender(*setup, from);
            continue;
        }
        data_rx = std::make_unique<DataReceiver>(
            *setup, me, reducers.reducerFor(phy::ofdmOf(setup->band)),
            RateSetup{.commands = settings.receiver_commands,
                      .policy = settings.ofdm_rate,
                      .scripted = settings.scripted_ofdm_wishes},
            readBudget(settings));
        data_rx_from = from;
        first_burst_at.reset();
        foreign_burst_at.reset();
        requestDataExpectation(from, first);
    }
}

// A burst this station named Short is read at its prior too; a resend goes Full, which every
// expectation reads.
void StationCore::Impl::requestDataExpectation(SampleTime from, rx::FirstBurstId first) {
    ReceiverRequest next{};
    next.kind = ReceiverRequest::Kind::Expectation;
    next.expectation = data_rx->expectation();
    next.expectation.short_chirp = named_data_short;
    next.from = from;
    next.first_burst = first;
    request(std::move(next));
}

// The call's setup no longer stands (session ended or renewed its exchange): its data state goes
// before any later result is read, and the receiver goes back to session's acceptance.
void StationCore::Impl::dropStaleData() {
    if (closing || !data_generation || calls->setupGeneration() == data_generation) return;
    reapply_acceptance = reapply_acceptance || data_rx != nullptr;
    traceRetirement();
    data_tx.reset();
    data_rx.reset();
    acks_due.clear();
    data_generation.reset();
    file_unidentified.reset();  // its failure was reported (peerEndedTransfer)
    open_turn.reset();
}

// A control frame just ended the call under a live transfer (the peer's Disconnect, or its new
// Connect): the transfer failed, the peer's doing. A transfer is under way as link loss judges it:
// a sender's, or a receiver's once it heard DATA of the call and until it holds the whole file
// (every answerer holds a receiver from the setup on); one closing reported its own end.
void StationCore::Impl::peerEndedTransfer(SampleTime at) {
    if (closing || !data_generation || calls->setupGeneration() == data_generation) return;
    if (calls->resumes(*data_generation)) return;  // the call's own: its batch goes anew
    if (!data_tx && !(data_rx && data_heard && !file_received)) return;
    StationEvent event{};
    event.kind = StationEventKind::TransferFailed;
    event.transfer_end =
        file_unidentified ? TransferEnd::PeerUnidentified : TransferEnd::PeerClosed;
    event.at = at;
    event.peer = data_peer;
    event.dial = data_dial;
    emit(event);
    if (data_tx) dialled.reset();  // a first burst's batch: reported
}

// Failure names the peer of this transfer, even if a different call has since started.
void StationCore::Impl::failTransfer(SampleTime at, TransferEnd why) {
    StationEvent event{};
    event.kind = StationEventKind::TransferFailed;
    event.transfer_end = why;
    event.at = at;
    event.peer = data_peer;
    event.dial = data_dial;
    emit(event);
    if (data_tx) dialled.reset();  // a first burst's batch: reported
    hangUpCall(false);
}

// Every hang-up (the operator's, a transfer's end, link loss): the call's Disconnect waits until
// the peer surely hears again, an answer still on its way included. A transfer's end hangs up only
// its own call; the operator's ends whatever call session holds.
void StationCore::Impl::hangUpCall(bool operator_command) {
    if (closing) {
        if (operator_command) calls->hangUp();  // a call begun since; the closing one is over
        return;
    }
    const bool own_call = data_generation && calls->setupGeneration() == data_generation;
    // The sender listens for an ACK. Keep the receiver and its key for a retry if the
    // file's rejection or the operator's hang-up is lost on the air (link.md, Close).
    if (own_call && data_rx && (operator_command || data_rx->mustClose())) {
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
    if (hold)
        held_teardown = HeldTeardown{*data_generation, data_tx->timing(),
                                     data_tx->ackShape().rendered_samples, data_tx->lateBy()};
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
        if (burst_pump) burst_pump->retire(report, from);
        const KeyedJob job = std::move(keyed.front());
        keyed.pop_front();
        meterKeyDown(report);
        if (report.first_missing) underruns.fetch_add(1, std::memory_order_relaxed);
        traceSpan(job, report);
        if (job.kind == KeyedJob::Kind::Control) {
            calls->sent(session::Sent{
                .frame_end = report.frame_end,
                .hears_again = report.hears_again,
                .whole = !report.first_missing && report.frame_end == report.planned_end,
                .planned_end = report.planned_end});
            if (job.control) {
                StationEvent control_event{};
                control_event.kind = StationEventKind::ControlSent;
                control_event.at = report.frame_end;
                control_event.peer = job.control->to;
                control_event.control = job.control->kind;
                control_event.short_code = job.control->code;
                emit(control_event);
                if (job.control->kind == session::ControlJob::ShortConnect) reportAsk(report);
            }
        } else {
            calls->keyedWithoutCallsign(report.frame_end);  // DATA and ACKs carry no callsign
            releaseTeardown(job, report);
            reportData(job, report, from);
            reportAck(job, report);
            if (job.kind == KeyedJob::Kind::Ack) traceAck(job, report);
        }
        StationEvent sent_event{};
        sent_event.kind = StationEventKind::FrameSent;
        sent_event.at = report.frame_end;
        sent_event.data_frames = job.data_frames;
        sent_event.data_rung = job.rung;
        emit(sent_event);
    }
}

// The peer answers the descriptor's full span even if the renderer stops partway, and a peer that
// lost a tail burst's descriptor from where W would have ended (late_by). A held Disconnect waits
// for that answer and the peer's recovery, just as a continuing sender does.
void StationCore::Impl::releaseTeardown(const KeyedJob& job, const audio::KeyDownReport& report) {
    if (!held_teardown || job.kind != KeyedJob::Kind::Data ||
        job.generation != held_teardown->generation)
        return;
    const link::ReplyWindow window = link::replyWindow(report.planned_end + held_teardown->late_by,
                                                       held_teardown->timing.my_deaf_after);
    calls->retimeDisconnect(link::afterLatestAnswer(window, held_teardown->ack_samples,
                                                    held_teardown->timing.peer_deaf_after));
    held_teardown.reset();
}

// Link lost at `air` (docs/design/link.md: 180 s with nothing qualifying from the peer): evidence
// starting later revives nothing, whatever window it fell in.
bool StationCore::Impl::pastLinkLost(SampleTime air) const {
    return data_generation && air > last_evidence + kLinkLostSamples;
}

void StationCore::Impl::noteEvidence(SampleTime air) {
    if (!pastLinkLost(air)) last_evidence = std::max(last_evidence, air);
}

// An ACK's key-down, keyed in the period ending at `take_until`; none when its frames could only
// start past the answer envelope: the peer has stopped listening, and they would meet its next
// turn.
std::optional<audio::KeyDown> StationCore::Impl::ackKeyDown(const AckJob& ack,
                                                            SampleTime take_until) const {
    const audio::KeyingTiming& k = settings.keying;
    audio::KeyDown key_down = keyDownAt(ack.not_before, take_until);
    const SampleTime start = audio::audioStart(k, ack.not_before, key_down.lead_in,
                                               key_down.frames_ready, take_until - period_size) +
                             static_cast<SampleTime>(key_down.lead_in) + k.output_latency;
    if (start > ack.not_before + wire::kMaxAnswerLateness) return std::nullopt;
    std::vector<float> audio = tx::voxLeadIn(key_down.lead_in, settings.peak);
    const std::vector<float> frames =
        tx::renderAck(data_band, ack.word, ack.key, *ack.shape, settings.peak);
    audio.insert(audio.end(), frames.begin(), frames.end());
    key_down.audio = std::make_unique<audio::KeyDownAudio>(std::move(audio));
    return key_down;
}

// In a long call the sender names itself before the burst due at `next` when its callsign could
// otherwise come too late: with this burst's turn and one more unanswered ahead of the next chance.
bool StationCore::Impl::namesFirst(SampleTime next) {
    const link::PeerTiming& timing = data_tx->timing();
    const SampleTime turn =
        missedTurnSamples(data_band, data_tx->rung(), timing.my_deaf_after, timing.peer_deaf_after);
    if (!calls->nameDue(next, 3 * turn, data_tx->answeredLast())) return false;
    data_tx->paused();
    calls->nameInCall(next);
    return true;
}

// After session's jobs: the answerer's ACKs, then the sender's next burst, each when Playout would
// key it (nextJob charges sends, so it is planned only then).
void StationCore::Impl::submitData(SampleTime from, SampleTime take_until) {
    if (!data_generation) return;
    // The call's generation as the loop began: an iteration that ended the call (its sender's
    // limits spent) keys nothing more.
    const std::uint32_t generation = *data_generation;
    while (data_generation == generation && playout.readyToKey(take_until - period_size)) {
        audio::KeyDown key_down{};
        KeyedJob keyed_job{KeyedJob::Kind::Ack, generation};
        if (!acks_due.empty()) {
            const AckJob ack = acks_due.front();
            if (!keysNow(ack.not_before, take_until)) return;
            acks_due.pop_front();
            std::optional<audio::KeyDown> in_time = ackKeyDown(ack, take_until);
            if (!in_time) continue;
            key_down = std::move(*in_time);
            keyed_job.word = ack.word;
            keyed_job.rx_burst = ack.rx_burst;
            keyed_job.named_from = ack.named_from;
        } else if (data_tx) {
            if (calls->askingAfterBurst() || senderEnded(from)) return;
            const std::optional<SampleTime> ready = data_tx->readyAt();
            if (!ready) return;
            const SampleTime next = std::max({*ready, from, calls->namingOver()});
            if (!keysNow(next, take_until) || namesFirst(next)) return;
            // Its frames reach the air by this period's decision plus the render allowance
            // (streamedStart's cap), a period of keying rounding and one in hand, and the card's
            // output latency: what the anchor rule charges. Capture and decoding are spent.
            const SampleTime decision = take_until - period_size;
            const SampleTime on_air =
                decision + render_allowance + 2 * period_size + settings.keying.output_latency;
            const std::optional<tx::TxJob> job =
                data_tx->nextJob(std::max(from, calls->namingOver()),
                                 std::max<SampleTime>(0, on_air - from), renderRoom());
            if (!job) {
                (void)senderEnded(from);  // planning found a frame's sends spent
                return;
            }
            key_down = dataKeyDown(*job, take_until);
            keyed_job.kind = KeyedJob::Kind::Data;
            keyed_job.data_frames = static_cast<std::uint32_t>(job->frames.size());
            keyed_job.rung = job->rung;
        } else {
            return;
        }
        const bool queued = playout.submit(std::move(key_down));
        assert(queued);
        (void)queued;
        keyed.push_back(std::move(keyed_job));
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
        failTransfer(at, file_unidentified ? TransferEnd::PeerUnidentified : TransferEnd::LinkLost);
        return;
    }
    hangUpCall(false);
}

}  // namespace ultra::engine
