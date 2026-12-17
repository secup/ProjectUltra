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
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/signature.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kControlCfoKept = 8;

// The modelled stall of the station's streamed burst `burst`, if the harness set one there.
std::optional<FrameStall> stallOf(const RenderCosts& costs, std::size_t burst) {
    if (!costs.stall || costs.stall->burst != burst) return std::nullopt;
    return FrameStall{.frame = costs.stall->frame, .cost = costs.stall->cost};
}

// A signature's block with the awaited station pinned: its hash, the info's first 3 bytes.
rx::KnownBlock signatureKnown(wire::SignatureKind kind, wire::StationHash station) {
    const std::optional<wire::ControlCode> code = kind == wire::SignatureKind::Answer
                                                      ? std::optional(wire::ControlCode::Bits224)
                                                      : std::nullopt;
    const auto info = wire::packSignature({kind, station, 0, code});
    return {.code = tx::signatureCode(kind),
            .values = {info[0], info[1], info[2], 0},
            .mask = {0xFF, 0xFF, 0xFF, 0}};
}

}  // namespace

rx::Expectation callExpectation(const AcceptanceRequest& request, const ReadingStation& station) {
    const session::ControlCheck control(request.kind, station.me, request.peer, request.short_code,
                                        request.keys);
    const session::SignatureCheck signatures(station.me, request.signature_calls,
                                             request.answer_from);
    rx::Expectation expectation{.accepts = control, .known = {}, .read_budget = station.budget};
    if (!signatures.awaitsAny()) return expectation;
    expectation.accepts = [control, signatures](std::span<const std::uint8_t> info,
                                                const fec::CodeSpec& code) {
        return signatures(info, code) || control(info, code);
    };
    if (request.signature_calls)
        expectation.known.push_back(signatureKnown(wire::SignatureKind::Call, station.me));
    if (request.answer_from != wire::kNoStation)
        expectation.known.push_back(
            signatureKnown(wire::SignatureKind::Answer, request.answer_from));
    return expectation;
}

void applyAcceptance(rx::RobustReceiver& receiver, const AcceptanceRequest& request,
                     const ReadingStation& station) {
    receiver.setExpectation(callExpectation(request, station), request.from);
    if (request.kind == session::Acceptance::FromPeer) receiver.newSession(request.from);
}

bool applyRequest(rx::RobustReceiver& receiver, rx::AckReceiver& acks,
                  const ReceiverRequest& request, const ReadingStation& station,
                  SampleTime consumed) {
    switch (request.kind) {
        case ReceiverRequest::Kind::Acceptance:
            applyAcceptance(receiver, request.acceptance, station);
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
    const bool set = applyRequest(receiver, acks, request,
                                  {.me = me, .budget = readBudget(settings)}, rx_consumed);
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
        file_unidentified.reset();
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
        data_rx = std::make_unique<DataReceiver>(
            *setup, me, reducers.reducerFor(kDataOfdmGeometry),
            OfdmRateSetup{.policy = settings.ofdm_rate, .scripted = settings.scripted_ofdm_wishes},
            readBudget(settings));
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
    file_unidentified.reset();  // its failure was reported (peerEndedTransfer)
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
    event.transfer_end =
        file_unidentified ? TransferEnd::PeerUnidentified : TransferEnd::PeerClosed;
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
    if (hold)
        held_teardown =
            HeldTeardown{*data_generation, data_tx->timing(), data_tx->ackShape().rendered_samples};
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
        if (report.first_missing) underruns.fetch_add(1, std::memory_order_relaxed);
        if (job.kind == KeyedJob::Kind::Control) {
            calls->sent(session::Sent{report.frame_end, report.hears_again});
            if (job.control) {
                StationEvent control_event{};
                control_event.kind = StationEventKind::ControlSent;
                control_event.at = report.frame_end;
                control_event.peer = job.control->to;
                control_event.control = job.control->kind;
                control_event.short_code = job.control->code;
                emit(control_event);
            }
        } else {
            releaseTeardown(job, report);
            reportData(job, report, from);
            if (job.kind == KeyedJob::Kind::Ack) traceKeyDown(job, report);
        }
        StationEvent sent_event{};
        sent_event.kind = StationEventKind::FrameSent;
        sent_event.at = report.frame_end;
        sent_event.data_frames = job.data_frames;
        sent_event.data_rung = job.rung;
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
    calls->retimeDisconnect(link::replyNotBefore(window.latest + held_teardown->ack_samples,
                                                 held_teardown->timing.peer_deaf_after));
    held_teardown.reset();
}

// A data burst's key-down. An OFDM burst streams (docs/design/engine.md, Streaming a burst): its
// key-down is made for the burst's announced length, the lead-in published, and the pump renders
// its frames and hands it the cores tx::BurstStream releases, now and at every control step until
// it is all out or stopped. Its frames wait until every core can be ready a control step and a
// period before the card reaches it, at a frame's render bound (streamedFramesReady): the declared
// frame_render_bound, or the longest render the last burst measured if longer.
audio::KeyDown StationCore::Impl::dataKeyDown(const tx::TxJob& job, SampleTime take_until) {
    if (job.shape != tx::TxShape::OfdmBurst) {
        audio::KeyDown key_down = keyDownAt(job.not_before, take_until);
        key_down.audio = std::make_unique<audio::KeyDownAudio>(
            tx::renderJob(job, key_down.lead_in, render_cache));
        return key_down;
    }
    tx::OfdmJobFeed feed(job, render_cache);
    // The ACK window opens at the key-down's capacity less its lead-in (KeyDownReport::
    // planned_end): it must be the burst the descriptor announced.
    assert(static_cast<SampleTime>(feed.samples()) ==
           dataBurstSamples(job.rung, job.frames.size()));
    const SampleTime margin = 2 * period_size;
    const SampleTime decision = take_until - period_size;
    const SampleTime bound =
        std::max(settings.frame_render_bound, measured_render.load(std::memory_order_relaxed));
    audio::KeyDown key_down = keyDownAt(
        job.not_before, take_until,
        streamedStart(decision, streamedFramesReady(
                                    decision, feed.frameEnds(),
                                    tx::streamLookahead(tx::ofdmBurstTaps(feed.geometry()).size()),
                                    bound, margin)));
    auto audio = std::make_unique<audio::KeyDownAudio>(key_down.lead_in + feed.samples());
    const bool led = audio->append(tx::voxLeadIn(key_down.lead_in, settings.peak));
    assert(led);
    (void)led;
    const PumpTiming timing{
        .audio_start = audio::audioStart(settings.keying, job.not_before, key_down.lead_in,
                                         key_down.frames_ready, decision),
        .lead_in = key_down.lead_in,
        .frame_bound = bound,
        .frame_cost = settings.render_costs.frame,
        .stall = stallOf(settings.render_costs, streamed_bursts++),
        .margin = margin,
        .period = period_size};
    const bool threads = settings.threading == Threading::Threads;
    burst_pump.emplace(std::move(feed), audio.get(), timing, threads ? &card_now : nullptr);
    burst_pump->pump(decision);
    key_down.audio = std::move(audio);
    return key_down;
}

// A streamed burst's frames' start: `ready`, its schedule's, unless that passes the render the
// protocol's answer envelope allows from `decision` (renderAllowance). Then the latest legal
// start, the burst stopping where its render falls behind, and the fault reported.
SampleTime StationCore::Impl::streamedStart(SampleTime decision, SampleTime ready) {
    const SampleTime latest = decision + renderAllowance(settings, period_size);
    if (ready <= latest) return ready;
    underruns.fetch_add(1, std::memory_order_relaxed);
    StationEvent late{};
    late.kind = StationEventKind::RenderLate;
    late.at = decision;
    emit(late);
    return latest;
}

// Link lost at `air` (docs/design/link.md: 180 s with nothing qualifying from the peer): evidence
// starting later revives nothing, whatever window it fell in (Codex on 2af05a14).
bool StationCore::Impl::pastLinkLost(SampleTime air) const {
    return data_generation && air > last_evidence + kLinkLostSamples;
}

void StationCore::Impl::noteEvidence(SampleTime air) {
    if (!pastLinkLost(air)) last_evidence = std::max(last_evidence, air);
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
            const AckJob& ack = acks_due.front();
            keyed_job.word = ack.word;
            keyed_job.rx_burst = ack.rx_burst;
            if (!keysNow(ack.not_before, take_until)) return;
            key_down = keyDownAt(ack.not_before, take_until);
            std::vector<float> audio = tx::voxLeadIn(key_down.lead_in, settings.peak);
            const std::vector<float> ack_audio =
                tx::renderAck(ack.word, ack.key, *ack.shape, settings.peak);
            audio.insert(audio.end(), ack_audio.begin(), ack_audio.end());
            key_down.audio = std::make_unique<audio::KeyDownAudio>(std::move(audio));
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
        endTransfer(StationEventKind::TransferFailed, at,
                    file_unidentified ? TransferEnd::PeerUnidentified : TransferEnd::LinkLost);
        return;
    }
    hangUpCall(false);
}

}  // namespace ultra::engine
