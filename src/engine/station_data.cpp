// The data path's control side (docs/design/engine.md, The data path): the call's DataSetup
// installed and dropped by generation, rx's data and ACK events through DataReceiver and
// DataSender, their key-downs to Playout in order, and the link-lost timer. M3 sends one way: the
// caller sends the file queued by sendFile(), the answerer receives.

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "engine/station_impl.hpp"
#include "tx/ack_tx.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kControlCfoKept = 8;

}  // namespace

void applyRequest(rx::RobustReceiver& receiver, rx::AckReceiver& acks,
                  const ReceiverRequest& request, wire::StationHash me) {
    switch (request.kind) {
        case ReceiverRequest::Kind::Acceptance:
            applyAcceptance(receiver, request.acceptance, me);
            break;
        case ReceiverRequest::Kind::Expectation:
            receiver.setExpectation(request.expectation, request.from);
            break;
        case ReceiverRequest::Kind::AckWindow:
            acks.expect(request.window);
            break;
    }
}

void StationCore::Impl::noteControlCfo(SampleTime air_start, double cfo_hz) {
    control_cfo.emplace_back(air_start, cfo_hz);
    if (control_cfo.size() > kControlCfoKept) control_cfo.pop_front();
}

// Every setup session published: the call's generation, its side of the transfer, the CFO rx
// measured on the peer frame it rests on. The answerer's expectation holds from the next
// unconsumed sample: its ConnectAck was just taken, so no DATA can have started yet.
void StationCore::Impl::installSetups(SampleTime from) {
    while (std::optional<session::DataSetup> setup = calls->takeSetup()) {
        data_tx.reset();
        data_rx.reset();
        acks_due.clear();
        data_generation = setup->generation;
        const auto frame = std::find_if(control_cfo.begin(), control_cfo.end(), [&](const auto& c) {
            return c.first == setup->peer_frame_start;
        });
        data_cfo_hz = frame != control_cfo.end() ? frame->second : 0.0;
        last_evidence = setup->peer_frame_start;
        if (setup->role == session::CallRole::Caller) {
            if (file_to_send) data_tx = std::make_unique<DataSender>(*setup, me, *file_to_send);
            file_to_send.reset();
            continue;
        }
        data_rx = std::make_unique<DataReceiver>(*setup, me);
        ReceiverRequest next{};
        next.kind = ReceiverRequest::Kind::Expectation;
        next.expectation = data_rx->expectation();
        next.from = from;
        request(std::move(next));
    }
}

// The call's setup no longer stands (session ended or renewed its exchange): its data state goes,
// and the receiver goes back to session's acceptance.
void StationCore::Impl::dropStaleData() {
    if (!data_generation || calls->setupGeneration() == data_generation) return;
    reapply_acceptance = reapply_acceptance || data_rx != nullptr;
    data_tx.reset();
    data_rx.reset();
    acks_due.clear();
    data_generation.reset();
    ack_window_open = false;
}

void StationCore::Impl::endTransfer(StationEventKind kind, SampleTime at) {
    StationEvent event{};
    event.kind = kind;
    event.at = at;
    event.peer = calls->peer();
    emit(event);
    if (kind == StationEventKind::FileReceived)
        return;  // keeps answering a lost final ACK's resend
    calls->hangUp();
    dropStaleData();
}

void StationCore::Impl::deliverData(const rx::RxEvent& event, SampleTime at) {
    const link::FileAssembler::Status before = data_rx->status();
    const DataOutcome outcome = data_rx->event(event, settings.keying.input_latency);
    if (outcome.evidence) last_evidence = std::max(last_evidence, airOf(event.evidence.start));
    if (outcome.ack) acks_due.push_back(*outcome.ack);
    if (outcome.expectation_changed) {
        ReceiverRequest next{};
        next.kind = ReceiverRequest::Kind::Expectation;
        next.expectation = data_rx->expectation();
        next.from = stream_end;
        request(std::move(next));
    }
    const link::FileAssembler::Status status = data_rx->status();
    if (status == before) return;
    if (status == link::FileAssembler::Status::Complete) {
        const std::span<const std::uint8_t> file = data_rx->file();
        (void)files_out.tryPush(std::vector<std::uint8_t>(file.begin(), file.end()));
        endTransfer(StationEventKind::FileReceived, at);
    } else if (status == link::FileAssembler::Status::Corrupt) {
        endTransfer(StationEventKind::TransferFailed, at);
    }
}

void StationCore::Impl::deliverAck(const rx::AckEvent& event, SampleTime at) {
    // One event per window: none is open for a sender of another call, or after a drop.
    if (!data_tx || !ack_window_open) return;
    ack_window_open = false;
    const SampleTime latency = settings.keying.input_latency;
    if (data_tx->answered(event, latency))
        last_evidence = std::max(last_evidence, airOf(event.start));
    if (data_tx->done()) {
        endTransfer(StationEventKind::FileSent, at);
    } else if (data_tx->failed()) {
        endTransfer(StationEventKind::TransferFailed, at);
    }
}

// A data burst's report opens its ACK window, which the ACK receiver must have before the stream
// passes its start by kIdleHistory; later, the window closes at once as a miss (Codex on #141).
void StationCore::Impl::reportData(const KeyedJob& job, const audio::KeyDownReport& report,
                                   SampleTime at) {
    if (job.kind != KeyedJob::Kind::Data || !data_tx || job.generation != data_generation) return;
    ReceiverRequest next{};
    next.kind = ReceiverRequest::Kind::AckWindow;
    next.window = data_tx->sent(report.frame_end, settings.keying.input_latency, data_cfo_hz);
    if (next.window.from + rx::AckReceiver::kIdleHistory < stream_end) {
        deliverAckMiss(at);
        return;
    }
    ack_window_open = true;
    request(std::move(next));
}

void StationCore::Impl::deliverAckMiss(SampleTime at) {
    ack_window_open = true;
    deliverAck(rx::AckEvent{}, at);
}

// After session's jobs: the answerer's ACKs, then the sender's next burst, each when Playout would
// key it (nextJob charges sends, so it is planned only then).
void StationCore::Impl::submitData(SampleTime from, SampleTime take_until, std::size_t lead_in) {
    if (!data_generation) return;
    while (playout.readyToKey(take_until - period_size)) {
        audio::KeyDown key_down{};
        key_down.lead_in = lead_in;
        KeyedJob keyed_job{KeyedJob::Kind::Ack, *data_generation};
        if (!acks_due.empty()) {
            const AckJob& ack = acks_due.front();
            if (!keysNow(ack.not_before, take_until)) return;
            key_down.not_before = ack.not_before;
            key_down.audio = tx::voxLeadIn(lead_in, settings.peak);
            const std::vector<float> audio = tx::renderAck(ack.word, ack.key, settings.peak);
            key_down.audio.insert(key_down.audio.end(), audio.begin(), audio.end());
            acks_due.pop_front();
        } else if (data_tx) {
            const std::optional<SampleTime> ready = data_tx->readyAt();
            if (!ready || !keysNow(std::max(*ready, from), take_until)) return;
            const std::optional<tx::TxJob> job = data_tx->nextJob(from);
            if (!job) return;
            key_down.not_before = job->not_before;
            key_down.audio = tx::renderJob(*job, settings.peak, lead_in);
            keyed_job.kind = KeyedJob::Kind::Data;
        } else {
            return;
        }
        const bool queued = playout.submit(std::move(key_down));
        assert(queued);
        (void)queued;
        keyed.push_back(keyed_job);
    }
}

// Link lost (docs/design/link.md): nothing of the call from the peer for 180 s of decided air.
void StationCore::Impl::checkLinkLost(SampleTime decided_through) {
    if (data_generation && decided_through > last_evidence + kLinkLostSamples)
        endTransfer(StationEventKind::TransferFailed, decided_through);
}

}  // namespace ultra::engine
