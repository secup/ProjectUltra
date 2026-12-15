// The data path's receiving side (docs/design/engine.md, The data path): rx's DATA events through
// DataReceiver, the ACKs they leave to key, and the file handed to the frontend.

#include <algorithm>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "engine/station_impl.hpp"

namespace ultra::engine {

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
    // Timed when control decided it, as FrameHeard and FileReceived are: `air` is the burst's
    // anchor, which Settled carries apart as chirp_at.
    traceReceived(outcome, at);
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

}  // namespace ultra::engine
