// The call trace (docs/design/engine.md, The call trace): control records what each call did as
// it happens, on the station's clock; nothing reads it back. With the trace off every record is
// dropped at once.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "engine/station_impl.hpp"

namespace ultra::engine {

namespace {

TraceScripted traceScripted(ScriptedOutcome outcome) {
    switch (outcome) {
        case ScriptedOutcome::Taken:
            return TraceScripted::Taken;
        case ScriptedOutcome::Ignored:
            return TraceScripted::Ignored;
        case ScriptedOutcome::Carried:
            return TraceScripted::Carried;
        case ScriptedOutcome::Retired:
            return TraceScripted::Retired;
    }
    return TraceScripted::None;
}

}  // namespace

void StationCore::Impl::trace(CallTrace record) {
    if (!traces || trace_finished) return;
    record.call = data_generation.value_or(0);
    if (traces->pushSome(std::span<const CallTrace>(&record, 1)) == 0)
        trace_overflowed.store(true, std::memory_order_relaxed);
}

// A DATA burst's report (its turn was just opened) or an ACK's.
void StationCore::Impl::traceKeyDown(const KeyedJob& job, const audio::KeyDownReport& report) {
    if (!traces || job.generation != data_generation) return;
    if (job.kind == KeyedJob::Kind::Ack) {
        CallTrace sent{};
        sent.kind = TraceKind::AckSent;
        sent.at = report.frame_end;
        sent.rx_burst = job.rx_burst;
        sent.word = job.word;
        sent.word_set = true;
        trace(sent);
        return;
    }
    if (job.kind != KeyedJob::Kind::Data || !data_tx || !open_turn) return;
    const std::uint32_t turn = *open_turn;
    const DataSender::SentBurst& burst = data_tx->lastBurst();
    CallTrace record{};
    record.kind = TraceKind::DataKeyDown;
    record.turn = turn;
    record.at = report.frame_end;
    record.chirp_at = report.frame_start + burst.chirp_lead;
    record.rung = burst.rung;
    record.epoch = burst.epoch;
    record.flag = burst.descriptor;
    record.count = static_cast<std::uint16_t>(burst.slots.size());
    trace(record);
    for (std::size_t i = 0; i < burst.slots.size(); ++i) {
        CallTrace member{};
        member.kind = TraceKind::Member;
        member.turn = turn;
        member.at = report.frame_end;
        member.slot = static_cast<std::uint16_t>(i);
        member.seq = burst.slots[i].seq;
        member.offset = burst.slots[i].offset;
        member.length = burst.slots[i].length;
        member.flag = burst.slots[i].repeat;
        trace(member);
    }
}

// The window's one verdict, then what it acknowledged and the rung move it made.
void StationCore::Impl::traceAnswer(std::uint32_t turn, SampleTime at, TraceDisposition disposition,
                                    const rx::AckEvent& event) {
    if (!traces || !data_tx) return;
    CallTrace verdict{};
    verdict.kind = TraceKind::AckDisposition;
    verdict.turn = turn;
    verdict.at = at;
    verdict.disposition = disposition;
    if (event.decoded && event.info.size() == wire::kAckBlockBytes) {
        const std::optional<wire::AckWord> word =
            wire::openAck(std::span<const std::uint8_t, wire::kAckBlockBytes>(
                event.info.data(), wire::kAckBlockBytes));
        verdict.word_set = word.has_value();
        if (word) verdict.word = *word;
    }
    trace(verdict);
    // A verdict that ended the transfer, or a window never decided, acknowledged nothing.
    if (disposition == TraceDisposition::Closed || disposition == TraceDisposition::Expired ||
        disposition == TraceDisposition::Pending)
        return;
    for (const link::ArqSender::Interval& acked : data_tx->newlyAcked()) {
        CallTrace record{};
        record.kind = TraceKind::Acknowledged;
        record.turn = turn;
        record.at = at;
        record.offset = acked.offset;
        record.length = acked.length;
        trace(record);
    }
    if (const std::optional<link::RungMove> move = data_tx->takeMove()) {
        CallTrace record{};
        record.kind = TraceKind::Recut;
        record.turn = turn;
        record.at = at;
        record.requested = move->requested;
        record.flag = move->accepted;
        record.rung = move->rung;
        record.epoch = move->epoch;
        trace(record);
    }
}

// One DATA event's: the intervals ARQ delivered, then the burst it closed. `at`: when control
// decided the event (FrameHeard's time), never the burst's anchor.
void StationCore::Impl::traceReceived(const DataOutcome& outcome, SampleTime at) {
    if (!traces) return;
    for (const link::ArqSender::Interval& covered : outcome.covered) {
        CallTrace record{};
        record.kind = TraceKind::Covered;
        record.at = at;
        record.rx_burst = outcome.rx_burst;
        record.offset = covered.offset;
        record.length = covered.length;
        trace(record);
    }
    if (!outcome.settled) return;
    const BurstSettled& burst = *outcome.settled;
    CallTrace record{};
    record.kind = TraceKind::Settled;
    record.at = at;
    record.rx_burst = burst.rx_burst;
    record.chirp_at = burst.chirp_at;
    record.read_rung = burst.read_rung.value_or(kNoRung);
    record.rung = burst.descriptor_rung.value_or(kNoRung);
    record.epoch = burst.descriptor_epoch.value_or(kTraceUnsetEpoch);
    record.count = burst.decoded;
    record.failed = burst.failed;
    trace(record);
    for (const ScriptedEvent& scripted : outcome.scripted) {
        CallTrace wish{};
        wish.kind = TraceKind::Scripted;
        wish.at = at;
        wish.rx_burst = burst.rx_burst;
        wish.seq = scripted.settled_burst;
        wish.requested = scripted.rung;
        wish.scripted = traceScripted(scripted.outcome);
        trace(wish);
    }
}

// A decoded word for a window no longer open (a duplicate, another window's): a diagnostic,
// outside the one verdict per window.
void StationCore::Impl::traceLateAck(const rx::AckEvent& event, SampleTime at) {
    if (!traces || !data_tx || !event.decoded) return;
    CallTrace record{};
    record.kind = TraceKind::LateAck;
    record.at = at;
    trace(record);
}

std::size_t StationCore::takeTraces(std::span<CallTrace> records) {
    return impl_->traces ? impl_->traces->popSome(records) : 0;
}

bool StationCore::traceOverflowed() const {
    return impl_->trace_overflowed.load(std::memory_order_relaxed);
}

void StationCore::finishTrace() {
    Impl& s = *impl_;
    if (s.open_turn && s.data_tx)
        s.traceAnswer(*s.open_turn, s.step_from, TraceDisposition::Pending, rx::AckEvent{});
    s.trace_finished = true;
}

}  // namespace ultra::engine
