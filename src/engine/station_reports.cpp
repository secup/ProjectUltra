// The key-downs' reports (docs/design/engine.md, The data path): each to its owner, and a held
// Disconnect's time.

#include <algorithm>
#include <atomic>
#include <cassert>
#include <utility>

#include "audio/playout.hpp"
#include "engine/burst_pump.hpp"
#include "engine/station_impl.hpp"
#include "link/turn_timing.hpp"

namespace ultra::engine {

// A control frame's: session's, then the frontend's. A skipped one radiated nothing, so it is no
// frame sent, and no Grant the peer could have heard.
void StationCore::Impl::reportControl(const session::ControlJobInfo& info,
                                      const audio::KeyDownReport& report) {
    calls->sent(
        session::Sent{.frame_end = report.frame_end,
                      .hears_again = report.hears_again,
                      .whole = !report.first_missing && report.frame_end == report.planned_end,
                      .planned_end = report.planned_end,
                      .skipped = report.skipped});
    if (report.skipped) return;
    StationEvent event{};
    event.kind = StationEventKind::ControlSent;
    event.at = report.frame_end;
    event.peer = info.to;
    event.control = info.kind;
    event.short_code = info.code;
    emit(event);
    if (info.kind == session::ControlJob::ShortConnect) reportAsk(report);
    // The peer counts its link-lost time from a Grant it heard.
    if (info.kind == session::ControlJob::TurnOver) {
        last_evidence = std::max(last_evidence, report.frame_end);
        if (whoseTurn().state() == session::TurnState::Waiting) empty_end = report.frame_end;
    }
}

// The key-downs Playout reported: each to its owner (session or the data sender), then FrameSent. A
// skipped burst is a turn without an answer; a skipped ACK is one that never went, as if dropped
// before it was submitted.
void StationCore::Impl::takeReports(SampleTime from) {
    audio::KeyDownReport report{};
    while (playout.takeReport(report)) {
        assert(!keyed.empty());
        if (burst_pump) burst_pump->retire(report, from);
        const KeyedJob job = std::move(keyed.front());
        keyed.pop_front();
        if (report.first_missing) underruns.fetch_add(1, std::memory_order_relaxed);
        if (!report.skipped) {
            meterKeyDown(report);
            traceSpan(job, report);
            // DATA and ACKs carry no callsign.
            if (!job.control) calls->keyedWithoutCallsign(report.frame_end);
        }
        if (job.control) reportControl(*job.control, report);
        if (job.kind == KeyedJob::Kind::Data) {
            releaseTeardown(job, report);
            reportData(job, report);
        }
        if (report.skipped) continue;
        if (job.kind == KeyedJob::Kind::Ack) {
            reportAck(job, report);
            traceAck(job, report);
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
    const SampleTime free_at = link::afterLatestAnswer(window, held_teardown->ack_samples,
                                                       held_teardown->timing.peer_deaf_after);
    calls->retimeDisconnect(free_at);
    calls->holdJobsUntil(free_at);  // an aborted call queued none, and a redial waits as long
    held_teardown.reset();
}

}  // namespace ultra::engine
