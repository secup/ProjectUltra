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
                // The peer counts its link-lost time from a Grant it heard.
                if (job.control->kind == session::ControlJob::TurnOver)
                    last_evidence = std::max(last_evidence, report.frame_end);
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

}  // namespace ultra::engine
