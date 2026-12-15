#include "transfer_sweep/trace.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <ostream>
#include <stdexcept>
#include <string_view>

#include "rx/rx_event.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/trace_index.hpp"

namespace ultra::sweep {

namespace {

std::string_view kindOf(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    using Frame = rx::RxEventKind;
    switch (event.kind) {
        case Kind::Calling:
            return "calling";
        case Kind::Connected:
            return "connected";
        case Kind::CallFailed:
            return "call_failed";
        case Kind::Disconnected:
            return "disconnected";
        case Kind::FrameSent:
            return "sent";
        case Kind::FileSent:
            return "file_sent";
        case Kind::FileReceived:
            return "file_received";
        case Kind::TransferFailed:
            if (event.transfer_end == engine::TransferEnd::FileCorrupt) return "file_corrupt";
            return "transfer_failed";
        case Kind::FrameHeard:
            if (event.frame_kind == Frame::DescriptorDecoded) return "descriptor";
            if (event.frame_kind == Frame::DescriptorLost) return "descriptor_lost";
            return event.frame_kind == Frame::FrameDecoded ? "decoded" : "failed";
        case Kind::AckHeard:
            if (event.ack_answered) return "ack_answered";
            if (event.frame_kind == Frame::FrameDecoded) return "ack_rejected";
            return event.evidence.start == 0 ? "ack_late" : "ack_missed";
    }
    throw std::logic_error("unknown station event");
}

using Kind = engine::TraceKind;
using Event = engine::CallTrace;

// Off the audio path. Missing values stay empty, including the identity at
// the other station when its chirp could not be associated.
using Row = std::map<std::string_view, std::string>;
constexpr auto kColumns = std::to_array<std::string_view>({"sample",
                                                           "station",
                                                           "event",
                                                           "rung",
                                                           "epoch",
                                                           "file_begin",
                                                           "file_end",
                                                           "call",
                                                           "turn",
                                                           "rx_burst",
                                                           "chirp_at",
                                                           "read_rung",
                                                           "descriptor",
                                                           "slot",
                                                           "seq",
                                                           "repeat",
                                                           "offset",
                                                           "length",
                                                           "decoded",
                                                           "failed",
                                                           "slots",
                                                           "disposition",
                                                           "requested",
                                                           "accepted",
                                                           "ack_type",
                                                           "ack_group",
                                                           "ack_mask",
                                                           "ack_rung",
                                                           "ack_drive",
                                                           "ack_epoch",
                                                           "reread_attempted",
                                                           "reread_accepted",
                                                           "reread",
                                                           "rescued"});

void write(std::ostream& out, const Row& fields, bool header = false) {
    for (const auto key : kColumns) {
        if (key != kColumns.front()) out << ',';
        if (header)
            out << key;
        else if (const auto it = fields.find(key); it != fields.end())
            out << it->second;
    }
    out << '\n';
}

void identity(Row& row, const Event& e, const TraceIndex& index) {
    auto turn = e.turn;
    auto burst = e.rx_burst;
    if (turn) {
        const auto it = std::ranges::lower_bound(index.pairs, turn, {}, &BurstPair::turn);
        if (it != index.pairs.end() && it->turn == turn) burst = it->burst;
    } else if (burst) {
        const auto it = std::ranges::lower_bound(index.pairs, burst, {}, &BurstPair::burst);
        if (it != index.pairs.end() && it->burst == burst) turn = it->turn;
    }
    row["call"] = std::to_string(e.call);
    if (turn) row["turn"] = std::to_string(turn);
    if (burst) row["rx_burst"] = std::to_string(burst);
    if (e.chirp_at != engine::kTraceUnsetTime) row["chirp_at"] = std::to_string(e.chirp_at);
    if (e.rung != kNoRung) row["rung"] = std::to_string(e.rung.value);
    if (e.epoch != engine::kTraceUnsetEpoch) row["epoch"] = std::to_string(e.epoch);
}

void ackFields(Row& row, const Event& e) {
    static constexpr auto kVerdicts =
        std::to_array<std::string_view>({"", "applied", "own_rung", "unusable", "unobeyable",
                                         "missed", "closed", "expired", "pending"});
    static constexpr auto kDrive =
        std::to_array<std::string_view>({"hold", "up", "down", "steady_hold"});
    if (e.kind == Kind::AckDisposition)
        row["disposition"] = kVerdicts.at(static_cast<std::size_t>(e.disposition));
    if (!e.word_set) return;
    row["ack_type"] = e.word.type == wire::AckType::Close ? "close" : "ack";
    row["ack_group"] = std::to_string(e.word.group);
    row["ack_mask"] = std::to_string(e.word.frame_mask);
    row["ack_rung"] = std::to_string(e.word.rung.value);
    row["ack_drive"] = kDrive.at(static_cast<std::size_t>(e.word.drive));
    row["ack_epoch"] = std::to_string(e.word.move_epoch);
}

Row fieldsOf(const Event& e, char station, const TraceIndex& index) {
    static constexpr auto kEvents = std::to_array<std::string_view>(
        {"data_sent", "member", "ack_disposition", "late_ack", "acknowledged", "recut", "settled",
         "ack_sent", "covered"});
    Row row;
    row["sample"] = std::to_string(e.at);
    row["station"] = station;
    row["event"] = kEvents.at(static_cast<std::size_t>(e.kind));
    identity(row, e, index);
    ackFields(row, e);
    if (e.kind == Kind::DataKeyDown) {
        row["slots"] = std::to_string(e.count);
        row["descriptor"] = e.flag ? "1" : "0";
    } else if (e.kind == Kind::Member) {
        row["slot"] = std::to_string(e.slot);
        row["seq"] = std::to_string(e.seq);
        row["repeat"] = e.flag ? "1" : "0";
    } else if (e.kind == Kind::Recut) {
        row["requested"] = std::to_string(e.requested.value);
        row["accepted"] = e.flag ? "1" : "0";
    } else if (e.kind == Kind::Settled) {
        if (e.read_rung != kNoRung) row["read_rung"] = std::to_string(e.read_rung.value);
        row["decoded"] = std::to_string(e.count);
        row["failed"] = std::to_string(e.failed);
        row["reread"] = std::to_string(e.reread);
        row["rescued"] = std::to_string(e.rescued);
    }
    if (e.kind == Kind::Member || e.kind == Kind::Acknowledged || e.kind == Kind::Covered) {
        row["offset"] = std::to_string(e.offset);
        row["length"] = std::to_string(e.length);
    }
    return row;
}

bool writeSide(std::ostream& out, const std::vector<Event>& records, char station,
               const TraceIndex& index, FileCoverage& file) {
    for (const auto& e : records) {
        auto row = fieldsOf(e, station, index);
        if (e.kind == Kind::Acknowledged || e.kind == Kind::Covered) {
            const auto gaps = file.acknowledge(e.offset, e.length);
            if (!gaps) return false;
            // Retain header-only and duplicate stream observations. Count
            // only the new file intervals, splitting around any holes.
            for (const auto& part : *gaps) {
                row["file_begin"] = std::to_string(part.begin);
                row["file_end"] = std::to_string(part.end);
                write(out, row);
            }
            if (!gaps->empty()) continue;
        }
        write(out, row);
    }
    return out.good();
}

}  // namespace

Record observe(const engine::StationEvent& event, char station, SampleTime input_latency) {
    Record record{event.at, station, kindOf(event), std::nullopt};
    // A frame's sync was measured in the capture stream. Settled uses
    // the receiver's air clock, one input buffer earlier.
    if (event.kind == engine::StationEventKind::FrameHeard) {
        record.chirp_at = event.evidence.start - input_latency;
        record.reread_attempted = event.evidence.reread_attempted;
        record.reread_accepted = event.evidence.reread_accepted;
    }
    return record;
}

std::optional<TraceSummary> writeRecords(std::ostream& out, const CallLog& log,
                                         std::size_t file_bytes) {
    const auto index = indexTrace(log);
    if (!index) return std::nullopt;
    write(out, {}, true);
    for (const auto& e : log.events) {
        Row row{{"sample", std::to_string(e.at)},
                {"station", std::string(1, e.station)},
                {"event", std::string(e.event)}};
        if (e.chirp_at) row["chirp_at"] = std::to_string(*e.chirp_at);
        if (e.reread_accepted && (!e.reread_attempted || e.event != "decoded")) return std::nullopt;
        if (e.event == "decoded" || e.event == "failed") {
            row["reread_attempted"] = e.reread_attempted ? "1" : "0";
            row["reread_accepted"] = e.reread_accepted ? "1" : "0";
        } else if (e.reread_attempted) {
            return std::nullopt;
        }
        write(out, row);
    }
    FileCoverage a(file_bytes);
    FileCoverage b(file_bytes);
    if (!writeSide(out, log.sender, 'A', *index, a) ||
        !writeSide(out, log.receiver, 'B', *index, b))
        return std::nullopt;
    TraceSummary result{index->sent_rungs, a.covered(), b.covered()};
    for (const auto& e : log.receiver) {
        if (e.kind != Kind::Settled) continue;
        if (e.rescued > e.count || e.rescued > e.reread || e.reread - e.rescued > e.failed)
            return std::nullopt;
        result.reread += e.reread;
        result.rescued += e.rescued;
    }
    return result;
}

}  // namespace ultra::sweep
