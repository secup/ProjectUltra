#include "transfer_sweep/trace.hpp"

#include <algorithm>
#include <array>
#include <iterator>
#include <map>
#include <ostream>
#include <ranges>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "rx/rx_event.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/sent_path.hpp"

namespace ultra::sweep {

namespace {

Observation frameHeard(rx::RxEventKind frame) {
    using Frame = rx::RxEventKind;
    if (frame == Frame::DescriptorDecoded) return Observation::Descriptor;
    if (frame == Frame::DescriptorLost) return Observation::LostDescriptor;
    return frame == Frame::FrameDecoded ? Observation::Decoded : Observation::Failed;
}

Observation ackHeard(const engine::StationEvent& event) {
    if (event.ack_answered) return Observation::Answered;
    if (event.frame_kind == rx::RxEventKind::FrameDecoded) return Observation::Rejected;
    return event.evidence.start == 0 ? Observation::Late : Observation::Missed;
}

Observation kindOf(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    switch (event.kind) {
        case Kind::Calling:
            return Observation::Calling;
        case Kind::Connected:
            return Observation::Connected;
        case Kind::CallFailed:
            return Observation::CallFailed;
        case Kind::Disconnected:
            return Observation::Disconnected;
        case Kind::FrameSent:
            return event.data_frames > 0 ? Observation::DataSent : Observation::Sent;
        case Kind::FileSent:
            return Observation::FileSent;
        case Kind::FileReceived:
            return Observation::FileReceived;
        case Kind::TransferFailed:
            return Observation::TransferFailed;
        case Kind::FrameHeard:
            return frameHeard(event.frame_kind);
        case Kind::DecodeWork:
        case Kind::ItemsTaken:
        case Kind::ItemsDropped:
        case Kind::Yielded:
        case Kind::IdentSettled:
        case Kind::IncomingCall:
        case Kind::IncomingGone:
            // The sweep filters the first three, and its calls never cross nor wait for an
            // operator.
            throw std::logic_error("no observation in call trace");
        case Kind::ControlSent:
            return Observation::ControlSent;
        case Kind::PeerIdentified:
            return Observation::PeerIdentified;
        case Kind::RenderLate:
            return Observation::RenderLate;
        case Kind::DutyExceeded:
            return Observation::DutyExceeded;
        case Kind::DutyCleared:
            return Observation::DutyCleared;
        case Kind::KeyDownTooLong:
            return Observation::KeyDownTooLong;
        case Kind::AckHeard:
            return ackHeard(event);
    }
    throw std::logic_error("unknown station event");
}

void writePrefix(std::ostream& out, const Record& event) {
    static constexpr std::array<std::string_view, 26> kNames{
        "calling",          "connected",       "call_failed",  "disconnected",    "sent",
        "decoded",          "failed",          "descriptor",   "descriptor_lost", "file_sent",
        "file_received",    "transfer_failed", "ack_answered", "ack_missed",      "ack_rejected",
        "ack_late",         "data_sent",       "ack_sent",     "recut",           "covered",
        "control_sent",     "peer_identified", "render_late",  "duty_exceeded",   "duty_cleared",
        "key_down_too_long"};
    out << event.at << ',' << event.station << ','
        << kNames.at(static_cast<std::size_t>(event.kind)) << ',';
    if (event.rung != kNoRung || event.kind == Observation::AckSent)
        out << static_cast<unsigned>(event.rung.value);
    out << ',';
    if (event.epoch >= 0) out << event.epoch;
    out << ',';
}

// A rung's settled bursts in a row: the first one's settling, and the new encoded bytes they
// delivered.
struct Run {
    std::uint8_t rung;
    int bursts;
    SampleTime first_at;
    double bytes;
};

// The receiver's runs in order; none when a Covered range is not the file's stream.
std::optional<std::vector<Run>> runsOf(std::span<const engine::CallTrace> receiver,
                                       StreamLayout stream) {
    std::vector<Run> runs;
    FileCoverage file(stream);
    std::map<std::uint32_t, double> covered;  // new body bytes by rx_burst, until it settles
    for (const engine::CallTrace& record : receiver) {
        if (record.kind == engine::TraceKind::Covered) {
            const std::size_t before = file.covered();
            if (!file.acknowledge(record.offset, record.length)) return std::nullopt;
            covered[record.rx_burst] += static_cast<double>(file.covered() - before);
        }
        if (record.kind != engine::TraceKind::Settled) continue;
        const double bytes = covered[record.rx_burst];
        covered.erase(record.rx_burst);
        const RungCode rung = record.rung != kNoRung ? record.rung : record.read_rung;
        if (rung == kNoRung) continue;
        if (runs.empty() || runs.back().rung != rung.value)
            runs.push_back({rung.value, 0, record.at, 0.0});
        ++runs.back().bursts;
        runs.back().bytes += bytes;
    }
    return runs;
}

// Run i's service: its bytes per sample over [its first settling, the next run's).
double serviceOf(std::span<const Run> runs, std::size_t i) {
    const auto span = static_cast<double>(runs[i + 1].first_at - runs[i].first_at);
    return span > 0.0 ? runs[i].bytes / span : 0.0;
}

Climbs countClimbs(std::span<const Run> runs) {
    Climbs out;
    std::array<bool, kMaxRungCode + 1> failed_at{};
    for (std::size_t i = 1; i < runs.size(); ++i) {
        const Run& run = runs[i];
        if (run.rung < runs[i - 1].rung) {
            ++out.drops;
            continue;
        }
        ++out.climbs;
        const bool repeat = failed_at.at(run.rung);
        if (repeat) ++out.repeated;
        if (i + 1 == runs.size()) continue;
        ++out.judged;
        const double shortfall = serviceOf(runs, i - 1) - serviceOf(runs, i);
        if (runs[i + 1].rung < run.rung && shortfall > 0.0) {
            ++out.failed;
            failed_at.at(run.rung) = true;
            const double cost =
                shortfall * static_cast<double>(runs[i + 1].first_at - run.first_at);
            out.failed_cost += cost;
            if (repeat) out.repeat_cost += cost;
        }
    }
    std::ostringstream path;
    for (const Run& run : runs) {
        if (path.tellp() > 0) path << ' ';
        path << static_cast<unsigned>(run.rung) << 'x' << run.bursts;
    }
    out.path = path.str();
    return out;
}

}  // namespace

CallStart callStart(RungCode initial, std::span<const engine::StationEvent> caller,
                    std::span<const engine::CallTrace> caller_trace) {
    using Kind = engine::StationEventKind;
    CallStart start;
    if (initial == kNoRung) {
        const auto up = std::ranges::find(caller, Kind::Connected, &engine::StationEvent::kind);
        if (up != caller.end()) start.picked_rung = up->data_rung;
    }
    const auto sent = std::ranges::find_if(caller, [](const auto& event) {
        return event.kind == Kind::FrameSent && event.data_frames > 0;
    });
    if (sent != caller.end()) start.first_sent_rung = sent->data_rung;
    bool first = true;
    for (const engine::CallTrace& row : caller_trace) {
        if (row.kind != engine::TraceKind::DataKeyDown) continue;
        if (!first && row.chirp == sync::ChirpLength::Short) ++start.later_short_bursts;
        first = false;
    }
    return start;
}

std::string checkedPath(std::span<const engine::CallTrace> sender,
                        std::span<const engine::StationEvent> events) {
    const auto keyed = [](const auto& row) { return row.kind == engine::TraceKind::DataKeyDown; };
    const auto sent = [](const auto& event) {
        return event.kind == engine::StationEventKind::FrameSent && event.data_frames > 0;
    };
    const auto same = [](const engine::CallTrace& burst, const engine::StationEvent& event) {
        return burst.at == event.at && burst.rung == event.data_rung &&
               burst.count == event.data_frames;
    };
    if (!std::ranges::equal(sender | std::views::filter(keyed), events | std::views::filter(sent),
                            same))
        throw std::runtime_error("sender trace disagrees with DATA reports");
    return sentPath(sender);
}

Record observe(const engine::StationEvent& event, char station) {
    const auto kind = kindOf(event);
    const bool has_rung = kind == Observation::DataSent || kind == Observation::Descriptor;
    return {event.at, station, kind, has_rung ? event.data_rung : kNoRung};
}

std::optional<SampleTime> transferStart(SampleTime connected_at,
                                        std::span<const engine::CallTrace> sender) {
    if (connected_at < 0) return std::nullopt;
    const auto keyed = std::ranges::find_if(sender, [](const engine::CallTrace& row) {
        return row.kind == engine::TraceKind::KeyedSpan && row.key == engine::TraceKey::Data;
    });
    return keyed == sender.end() ? connected_at : std::min(connected_at, keyed->begin);
}

std::string rungHistogram(std::span<const Record> records) {
    std::array<std::size_t, kMaxRungCode + 1> sent{};
    for (const auto& record : records) {
        if (record.kind != Observation::DataSent) continue;
        if (record.rung == kNoRung) return {};
        ++sent.at(record.rung.value);
    }
    std::ostringstream out;
    for (std::size_t i = 1; i < sent.size(); ++i) {
        if (sent[i] == 0) continue;
        if (out.tellp() > 0) out << ' ';
        out << i << '=' << sent[i];
    }
    return out.str();
}

std::optional<Climbs> climbsOf(std::span<const engine::CallTrace> receiver, StreamLayout stream) {
    const auto runs = runsOf(receiver, stream);
    if (!runs) return std::nullopt;
    return countClimbs(*runs);
}

bool writeRecords(std::ostream& output, std::span<const Record> records, StreamLayout stream) {
    output << "sample,station,event,rung,epoch,file_begin,file_end\n";
    FileCoverage file(stream);
    for (const auto& record : records) {
        if (record.kind == Observation::Covered) {
            const auto gaps = file.acknowledge(record.offset, record.length);
            if (!gaps) return false;
            for (const auto& part : *gaps) {
                writePrefix(output, record);
                output << part.begin << ',' << part.end << '\n';
            }
        } else {
            writePrefix(output, record);
            output << ",\n";
        }
    }
    return output.good();
}

std::vector<engine::CallTrace> controlSpans(std::span<const engine::CallTrace> traces) {
    std::vector<engine::CallTrace> spans;
    std::ranges::copy_if(traces, std::back_inserter(spans), [](const engine::CallTrace& record) {
        return record.kind == engine::TraceKind::KeyedSpan &&
               record.key == engine::TraceKey::Control;
    });
    return spans;
}

SampleTime keyDownStart(std::span<const engine::StationEvent> events,
                        std::span<const engine::CallTrace> control_spans,
                        session::ControlJob control) {
    const auto sent = std::ranges::find_if(events, [control](const engine::StationEvent& event) {
        return event.kind == engine::StationEventKind::ControlSent && event.control == control;
    });
    if (sent == events.end()) return 0;
    const auto span = std::ranges::find_if(
        control_spans, [&sent](const engine::CallTrace& record) { return record.at == sent->at; });
    return span == control_spans.end() ? 0 : span->begin;
}

}  // namespace ultra::sweep
