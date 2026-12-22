#include "transfer_sweep/caller_proof.hpp"

#include <algorithm>

#include "session/call_control.hpp"
#include "sweep_common/stations.hpp"

namespace ultra::sweep {

namespace {

using Kind = engine::StationEventKind;
using Event = engine::StationEvent;

// A link key-down: a FrameSent with no ControlSent ending with it.
bool linkKeyDown(const StationRun& station, std::size_t i) {
    const Event& event = station.events[i];
    if (event.kind != Kind::FrameSent) return false;
    return std::ranges::none_of(station.events, [&event](const Event& other) {
        return other.kind == Kind::ControlSent && other.at == event.at;
    });
}

}  // namespace

double heardAirS(const StationRun& station, const Event& event) {
    return airSeconds(event.evidence.start - station.input_latency, station.clock_ppm);
}

std::optional<SampleTime> identifiedInTime(const StationRun& callee, std::size_t connected,
                                           wire::StationHash caller, bool in_stream) {
    const auto& setup = callee.events[connected];
    std::optional<SampleTime> by;
    for (std::size_t i = connected + 1; !by && i < callee.events.size(); ++i) {
        if (callee.events[i].kind == Kind::Disconnected) break;
        const bool due =
            in_stream ? callee.events[i].kind == Kind::FileReceived : linkKeyDown(callee, i);
        if (due) by = callee.events[i].at;
    }
    for (const auto& event : callee.events)
        if (event.kind == Kind::PeerIdentified && event.peer == caller && event.seq == setup.seq &&
            (!setup.short_call || event.at >= setup.at) && (!by || event.at <= *by))
            return event.at;
    return std::nullopt;
}

bool namedByConnect(const StationRun& caller, const StationRun& callee, SampleTime at) {
    const auto on_air = [&](double heard_s) {
        return std::ranges::any_of(caller.events, [&](const Event& sent) {
            if (sent.kind != Kind::ControlSent || sent.control != session::ControlJob::Connect)
                return false;
            const auto span =
                std::ranges::find(caller.control_spans, sent.at, &engine::CallTrace::at);
            return span != caller.control_spans.end() &&
                   airSeconds(span->begin, caller.clock_ppm) <= heard_s &&
                   heard_s < airSeconds(span->at, caller.clock_ppm);
        });
    };
    return std::ranges::any_of(callee.events, [&](const Event& heard) {
        return heard.kind == Kind::FrameHeard && heard.at == at &&
               heard.frame_kind == rx::RxEventKind::FrameDecoded &&
               on_air(heardAirS(callee, heard));
    });
}

}  // namespace ultra::sweep
