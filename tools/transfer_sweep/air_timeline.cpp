#include "transfer_sweep/air_timeline.hpp"

#include <algorithm>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <vector>

#include "wire/reply_timing.hpp"

namespace ultra::sweep {

namespace {

void radioEdges(std::vector<SampleTime>& edges, const sim::StationAirSpans& radio,
                SampleTime elapsed) {
    for (const auto* list : {&radio.keyed, &radio.on_air, &radio.clipped, &radio.deaf}) {
        SampleTime end = 0;
        for (const auto& span : *list) {
            if (span.begin < end || span.end <= span.begin)
                throw std::invalid_argument("invalid radio span order");
            if (span.begin < elapsed) edges.push_back(span.begin);
            if (span.end < elapsed) edges.push_back(span.end);
            end = span.end;
        }
    }
}

// After splitting at every edge, the state at the first sample holds throughout a slice.
RadioState radioAt(const sim::StationAirSpans& radio, SampleTime at) {
    const auto active = [at](const auto& spans) {
        const auto it = std::ranges::upper_bound(spans, at, {}, &sim::AirSpan::end);
        return it != spans.end() && it->begin <= at;
    };
    return {.gate = {.keyed = active(radio.keyed),
                     .on_air = active(radio.on_air),
                     .receiver_deaf = active(radio.deaf)},
            .clipped = active(radio.clipped)};
}

}  // namespace

std::vector<AirSlice> airTimeline(const sim::StationAirSpans& sender,
                                  const sim::StationAirSpans& receiver, SampleTime elapsed,
                                  std::span<const SampleTime> boundaries) {
    if (elapsed < 0) throw std::invalid_argument("negative call duration");
    std::vector<SampleTime> edges{0, elapsed};
    radioEdges(edges, sender, elapsed);
    radioEdges(edges, receiver, elapsed);
    for (const SampleTime at : boundaries)
        if (0 < at && at < elapsed) edges.push_back(at);
    std::ranges::sort(edges);
    const auto repeats = std::ranges::unique(edges);
    edges.erase(repeats.begin(), repeats.end());
    std::vector<AirSlice> rows;
    rows.reserve(edges.size() - 1);
    for (std::size_t i = 1; i < edges.size(); ++i) {
        const SampleTime begin = edges[i - 1];
        rows.push_back({.span = {begin, edges[i]},
                        .sender = radioAt(sender, begin),
                        .receiver = radioAt(receiver, begin)});
    }
    return rows;
}

TimelineCheck checkTimeline(std::span<const AirSlice> rows, SampleTime elapsed) {
    if (elapsed < 0) throw std::invalid_argument("negative call duration");
    TimelineCheck result;
    SampleTime next = 0;
    for (const auto& row : rows) {
        const auto [begin, end] = row.span;
        if (begin != next || end <= begin || end > elapsed) {
            result.broken = begin != next ? std::min(begin, next) : std::min(end, elapsed);
            return result;
        }
        if (!result.both_keyed && row.sender.gate.keyed && row.receiver.gate.keyed)
            result.both_keyed = begin;
        next = end;
    }
    if (next != elapsed) result.broken = next;
    return result;
}

KeyDelay keyDelay(const engine::CallTrace& key) {
    if (key.kind != engine::TraceKind::KeyedSpan || key.scheduled < 0 ||
        key.begin < key.scheduled || key.at < key.begin)
        throw std::invalid_argument("invalid key schedule");
    const SampleTime samples = key.begin - key.scheduled;
    return {.samples = samples, .past_limit = samples > wire::kMaxAnswerLateness};
}

}  // namespace ultra::sweep
