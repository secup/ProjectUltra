#include "frame_probe/match.hpp"

#include <algorithm>
#include <cmath>

#include "base/units.hpp"

namespace ultra::probe {

namespace {

// Each decoded planned frame's offset to every copy of its planned frame.
std::vector<double> offeredOffsets(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                                   const std::vector<rx::RxEvent>& events) {
    std::vector<double> offsets;
    for (const rx::RxEvent& event : events) {
        const std::size_t index = planIndex(plan, event);
        if (event.kind != rx::RxEventKind::FrameDecoded || index >= plan.size()) continue;
        for (std::size_t copy = 0; copy < played.copies; ++copy) {
            const std::size_t frame = index * played.copies + copy;
            if (frame < played.frame_starts.size())
                offsets.push_back(static_cast<double>(event.evidence.start) -
                                  static_cast<double>(played.frame_starts[frame]));
        }
    }
    return offsets;
}

struct Nearest {
    std::size_t frame;
    double distance;
};

// The played frame nearest an event's chirp, if one lies within kMatchToleranceS.
std::optional<Nearest> nearestFrame(const rx::RxEvent& event, const PlayedTimes& played,
                                    double offset) {
    const double ratio = played.clock_ratio.value_or(1.0);
    std::optional<Nearest> nearest;
    double distance = kMatchToleranceS * kSampleRateHz;
    for (std::size_t frame = 0; frame < played.frame_starts.size(); ++frame) {
        const double expected = ratio * static_cast<double>(played.frame_starts[frame]) + offset;
        const double d = std::abs(static_cast<double>(event.evidence.start) - expected);
        if (d <= distance) {
            distance = d;
            nearest = Nearest{.frame = frame, .distance = d};
        }
    }
    return nearest;
}

}  // namespace

std::size_t planIndex(const std::vector<PlannedFrame>& plan, const rx::RxEvent& event) {
    const auto found = std::find_if(plan.begin(), plan.end(), [&](const PlannedFrame& frame) {
        return frame.info == event.info;
    });
    return static_cast<std::size_t>(found - plan.begin());
}

Alignment alignmentOf(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                      const std::vector<rx::RxEvent>& events) {
    if (played.offset_samples) return {.offset = played.offset_samples, .ambiguous = false};
    const std::vector<double> offsets = offeredOffsets(played, plan, events);
    const double agreement = kOffsetAgreementS * kSampleRateHz;
    const auto votes = [&](double offset) {
        return std::count_if(offsets.begin(), offsets.end(),
                             [&](double other) { return std::abs(other - offset) <= agreement; });
    };
    std::optional<double> best;
    std::ptrdiff_t best_votes = 0;
    for (const double offset : offsets) {
        const std::ptrdiff_t v = votes(offset);
        if (v > best_votes) {
            best_votes = v;
            best = offset;
        }
    }
    if (!best) return {};
    const bool tied = std::any_of(offsets.begin(), offsets.end(), [&](double offset) {
        return std::abs(offset - *best) > agreement && votes(offset) == best_votes;
    });
    if (tied) return {.offset = std::nullopt, .ambiguous = true};
    return {.offset = best, .ambiguous = false};
}

Matches matchEvents(const std::vector<rx::RxEvent>& events, const PlayedTimes& played,
                    double offset) {
    Matches matches;
    matches.frame_of_event.assign(events.size(), std::nullopt);
    std::vector<std::optional<std::size_t>> taker(played.frame_starts.size());
    std::vector<double> distance(events.size(), 0.0);
    for (std::size_t e = 0; e < events.size(); ++e) {
        const std::optional<Nearest> nearest = nearestFrame(events[e], played, offset);
        if (!nearest) {
            ++matches.outside;
            continue;
        }
        distance[e] = nearest->distance;
        std::optional<std::size_t>& holder = taker[nearest->frame];
        if (holder && distance[*holder] <= nearest->distance) {
            ++matches.second;
            continue;
        }
        if (holder) {
            ++matches.second;
            matches.frame_of_event[*holder] = std::nullopt;
        }
        holder = e;
        matches.frame_of_event[e] = nearest->frame;
    }
    matches.missed = static_cast<std::size_t>(
        std::count(taker.begin(), taker.end(), std::optional<std::size_t>{}));
    return matches;
}

}  // namespace ultra::probe
