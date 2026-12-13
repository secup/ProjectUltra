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

// The played frame nearest an event's chirp, if one lies within kMatchToleranceS of its place.
std::optional<Nearest> nearestFrame(const rx::RxEvent& event, const PlayedTimes& played,
                                    const Alignment& alignment) {
    const double offset = alignment.offset.value_or(0.0);
    std::optional<Nearest> nearest;
    double distance = kMatchToleranceS * kSampleRateHz;
    for (std::size_t frame = 0; frame < played.frame_starts.size(); ++frame) {
        const double expected =
            alignment.ratio * static_cast<double>(played.frame_starts[frame]) + offset;
        const double d = std::abs(static_cast<double>(event.evidence.start) - expected);
        if (d <= distance) {
            distance = d;
            nearest = Nearest{.frame = frame, .distance = d};
        }
    }
    return nearest;
}

// A decoded frame's played start and where it was found.
struct Pair {
    double played;
    double found;
};

// Each decoded frame at the copy of its planned frame nearest the line, within kMatchToleranceS.
std::vector<Pair> pairsNear(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                            const std::vector<rx::RxEvent>& events, const Alignment& line) {
    std::vector<Pair> pairs;
    for (const rx::RxEvent& event : events) {
        const std::size_t index = planIndex(plan, event);
        if (event.kind != rx::RxEventKind::FrameDecoded || index >= plan.size()) continue;
        std::optional<Pair> nearest;
        double distance = kMatchToleranceS * kSampleRateHz;
        for (std::size_t copy = 0; copy < played.copies; ++copy) {
            const std::size_t frame = index * played.copies + copy;
            if (frame >= played.frame_starts.size()) continue;
            const Pair pair{.played = static_cast<double>(played.frame_starts[frame]),
                            .found = static_cast<double>(event.evidence.start)};
            const double d =
                std::abs(pair.found - (line.ratio * pair.played + line.offset.value_or(0.0)));
            if (d <= distance) {
                distance = d;
                nearest = pair;
            }
        }
        if (nearest) pairs.push_back(*nearest);
    }
    return pairs;
}

// The least-squares line through the pairs: nothing from fewer than two played starts apart, or
// for a slope no sound card has.
std::optional<Alignment> fitLine(const std::vector<Pair>& pairs) {
    if (pairs.size() < 2) return std::nullopt;
    double mean_played = 0.0;
    double mean_found = 0.0;
    for (const Pair& pair : pairs) {
        mean_played += pair.played;
        mean_found += pair.found;
    }
    mean_played /= static_cast<double>(pairs.size());
    mean_found /= static_cast<double>(pairs.size());
    double spread = 0.0;
    double cross = 0.0;
    for (const Pair& pair : pairs) {
        spread += (pair.played - mean_played) * (pair.played - mean_played);
        cross += (pair.played - mean_played) * (pair.found - mean_found);
    }
    if (!(spread > 0.0)) return std::nullopt;
    const double ratio = cross / spread;
    if (!(std::abs(ratio - 1.0) <= kMaxClockOffsetPpm * 1e-6)) return std::nullopt;
    return Alignment{.offset = mean_found - ratio * mean_played,
                     .ratio = ratio,
                     .ambiguous = false,
                     .fitted = pairs.size()};
}

// From the vote's line, refit while the line takes in more decoded frames (each round takes in at
// least one more, so this ends).
Alignment fittedLine(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                     const std::vector<rx::RxEvent>& events, double voted) {
    Alignment line{.offset = voted};
    for (std::size_t held = 0;;) {
        const std::vector<Pair> pairs = pairsNear(played, plan, events, line);
        if (pairs.size() <= held) return line;
        held = pairs.size();
        const std::optional<Alignment> fit = fitLine(pairs);
        if (!fit) return line;
        line = *fit;
    }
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
    if (played.offset_samples)
        return {.offset = played.offset_samples, .ratio = played.clock_ratio.value_or(1.0)};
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
    return fittedLine(played, plan, events, *best);
}

Matches matchEvents(const std::vector<rx::RxEvent>& events, const PlayedTimes& played,
                    const Alignment& alignment) {
    Matches matches;
    matches.frame_of_event.assign(events.size(), std::nullopt);
    std::vector<std::optional<std::size_t>> taker(played.frame_starts.size());
    std::vector<double> distance(events.size(), 0.0);
    for (std::size_t e = 0; e < events.size(); ++e) {
        const std::optional<Nearest> nearest = nearestFrame(events[e], played, alignment);
        if (!nearest) {
            ++matches.outside;
            if (events[e].kind == rx::RxEventKind::FrameDecoded) ++matches.decoded_outside;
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
