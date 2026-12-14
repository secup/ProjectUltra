#include "frame_probe/match.hpp"

#include <algorithm>
#include <cmath>

#include "base/units.hpp"
#include "sync/chirp.hpp"

namespace ultra::probe {

namespace {

struct Pair {
    double played;
    double found;
    double offset() const { return found - played; }
};

std::vector<Pair> offeredPairs(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                               const std::vector<rx::RxEvent>& events) {
    std::vector<Pair> pairs;
    for (const rx::RxEvent& event : events) {
        const std::size_t index = planIndex(plan, event);
        if (event.kind != rx::RxEventKind::FrameDecoded || index >= plan.size()) continue;
        for (std::size_t copy = 0; copy < played.copies; ++copy) {
            const std::size_t frame = index * played.copies + copy;
            if (frame < played.frame_starts.size())
                pairs.push_back({.played = static_cast<double>(played.frame_starts[frame]),
                                 .found = static_cast<double>(event.evidence.start)});
        }
    }
    return pairs;
}

constexpr double kTolerance = kMatchToleranceS * kSampleRateHz;
constexpr double kClockLimit = kMaxClockOffsetPpm * 1e-6;

struct Place {
    double expected;
    double radius;
    bool limited() const { return radius > kTolerance; }
};

std::vector<Place> predictions(const PlayedTimes& played, const Alignment& line) {
    // Largest measured lock standard deviations, rounded up (sync.md, Chirp lock error).
    constexpr double kWideSigmaSamples = 27.0;
    constexpr double kNarrowSigmaSamples = 47.0;
    const bool narrow = played.chirp.sweepRateHzPerS() == sync::kNarrowChirp.sweepRateHzPerS();
    const double three_sigma = 3.0 * (narrow ? kNarrowSigmaSamples : kWideSigmaSamples);
    std::vector<Place> places;
    places.reserve(played.frame_starts.size());
    for (const std::size_t start : played.frame_starts) {
        const double time = static_cast<double>(start);
        double radius = 0.0;
        if (line.voted_at) {
            // The anchor fixes the offset there. Either sign of clock error remains possible.
            radius = three_sigma + kClockLimit * std::abs(time - *line.voted_at);
        } else if (line.fitted > 0 && line.spread > 0.0) {
            const double delta = time - line.mean_played;
            const double leverage =
                1.0 / static_cast<double>(line.fitted) + delta * delta / line.spread;
            radius = three_sigma * std::sqrt(leverage);
        }
        places.push_back(
            {.expected = line.ratio * time + line.offset.value_or(0.0), .radius = radius});
    }
    return places;
}

struct Nearest {
    std::size_t frame;
    double distance;
};

// The played frame nearest an event's chirp, if one lies within kMatchToleranceS of its place.
std::optional<Nearest> nearestFrame(double found, const std::vector<Place>& places) {
    std::optional<Nearest> nearest;
    double distance = kTolerance;
    for (std::size_t frame = 0; frame < places.size(); ++frame) {
        if (places[frame].limited()) continue;
        const double d = std::abs(found - places[frame].expected);
        if (d <= distance) {
            distance = d;
            nearest = Nearest{.frame = frame, .distance = d};
        }
    }
    return nearest;
}

// Each decoded frame at the copy of its planned frame nearest the line, within kMatchToleranceS.
std::vector<Pair> pairsNear(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                            const std::vector<rx::RxEvent>& events, const Alignment& line) {
    std::vector<Pair> pairs;
    for (const rx::RxEvent& event : events) {
        const std::size_t index = planIndex(plan, event);
        if (event.kind != rx::RxEventKind::FrameDecoded || index >= plan.size()) continue;
        std::optional<Pair> nearest;
        double distance = kTolerance;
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
    if (!(ratio >= 1.0 - kClockLimit && ratio <= 1.0 + kClockLimit)) return std::nullopt;
    return Alignment{.offset = mean_found - ratio * mean_played,
                     .ratio = ratio,
                     .ambiguous = false,
                     .fitted = pairs.size(),
                     .mean_played = mean_played,
                     .spread = spread};
}

std::optional<Alignment> directFit(const std::vector<Pair>& pairs) {
    const auto line = fitLine(pairs);
    if (!line) return std::nullopt;
    for (const Pair& pair : pairs) {
        const double predicted = line->ratio * pair.played + *line->offset;
        if (std::abs(pair.found - predicted) > kTolerance) return std::nullopt;
    }
    return line;
}

// From the vote's line, refit while the line takes in more decoded frames (each round takes in at
// least one more, so this ends).
Alignment fittedLine(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                     const std::vector<rx::RxEvent>& events, const Pair& voted) {
    Alignment line{.offset = voted.offset(), .voted_at = voted.played};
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
    const std::vector<Pair> pairs = offeredPairs(played, plan, events);
    if (played.copies == 1) {
        if (const auto line = directFit(pairs)) return *line;
    }
    const double agreement = kOffsetAgreementS * kSampleRateHz;
    const auto votes = [&](const Pair& candidate) {
        return std::count_if(pairs.begin(), pairs.end(), [&](const Pair& other) {
            return std::abs(other.offset() - candidate.offset()) <= agreement;
        });
    };
    std::optional<Pair> best;
    std::ptrdiff_t best_votes = 0;
    for (const Pair& pair : pairs) {
        const std::ptrdiff_t v = votes(pair);
        if (v > best_votes) {
            best_votes = v;
            best = pair;
        }
    }
    if (!best) return {};
    const bool tied = std::any_of(pairs.begin(), pairs.end(), [&](const Pair& pair) {
        return std::abs(pair.offset() - best->offset()) > agreement && votes(pair) == best_votes;
    });
    if (tied) return {.offset = std::nullopt, .ambiguous = true};
    return fittedLine(played, plan, events, *best);
}

Matches matchEvents(const std::vector<rx::RxEvent>& events, const PlayedTimes& played,
                    const Alignment& alignment) {
    Matches matches;
    const std::vector<Place> places = predictions(played, alignment);
    matches.limited_frames = static_cast<std::size_t>(std::count_if(
        places.begin(), places.end(), [](const Place& place) { return place.limited(); }));
    matches.frame_of_event.assign(events.size(), std::nullopt);
    std::vector<std::optional<std::size_t>> taker(played.frame_starts.size());
    std::vector<double> distance(events.size(), 0.0);
    for (std::size_t e = 0; e < events.size(); ++e) {
        const double found = static_cast<double>(events[e].evidence.start);
        const std::optional<Nearest> nearest = nearestFrame(found, places);
        if (!nearest) {
            if (std::any_of(places.begin(), places.end(), [found](const Place& place) {
                    return place.limited() && std::abs(found - place.expected) <= place.radius;
                })) {
                ++matches.limited_events;
                continue;
            }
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
    const auto empty = std::count(taker.begin(), taker.end(), std::optional<std::size_t>{});
    matches.missed = static_cast<std::size_t>(empty) - matches.limited_frames;
    return matches;
}

}  // namespace ultra::probe
