#include "frame_probe/self_test.hpp"

#include <cmath>
#include <cstddef>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "base/units.hpp"
#include "frame_probe/match.hpp"

namespace ultra::probe {

namespace {

int failures = 0;

void check(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    std::cout << "FAILED: " << what << "\n";
}

// A chirp found at `seconds` into the recording: decoded as `frame`'s block, or failed.
rx::RxEvent eventAt(double seconds, const std::vector<PlannedFrame>& plan,
                    std::optional<std::size_t> frame) {
    rx::RxEvent event{};
    event.kind = frame ? rx::RxEventKind::FrameDecoded : rx::RxEventKind::FrameFailed;
    if (frame) event.info = plan[*frame].info;
    event.evidence.start = samplesFromSeconds(seconds);
    return event;
}

std::size_t at(double seconds) {
    return static_cast<std::size_t>(samplesFromSeconds(seconds));
}

// Two chirps near one frame's start and none near the other's: one placed, one second, one miss.
// A chirp near no frame is counted, never dropped.
void oneToOne() {
    const std::vector<PlannedFrame> plan = probePlan(1);
    const PlayedTimes played{
        .frame_starts = {at(1.0), at(6.0)}, .copies = 1, .clock_ratio = 1.0, .offset_samples = 0.0};
    const std::vector<rx::RxEvent> events{eventAt(1.1, plan, std::nullopt), eventAt(1.0, plan, 0),
                                          eventAt(3.5, plan, std::nullopt)};
    const Matches m = matchEvents(events, played, {.offset = 0.0});
    check(m.frame_of_event[1] == std::optional<std::size_t>{0}, "the nearer chirp takes the frame");
    check(!m.frame_of_event[0], "the farther chirp at the same frame is not placed");
    check(!m.frame_of_event[2], "a chirp near no frame is not placed");
    check(m.second == 1, "the farther chirp counts as a second at its frame");
    check(m.outside == 1, "the chirp near no frame is counted");
    check(m.missed == 1, "the frame no chirp reached is a miss");
}

// Identical copies of one frame, the second decoded alone: its offsets to the two copies tie, and
// the recording is not placed. Both copies decoded break the tie on the true offset; a known
// offset is never ambiguous.
void tiedCopies() {
    const std::vector<PlannedFrame> plan = probePlan(1);
    PlayedTimes played{.frame_starts = {at(1.0), at(4.0)},
                       .copies = 2,
                       .clock_ratio = std::nullopt,
                       .offset_samples = std::nullopt};
    const Alignment tie = alignmentOf(played, plan, {eventAt(4.0, plan, 0)});
    check(!tie.offset && tie.ambiguous, "one decoded copy of two leaves the place ambiguous");
    const Alignment both =
        alignmentOf(played, plan, {eventAt(1.0, plan, 0), eventAt(4.0, plan, 0)});
    check(both.offset && !both.ambiguous && *both.offset == 0.0,
          "two decoded copies agree on the true offset");
    const Alignment none = alignmentOf(played, plan, {eventAt(4.0, plan, std::nullopt)});
    check(!none.offset && !none.ambiguous, "no decoded frame places nothing, and is no tie");
    played.offset_samples = 0.0;
    const Alignment known = alignmentOf(played, plan, {eventAt(4.0, plan, 0)});
    check(known.offset && !known.ambiguous, "a known offset is taken as it is");
}

void separatedAnchors(const std::vector<PlannedFrame>& plan) {
    const PlayedTimes played{.frame_starts = {at(2), at(8), at(1496), at(1502)},
                             .copies = 1,
                             .clock_ratio = std::nullopt,
                             .offset_samples = std::nullopt};
    for (const double ratio : {1.0002, 0.9998, 1.001, 0.999}) {
        std::vector<rx::RxEvent> events;
        for (std::size_t index = 0; index < played.frame_starts.size(); ++index) {
            const double time = static_cast<double>(played.frame_starts[index]) / kSampleRateHz;
            events.push_back(eventAt(ratio * time + 0.5, plan, index));
        }
        const Alignment line = alignmentOf(played, plan, events);
        check(line.offset && !line.ambiguous && line.fitted == 4 &&
                  std::abs(line.ratio - ratio) < 1e-7,
              "distinct blocks identify one clock even when two offset clusters tie");
        const Matches placed = matchEvents(events, played, line);
        check(placed.missed == 0 && placed.outside == 0 && placed.limited_frames == 0,
              "the four anchors place all four chirps");
    }
}

void outsideClockLimit(const std::vector<PlannedFrame>& plan) {
    const PlayedTimes played{.frame_starts = {at(2), at(1002)},
                             .copies = 1,
                             .clock_ratio = std::nullopt,
                             .offset_samples = std::nullopt};
    for (const int direction : {-1, 1}) {
        auto last = eventAt(1002.5 + direction, plan, 1);
        last.evidence.start += direction;
        const Alignment line = alignmentOf(played, plan, {eventAt(2.5, plan, 0), last});
        check(!line.offset && line.ambiguous,
              "one sample past either 1000 ppm bound leaves two conflicting offsets");
    }
}

void sparseAnchors(const PlayedTimes& played, const std::vector<PlannedFrame>& plan) {
    std::vector<rx::RxEvent> events{eventAt(2.5, plan, 0), eventAt(8.502, plan, 1),
                                    eventAt(14.5, plan, std::nullopt),
                                    eventAt(1502.5, plan, std::nullopt)};
    const Alignment line = alignmentOf(played, plan, events);
    check(line.offset && line.fitted == 2 && std::abs(line.ratio - 6.002 / 6.0) < 1e-10,
          "the second anchor 96 samples late moves the fitted clock");
    const Matches placed = matchEvents(events, played, line);
    check(placed.frame_of_event[2] == 2 && !placed.frame_of_event[3],
          "the nearby failed chirp is placed and the distant one is uncertain");
    check(placed.limited_frames == 1 && placed.limited_events == 1 && placed.outside == 0 &&
              placed.missed == 0 && placed.second == 0,
          "extrapolation costs neither a miss nor an outside chirp");
    std::ostringstream report;
    printReport(report, plan, events, {}, played);
    check(report.str().find("ALIGNMENT-LIMITED") != std::string::npos &&
              report.str().find("chirps placed: 3 ") != std::string::npos,
          "the report separates uncertain places from the three placed chirps");
    events.back() = eventAt(1503.0, plan, std::nullopt);
    events.push_back(eventAt(50.0, plan, std::nullopt));
    const Matches on_line = matchEvents(events, played, line);
    check(!on_line.frame_of_event[3] && on_line.limited_events == 1 && on_line.outside == 1,
          "even an exact hit on an uncertain prediction is withheld, a stray still counts");
}

void predictionLimits(const std::vector<PlannedFrame>& plan) {
    PlayedTimes played{.frame_starts = {at(2), at(8), at(365), at(370), at(630), at(635)},
                       .copies = 1,
                       .clock_ratio = std::nullopt,
                       .offset_samples = std::nullopt};
    const std::vector<rx::RxEvent> events{eventAt(2.5, plan, 0), eventAt(8.5, plan, 1)};
    const Alignment line = alignmentOf(played, plan, events);
    const Matches wide = matchEvents(events, played, line);
    check(wide.limited_frames == 1 && wide.missed == 3,
          "wideband anchors at 2 and 8 s support predictions through 633.5 s");
    played.chirp = sync::kNarrowChirp;
    const Matches narrow = matchEvents(events, played, line);
    check(narrow.limited_frames == 3 && narrow.missed == 1,
          "500 Hz anchors at 2 and 8 s support predictions through 366.1 s");
    played.offset_samples = 0.5 * kSampleRateHz;
    const Matches known = matchEvents(events, played, alignmentOf(played, plan, events));
    check(known.limited_frames == 0 && known.missed == 4, "known timing needs no extrapolation");
}

void inconsistentAnchor(const PlayedTimes& played, const std::vector<PlannedFrame>& plan) {
    const std::vector<rx::RxEvent> events{eventAt(2.5, plan, 0), eventAt(8.5, plan, 1),
                                          eventAt(14.9, plan, 2), eventAt(1502.5, plan, 3)};
    const Alignment line = alignmentOf(played, plan, events);
    const Matches placed = matchEvents(events, played, line);
    check(line.fitted == 3 && line.ratio == 1.0 && placed.decoded_outside == 1,
          "a plausible slope with an excessive residual falls back to the three agreeing anchors");
}

void unknownRate(PlayedTimes played, const std::vector<PlannedFrame>& plan) {
    constexpr double kRatio = 1.0002;
    std::vector<rx::RxEvent> events;
    for (const std::size_t start : played.frame_starts) {
        const double time = static_cast<double>(start) / kSampleRateHz;
        events.push_back(eventAt(kRatio * time + 0.5, plan, std::nullopt));
    }
    const auto decode = [&](std::size_t index) {
        events[index].kind = rx::RxEventKind::FrameDecoded;
        events[index].info = plan[index].info;
    };
    const auto match = [&] {
        return matchEvents(events, played, alignmentOf(played, plan, events));
    };
    decode(0);
    const Matches first = match();
    check(first.frame_of_event[0] == 0 && first.frame_of_event[1] == 1 &&
              first.frame_of_event[2] == 2 && !first.frame_of_event[3],
          "one anchor places the nearby chirps only");
    check(first.limited_frames == 1 && first.limited_events == 1 && first.outside == 0 &&
              first.missed == 0,
          "one decode cannot certify the distant frame");
    std::ostringstream report;
    printReport(report, plan, events, {}, played);
    check(report.str().find("ALIGNMENT-LIMITED: unknown rate") != std::string::npos,
          "a voted offset reports the unknown clock rate");
    decode(1);
    const Matches two = match();
    check(two.frame_of_event == first.frame_of_event && two.limited_frames == 1 &&
              two.limited_events == 1 && two.missed == 0 && two.outside == 0,
          "two nearby anchors also leave the distant frame uncertain");
    events[0].kind = rx::RxEventKind::FrameFailed;
    events[1].kind = rx::RxEventKind::FrameFailed;
    decode(3);
    const Matches last = match();
    check(last.frame_of_event[3] == 3 && last.limited_frames == 3 && last.limited_events == 3 &&
              last.outside == 0 && last.missed == 0,
          "one late anchor limits backward extrapolation");
    played.clock_ratio = kRatio;
    played.offset_samples = 0.5 * kSampleRateHz;
    const Matches known = match();
    check(known.limited_frames == 0 && known.limited_events == 0 && known.missed == 0 &&
              known.outside == 0,
          "supplied clock and offset place all four");
    for (std::size_t index = 0; index < events.size(); ++index)
        check(known.frame_of_event[index] == index, "truth identifies every played start");
}

void unknownRateLimits(const std::vector<PlannedFrame>& plan) {
    const std::vector<rx::RxEvent> events{eventAt(2.5, plan, 0)};
    // 12000 samples less 81 or 141 samples of lock error, at 48 samples of drift per second.
    const auto boundary = [&](sync::ChirpGeometry chirp, double seconds) {
        PlayedTimes played{.frame_starts = {at(2), at(2.0 + seconds)},
                           .copies = 1,
                           .clock_ratio = std::nullopt,
                           .offset_samples = std::nullopt,
                           .chirp = chirp};
        const Alignment voted = alignmentOf(played, plan, events);
        const Matches at_limit = matchEvents(events, played, voted);
        ++played.frame_starts.back();
        const Matches beyond = matchEvents(events, played, voted);
        return at_limit.missed == 1 && at_limit.limited_frames == 0 && beyond.missed == 0 &&
               beyond.limited_frames == 1;
    };
    check(boundary(sync::kWideChirp, 248.3125), "wide offset vote supports exactly 248.3125 s");
    check(boundary(sync::kNarrowChirp, 247.0625), "narrow offset vote supports exactly 247.0625 s");
}

// A recording whose clock runs 200 ppm fast, frames played at 2, 8, 14 and 1502 s and found 0.5 s
// late: at ratio 1 the last lies 300 ms from its place, beyond the match. The fitted line finds
// the clock and places all four. A slope beyond any sound card's (1 %) is not fitted: the frame it
// leaves near no place is counted the alignment's, never lost silently.
void clockDrift() {
    // Four distinct decoded anchors and up to six predicted places (predictionLimits).
    // Each round supplies the two spread lengths with fresh blocks.
    const std::vector<PlannedFrame> plan = probePlan(3);
    const std::vector<double> times{2.0, 8.0, 14.0, 1502.0};
    check(plan.size() >= times.size(), "the plan has a frame for each time");
    if (plan.size() < times.size()) return;
    PlayedTimes played{.frame_starts = {},
                       .copies = 1,
                       .clock_ratio = std::nullopt,
                       .offset_samples = std::nullopt};
    for (const double t : times)
        played.frame_starts.push_back(at(t));
    separatedAnchors(plan);
    outsideClockLimit(plan);
    sparseAnchors(played, plan);
    predictionLimits(plan);
    inconsistentAnchor(played, plan);
    unknownRate(played, plan);
    unknownRateLimits(plan);
    for (const double ratio : {1.0002, 1.01}) {
        std::vector<rx::RxEvent> events;
        events.reserve(times.size());
        for (std::size_t i = 0; i < times.size(); ++i)
            events.push_back(eventAt(ratio * times[i] + 0.5, plan, i));
        const Alignment line = alignmentOf(played, plan, events);
        const Matches m = matchEvents(events, played, line);
        if (ratio < 1.001) {
            check(line.offset && std::abs(line.ratio - ratio) < 1e-7 && line.fitted == 4,
                  "the line through four decoded frames finds a 200 ppm clock");
            check(m.missed == 0 && m.outside == 0, "at 200 ppm all four are placed");
        } else {
            check(line.offset && line.ratio == 1.0 && line.voted_at == static_cast<double>(at(8)),
                  "a 1 % slope is refused, the offset at 8 s wins the vote");
            check(m.decoded_outside == 1 && m.outside == 1 && m.missed == 0 &&
                      m.limited_frames == 1 && m.limited_events == 0,
                  "the stray decode lies beyond even the uncertain prediction at 1502 s");
            PlayedTimes earlier = played;
            earlier.frame_starts.back() = at(152.0);
            events.back() = eventAt(ratio * 152.0 + 0.5, plan, 3);
            const Alignment shorter = alignmentOf(earlier, plan, events);
            const Matches near = matchEvents(events, earlier, shorter);
            check(shorter.offset && shorter.ratio == 1.0 && near.decoded_outside == 1 &&
                      near.outside == 1 && near.missed == 1 && near.limited_frames == 0,
                  "at 152 s the decoded frame outside still leaves a countable miss");
        }
    }
}

}  // namespace

int selfTest() {
    oneToOne();
    tiedCopies();
    clockDrift();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures == 0 ? 0 : 1;
}

}  // namespace ultra::probe
