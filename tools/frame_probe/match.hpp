#pragma once

// Which played frame each chirp the receiver found is: the recording's offset from the played
// audio, then a one-to-one match, nearest first (docs/design/tools.md, frame_probe).

#include <cstddef>
#include <optional>
#include <vector>

#include "frame_probe/plan.hpp"
#include "frame_probe/report.hpp"
#include "rx/rx_event.hpp"

namespace ultra::probe {

// A chirp found is the played frame within this of it: a chirp's start reads within milliseconds,
// and the plan's frames lie a gap of at least a second apart.
inline constexpr double kMatchToleranceS = 0.25;
// Decoded frames agree on the recording's offset within this (a sound card's drift over a probe).
inline constexpr double kOffsetAgreementS = 0.1;
// A sound card's clock is within this of its nominal rate (cards run within tens of ppm): a line
// through the decoded frames steeper than this is a mismatch, never a clock.
inline constexpr double kMaxClockOffsetPpm = 1000.0;

// The plan's frame a decoded block is, or the plan's size if none.
std::size_t planIndex(const std::vector<PlannedFrame>& plan, const rx::RxEvent& event);

// Where played sample k lands in the recording, ratio * k + offset: the truth's when the probe
// knows it. With one copy, fit the decoded blocks' known starts directly if the slope and
// every residual fit the bounds above. Else vote at ratio 1, each decoded frame voting once
// for each copy of its planned frame; when another offset has as many votes (identical copies, one
// decoded of each), the recording's place is ambiguous and no offset is taken: a tie is never
// broken by the order of the votes. From the vote on, the line is fitted (least squares) to the
// decoded frames within kMatchToleranceS of it, again while that takes in more of them, a slope
// beyond kMaxClockOffsetPpm refused: a recording's clock is not the player's, and at 200 ppm a
// frame 25 minutes in lies 300 ms from its place at ratio 1.
struct Alignment {
    std::optional<double> offset;
    double ratio = 1.0;
    bool ambiguous = false;
    std::size_t fitted = 0;  // decoded anchors used in a fitted line
    double mean_played = 0.0;
    double spread = 0.0;  // sum of squared distances from mean_played, in samples squared
    // Only for a voted offset without a usable slope. Supplied timing has no uncertainty.
    std::optional<double> voted_at = std::nullopt;  // played sample of the winning vote
};
Alignment alignmentOf(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                      const std::vector<rx::RxEvent>& events);

// Each event's played frame, one to one: an event within kMatchToleranceS of a frame's place on
// the alignment's line claims the nearest such frame, and of two events at one frame the nearer
// keeps it. A place uncertain beyond the match tolerance is counted separately, along
// with unplaced chirps in its prediction band. Of the rest, every event is counted once:
// matched, near no frame, or second at a frame. Every remaining frame no event took is a miss.
// A decoded frame is a frame that was played, so one near none is
// the alignment's failure, not the receiver's: counted apart, and the report says its counts are
// limited by the alignment.
struct Matches {
    std::vector<std::optional<std::size_t>> frame_of_event;
    std::size_t outside = 0;          // events near no played frame
    std::size_t decoded_outside = 0;  // of those, decoded frames: the alignment's limit
    std::size_t second = 0;           // events at a frame a nearer event took
    std::size_t missed = 0;           // played frames no event took
    std::size_t limited_frames = 0;
    std::size_t limited_events = 0;
};
Matches matchEvents(const std::vector<rx::RxEvent>& events, const PlayedTimes& played,
                    const Alignment& alignment);

}  // namespace ultra::probe
