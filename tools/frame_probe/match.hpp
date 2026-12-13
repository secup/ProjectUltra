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

// The plan's frame a decoded block is, or the plan's size if none.
std::size_t planIndex(const std::vector<PlannedFrame>& plan, const rx::RxEvent& event);

// The recording's offset from the played audio: the truth's when the probe knows it, else the one
// most decoded frames agree on, each decoded frame voting once for each copy of its planned frame.
// When another offset has as many votes (identical copies, one decoded of each), the recording's
// place is ambiguous and no offset is taken: a tie is never broken by the order of the votes.
struct Alignment {
    std::optional<double> offset;
    bool ambiguous = false;
};
Alignment alignmentOf(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                      const std::vector<rx::RxEvent>& events);

// Each event's played frame, one to one: an event within kMatchToleranceS of a frame's expected
// place claims the nearest such frame, and of two events at one frame the nearer keeps it. Every
// event is counted once: matched, near no frame, or second at a frame; every played frame no event
// took is a miss.
struct Matches {
    std::vector<std::optional<std::size_t>> frame_of_event;
    std::size_t outside = 0;  // events near no played frame
    std::size_t second = 0;   // events at a frame a nearer event took
    std::size_t missed = 0;   // played frames no event took
};
Matches matchEvents(const std::vector<rx::RxEvent>& events, const PlayedTimes& played,
                    double offset);

}  // namespace ultra::probe
