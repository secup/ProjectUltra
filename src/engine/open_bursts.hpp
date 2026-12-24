#pragma once

// The bursts a station is reading, their events kept apart by the burst's anchor
// (docs/design/engine.md, the receiver's turn): rx reads bursts that overlap side by side and mixes
// their events.

#include <algorithm>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "rx/rx_event.hpp"

namespace ultra::engine {

// A burst's events, in rx's order and all at one shape, and whether a member decoded but wire
// refused it (rate then counts it as not decoded).
struct OpenBurst {
    std::uint32_t number;  // the call trace's rx_burst, from 1 in the order the bursts opened
    std::vector<rx::RxEvent> events;
    std::vector<bool> refused;
};

class OpenBursts {
   public:
    // The burst `event` belongs to, opened by its first. One whose longest end has passed is gone:
    // rx gave it up.
    OpenBurst& of(const rx::RxEvent& event) {
        const SampleTime start = event.evidence.start;
        std::erase_if(open_, [start](const OpenBurst& burst) {
            return startOf(burst) + kMaxBurstSamples < start;
        });
        const auto known = std::ranges::find(open_, start, startOf);
        if (known != open_.end()) return *known;
        return open_.emplace_back(OpenBurst{.number = ++opened_, .events = {}, .refused = {}});
    }

    // Closes the burst `event`, its last, belongs to.
    OpenBurst take(const rx::RxEvent& event) {
        OpenBurst ended = std::move(of(event));
        std::erase_if(open_, [](const OpenBurst& burst) { return burst.events.empty(); });
        return ended;
    }

    // The latest open burst's anchor (or where it would start), in stream samples.
    std::optional<SampleTime> latestAnchor(Band band) const {
        std::optional<SampleTime> latest;
        for (const OpenBurst& burst : open_)
            latest =
                std::max(latest, std::optional(anchorStart(burst.events.front().evidence, band)));
        return latest;
    }

   private:
    static SampleTime startOf(const OpenBurst& burst) {
        return burst.events.front().evidence.start;
    }

    std::vector<OpenBurst> open_;  // each with an event
    std::uint32_t opened_ = 0;
};

}  // namespace ultra::engine
