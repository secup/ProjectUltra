#pragma once

// The simulator serves whole callbacks. A card can therefore report events past the
// trial's last air sample even when the air itself stops exactly at the deadline.

#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "transfer_sweep/member_outcomes.hpp"
#include "transfer_sweep/study.hpp"

namespace ultra::sweep {

class TrialEvents {
   public:
    // Keep every key-down report for the path check against the complete sender trace.
    // The separate air audit counts only the members inside its scored interval.
    bool record(const engine::StationEvent& event, SampleTime limit, double clock_ppm) {
        using Kind = engine::StationEventKind;
        // The trace reads what goes on the air: receiver work and the station's queue are not.
        if (event.kind == Kind::DecodeWork || event.kind == Kind::ItemsTaken ||
            event.kind == Kind::ItemsDropped)
            return false;
        const bool timely = airEdge(event.at, clock_ppm) <= limit;
        if (event.kind == Kind::FileReceived) receipts_.push_back(timely);
        if (!timely && event.kind != Kind::FrameSent) return false;
        events_.push_back(event);
        return true;
    }

    // Match the nth file to the nth receipt before discarding late copies. This keeps
    // file identity and delivery counts aligned across all calls of a contention scene.
    void finish(engine::StationCore& core, StationRun& run) {
        run.events = std::move(events_);
        std::vector<std::uint8_t> file;
        for (const bool timely : receipts_) {
            if (!core.takeFile(file)) throw std::runtime_error("missing received file");
            if (timely) run.taken.push_back(std::move(file));
        }
        if (core.takeFile(file)) throw std::runtime_error("file without a receipt");
    }

   private:
    std::vector<engine::StationEvent> events_;
    std::vector<bool> receipts_;
};

}  // namespace ultra::sweep
