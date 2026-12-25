#pragma once

// The stations that call while this one asks its operator first (docs/design/app.md, Answering).
// No operator can answer inside the reply window: an accepted caller is answered when it calls
// again, which `next_call_at` says when to expect.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "engine/station_core.hpp"

namespace ultra::app {

struct Caller {
    wire::Callsign callsign;
    std::string name;
    std::uint16_t seq = 0;
    Band band = Band::Wide;
    std::optional<double> snr_db{};
    SampleTime next_call_at = 0;
    double seconds_left = 0.0;  // the least there is before it calls again; 0: at any moment
    bool accepted = false;
};

class Callers {
   public:
    // What the event has to tell the operator; empty: nothing.
    std::string take(const engine::StationEvent& event);
    // The station's clock.
    void look(SampleTime now);
    const Caller* find(const std::string& name) const;
    void accept(const std::string& name);
    void forget(const std::string& name);
    // The operator hung up: nobody accepted is answered any more.
    void hungUp();
    void clear() { waiting_.clear(); }
    // Oldest first.
    const std::vector<Caller>& waiting() const { return waiting_; }

   private:
    std::vector<Caller> waiting_;
};

}  // namespace ultra::app
