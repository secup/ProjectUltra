#pragma once

// How far off each station arrives, as last heard: its tone ACK is searched for there.

#include <algorithm>
#include <optional>
#include <vector>

#include "monitor/key_ring.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

class SenderCfos {
   public:
    void note(wire::StationHash station, double cfo_hz) {
        std::erase_if(cfos_, [station](const Entry& e) { return e.station == station; });
        if (cfos_.size() == kMaxSenders) cfos_.erase(cfos_.begin());
        cfos_.push_back({.station = station, .cfo_hz = cfo_hz});
    }
    std::optional<double> of(wire::StationHash station) const {
        const auto found = std::ranges::find(cfos_, station, &Entry::station);
        return found != cfos_.end() ? std::optional(found->cfo_hz) : std::nullopt;
    }

   private:
    // Both ends of the calls KeyRing can hold.
    static constexpr std::size_t kMaxSenders = KeyRing::kMaxKeys;

    struct Entry {
        wire::StationHash station;
        double cfo_hz;
    };
    std::vector<Entry> cfos_;  // the latest heard last
};

}  // namespace ultra::monitor
