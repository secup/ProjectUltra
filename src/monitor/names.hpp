#pragma once

// The callsigns a listener remembers (docs/design/monitor.md, Without frame 3 or 4): one learned
// from a frame its checksum proves, or brought from earlier days, opens the calls to its station.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "wire/station.hpp"

namespace ultra::monitor {

class Names {
   public:
    // More stations than a listener hears in a year of evenings; past it the least recently heard
    // goes. A look-up is one pass over 64 kB, at most once a decoding iteration of a control frame.
    static constexpr std::size_t kMaxNames = 4096;

    struct Name {
        wire::StationHash station;
        std::uint32_t key;  // wire::callsignKey
        wire::Callsign callsign;
    };

    void add(const wire::Callsign& callsign);
    // Every one remembered with this hash: 24 bits, so two stations can share it.
    std::vector<Name> of(wire::StationHash station) const;
    // How many times one was added that was not remembered.
    std::uint64_t added() const { return added_; }
    // The least recently heard first.
    std::span<const Name> all() const { return names_; }

   private:
    std::vector<Name> names_;
    std::uint64_t added_ = 0;
};

}  // namespace ultra::monitor
