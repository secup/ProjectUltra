#pragma once

// What a station does, told one line a fact on stdout: cable_calls.py reads them
// (docs/design/tools.md, cable_station).

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "cable_station/probed_machine.hpp"

namespace ultra::cable {

std::string hexOf(const std::vector<std::uint8_t>& bytes);

class Teller {
   public:
    Teller(const app::StationController& station, const CardTiming& timing)
        : station_(station), timing_(timing) {}

    // What changed since the last look.
    void look();
    // The card's timing since it was opened.
    void clock() const;
    // What the process holds from the allocator, to the byte. False where the system does not say.
    static bool memory();

   private:
    void items();

    const app::StationController& station_;
    const CardTiming& timing_;
    app::Power power_ = app::Power::Off;
    std::string fault_;
    std::uint64_t underruns_ = 0;
    bool transmitting_ = false;
    app::CallPhase phase_ = app::CallPhase::Idle;
    std::size_t notices_ = 0;
    std::map<std::uint64_t, app::Progress> told_;  // the log's entries, as last told
};

}  // namespace ultra::cable
