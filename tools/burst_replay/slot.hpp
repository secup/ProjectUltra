#pragma once

#include <cstddef>
#include <iosfwd>
#include <optional>

#include "base/rung.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_anchors.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/rx_event.hpp"

namespace ultra::replay {

// The output fields owned by the receiver. No scheduled rung enters them.
struct Slot {
    phy::MemberInformation info{};
    std::optional<RungCode> read_rung;
    bool accepted = false;
    bool reread = false;
    bool rescued = false;

    void write(std::ostream& out, bool descriptor, std::size_t index,
               const rate::OfdmReducer& reducer, const rate::OfdmAnchors& anchors) const;
};

Slot observe(const rx::RxEvent& event, bool accepted);

}  // namespace ultra::replay
