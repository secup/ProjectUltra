#pragma once

// The receiver's OFDM rung command (docs/design/rate.md, The OFDM controller): after each anchored
// burst, the rung among hold, one above and every one below that moves the most new file bytes
// over the next H turns once the change has paid its cost. Up one rung, only from a burst whose
// descriptor settled the rung it was read at and that carried a member, and only when the
// surplus's lower bound is positive; down as far as the surplus says. Pure: no allocation after
// construction, no clock, no I/O.

#include <array>
#include <cstddef>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_reducer.hpp"

namespace ultra::rate {

// One physical DATA slot of a burst, failures included: its information per coded bit at every
// rung (OfdmReducer::reduce) and whether its block passed acceptance.
struct OfdmSlot {
    phy::MemberInformation information;
    bool accepted = false;
};

// A burst as the controller weighs it.
struct OfdmBurstView {
    std::optional<RungCode> descriptor;  // the decoded descriptor's rung; nullopt: lost
    RungCode read_rung;                  // the rung its members were read at
    std::span<const OfdmSlot> slots;
};

// The switching cost C_sr in turns at the incumbent's rate (rate.md, What a change must earn), by
// direction; measured, never assumed.
struct SwitchCost {
    double up_turns;
    double down_turns;
};

// The surplus's uncertainty: the one-sided 95 % bound below the window's mean surplus, in
// incumbent turns, by how many bursts the window holds (index 0: one burst). Tabulated offline
// from whole-call resampling (rate.md); +inf forbids a climb on that evidence.
inline constexpr std::size_t kOfdmWindowBursts = 4;
using SurplusBound = std::array<double, kOfdmWindowBursts>;

struct OfdmControllerConfig {
    RungCode first;  // the connect pick: the settled rung before any descriptor
    // B_r: W times the frame's payload after header and CRC, bytes per turn, per OFDM rung in
    // phy::kOfdmDataRungs order (the engine's, from tx and link).
    std::array<double, phy::kOfdmDataRungs.size()> payload_bytes;
    double horizon_turns;  // H
    SwitchCost cost;
    SurplusBound bound;
};

class OfdmController {
   public:
    OfdmController(const OfdmReducer& reducer, const OfdmControllerConfig& config);

    // A settled burst (its ACK is being built). Returns the rung to command in that ACK.
    RungCode burst(const OfdmBurstView& burst);

    RungCode settled() const { return settled_; }

    // U_r over the window, bytes per turn (NaN: no evidence).
    double expected(RungCode rung) const;

   private:
    const OfdmReducer* reducer_;
    OfdmControllerConfig config_;
    RungCode settled_;
    // Per burst in the window: mean decode probability at every rung.
    std::array<std::array<double, phy::kOfdmDataRungs.size()>, kOfdmWindowBursts> window_{};
    std::size_t bursts_ = 0;  // bursts in the window, at most kOfdmWindowBursts
    std::size_t next_ = 0;    // the ring's next slot
};

}  // namespace ultra::rate
