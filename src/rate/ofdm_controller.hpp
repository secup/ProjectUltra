#pragma once

// The receiver's OFDM rung command (docs/design/rate.md, The OFDM controller): after each anchored
// burst, the rung among hold, one above and every one below that moves the most new file bytes
// over the next H turns once the change has paid its cost. Up one rung, only from a burst whose
// descriptor settled the rung it was read at and that carried a member, and only when the
// surplus's lower bound (the window's mean less the bound table's entry times the incumbent's
// rate) is positive; down as far as a positive mean surplus says. Pure: no allocation after
// construction, no clock, no I/O.

#include <array>
#include <cstddef>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_reducer.hpp"

namespace ultra::rate {

// One DATA member of a burst, failures included: its information per coded bit at every rung
// (OfdmReducer::reduce) and whether its block was accepted (decoded and not refused by wire, the
// engine's settled count; a wire-refused member's reading still counts).
struct OfdmSlot {
    phy::MemberInformation information;
    bool accepted = false;
};

// A burst as the controller weighs it.
struct OfdmBurstView {
    std::optional<RungCode> descriptor;  // the decoded descriptor's rung; nullopt: lost
    RungCode read_rung;                  // the rung its members were read at
    std::span<const OfdmSlot> slots;     // the members rx reported
    // The members the decoded descriptor announced; each one rx never reported counts as no
    // delivery at every rung (p = 0). Unused without a descriptor.
    std::size_t announced = 0;
};

// The switching cost C_sr in seconds of the incumbent's rate (rate.md, What a change must earn),
// by direction; measured, never assumed.
struct SwitchCost {
    double up_s;
    double down_s;
    double retry_up_s;  // up to a rung whose last climb failed (no accepted member)
};

// The surplus's uncertainty: the one-sided 95 % bound below the window's mean surplus, in seconds
// of the incumbent's rate, by how many bursts the window holds (index 0: one burst). Tabulated
// offline from whole-call resampling (rate.md); +inf forbids a climb on that evidence.
inline constexpr std::size_t kOfdmWindowBursts = 4;
using SurplusBound = std::array<double, kOfdmWindowBursts>;

struct OfdmControllerConfig {
    RungCode first;  // the connect pick: the settled rung before any descriptor
    // R_r: the rung's full rate, file bytes per second of channel time when every member decodes
    // (the engine's fullRateBps over 8, with the call's deaf-afters), per OFDM rung in
    // phy::kOfdmDataRungs order. Per second, not per turn: a rung whose window the cap cuts has
    // a shorter turn.
    std::array<double, phy::kOfdmDataRungs.size()> full_rate;
    double horizon_s;  // H
    SwitchCost cost;
    SurplusBound bound;
};

class OfdmController {
   public:
    OfdmController(const OfdmReducer& reducer, const OfdmControllerConfig& config);

    // A settled burst (its ACK is being built). Returns the rung to command in that ACK, or
    // kNoRung to hold: never the settled rung, which link reads as unheard (OwnRung).
    RungCode burst(const OfdmBurstView& burst);

    RungCode settled() const { return settled_; }

    // U_r over the window, file bytes per second (NaN: no evidence).
    double expected(RungCode rung) const;

   private:
    const OfdmReducer* reducer_;
    OfdmControllerConfig config_;
    RungCode settled_;
    RungCode target_ = kNoRung;  // commanded and not yet named by a descriptor
    RungCode failed_ = kNoRung;  // the rung whose last climb failed, until it carries
    // Per burst in the window: mean decode probability at every rung.
    std::array<std::array<double, phy::kOfdmDataRungs.size()>, kOfdmWindowBursts> window_{};
    std::size_t bursts_ = 0;  // bursts in the window, at most kOfdmWindowBursts
    std::size_t next_ = 0;    // the ring's next slot
};

}  // namespace ultra::rate
