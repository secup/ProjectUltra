#pragma once

// The receiver's OFDM rung command (docs/design/rate.md, The OFDM controller): after each anchored
// burst, the rung among hold, one above and every one below that moves the most new file bytes
// over the next H seconds once the change has paid its cost. Below includes the robust rungs 1-3,
// read from the members' carrier SNR (rate.md, The crossing and the connect pick). Up one rung,
// only from a burst whose descriptor settled the rung it was read at and that carried a member, and
// only when the surplus's lower bound (the window's mean less the bound table's entry times the
// larger of the two rates) is positive; down as far as a positive mean surplus says. Pure: no
// allocation after construction, no clock, no I/O.

#include <array>
#include <cstddef>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/decode_odds.hpp"
#include "rate/ladder_rate.hpp"
#include "rate/ofdm_anchors.hpp"
#include "rate/ofdm_reducer.hpp"

namespace ultra::rate {

// One DATA member of a burst, failures included: its information per coded bit at every rung
// (OfdmReducer::reduce), its carrier SNR (rx's LTS reading; none, below the meter's resolution: no
// vote at a robust rung, never read as 0 dB or as a failure) and whether its block was accepted
// (decoded and not refused by wire, the engine's settled count; a wire-refused member's reading
// still counts).
struct OfdmSlot {
    phy::MemberInformation information;
    std::optional<double> carrier_snr_db{};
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
// of the larger of the two rates compared, by how many bursts the window holds (index 0: one
// burst). Tabulated offline from whole-call resampling (rate.md); +inf forbids a climb on that
// evidence.
inline constexpr std::size_t kOfdmWindowBursts = 4;
using SurplusBound = std::array<double, kOfdmWindowBursts>;

inline constexpr std::size_t kOfdmRungs = kOfdmRungCodes.size();
using PerOfdmRung = std::array<double, kOfdmRungs>;  // in kOfdmRungCodes order

// One member's decode probability at every rung: its equivalent SNR per target
// (OfdmReducer::equivalent; a limit reads the bounded value) through that rung's anchors with no
// margin. nullopt when any target's reading is invalid: missing evidence, no vote. The one
// definition the controller and the calibration replay share.
std::optional<PerOfdmRung> memberOdds(const OfdmReducer& reducer, const OfdmAnchors& anchors,
                                      const phy::MemberInformation& member);

// The same member's decode log odds at every rung (decodeLogit), nullopt exactly when memberOdds
// is: what a scorer takes a log loss from, since a probability rounds to exactly 1 where the
// logit is still finite.
std::optional<PerOfdmRung> memberLogits(const OfdmReducer& reducer, const OfdmAnchors& anchors,
                                        const phy::MemberInformation& member);

// The controller's measured policy: H, C_sr and the climb bound (rate.md, Measured before the
// switch turns on). No defaults exist in src: a station without one holds its first rung, and the
// one the app runs is set from the campaigns with its provenance in rate.md.
struct OfdmRatePolicy {
    double horizon_s;  // H
    SwitchCost cost;
    SurplusBound bound;
};

struct OfdmControllerConfig {
    phy::OfdmGeometry geometry;  // picks the anchors
    RungCode first;              // the connect pick: the settled rung before any descriptor
    // R_r: every rung's full rate (LadderRate), the robust rungs' for a drop across.
    LadderRate full_rate;
    OfdmRatePolicy policy;
};

class OfdmController {
   public:
    // nullopt for a geometry without anchors, a first rung that is not OFDM, or a rate, horizon,
    // cost or bound that is negative or NaN.
    static std::optional<OfdmController> make(const OfdmReducer& reducer,
                                              const OfdmControllerConfig& config);

    // A settled burst (its ACK is being built). Returns rate's wish for the next burst: a rung to
    // command, or kNoRung to hold. link::RungCommander::want ignores kNoRung, so a hold never puts
    // a command on the air, even where link's view of the sender's rung (a mark adopted without a
    // decode) differs from the controller's; it keeps the one outstanding command and never puts
    // the sender's own rung on the air.
    RungCode burst(const OfdmBurstView& burst);

    RungCode settled() const { return settled_; }

    // Active again after the robust side (rate.md, The crossing and the connect pick): `rung`, an
    // OFDM rung, settled, the window empty; a failed climb's rung kept.
    void enter(RungCode rung);

    // U_r over the window, file bytes per second, at any rung of the ladder (NaN: no evidence or
    // a code the catalog does not hold).
    double expected(RungCode rung) const;

   private:
    struct Weighed {
        LadderRate p{};              // the burst's mean decode probability at every rung
        bool counted = false;        // a member was read or announced: the burst enters the window
        bool valid_reading = false;  // at least one member gave a valid reading
        bool accepted = false;       // at least one member was accepted
    };

    OfdmController(const OfdmReducer& reducer, const OfdmControllerConfig& config,
                   const OfdmAnchors& anchors);

    Weighed weigh(const OfdmBurstView& burst) const;
    void settle(RungCode rung, bool accepted);
    void remember(const Weighed& weighed);
    RungCode choose(bool may_climb);
    double meanRate(std::size_t index) const;  // index: ladderIndex
    double meanSurplus(std::size_t s, std::size_t r, double cost_s) const;

    const OfdmReducer* reducer_;
    OfdmControllerConfig config_;
    OfdmAnchors anchors_;
    RungCode settled_;
    RungCode failed_ = kNoRung;  // the rung whose last climb failed, until it carries
    std::array<LadderRate, kOfdmWindowBursts> window_{};  // each burst's p, a ring
    std::size_t bursts_ = 0;                              // in the window
    std::size_t next_ = 0;                                // the ring's next slot
};

}  // namespace ultra::rate
