#pragma once

// The OFDM controller tests' channel, configuration and bursts.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/constellation.hpp"
#include "phy/information_curve.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/frame_sends.hpp"
#include "rate/ofdm_anchors.hpp"
#include "rate/ofdm_controller.hpp"
#include "rate/ofdm_reducer.hpp"

namespace ultra::rate {

// The controller works in log odds. Its AWGN anchors specify ordinary probabilities.
inline double decodeProbability(const OfdmAnchor& anchor, double x_db) {
    return 1.0 / (1.0 + std::exp(-decodeLogit(anchor, x_db)));
}

inline constexpr double kInf = std::numeric_limits<double>::infinity();

// Flat power tables: equivalent() inverts each target's own curve, which the powers do not touch.
inline std::optional<OfdmReducer> makeReducer(const phy::OfdmGeometry& g) {
    static const std::vector<double> ones(g.carriers, 1.0);
    static const std::vector<double> small(g.carriers, 1e-3);
    std::array<phy::OfdmPowers, kOfdmRungs> powers{};
    powers.fill({ones, small, ones, small});
    return OfdmReducer::make(g, powers);
}

inline const OfdmReducer& wideReducer() {
    static const OfdmReducer reducer = [] {
        const std::optional<OfdmReducer> made = makeReducer(phy::kWideOfdm);
        if (!made) std::abort();  // the tables are the test's own
        return *made;
    }();
    return reducer;
}

inline OfdmController controllerFor(const OfdmControllerConfig& c) {
    const std::optional<OfdmController> made = OfdmController::make(wideReducer(), c);
    CHECK(made.has_value());
    if (!made) std::abort();
    return *made;
}

// A member on a flat channel at x dB per-carrier Es/N0: every rung's information per coded bit.
inline phy::MemberInformation flat(double x_db) {
    phy::MemberInformation member;
    for (std::size_t i = 0; i < kOfdmRungs; ++i) {
        const Rung* rung = rungOfCode(kOfdmRungCodes[i]);
        member.per_bit[i] = phy::InformationCurve(rung->modulation).at(std::pow(10.0, x_db / 10.0));
    }
    return member;
}

inline std::size_t indexOf(RungCode code) {
    for (std::size_t i = 0; i < kOfdmRungs; ++i)
        if (kOfdmRungCodes[i] == code) return i;
    return kOfdmRungs;
}

inline OfdmControllerConfig config(RungCode first, SurplusBound bound = {0.0, 0.0, 0.0, 0.0}) {
    OfdmControllerConfig c{.geometry = phy::kWideOfdm,
                           .first = first,
                           .full_rate = {},
                           .frame_bytes = {},
                           .window = {},
                           .member_s = {},
                           .policy = {.horizon_s = 60.0,
                                      .cost = {.up_s = 5.0, .down_s = 2.0, .retry_up_s = 5.0},
                                      .bound = bound}};
    // The robust rungs slower than any OFDM one: a drop across needs their odds, which a slot
    // without a carrier SNR never gives.
    for (const Rung& rung : kRungs)
        c.full_rate[ladderIndex(rung.code)] =
            rung.waveform == Waveform::Ofdm
                ? 100.0 * static_cast<double>(phy::constellationOf(rung.modulation).bits) *
                      rung.rate.value()
                : 10.0 * static_cast<double>(rung.code.value);
    for (std::size_t i = 0; i < kLadderRungs; ++i)
        c.frame_bytes[i] = 2.0 * c.full_rate[i];  // every rung's member lasts the same two seconds
    c.window.fill(13);
    c.member_s.fill(1.5);  // of them, the rest is the turn's
    return c;
}

// A burst of `members` slots at x dB, all accepted or none, settled at `rung`.
struct Burst {
    std::vector<OfdmSlot> slots;
    OfdmBurstView view;
    Burst(RungCode rung, double x_db, bool accepted, std::size_t members = 13)
        : slots(members, OfdmSlot{.information = flat(x_db), .accepted = accepted}),
          view{.descriptor = rung, .read_rung = rung, .slots = slots, .announced = members} {}
};

inline constexpr RungCode kSix{6};
// The flat channel whose best rung is 7: 7 decodes every copy, 8 only joined ones.
inline constexpr double kSevenDb = 5.5;

// U at `rung` from the chance one copy decodes and the chance two joined do.
inline double rateOf(RungCode rung, double once, double joined) {
    return config(kSix).full_rate[ladderIndex(rung)] / frameSends(1.0 - once, 1.0 - joined).mean;
}

inline constexpr double kTwoCopiesDb = 3.010299956639812;  // 10 lg 2: two copies joined

}  // namespace ultra::rate
