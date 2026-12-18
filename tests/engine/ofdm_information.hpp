#pragma once

// A member read on a flat channel, for the engine's OFDM rung-command tests.

#include <cstddef>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "phy/information_curve.hpp"
#include "phy/ofdm_evidence.hpp"

namespace ultra::engine {

// A member on a flat channel at x dB per-carrier Es/N0: every rung's information per coded bit.
inline phy::MemberInformation flat(double x_db) {
    phy::MemberInformation member;
    for (std::size_t i = 0; i < kOfdmRungCodes.size(); ++i) {
        const Rung* rung = rungOfCode(kOfdmRungCodes[i]);
        member.per_bit[i] = phy::InformationCurve(rung->modulation).at(powerRatioFromDb(x_db));
    }
    return member;
}

}  // namespace ultra::engine
