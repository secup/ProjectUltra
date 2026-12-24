#pragma once

// OFDM members as a receiver hands them over, made to order.

#include <cmath>
#include <cstddef>

#include "base/units.hpp"
#include "engine/member_points.hpp"
#include "phy/constellation.hpp"
#include "sim/random.hpp"

namespace ultra::app {

inline constexpr SampleTime kMember = 60'000;  // a member's length

// A member of `modulation` that ended at `end`, its ideal points in turn under noise `noise_db`
// from their power.
inline engine::MemberPoints memberOf(Modulation modulation, double noise_db, SampleTime end) {
    const phy::Constellation ideal = phy::constellationOf(modulation);
    engine::MemberPoints member;
    member.modulation = modulation;
    member.decoded = true;
    member.end = end;
    member.samples = kMember;
    member.count = member.cells.size();
    sim::Random random(5);
    const double power = powerRatioFromDb(noise_db);
    for (std::size_t i = 0; i < member.count; ++i) {
        const dsp::Complex point = ideal.points[i % ideal.points.size()] +
                                   dsp::Complex(std::sqrt(power) * random.complexGaussian());
        member.cells[i] = {
            .i = point.real(), .q = point.imag(), .noise = static_cast<float>(power)};
    }
    return member;
}

}  // namespace ultra::app
