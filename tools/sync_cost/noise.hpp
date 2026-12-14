#pragma once

#include <cstdint>

#include "sync/chirp.hpp"

namespace ultra::synccost {

inline constexpr double kNominalSweepsPerHour = 1.0;

void reportNoise(const sync::ChirpGeometry& geometry, std::uint64_t seed, std::uint64_t seconds);
void checkExposure();

}  // namespace ultra::synccost
