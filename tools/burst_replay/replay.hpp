#pragma once

#include <cstddef>
#include <cstdint>

#include "base/rung.hpp"
#include "transfer_sweep/calls.hpp"

namespace ultra::replay {

struct Schedule {
    sweep::Plan plan;
    std::size_t turn_samples;
    std::size_t bursts;
    RungCode only = kNoRung;
};

std::size_t payloadBytes(RungCode rung);
void replay(const Schedule& schedule);

}  // namespace ultra::replay
