#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/rung.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "transfer_sweep/calls.hpp"

namespace ultra::replay {

struct Schedule {
    sweep::Plan plan;
    std::size_t turn_samples;
    std::size_t bursts;
    RungCode only = kNoRung;
    std::optional<rx::OfdmReadBudget> read_budget;
};

std::size_t payloadBytes(RungCode rung);
void replay(const Schedule& schedule);

}  // namespace ultra::replay
