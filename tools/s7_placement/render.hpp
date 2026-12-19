#pragma once

// The chirpless recording before padding and the channel (docs/design/tools.md, s7_placement).

#include <span>
#include <vector>

#include "base/rung.hpp"
#include "s7_placement/placement.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::placement {

// The descriptor and DATA for rec.seed, retaining their information blocks for scoring.
std::vector<tx::OfdmFrameOnAir> renderFrames(RungCode rung, Recording& rec);
tx::OfdmMembers joinFrames(std::span<const tx::OfdmFrameOnAir> frames);

}  // namespace ultra::placement
