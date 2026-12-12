#include <array>
#include <cassert>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

bool firstContactAccepts(std::span<const std::uint8_t> block, const void* me) {
    if (block.size() != kLongContentBytes + kCrcBytes) return false;
    assert(me != nullptr);
    const StationHash self = *static_cast<const StationHash*>(me);
    assert(self != kNoStation && self != kEveryStation);
    std::array<std::uint8_t, kLongContentBytes> content{};
    openInfoBlock(block, content);
    const StationHash from{(std::uint32_t{content[3]} << 16) | (std::uint32_t{content[4]} << 8) |
                           std::uint32_t{content[5]}};
    const StationHash to{(std::uint32_t{content[6]} << 16) | (std::uint32_t{content[7]} << 8) |
                         std::uint32_t{content[8]}};
    // The cheap tests first: this runs on every decoding iteration of every candidate.
    if (content[0] != 0 || to != self) return false;
    if (keyOfBlock(block) != pairKey(from, self)) return false;
    const std::optional<ControlFrame> frame = parseControl(content);
    return frame && std::holds_alternative<Connect>(frame->body);
}

}  // namespace ultra::wire
