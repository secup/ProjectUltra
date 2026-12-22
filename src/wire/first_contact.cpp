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

bool firstContactAccepts(std::span<const std::uint8_t> block, const void* station) {
    if (block.size() != kLongBlockBytes) return false;
    assert(station != nullptr);
    const CalledStation called = *static_cast<const CalledStation*>(station);
    const StationHash self = called.me;
    assert(self != kNoStation && self != kEveryStation);
    std::array<std::uint8_t, kLongContentBytes> content{};
    openInfoBlock(block, content);
    const StationHash from{(std::uint32_t{content[3]} << 16) | (std::uint32_t{content[4]} << 8) |
                           std::uint32_t{content[5]}};
    const StationHash to{(std::uint32_t{content[6]} << 16) | (std::uint32_t{content[7]} << 8) |
                         std::uint32_t{content[8]}};
    // The cheap tests first: this runs on every decoding iteration of every candidate.
    if (content[0] != 0 || to != self) return false;
    if (keyOfBlock(block) != callPairKey(from, self, called.key)) return false;
    const std::optional<ControlFrame> frame = parseControl(content);
    return frame && std::holds_alternative<Connect>(frame->body);
}

std::optional<ControlFrame> openCallBurst(std::span<const std::uint8_t> block,
                                          const CalledStation& called) {
    if (block.size() != kShortBlockBytes) return std::nullopt;
    std::optional<ControlFrame> frame = openControl(block);
    if (!frame || frame->to != called.me || !std::holds_alternative<CallBurst>(frame->body) ||
        keyOfBlock(block) != callPairKey(frame->from, called.me, called.key))
        return std::nullopt;
    return frame;
}

}  // namespace ultra::wire
