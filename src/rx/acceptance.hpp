#pragma once

#include <cstdint>
#include <functional>
#include <span>

namespace ultra::rx {

// What a decoded information block must pass to be the frame (wire's check of its CRC and key). A
// value: each frame keeps the one it was judged by, whatever is set later.
using Acceptance = std::function<bool(std::span<const std::uint8_t> info)>;

}  // namespace ultra::rx
