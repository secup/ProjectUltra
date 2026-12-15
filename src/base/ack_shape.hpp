#pragma once

// The tone ACK's air shapes (docs/design/link.md, The ACK's length): a protocol value that wire
// seals each shape's ACKs by and phy's ACK table describes. Full is the ACK every rung may use.

#include <cstdint>

namespace ultra {

enum class AckShape : std::uint8_t { Full, Short };

}  // namespace ultra
