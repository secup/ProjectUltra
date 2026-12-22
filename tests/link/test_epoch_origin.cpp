// A repeat of the adopted epoch moves nothing (link.md, The receiver adopts a re-cut). It agrees
// with the latched origin when the bits it carries do: a descriptor's 13, a robust frame's 16.

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "check.hpp"
#include "link/arq.hpp"
#include "wire/field_widths.hpp"

using namespace ultra;

ULTRA_TEST(aRepeatedEpochIsComparedWithItsOriginAtTheWidthItCarries) {
    constexpr std::uint16_t kOrigin = 1U << wire::kWindowBaseBits;  // its low 13 bits are zero
    link::ArqReceiver receiver;
    std::uint8_t epoch = 0;
    for (std::uint16_t base = 0; base < kOrigin;) {
        base = static_cast<std::uint16_t>(std::min<std::size_t>(base + link::kMaxSpan, kOrigin));
        epoch = static_cast<std::uint8_t>((epoch + 1) % 4);
        const bool moved = receiver.adopt(epoch, base, 16) && receiver.next() == base;
        CHECK(moved);
        if (!moved) return;
    }
    CHECK(!receiver.adopt(epoch, 0, wire::kWindowBaseBits) && receiver.atOrigin());
    CHECK(!receiver.adopt(epoch, kOrigin, 16) && receiver.atOrigin());
    CHECK(!receiver.adopt(epoch, 0, 16) && !receiver.atOrigin());
    CHECK(receiver.next() == kOrigin);
}
