#include <array>
#include <cmath>

#include "check.hpp"
#include "rate/short_answer.hpp"

namespace ultra::rate {

// The 224-bit code qualifies at the threshold itself, in either table order.
ULTRA_TEST(theNextFramesCodeIsTheShortestTheReadingAssures) {
    const std::array<CodeOption, 2> codes{CodeOption{.info_bits = 160, .air_bits = 224},
                                          CodeOption{.info_bits = 160, .air_bits = 336}};
    const std::array<CodeOption, 2> reversed{codes[1], codes[0]};
    const double fast = 160.0 / 224.0 + kShortCodeGap;
    CHECK(shortControlCode(fast, codes) == 0);
    CHECK(shortControlCode(fast, reversed) == 1);
    CHECK(shortControlCode(std::nextafter(fast, 0.0), codes) == 1);
    CHECK(shortControlCode(0.0, reversed) == 0);  // none assured: the most robust
}

}  // namespace ultra::rate
