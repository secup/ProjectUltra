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
    CHECK(shortControlCode(Band::Wide, fast, codes) == 0);
    CHECK(shortControlCode(Band::Wide, fast, reversed) == 1);
    CHECK(shortControlCode(Band::Wide, std::nextafter(fast, 0.0), codes) == 1);
    CHECK(shortControlCode(Band::Wide, 0.0, reversed) == 0);  // none assured: the most robust
}

// A band that fades as one gives no reading that speaks for the next frame.
ULTRA_TEST(at500HzTheNextFrameTakesTheMostRobustCode) {
    const std::array<CodeOption, 2> codes{CodeOption{.info_bits = 160, .air_bits = 224},
                                          CodeOption{.info_bits = 160, .air_bits = 336}};
    for (const double information : {0.0, 0.8, 1.0})
        CHECK(shortControlCode(Band::Narrow, information, codes) == 1);
}

}  // namespace ultra::rate
