#include "check.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"

namespace ultra::fec {

ULTRA_TEST(hardBitFollowsTheSign) {
    // Positive evidence is bit 0, negative is bit 1, an erasure reads 0.
    CHECK(hardBit(3.5f) == 0);
    CHECK(hardBit(-0.01f) == 1);
    CHECK(hardBit(0.0f) == 0);
}

ULTRA_TEST(hardBitIgnoresScale) {
    // A uniform scale moves no decision (llr.hpp): the decoders rely on it.
    for (const float llr : {-7.0f, -0.5f, 0.25f, 12.0f}) {
        CHECK(hardBit(llr) == hardBit(llr * 0.01f));
        CHECK(hardBit(llr) == hardBit(llr * 100.0f));
    }
}

}  // namespace ultra::fec
