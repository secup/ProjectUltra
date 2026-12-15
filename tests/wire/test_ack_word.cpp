// The tone ACK's block. Vectors pinned from an independent Python implementation of the packing,
// the whitening and the CRC-24.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/ack_shape.hpp"
#include "check.hpp"
#include "wire/ack_word.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

std::uint32_t keyOf(const char* from, const char* to) {
    return pairKey(hashCallsign(makeCallsign(from).value_or(Callsign{})),
                   hashCallsign(makeCallsign(to).value_or(Callsign{})));
}

// A Close: the receiver's teardown counts only under its call's key, as any ACK (Mac on the
// Close design; the refusal tests below).
constexpr AckWord kWord{.type = AckType::Close,
                        .group = 37,
                        .frame_mask = 0xA5C3,
                        .rung = {9},
                        .drive = DriveAdvice::Up,
                        .move_epoch = 2};

bool accepts(std::span<const std::uint8_t> block, std::uint32_t key) {
    return ackAccepts(block, &key);
}

}  // namespace

ULTRA_TEST(crc24HasItsCheckValue) {
    const std::vector<std::uint8_t> digits = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc24(digits) == 0x21CF02U);
}

ULTRA_TEST(aSealedAckMatchesThePinnedVector) {
    // The zero word shows the whitening stream itself.
    const std::array<std::uint8_t, kAckBlockBytes> zero{0x53, 0xc2, 0xbe, 0x8c, 0x5b, 0x89, 0x06};
    CHECK(sealAck(AckWord{}, 0) == zero);
    const std::array<std::uint8_t, kAckBlockBytes> word{0xc7, 0x2b, 0xce, 0x69, 0x2e, 0xfb, 0xbb};
    CHECK(sealAck(kWord, 0x12345678U) == word);
    CHECK(ackKey(0x12345678U, 0x1234) == 0x77069701U);
}

ULTRA_TEST(everyFieldRoundTripsAtItsExtremes) {
    const std::array<AckWord, 3> words{kWord,
                                       AckWord{.type = AckType::Ack,
                                               .group = 63,
                                               .frame_mask = 0xFFFF,
                                               .rung = {13},
                                               .drive = DriveAdvice::SteadyHold,
                                               .move_epoch = 3},
                                       AckWord{.type = AckType::Ack,
                                               .group = 0,
                                               .frame_mask = 0,
                                               .rung = kNoRung,
                                               .drive = DriveAdvice::Hold,
                                               .move_epoch = 0}};
    const std::uint32_t key = keyOf("VE2ABC", "W1AW");
    for (const AckWord& w : words) {
        const auto block = sealAck(w, key);
        CHECK(accepts(block, key));
        CHECK(openAck(block) == w);
    }
}

// The key is ackKey(pairKey(the ACK's sender, the burst's sender), the call's seq): the other
// direction, another pair and another station's ACK all fail like noise.
ULTRA_TEST(onlyItsOwnPairAndDirectionAcceptsAnAck) {
    const std::uint32_t key = ackKey(keyOf("W1AW", "VE2ABC"), 7);
    const auto block = sealAck(kWord, key);
    CHECK(accepts(block, key));
    CHECK(!accepts(block, ackKey(keyOf("VE2ABC", "W1AW"), 7)));
    CHECK(!accepts(block, ackKey(keyOf("W1AW", "K1ABC"), 7)));
    CHECK(!accepts(block, ackKey(keyOf("K1ABC", "VE2ABC"), 7)));
}

// Two calls between the same stations in the same direction share a pair key, and a word can
// repeat its group and epoch across them: only the call's seq tells their ACKs apart.
ULTRA_TEST(anEarlierCallsAckIsRefusedInALaterCall) {
    const std::uint32_t pair = keyOf("W1AW", "VE2ABC");
    const auto earlier = sealAck(kWord, ackKey(pair, 0x1234));
    CHECK(accepts(earlier, ackKey(pair, 0x1234)));
    for (const std::uint16_t later :
         {std::uint16_t{0x1235}, std::uint16_t{0x9234}, std::uint16_t{0}, std::uint16_t{0xFFFF}})
        CHECK(!accepts(earlier, ackKey(pair, later)));
    CHECK(ackKey(pair, 0x1234) != pair);  // never a frame's key
}

// A CRC-24 detects every single-bit error, in the content and in the CRC itself.
ULTRA_TEST(everySingleBitErrorIsRefused) {
    const std::uint32_t key = keyOf("W1AW", "VE2ABC");
    const auto block = sealAck(kWord, key);
    for (std::size_t bit = 0; bit < kAckBlockBytes * 8; ++bit) {
        auto damaged = block;
        damaged[bit / 8] = static_cast<std::uint8_t>(damaged[bit / 8] ^ (0x80U >> (bit % 8)));
        CHECK(!accepts(damaged, key));
    }
}

ULTRA_TEST(aBlockOfAnotherSizeIsRefused) {
    const std::uint32_t key = 0;
    const auto block = sealAck(AckWord{}, key);
    CHECK(accepts(block, key));
    CHECK(!accepts(std::span(block).first(kAckBlockBytes - 1), key));
    const std::vector<std::uint8_t> longer(kAckBlockBytes + 1, 0);
    CHECK(!accepts(longer, key));
}

// A sender only commands catalog rungs: a CRC-valid word naming another code is refused.
ULTRA_TEST(aRungTheCatalogDoesNotHoldIsRefused) {
    AckWord word = kWord;
    word.rung = {kMaxRungCode};
    const auto block = sealAck(word, 0);
    CHECK(accepts(block, 0));
    CHECK(!openAck(block).has_value());
}

ULTRA_TEST(aShortAckIsSealedUnderItsOwnOffset) {
    // The full shape seals as before; the short one under the key with 0x4C4371 in its low 24 bits.
    CHECK(ackShapeKey(0x12345678U, AckShape::Full) == 0x12345678U);
    CHECK(ackShapeKey(0x12345678U, AckShape::Short) == (0x12345678U ^ 0x4C4371U));
    const std::array<std::uint8_t, kAckBlockBytes> word{0xc7, 0x2b, 0xce, 0x69, 0x62, 0xb8, 0xca};
    CHECK(sealAck(kWord, ackShapeKey(0x12345678U, AckShape::Short)) == word);
}

ULTRA_TEST(theSameBlockNeverPassesUnderBothShapes) {
    const std::uint32_t key = keyOf("VE2ABC", "W1AW");
    const std::uint32_t full = ackShapeKey(key, AckShape::Full);
    const std::uint32_t brief = ackShapeKey(key, AckShape::Short);
    const auto sealed_full = sealAck(kWord, full);
    const auto sealed_short = sealAck(kWord, brief);
    CHECK(accepts(sealed_full, full) && !accepts(sealed_full, brief));
    CHECK(accepts(sealed_short, brief) && !accepts(sealed_short, full));
}

namespace {

// The CRC-24 syndrome of a one-bit error in each of the block's 56 bits: content bits through the
// CRC's linear part, check bits as themselves.
std::array<std::uint32_t, 8 * kAckBlockBytes> bitSyndromes() {
    std::array<std::uint32_t, 8 * kAckBlockBytes> columns{};
    const std::array<std::uint8_t, kAckContentBytes> zero{};
    for (std::size_t bit = 0; bit < 8 * kAckContentBytes; ++bit) {
        std::array<std::uint8_t, kAckContentBytes> error{};
        error[bit / 8] = static_cast<std::uint8_t>(0x80U >> (bit % 8));
        columns[bit] = crc24(error) ^ crc24(zero);
    }
    for (std::size_t bit = 0; bit < 8 * kAckCrcBytes; ++bit)
        columns[(8 * kAckContentBytes) + bit] = 1U << (23 - bit);
    return columns;
}

// The syndromes of every error of exactly `weight` bits, appended to `out`.
void syndromesOfWeight(const std::array<std::uint32_t, 8 * kAckBlockBytes>& columns, int weight,
                       std::size_t first, std::uint32_t partial, std::vector<std::uint32_t>& out) {
    if (weight == 0) {
        out.push_back(partial);
        return;
    }
    for (std::size_t bit = first; bit + static_cast<std::size_t>(weight) <= columns.size(); ++bit)
        syndromesOfWeight(columns, weight - 1, bit + 1, partial ^ columns[bit], out);
}

// Ordered pairs of 4-bit errors whose syndromes XOR to `offset`. When no lighter error has that
// syndrome every such pair is disjoint (an overlap would be a lighter one), and each 8-bit error
// splits into C(8, 4) = 70 of them, so the pairs are 70 times the 8-bit errors.
std::size_t orderedWeightFourPairs(const std::vector<std::uint32_t>& sorted_four,
                                   std::uint32_t offset) {
    std::size_t pairs = 0;
    for (const std::uint32_t half : sorted_four) {
        const auto [lo, hi] = std::ranges::equal_range(sorted_four, half ^ offset);
        pairs += static_cast<std::size_t>(hi - lo);
    }
    return pairs;
}

// Whether no error of 7 bits or fewer has syndrome `offset`: such an error is a light half of
// weight <= 3 and a heavy one of weight <= 4.
bool noLighterError(const std::vector<std::uint32_t>& light,
                    const std::vector<std::uint32_t>& sorted_heavy, std::uint32_t offset) {
    return std::ranges::none_of(light, [&](std::uint32_t s) {
        return std::ranges::binary_search(sorted_heavy, s ^ offset);
    });
}

}  // namespace

ULTRA_TEST(theShortOffsetNeedsAnEightBitError) {
    // The offset's derivation (ack_word.cpp): no error of 7 bits or fewer turns a block of one
    // shape into a pass under the other, shown by meeting in the middle (an error of weight w <= 7
    // is a light half of weight <= 3 and a heavy one of weight <= 4); then exactly 128 errors of 8
    // bits, as many as the other syndrome tied with it, which the weight-10 count breaks.
    const auto columns = bitSyndromes();
    std::vector<std::uint32_t> light;
    std::vector<std::uint32_t> heavy;
    for (int weight = 0; weight <= 3; ++weight)
        syndromesOfWeight(columns, weight, 0, 0, light);
    heavy = light;
    std::vector<std::uint32_t> four;
    syndromesOfWeight(columns, 4, 0, 0, four);
    heavy.insert(heavy.end(), four.begin(), four.end());
    std::ranges::sort(heavy);
    std::ranges::sort(four);
    // The chosen offset and the one tied with it: each needs 8 bits, and has 128 such errors.
    for (const std::uint32_t offset : {ackShapeKey(0, AckShape::Short), 0x580F67U}) {
        CHECK(noLighterError(light, heavy, offset));
        CHECK(orderedWeightFourPairs(four, offset) == std::size_t{128} * 70);
    }
}

}  // namespace ultra::wire
