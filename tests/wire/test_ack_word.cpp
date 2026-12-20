// The tone ACK's block. Vectors pinned from an independent Python implementation of the packing,
// the whitening and the CRC-24.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "wire/ack_word.hpp"
#include "wire/field_widths.hpp"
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
                        .frame_mask = 0xA5C2,
                        .rung = {9},
                        .drive = DriveAdvice::Up,
                        .move_epoch = 2,
                        .next_short = true};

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
    // Bit 27, anchor optional: the first content byte's bit 3, before whitening.
    AckWord anchor_optional = kWord;
    anchor_optional.anchor_optional = true;
    const std::array<std::uint8_t, kAckBlockBytes> optional{0xcf, 0x2b, 0xce, 0x69,
                                                            0x18, 0xfd, 0xd0};
    CHECK(sealAck(anchor_optional, 0x12345678U) == optional);
    CHECK(ackKey(0x12345678U, 0x1234) == 0x77069701U);
}

ULTRA_TEST(everyFieldRoundTripsAtItsExtremes) {
    const std::array<AckWord, 3> words{kWord,
                                       AckWord{.type = AckType::Ack,
                                               .group = 63,
                                               .frame_mask = 0xFFFE,
                                               .rung = {13},
                                               .drive = DriveAdvice::SteadyHold,
                                               .move_epoch = 3,
                                               .anchor_optional = true,
                                               .next_short = true},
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
ULTRA_TEST(everySingleBitErrorInAnAckIsRefused) {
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

// A sender only commands catalog rungs: a CRC-valid word naming another code the field can carry
// is refused.
ULTRA_TEST(aRungTheCatalogDoesNotHoldIsRefused) {
    AckWord word = kWord;
    word.rung = {static_cast<std::uint8_t>((1U << kAckRungBits) - 1U)};
    CHECK(rungOfCode(word.rung) == nullptr);
    const auto block = sealAck(word, 0);
    CHECK(accepts(block, 0));
    CHECK(!openAck(block).has_value());
}

// Bit 27 is the anchor flag, never a rung bit: a word with it set opens on its own rung.
ULTRA_TEST(theAnchorFlagLeavesTheRungAlone) {
    for (const Rung& rung : kRungs) {
        for (const bool optional : {false, true}) {
            AckWord word = kWord;
            word.rung = rung.code;
            word.anchor_optional = optional;
            const auto opened = openAck(sealAck(word, 0));
            CHECK(opened && opened->rung == rung.code && opened->anchor_optional == optional);
        }
    }
}

// The next anchor's Short request is the frame mask's bit 0, which no held frame sets (seq next
// is the first not held): it leaves every mask bit and field alone, and an old word that set it
// was refused by every receiver.
ULTRA_TEST(theShortRequestIsTheMasksBitZeroAlone) {
    for (const std::uint16_t mask :
         {std::uint16_t{0}, std::uint16_t{0x0002}, std::uint16_t{0xFFFE}}) {
        for (const bool named : {false, true}) {
            AckWord word = kWord;
            word.frame_mask = mask;
            word.next_short = named;
            const auto opened = openAck(sealAck(word, 0));
            CHECK(opened && opened->frame_mask == mask && opened->next_short == named);
            CHECK(opened && opened->rung == kWord.rung && opened->group == kWord.group);
            AckWord plain = word;
            plain.next_short = false;
            // Content bit 6, stored big-endian: the fourth byte's 0x40, past the same whitening.
            const auto a = sealAck(word, 0);
            const auto b = sealAck(plain, 0);
            CHECK(a[0] == b[0] && a[1] == b[1] && a[2] == b[2]);
            CHECK((a[3] ^ b[3]) == (named ? 0x40 : 0));
        }
    }
}

// A clear bit 27 keeps the anchor. This fixture uses a fixed CRC seed.
ULTRA_TEST(aClearFlagKeepsTheAnchor) {
    const std::array<std::uint8_t, kAckBlockBytes> block{0xc7, 0x2b, 0xce, 0x69, 0x2e, 0xfb, 0xbb};
    CHECK(accepts(block, 0x12345678U));
    const std::optional<AckWord> opened = openAck(block);
    CHECK(opened.has_value() && *opened == kWord && !opened->anchor_optional);
}

}  // namespace ultra::wire
