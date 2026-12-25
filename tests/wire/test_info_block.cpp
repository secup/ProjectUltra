// Vectors pinned from an independent Python implementation of the whitening and the CRC.

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "check.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

std::vector<std::uint8_t> counting(std::size_t n) {
    std::vector<std::uint8_t> bytes(n);
    for (std::size_t i = 0; i < n; ++i)
        bytes[i] = static_cast<std::uint8_t>(i);
    return bytes;
}

std::uint32_t keyOf(const char* from, const char* to) {
    return pairKey(hashCallsign(makeCallsign(from).value_or(Callsign{})),
                   hashCallsign(makeCallsign(to).value_or(Callsign{})));
}

std::vector<std::uint8_t> sealed(const std::vector<std::uint8_t>& content, std::uint32_t key) {
    std::vector<std::uint8_t> block(content.size() + kCrcBytes);
    sealInfoBlock(content, key, block);
    return block;
}

}  // namespace

ULTRA_TEST(crc32cHasItsCheckValue) {
    const std::vector<std::uint8_t> digits = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc32c(digits) == 0xE3069283U);
}

ULTRA_TEST(aStretchsChecksumComesFromThoseAroundIt) {
    std::vector<std::uint8_t> bytes(70'000);
    std::uint64_t state = 5;
    for (std::uint8_t& byte : bytes)
        byte = static_cast<std::uint8_t>(splitmix64Next(state));
    const std::span<const std::uint8_t> all(bytes);
    for (const std::size_t front : {0U, 1U, 63U, 4096U, 69'999U, 70'000U}) {
        const std::uint32_t before = crc32c(all.first(front));
        const std::span<const std::uint8_t> last = all.subspan(front);
        CHECK(crc32cAfter(before, last) == crc32c(all));
        CHECK(crc32cOfLast(crc32c(all), before, static_cast<std::uint32_t>(last.size())) ==
              crc32c(last));
    }
}

ULTRA_TEST(aSealedBlockMatchesThePinnedVector) {
    // Zero content shows the streams themselves (the head's fixed one, then the body's keyed by a
    // zero head); counting content, the whole block.
    const std::vector<std::uint8_t> zeros = sealed(std::vector<std::uint8_t>(16, 0), 0);
    const std::vector<std::uint8_t> stream = {0x53, 0xc2, 0xbe, 0x8c, 0x41, 0x40, 0x4c, 0xf4,
                                              0xdd, 0xc4, 0xa5, 0x3e, 0x1c, 0x09, 0xb7, 0x99};
    CHECK(std::vector<std::uint8_t>(zeros.begin(), zeros.begin() + 16) == stream);
    const std::vector<std::uint8_t> expected = {0x53, 0xc3, 0xbc, 0x8f, 0x45, 0x45, 0x4a,
                                                0xf3, 0xd5, 0x12, 0x11, 0x2c, 0x50, 0x6a,
                                                0x73, 0xf4, 0xb4, 0xc5, 0xaf, 0xdf};
    CHECK(sealed(counting(16), keyOf("VE2ABC", "W1AW")) == expected);
}

ULTRA_TEST(theHeadsLastByteKeysTheBodyInTheSecondSeedRound) {
    // Vectors that agree with an independent Python reference: a 10-byte content, the head's 9th
    // byte its own seed word.
    std::vector<std::uint8_t> content = counting(10);
    const std::vector<std::uint8_t> counted = {0x53, 0xc3, 0xbc, 0x8f, 0x45, 0x45, 0x4a,
                                               0xf3, 0xd5, 0x12, 0xe3, 0x14, 0xf7, 0xeb};
    CHECK(sealed(content, 0) == counted);
    content[8] = 9;
    const std::vector<std::uint8_t> toggled = {0x53, 0xc3, 0xbc, 0x8f, 0x45, 0x45, 0x4a,
                                               0xf3, 0xd4, 0xf0, 0xf2, 0xbd, 0xb7, 0x71};
    CHECK(sealed(content, 0) == toggled);
}

ULTRA_TEST(everyLengthAroundTheHeadOpensToItsContent) {
    // Shorter than the head (the fixed stream alone), the head exactly, one body byte, and the
    // body's word boundaries.
    const std::uint32_t key = keyOf("VE2ABC", "W1AW");
    for (const std::size_t n : {1U, 4U, 8U, 9U, 10U, 17U, 18U}) {
        const std::vector<std::uint8_t> block = sealed(counting(n), key);
        CHECK(infoBlockAccepts(block, &key));
        std::vector<std::uint8_t> content(n);
        openInfoBlock(block, content);
        CHECK(content == counting(n));
    }
}

ULTRA_TEST(framesDifferingInTheirHeadAloneAreHalfApart) {
    // Equal payloads under seqs a and a+1 (or 63/64, 16383/16384) shared 70-85 % of their air bits
    // under one fixed stream; so would two callers' Connects at one seq. Keyed by the head, their
    // bodies are about half apart, and a copy is still bit-identical.
    const std::uint32_t key = keyOf("VE2ABC", "W1AW");
    // Head byte 5 is a control frame's low byte of `from`.
    const auto frame = [&key](unsigned seq, std::uint8_t from_low) {
        std::vector<std::uint8_t> content(56, 0x5A);
        content[0] = 0;
        content[1] = static_cast<std::uint8_t>(seq >> 8);
        content[2] = static_cast<std::uint8_t>(seq);
        content[5] = from_low;
        return sealed(content, key);
    };
    struct Pair {
        unsigned seq_a, seq_b;
        std::uint8_t from_a, from_b;
    };
    for (const Pair& p : {Pair{0, 1, 0, 0}, Pair{63, 64, 0, 0}, Pair{255, 256, 0, 0},
                          Pair{16383, 16384, 0, 0}, Pair{0, 0, 0x10, 0x11}, Pair{7, 7, 3, 3}}) {
        const std::vector<std::uint8_t> x = frame(p.seq_a, p.from_a);
        const std::vector<std::uint8_t> y = frame(p.seq_b, p.from_b);
        std::size_t differ = 0;
        for (std::size_t i = kHeadBytes; i < 56; ++i)
            differ += static_cast<std::size_t>(std::popcount(static_cast<unsigned>(x[i] ^ y[i])));
        const std::size_t bits = (56 - kHeadBytes) * 8;  // 376: half is 188, sigma ~9.7
        if (p.seq_a == p.seq_b && p.from_a == p.from_b) {
            CHECK(x == y);
        } else {
            CHECK(differ > bits / 2 - 50 && differ < bits / 2 + 50);
        }
    }
}

ULTRA_TEST(aBlockOpensToItsContent) {
    const std::uint32_t key = keyOf("VE2ABC", "W1AW");
    for (const std::size_t n : {16U, 36U, 56U}) {
        const std::vector<std::uint8_t> block = sealed(counting(n), key);
        CHECK(infoBlockAccepts(block, &key));
        std::vector<std::uint8_t> content(contentBytes(block.size()));
        openInfoBlock(block, content);
        CHECK(content == counting(n));
        CHECK(keyOfBlock(block) == key);
    }
}

ULTRA_TEST(aBlockIsRefusedUnderAnyOtherKey) {
    const std::uint32_t forward = keyOf("VE2ABC", "W1AW");
    const std::uint32_t backward = keyOf("W1AW", "VE2ABC");
    const std::uint32_t other = keyOf("VE2ABC", "K1ABC/P");
    const std::vector<std::uint8_t> block = sealed(counting(16), forward);
    CHECK(!infoBlockAccepts(block, &backward));
    CHECK(!infoBlockAccepts(block, &other));
}

ULTRA_TEST(everySingleBitErrorInAnInfoBlockIsRefused) {
    const std::uint32_t key = keyOf("VE2ABC", "W1AW");
    const std::vector<std::uint8_t> block = sealed(counting(36), key);
    bool all_refused = true;
    for (std::size_t bit = 0; bit < block.size() * 8; ++bit) {
        std::vector<std::uint8_t> damaged = block;
        damaged[bit / 8] ^= static_cast<std::uint8_t>(1U << (bit % 8));
        all_refused = all_refused && !infoBlockAccepts(damaged, &key);
    }
    CHECK(all_refused);
}

}  // namespace ultra::wire
