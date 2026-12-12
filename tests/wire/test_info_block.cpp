// Vectors pinned from an independent Python implementation of the whitening and the CRC.

#include <cstdint>
#include <vector>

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

ULTRA_TEST(aSealedBlockMatchesThePinnedVector) {
    // Zero content shows the whitening stream itself; counting content, the whole block.
    const std::vector<std::uint8_t> zeros = sealed(std::vector<std::uint8_t>(16, 0), 0);
    const std::vector<std::uint8_t> stream = {0x53, 0xc2, 0xbe, 0x8c, 0x41, 0x40, 0x4c, 0xf4,
                                              0xdd, 0x28, 0xb5, 0x9d, 0x35, 0xac, 0xe0, 0x24};
    CHECK(std::vector<std::uint8_t>(zeros.begin(), zeros.begin() + 16) == stream);
    const std::vector<std::uint8_t> expected = {0x53, 0xc3, 0xbc, 0x8f, 0x45, 0x45, 0x4a,
                                                0xf3, 0xd5, 0x21, 0xbf, 0x96, 0x39, 0xa1,
                                                0xee, 0x2b, 0x1c, 0xc9, 0xb2, 0x29};
    CHECK(sealed(counting(16), keyOf("VE2ABC", "W1AW")) == expected);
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

ULTRA_TEST(everySingleBitErrorIsRefused) {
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
