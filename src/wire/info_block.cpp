#include "wire/info_block.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

#include "base/splitmix64.hpp"

namespace ultra::wire {

namespace {

// The whitening stream's fixed seed: "WHITEN01" in ASCII.
constexpr std::uint64_t kWhiteningSeed = 0x57484954454E3031ULL;

// CRC-32C (Castagnoli), reflected: polynomial 0x82F63B78, initial and final value 0xFFFFFFFF.
constexpr std::uint32_t kCrc32cPolynomial = 0x82F63B78U;

constexpr std::array<std::uint32_t, 256> crcTable() {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t i = 0; i < 256; ++i) {
        std::uint32_t crc = i;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) != 0 ? kCrc32cPolynomial : 0U);
        table[i] = crc;
    }
    return table;
}

constexpr std::array<std::uint32_t, 256> kCrcTable = crcTable();

// XORs the whitening stream onto `bytes`: whitening and de-whitening are the same operation.
void whiten(std::span<std::uint8_t> bytes) {
    std::uint64_t state = kWhiteningSeed;
    std::uint64_t word = 0;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        if (i % 8 == 0) word = splitmix64Next(state);
        bytes[i] ^= static_cast<std::uint8_t>(word >> (8 * (i % 8)));
    }
}

std::uint32_t readCrc(std::span<const std::uint8_t> block) {
    const std::size_t at = block.size() - kCrcBytes;
    return (std::uint32_t{block[at]} << 24) | (std::uint32_t{block[at + 1]} << 16) |
           (std::uint32_t{block[at + 2]} << 8) | std::uint32_t{block[at + 3]};
}

}  // namespace

std::uint32_t crc32c(std::span<const std::uint8_t> bytes) {
    std::uint32_t crc = 0xFFFFFFFFU;
    for (const std::uint8_t b : bytes)
        crc = (crc >> 8) ^ kCrcTable[(crc ^ b) & 0xFFU];
    return crc ^ 0xFFFFFFFFU;
}

void sealInfoBlock(std::span<const std::uint8_t> content, std::uint32_t key,
                   std::span<std::uint8_t> block) {
    assert(block.size() == content.size() + kCrcBytes);
    const std::span<std::uint8_t> body = block.first(content.size());
    std::copy(content.begin(), content.end(), body.begin());
    whiten(body);
    const std::uint32_t crc = crc32c(body) ^ key;
    for (std::size_t i = 0; i < kCrcBytes; ++i)
        block[content.size() + i] = static_cast<std::uint8_t>(crc >> (24 - 8 * i));
}

bool infoBlockAccepts(std::span<const std::uint8_t> block, const void* key) {
    if (block.size() <= kCrcBytes) return false;
    return keyOfBlock(block) == *static_cast<const std::uint32_t*>(key);
}

void openInfoBlock(std::span<const std::uint8_t> block, std::span<std::uint8_t> content) {
    assert(content.size() == contentBytes(block.size()));
    std::copy(block.begin(), block.begin() + static_cast<std::ptrdiff_t>(content.size()),
              content.begin());
    whiten(content);
}

std::uint32_t keyOfBlock(std::span<const std::uint8_t> block) {
    assert(block.size() > kCrcBytes);
    return crc32c(block.first(block.size() - kCrcBytes)) ^ readCrc(block);
}

}  // namespace ultra::wire
