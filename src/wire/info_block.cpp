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

std::uint32_t readCrc(std::span<const std::uint8_t> block) {
    const std::size_t at = block.size() - kCrcBytes;
    return (std::uint32_t{block[at]} << 24) | (std::uint32_t{block[at + 1]} << 16) |
           (std::uint32_t{block[at + 2]} << 8) | std::uint32_t{block[at + 3]};
}

void xorStream(std::span<std::uint8_t> bytes, std::uint64_t seed) {
    std::uint64_t state = seed;
    std::uint64_t word = 0;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        if (i % 8 == 0) word = splitmix64Next(state);
        bytes[i] ^= static_cast<std::uint8_t>(word >> (8 * (i % 8)));
    }
}

// The body's stream, keyed by the head's plain bytes, 8 at a time (big-endian), each word mixed
// in through a splitmix64 output: seeds a whole number of splitmix64's increments apart would give
// the same stream shifted, so the head never enters the seed by XOR alone.
std::uint64_t bodySeed(std::span<const std::uint8_t> plain_head) {
    std::uint64_t seed = kWhiteningSeed;
    for (std::size_t at = 0; at < plain_head.size(); at += 8) {
        std::uint64_t word = 0;
        for (std::size_t i = at; i < std::min(at + 8, plain_head.size()); ++i)
            word = (word << 8) | plain_head[i];
        std::uint64_t state = seed ^ word;
        seed = splitmix64Next(state);
    }
    return seed;
}

// Whitens (or de-whitens) a block's content whose head is `plain_head` before whitening.
void whitenContent(std::span<std::uint8_t> bytes, std::span<const std::uint8_t> plain_head) {
    const std::size_t head = std::min(bytes.size(), kHeadBytes);
    xorStream(bytes.first(head), kWhiteningSeed);
    if (bytes.size() > kHeadBytes) xorStream(bytes.subspan(kHeadBytes), bodySeed(plain_head));
}

// The product of two polynomials modulo the CRC's, reflected: x^0 is the top bit.
constexpr std::uint32_t timesModulo(std::uint32_t a, std::uint32_t b) {
    std::uint32_t product = 0;
    for (std::uint32_t term = std::uint32_t{1} << 31; term != 0; term >>= 1) {
        if ((a & term) != 0) product ^= b;
        b = (b >> 1) ^ ((b & 1U) != 0 ? kCrc32cPolynomial : 0U);
    }
    return product;
}

// x^(8 * 2^k) modulo the polynomial: what 2^k zero bytes behind it do to a checksum.
constexpr std::array<std::uint32_t, 32> zeroBytePowers() {
    std::array<std::uint32_t, 32> powers{std::uint32_t{1} << (31 - 8)};
    for (std::size_t k = 1; k < powers.size(); ++k)
        powers[k] = timesModulo(powers[k - 1], powers[k - 1]);
    return powers;
}

constexpr std::array<std::uint32_t, 32> kZeroBytes = zeroBytePowers();

}  // namespace

void whiten(std::span<std::uint8_t> bytes) {
    xorStream(bytes, kWhiteningSeed);
}

std::uint32_t crc32c(std::span<const std::uint8_t> bytes) {
    return crc32cAfter(0, bytes);
}

std::uint32_t crc32cAfter(std::uint32_t before, std::span<const std::uint8_t> bytes) {
    std::uint32_t crc = before ^ 0xFFFFFFFFU;
    for (const std::uint8_t b : bytes)
        crc = (crc >> 8) ^ kCrcTable[(crc ^ b) & 0xFFU];
    return crc ^ 0xFFFFFFFFU;
}

// The checksum of two parts is the first one's times x^(8 n), n the second one's bytes, plus the
// second one's: the initial and the final value cancel out.
std::uint32_t crc32cOfLast(std::uint32_t whole, std::uint32_t front, std::uint32_t count) {
    for (const std::uint32_t power : kZeroBytes) {
        if ((count & 1U) != 0) front = timesModulo(front, power);
        count >>= 1;
    }
    return whole ^ front;
}

void sealInfoBlock(std::span<const std::uint8_t> content, std::uint32_t key,
                   std::span<std::uint8_t> block) {
    assert(block.size() == content.size() + kCrcBytes);
    const std::span<std::uint8_t> body = block.first(content.size());
    std::copy(content.begin(), content.end(), body.begin());
    std::array<std::uint8_t, kHeadBytes> head{};
    std::copy_n(content.begin(), std::min(content.size(), kHeadBytes), head.begin());
    whitenContent(body, head);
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
    // The head's fixed stream first: its plain bytes key the body's.
    const std::size_t head = std::min(content.size(), kHeadBytes);
    xorStream(content.first(head), kWhiteningSeed);
    std::array<std::uint8_t, kHeadBytes> plain{};
    std::copy_n(content.begin(), head, plain.begin());
    if (content.size() > kHeadBytes) xorStream(content.subspan(kHeadBytes), bodySeed(plain));
}

std::uint32_t keyOfBlock(std::span<const std::uint8_t> block) {
    assert(block.size() > kCrcBytes);
    return crc32c(block.first(block.size() - kCrcBytes)) ^ readCrc(block);
}

}  // namespace ultra::wire
