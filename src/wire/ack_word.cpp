#include "wire/ack_word.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "wire/info_block.hpp"

namespace ultra::wire {

namespace {

// "AK": the ACK key's domain, above the pair key's 32 bits and the seq's 16.
constexpr std::uint64_t kAckKeyDomain = 0x414BULL;

constexpr std::uint32_t kCrc24Polynomial = 0x864CFBU;
constexpr std::uint32_t kCrc24Initial = 0xB704CEU;
constexpr std::uint32_t kCrc24Mask = 0xFFFFFFU;

// The content word, LSB-first: group 0-5, frame mask 6-21, type 22, rung 23-27, drive 28-29,
// move epoch 30-31. Stored big-endian.
constexpr int kMaskShift = 6;
constexpr int kTypeShift = 22;
constexpr int kRungShift = 23;
constexpr int kDriveShift = 28;
constexpr int kEpochShift = 30;

std::uint32_t packWord(const AckWord& word) {
    assert(word.group < 64 && word.rung.value <= kMaxRungCode && word.move_epoch < 4);
    return std::uint32_t{word.group} | (std::uint32_t{word.frame_mask} << kMaskShift) |
           (static_cast<std::uint32_t>(word.type) << kTypeShift) |
           (std::uint32_t{word.rung.value} << kRungShift) |
           (static_cast<std::uint32_t>(word.drive) << kDriveShift) |
           (std::uint32_t{word.move_epoch} << kEpochShift);
}

std::uint32_t bits(std::uint32_t word, int shift, int count) {
    return (word >> shift) & ((1U << count) - 1U);
}

AckWord unpackWord(std::uint32_t word) {
    return {.type = static_cast<AckType>(bits(word, kTypeShift, 1)),
            .group = static_cast<std::uint8_t>(bits(word, 0, kMaskShift)),
            .frame_mask = static_cast<std::uint16_t>(bits(word, kMaskShift, 16)),
            .rung = {static_cast<std::uint8_t>(bits(word, kRungShift, 5))},
            .drive = static_cast<DriveAdvice>(bits(word, kDriveShift, 2)),
            .move_epoch = static_cast<std::uint8_t>(bits(word, kEpochShift, 2))};
}

std::uint32_t storedCrc(std::span<const std::uint8_t> block) {
    return (std::uint32_t{block[4]} << 16) | (std::uint32_t{block[5]} << 8) |
           std::uint32_t{block[6]};
}

}  // namespace

std::uint32_t ackKey(std::uint32_t pair_key, std::uint16_t call_seq) {
    std::uint64_t state =
        (kAckKeyDomain << 48) | (std::uint64_t{pair_key} << 16) | std::uint64_t{call_seq};
    return static_cast<std::uint32_t>(splitmix64Next(state));
}

std::uint32_t crc24(std::span<const std::uint8_t> bytes) {
    std::uint32_t crc = kCrc24Initial;
    for (const std::uint8_t b : bytes) {
        crc ^= std::uint32_t{b} << 16;
        for (int bit = 0; bit < 8; ++bit) {
            crc <<= 1;
            if ((crc & 0x1000000U) != 0) crc ^= kCrc24Polynomial;
        }
    }
    return crc & kCrc24Mask;
}

std::array<std::uint8_t, kAckBlockBytes> sealAck(const AckWord& word, std::uint32_t key) {
    std::array<std::uint8_t, kAckBlockBytes> block{};
    const std::uint32_t packed = packWord(word);
    for (std::size_t i = 0; i < kAckContentBytes; ++i)
        block[i] = static_cast<std::uint8_t>(packed >> (24 - 8 * i));
    const std::span<std::uint8_t> content = std::span(block).first(kAckContentBytes);
    whiten(content);
    const std::uint32_t crc = crc24(content) ^ (key & kCrc24Mask);
    for (std::size_t i = 0; i < kAckCrcBytes; ++i)
        block[kAckContentBytes + i] = static_cast<std::uint8_t>(crc >> (16 - 8 * i));
    return block;
}

bool ackAccepts(std::span<const std::uint8_t> block, const void* key) {
    if (block.size() != kAckBlockBytes) return false;
    const std::uint32_t seed = *static_cast<const std::uint32_t*>(key) & kCrc24Mask;
    return (crc24(block.first(kAckContentBytes)) ^ storedCrc(block)) == seed;
}

std::optional<AckWord> openAck(std::span<const std::uint8_t, kAckBlockBytes> block) {
    std::array<std::uint8_t, kAckContentBytes> content{};
    for (std::size_t i = 0; i < kAckContentBytes; ++i)
        content[i] = block[i];
    whiten(content);
    std::uint32_t packed = 0;
    for (const std::uint8_t b : content)
        packed = (packed << 8) | b;
    const AckWord word = unpackWord(packed);
    if (word.rung != kNoRung && rungOfCode(word.rung) == nullptr) return std::nullopt;
    return word;
}

}  // namespace ultra::wire
