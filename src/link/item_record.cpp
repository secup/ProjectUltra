#include "link/item_record.hpp"

#include <limits>
#include <miniz.h>

namespace ultra::link {

namespace {

constexpr std::size_t kMaxMetadataBytes = 2 + std::numeric_limits<std::uint8_t>::max();
constexpr std::uint32_t kLengthMask = wire::kStreamLimit - 1;

// A DEFLATE match represents at most 258 bytes and needs a length code and a distance
// code of at least one bit each. The item limit bounds the allocation independently.
constexpr std::size_t kMaxExpansion = 258 * item::kByteBits / 2;

bool inflateExact(std::span<const std::uint8_t> source, std::span<std::uint8_t> target) {
    tinfl_decompressor state{};
    tinfl_init(&state);
    std::size_t consumed = source.size();
    std::size_t produced = target.size();
    const auto status =
        tinfl_decompress(&state, source.data(), &consumed, target.data(), target.data(), &produced,
                         TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
    return status == TINFL_STATUS_DONE && consumed == source.size() && produced == target.size();
}

}  // namespace

std::optional<ItemHead> readItemHead(std::span<const std::uint8_t> bytes) {
    const std::uint32_t word = item::readBigEndian(bytes);
    const std::size_t stored = word & kLengthMask;
    ItemHead head{.flags = word & ~kLengthMask, .header = kFileHeaderBytes, .size = 0};
    if (head.metadata() && (stored < 2 || stored > kMaxMetadataBytes)) return std::nullopt;
    if (!head.metadata() && !head.compressed() && head.flags != 0) return std::nullopt;
    if (head.compressed() && stored == 0) return std::nullopt;
    if (head.compressed()) head.header = kCompressedHeader;
    head.size = head.header + stored;
    return head;
}

bool recordChecks(std::span<const std::uint8_t> record, const ItemHead& head) {
    return item::crcMatches(record, record.subspan(head.header));
}

std::optional<std::size_t> originalBytes(std::span<const std::uint8_t> record,
                                         const ItemHead& head) {
    const std::size_t stored = record.size() - head.header;
    if (!head.compressed()) return stored <= kMaxFileBytes ? std::optional(stored) : std::nullopt;
    const std::size_t original = item::readBigEndian(record.subspan(kFileHeaderBytes));
    const bool gains = original > stored + kOriginalBytes;
    const bool expands = original <= static_cast<std::uint64_t>(stored) * kMaxExpansion;
    return gains && expands && original <= kMaxFileBytes ? std::optional(original) : std::nullopt;
}

std::optional<std::vector<std::uint8_t>> openRecord(std::span<const std::uint8_t> record,
                                                    const ItemHead& head, std::size_t room) {
    const auto content = record.subspan(head.header);
    const std::optional<std::size_t> original = originalBytes(record, head);
    if (!original || *original > room) return std::nullopt;
    if (!head.compressed()) return std::vector<std::uint8_t>(content.begin(), content.end());
    std::vector<std::uint8_t> bytes(*original);
    if (!inflateExact(content, bytes)) return std::nullopt;
    return bytes;
}

}  // namespace ultra::link
