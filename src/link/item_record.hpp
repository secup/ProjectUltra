#pragma once

// One item as the stream carries it (docs/design/link.md, The stream): its header, its content and
// the checksum over it. The one parser of both readers: FileAssembler, which knows where each item
// begins, and ItemSearch, which does not.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "link/item_header.hpp"
#include "wire/data_frame.hpp"

namespace ultra::link {

// The largest file a stream carries: the offset field's reach less the header.
inline constexpr std::size_t kMaxFileBytes = wire::kStreamLimit - kFileHeaderBytes;

inline constexpr std::uint32_t kCompressedItem = std::uint32_t{1} << 31;
inline constexpr std::size_t kOriginalBytes = sizeof(std::uint32_t);  // its original length
inline constexpr std::size_t kCompressedHeader = kFileHeaderBytes + kOriginalBytes;

struct ItemHead {
    std::uint32_t flags;  // 0, item::kMetadataKind or kCompressedItem
    std::size_t header;   // bytes before the content
    std::size_t size;     // the whole record's

    bool metadata() const { return flags == item::kMetadataKind; }
    bool compressed() const { return flags == kCompressedItem; }
};

// The head `bytes` (at least kFileHeaderBytes) begin with; none for a kind or a length no item of
// the stream has. A callsign item is no such item (callsign_item.hpp).
std::optional<ItemHead> readItemHead(std::span<const std::uint8_t> bytes);

// Whether a whole record's checksum is its content's.
bool recordChecks(std::span<const std::uint8_t> record, const ItemHead& head);

// The size of a whole record's content once opened; none past a stream's reach, or one no encoder
// gives for this much compressed content.
std::optional<std::size_t> originalBytes(std::span<const std::uint8_t> record,
                                         const ItemHead& head);

// The original bytes of a whole content record that checks; none past `room` bytes, or where the
// compressed content does not expand to exactly what it announces.
std::optional<std::vector<std::uint8_t>> openRecord(std::span<const std::uint8_t> record,
                                                    const ItemHead& head, std::size_t room);

}  // namespace ultra::link
