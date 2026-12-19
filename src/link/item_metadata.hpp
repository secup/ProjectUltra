#pragma once

// The content of a kind-2 item (docs/design/link.md, The stream). The surrounding item
// supplies the length and CRC. Its type and name describe the content that follows.

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace ultra::link {

enum class ContentType : std::uint8_t { Message = 0, File = 1, Opaque = 2 };

struct ItemMetadata {
    ContentType type = ContentType::Message;
    std::string name;  // UTF-8, required for a file
};

// One type byte, one name-length byte, then the exact name bytes. Both directions
// refuse an unknown type or an invalid name.
std::optional<std::vector<std::uint8_t>> encodeMetadata(const ItemMetadata& metadata);
std::optional<ItemMetadata> decodeMetadata(std::span<const std::uint8_t> content);

}  // namespace ultra::link
