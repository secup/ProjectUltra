#include "link/item_metadata.hpp"

#include <cstddef>
#include <string_view>
#include <utility>

namespace ultra::link {
namespace {

constexpr std::size_t kPrefixBytes = 2;  // type and name length

bool validMetadata(ContentType type, std::string_view name) {
    if (type != ContentType::Message && type != ContentType::File && type != ContentType::Opaque)
        return false;
    if (name.empty()) return type != ContentType::File;
    if (!std::in_range<std::uint8_t>(name.size()) || name == "." || name == "..") return false;

    // UTF-8 (RFC 3629, section 4). Each permitted ASCII character has just one encoding.
    for (std::size_t i = 0; i < name.size();) {
        const auto lead = static_cast<std::uint8_t>(name[i++]);
        if (lead < 0x80) {
            if (lead < 0x20 || lead == 0x7F || lead == '/' || lead == '\\') return false;
            continue;
        }
        if (lead < 0xC2 || lead > 0xF4) return false;
        const std::size_t tails = lead < 0xE0 ? 1 : lead < 0xF0 ? 2 : 3;
        if (tails > name.size() - i) return false;
        // The second byte excludes overlong forms, surrogates and values above U+10FFFF.
        const auto second = static_cast<std::uint8_t>(name[i]);
        if ((lead == 0xE0 && second < 0xA0) || (lead == 0xF0 && second < 0x90) ||
            (lead == 0xED && second >= 0xA0) || (lead == 0xF4 && second >= 0x90))
            return false;
        for (std::size_t j = 0; j < tails; ++j) {
            const auto tail = static_cast<std::uint8_t>(name[i++]);
            if (tail < 0x80 || tail > 0xBF) return false;
        }
    }
    return true;
}

}  // namespace

std::optional<std::vector<std::uint8_t>> encodeMetadata(const ItemMetadata& metadata) {
    if (!validMetadata(metadata.type, metadata.name)) return std::nullopt;
    std::vector<std::uint8_t> content;
    content.reserve(kPrefixBytes + metadata.name.size());
    content.push_back(static_cast<std::uint8_t>(metadata.type));
    content.push_back(static_cast<std::uint8_t>(metadata.name.size()));
    content.insert(content.end(), metadata.name.begin(), metadata.name.end());
    return content;
}

std::optional<ItemMetadata> decodeMetadata(std::span<const std::uint8_t> content) {
    if (content.size() < kPrefixBytes || content.size() - kPrefixBytes != content[1])
        return std::nullopt;
    const auto type = static_cast<ContentType>(content[0]);
    const auto bytes = content.subspan(kPrefixBytes);
    const std::string_view name(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    if (!validMetadata(type, name)) return std::nullopt;
    return ItemMetadata{type, std::string(name)};
}

}  // namespace ultra::link
