#include "link/callsign_item.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <span>

#include "link/item_header.hpp"
#include "wire/station.hpp"

namespace ultra::link {

namespace {

constexpr std::uint32_t kCallsignKind = std::uint32_t{1} << 24;

}  // namespace

CallsignItem encodeCallsignItem(const wire::Callsign& caller) {
    CallsignItem item_bytes{};
    const auto content = std::span(item_bytes).last<wire::kCallsignBytes>();
    wire::packCallsign(caller, content);
    item::seal(item_bytes, kCallsignKind, content);
    return item_bytes;
}

bool matchesCallsignHead(std::span<const std::uint8_t> bytes) {
    std::array<std::uint8_t, 4> word{};
    item::putBigEndian(kCallsignKind | wire::kCallsignBytes, word);
    const auto n = std::min(word.size(), bytes.size());
    return std::ranges::equal(bytes.first(n), std::span(word).first(n));
}

std::optional<wire::Callsign> decodeCallsignItem(
    std::span<const std::uint8_t, kCallsignItemBytes> bytes, wire::StationHash peer) {
    const auto content = bytes.last<wire::kCallsignBytes>();
    if (!matchesCallsignHead(bytes) || !item::crcMatches(bytes, content)) return std::nullopt;
    const auto name = wire::unpackCallsign(content);
    if (!name || wire::hashCallsign(*name) != peer) return std::nullopt;
    return name;
}

}  // namespace ultra::link
