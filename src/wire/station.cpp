#include "wire/station.hpp"

#include <cstdint>

#include "base/splitmix64.hpp"

namespace ultra::wire {

namespace {

constexpr std::uint64_t kFnvOffset = 0xCBF29CE484222325ULL;
constexpr std::uint64_t kFnvPrime = 0x100000001B3ULL;
constexpr std::uint32_t kHashMask = 0xFFFFFF;

char upper(char c) {
    return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
}

bool allowed(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '/';
}

}  // namespace

std::optional<Callsign> makeCallsign(std::string_view text) {
    if (text.empty() || text.size() > kMaxCallsignChars) return std::nullopt;
    Callsign callsign{};
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char c = upper(text[i]);
        if (!allowed(c)) return std::nullopt;
        callsign.chars[i] = c;
    }
    return callsign;
}

StationHash hashCallsign(const Callsign& callsign) {
    // FNV-1a over the characters (the padding included, so the length counts), then the
    // SplitMix64 finaliser to spread it; the top 24 bits, moved off the two reserved values.
    std::uint64_t fnv = kFnvOffset;
    for (const char c : callsign.chars) {
        fnv ^= static_cast<std::uint8_t>(c);
        fnv *= kFnvPrime;
    }
    const auto hash = static_cast<std::uint32_t>(splitmix64Next(fnv) >> 40) & kHashMask;
    if (hash == kNoStation.value) return {1};
    if (hash == kEveryStation.value) return {kHashMask - 1};
    return {hash};
}

std::uint32_t pairKey(StationHash from, StationHash to) {
    std::uint64_t state = (std::uint64_t{kWireVersion} << 48) | (std::uint64_t{from.value} << 24) |
                          std::uint64_t{to.value};
    return static_cast<std::uint32_t>(splitmix64Next(state));
}

}  // namespace ultra::wire
