#include "wire/station.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "base/bits.hpp"
#include "base/fnv1a.hpp"
#include "base/splitmix64.hpp"

namespace ultra::wire {

namespace {

constexpr std::uint32_t kHashMask = 0xFFFFFF;

char upper(char c) {
    return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
}

bool allowed(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '/';
}

// The SSID of a suffix after '-': 1..15 in decimal, no leading zero.
std::optional<std::uint8_t> parseSsid(std::string_view digits) {
    if (digits.empty() || digits.size() > 2 || digits[0] == '0') return std::nullopt;
    unsigned value = 0;
    for (const char c : digits) {
        if (c < '0' || c > '9') return std::nullopt;
        value = value * 10 + static_cast<unsigned>(c - '0');
    }
    if (value > kMaxSsid) return std::nullopt;
    return static_cast<std::uint8_t>(value);
}

}  // namespace

std::optional<Callsign> makeCallsign(std::string_view text) {
    Callsign callsign{};
    const std::size_t dash = text.find('-');
    if (dash != std::string_view::npos) {
        const std::optional<std::uint8_t> ssid = parseSsid(text.substr(dash + 1));
        if (!ssid) return std::nullopt;
        callsign.ssid = *ssid;
        text = text.substr(0, dash);
    }
    if (text.size() < kMinCallsignChars || text.size() > kMaxCallsignChars) return std::nullopt;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char c = upper(text[i]);
        if (!allowed(c)) return std::nullopt;
        callsign.chars[i] = c;
    }
    return callsign;
}

namespace {

constexpr unsigned kCharBits = 6;
constexpr unsigned kSsidBits = 4;
constexpr std::uint8_t kSlashCode = 37;

std::uint8_t charCode(char c) {
    if (c >= 'A' && c <= 'Z') return static_cast<std::uint8_t>(c - 'A' + 1);
    if (c >= '0' && c <= '9') return static_cast<std::uint8_t>(c - '0' + 27);
    if (c == '/') return kSlashCode;
    return 0;
}

char codeChar(std::uint8_t code) {
    if (code >= 1 && code <= 26) return static_cast<char>('A' + code - 1);
    if (code >= 27 && code <= 36) return static_cast<char>('0' + code - 27);
    return code == kSlashCode ? '/' : '\0';
}

// MSB-first bit access to a byte span.
void putBits(std::span<std::uint8_t> bytes, std::size_t at, unsigned bits, unsigned value) {
    for (unsigned i = 0; i < bits; ++i) {
        const std::size_t bit = at + i;
        if (((value >> (bits - 1 - i)) & 1U) != 0) setBit(bytes, bit, 1);
    }
}

unsigned getBits(std::span<const std::uint8_t> bytes, std::size_t at, unsigned bits) {
    unsigned value = 0;
    for (unsigned i = 0; i < bits; ++i) {
        const std::size_t bit = at + i;
        value = (value << 1) | static_cast<unsigned>(bitOf(bytes, bit));
    }
    return value;
}

}  // namespace

void packCallsign(const Callsign& callsign, std::span<std::uint8_t, kCallsignBytes> out) {
    std::fill(out.begin(), out.end(), std::uint8_t{0});
    for (std::size_t i = 0; i < kMaxCallsignChars; ++i)
        putBits(out, i * kCharBits, kCharBits, charCode(callsign.chars[i]));
    putBits(out, kMaxCallsignChars * kCharBits, kSsidBits, callsign.ssid);
}

std::optional<Callsign> unpackCallsign(std::span<const std::uint8_t, kCallsignBytes> in) {
    Callsign callsign{};
    std::size_t length = 0;
    for (std::size_t i = 0; i < kMaxCallsignChars; ++i) {
        const auto code = static_cast<std::uint8_t>(getBits(in, i * kCharBits, kCharBits));
        if (code > kSlashCode || (code != 0 && length != i)) return std::nullopt;
        if (code != 0) callsign.chars[length++] = codeChar(code);
    }
    if (length < kMinCallsignChars) return std::nullopt;
    const std::size_t ssid_at = kMaxCallsignChars * kCharBits;
    callsign.ssid = static_cast<std::uint8_t>(getBits(in, ssid_at, kSsidBits));
    for (std::size_t bit = ssid_at + kSsidBits; bit < kCallsignBytes * 8; ++bit)
        if (getBits(in, bit, 1) != 0) return std::nullopt;
    return callsign;
}

namespace {

// FNV-1a over the characters (the padding included, so the length counts) and the SSID.
std::uint64_t callsignFnv(const Callsign& callsign) {
    Fnv1a fnv;
    for (const char c : callsign.chars)
        fnv.add(static_cast<std::uint8_t>(c));
    fnv.add(callsign.ssid);
    return fnv.value();
}

// Tags the callsign key's finaliser input apart from the hash's: the two are distinct SplitMix64
// outputs of one FNV state, so equal hashes say nothing of the keys.
constexpr std::uint64_t kCallsignKeyTag = 0x43414C4C45454B59ULL;

}  // namespace

StationHash hashCallsign(const Callsign& callsign) {
    // The SplitMix64 finaliser over the FNV state; the top 24 bits, off the two reserved values.
    std::uint64_t state = callsignFnv(callsign);
    const auto hash = static_cast<std::uint32_t>(splitmix64Next(state) >> 40) & kHashMask;
    if (hash == kNoStation.value) return {1};
    if (hash == kEveryStation.value) return {kHashMask - 1};
    return {hash};
}

std::uint32_t callKey(std::uint32_t pair_key, std::uint16_t call_seq, std::uint16_t domain) {
    std::uint64_t state =
        (std::uint64_t{domain} << 48) | (std::uint64_t{pair_key} << 16) | std::uint64_t{call_seq};
    return static_cast<std::uint32_t>(splitmix64Next(state));
}

std::uint32_t turnPairKey(std::uint32_t pair_key, std::uint16_t turn) {
    constexpr std::uint16_t kTurnDomain = 0x544B;  // "TK"
    return turn == 0 ? pair_key : callKey(pair_key, turn, kTurnDomain);
}

std::uint32_t callsignKey(const Callsign& callsign) {
    std::uint64_t state = callsignFnv(callsign) ^ kCallsignKeyTag;
    return static_cast<std::uint32_t>(splitmix64Next(state));
}

namespace {

std::uint32_t bindToCallee(std::uint32_t pair_key, std::uint32_t callee_key) {
    std::uint64_t state = (std::uint64_t{pair_key} << 32) | std::uint64_t{callee_key};
    return static_cast<std::uint32_t>(splitmix64Next(state));
}

}  // namespace

std::uint32_t callPairKey(StationHash from, StationHash to, std::uint32_t callee_key) {
    return bindToCallee(pairKey(from, to), callee_key);
}

std::vector<std::uint32_t> calleeKeysOf(StationHash from, StationHash to, std::uint32_t pair_key,
                                        std::uint64_t first, std::uint64_t count) {
    const std::uint32_t pair = pairKey(from, to);
    std::vector<std::uint32_t> found;
    for (std::uint64_t key = first; key < first + count; ++key)
        if (bindToCallee(pair, static_cast<std::uint32_t>(key)) == pair_key)
            found.push_back(static_cast<std::uint32_t>(key));
    return found;
}

std::uint32_t publicKey() {
    return pairKey(kNoStation, kNoStation);
}

std::uint32_t pairKey(StationHash from, StationHash to) {
    std::uint64_t state = (std::uint64_t{kWireVersion} << 48) | (std::uint64_t{from.value} << 24) |
                          std::uint64_t{to.value};
    return static_cast<std::uint32_t>(splitmix64Next(state));
}

}  // namespace ultra::wire
