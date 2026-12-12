// Callsigns on the air - see callsign.hpp.
#include "wire/callsign.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>

namespace ultra {
namespace protocol {

namespace {
// The callsign base alphabet: parseCallsign's character set, and call64 / call48 digit d = index + 1.
constexpr char kCallsignBaseAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/";
}  // namespace

namespace v2 {

// ============================================================================
// Callsign hashing (DJB2, 24-bit)
// ============================================================================
// Two 24-bit values are RESERVED and no callsign may hash to them: 0 means "no address" (a decoder
// or combiner without a session, ModemEngine::setMcDpskSessionAddresses) and 0xFFFFFF is the
// broadcast destination every station accepts. Plain DJB2 maps real callsigns onto both (KM0FBW and
// AD4GTG hash to 0, which turned compact frames, data combining and chase combining off for the
// whole session; FP6AVM and GG3KHJ to 0xFFFFFF, every frame to them read as broadcast). A reserved
// result takes one more DJB2 round with a fixed byte; one round always leaves the reserved set
// (low 24 bits 0 -> 0x2F, 0xFFFFFF -> 33 x 0xFFFFFF ^ 0x2F = 0xFFFFF0), so no loop.
uint32_t hashCallsign(const std::string& callsign) {
    uint32_t hash = 5381;
    for (char c : callsign) {
        // std::toupper takes an unsigned char's value: a byte above 0x7F in a plain (signed) char
        // is negative, outside its domain (undefined; MSVC's debug CRT asserts). ASCII unchanged.
        hash = ((hash << 5) + hash) ^
               static_cast<uint8_t>(std::toupper(static_cast<unsigned char>(c)));
    }
    if (!isAssignableCallsignHash(hash & 0xFFFFFF)) {
        hash = ((hash << 5) + hash) ^ 0x2Fu;
    }
    return hash & 0xFFFFFF;  // 24 bits
}

namespace {
constexpr uint64_t kCallsignRadix = 38;
constexpr uint64_t kCallsignSsidStates = kMaxCallsignSsid + 2;  // none, -0..-15
constexpr uint64_t callsignRadixPow(size_t n) {
    uint64_t v = 1;
    for (size_t i = 0; i < n; ++i) v *= kCallsignRadix;
    return v;
}
constexpr uint64_t kCall48Limit = callsignRadixPow(kMaxCallsign48BaseChars);
constexpr uint64_t kLongCallsignMarker48Value = kCall48Limit;
static_assert(sizeof(kCallsignBaseAlphabet) - 1 + 1 == kCallsignRadix,
              "38 digits: the 37 base characters and 0 = past the end");
static_assert(callsignRadixPow(kMaxCallsignBaseChars) * kCallsignSsidStates - 1 < (uint64_t{1} << 62),
              "call64: 11 base characters and the SSID fit 64 bits");
static_assert(kLongCallsignMarker48Value < (uint64_t{1} << 48), "call48 and its marker fit 48 bits");
static_assert((kLongCallsignMarker48Value >> 32) < 0xFFFFu,
              "call48 bytes 0-1 never read 0xFFFF (a SACK's echoed base at DISCONNECT_SEQ)");
static_assert(kCallsign64Bytes == 8 && kCallsign48Bytes == 6, "call64 is 64 bits, call48 48 bits");

uint64_t baseDigitsValue(const std::string& base, size_t positions) {
    uint64_t v = 0;
    for (size_t i = 0; i < positions; ++i) {
        uint64_t digit = 0;
        if (i < base.size()) {
            const char* at = std::strchr(kCallsignBaseAlphabet, base[i]);
            digit = static_cast<uint64_t>(at - kCallsignBaseAlphabet) + 1;  // parseCallsign checked it
        }
        v = v * kCallsignRadix + digit;
    }
    return v;
}

// The base `positions` digits of v hold; v keeps what lies above them.
std::optional<std::string> baseFromDigits(uint64_t& v, size_t positions) {
    char digits[kMaxCallsignBaseChars] = {};
    for (size_t k = positions; k-- > 0;) {
        digits[k] = static_cast<char>(v % kCallsignRadix);
        v /= kCallsignRadix;
    }
    std::string base;
    bool ended = false;
    for (size_t k = 0; k < positions; ++k) {
        const int d = digits[k];
        if (d == 0) {
            ended = true;
            continue;
        }
        if (ended) return std::nullopt;  // a character after the end: no callsign packs to it
        base += kCallsignBaseAlphabet[d - 1];
    }
    return base;
}

void putBigEndian(uint64_t v, uint8_t* out, size_t n) {
    for (size_t b = n; b-- > 0;) {
        out[b] = static_cast<uint8_t>(v & 0xFF);
        v >>= 8;
    }
}
uint64_t getBigEndian(const uint8_t* in, size_t n) {
    uint64_t v = 0;
    for (size_t b = 0; b < n; ++b) v = (v << 8) | in[b];
    return v;
}
}  // namespace

bool packCallsign64(const std::string& callsign, uint8_t out[8]) {
    std::memset(out, 0, kCallsign64Bytes);
    const auto parsed = parseCallsign(callsign);
    if (!parsed.call) return false;
    const uint64_t v = baseDigitsValue(parsed.call->base, kMaxCallsignBaseChars) * kCallsignSsidStates +
                       static_cast<uint64_t>(parsed.call->ssid + 1);
    putBigEndian(v, out, kCallsign64Bytes);
    return true;
}

std::optional<std::string> unpackCallsign64(const uint8_t in[8]) {
    uint64_t v = getBigEndian(in, kCallsign64Bytes);
    const int ssid_code = static_cast<int>(v % kCallsignSsidStates);
    v /= kCallsignSsidStates;
    const auto base = baseFromDigits(v, kMaxCallsignBaseChars);
    if (!base || v != 0) return std::nullopt;
    Callsign call{*base, ssid_code - 1};
    const std::string text = call.text();
    const auto parsed = parseCallsign(text);
    if (!parsed.call || parsed.call->text() != text) return std::nullopt;
    return text;
}

bool packCallsignBase48(const std::string& callsign, uint8_t out[6]) {
    std::memset(out, 0, kCallsign48Bytes);
    const auto parsed = parseCallsign(callsign);
    if (!parsed.call || parsed.call->base.size() > kMaxCallsign48BaseChars) return false;
    putBigEndian(baseDigitsValue(parsed.call->base, kMaxCallsign48BaseChars), out, kCallsign48Bytes);
    return true;
}

std::optional<std::string> unpackCallsignBase48(const uint8_t in[6]) {
    uint64_t v = getBigEndian(in, kCallsign48Bytes);
    if (v >= kCall48Limit) return std::nullopt;  // the long-callsign marker, or no callsign
    const auto base = baseFromDigits(v, kMaxCallsign48BaseChars);
    if (!base) return std::nullopt;
    const auto parsed = parseCallsign(*base);
    if (!parsed.call || parsed.call->ssid >= 0) return std::nullopt;
    return base;
}

void packLongCallsignMarker48(uint8_t out[6]) {
    putBigEndian(kLongCallsignMarker48Value, out, kCallsign48Bytes);
}

bool isLongCallsignMarker48(const uint8_t in[6]) {
    return getBigEndian(in, kCallsign48Bytes) == kLongCallsignMarker48Value;
}

}  // namespace v2

CallsignParse parseCallsign(std::string_view text) {
    CallsignParse r;
    while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front()))) text.remove_prefix(1);
    while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.remove_suffix(1);
    if (text.empty()) {
        r.reason = "no callsign";
        return r;
    }
    std::string up;
    up.reserve(text.size());
    for (char c : text) up += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    const size_t dash = up.find('-');
    Callsign call;
    call.base = up.substr(0, dash);
    if (dash != std::string::npos) {
        const std::string ssid = up.substr(dash + 1);
        if (ssid.empty() || ssid.size() > 2 || !std::all_of(ssid.begin(), ssid.end(), [](char c) {
                return c >= '0' && c <= '9';
            }) || (ssid.size() == 2 && ssid[0] == '0')) {
            r.reason = "the SSID after '-' must be 0 to 15 (no leading zero)";
            return r;
        }
        call.ssid = std::stoi(ssid);
        if (call.ssid > kMaxCallsignSsid) {
            r.reason = "the SSID after '-' must be 0 to 15";
            return r;
        }
    }
    for (char c : call.base) {
        if (!std::strchr(kCallsignBaseAlphabet, c) || c == '\0') {
            r.reason = std::string("'") + c + "' is not a callsign character (A-Z, 0-9, '/', one '-SSID')";
            return r;
        }
    }
    if (call.base.size() < kMinCallsignBaseChars) {
        r.reason = "a callsign has at least 3 characters";
        return r;
    }
    if (call.base.size() > kMaxCallsignBaseChars) {
        r.reason = "a callsign has at most 11 characters before its -SSID";
        return r;
    }
    if (call.base.front() == '/' || call.base.back() == '/' ||
        call.base.find("//") != std::string::npos) {
        r.reason = "'/' goes between two parts of a callsign";
        return r;
    }
    r.call = std::move(call);
    return r;
}

}  // namespace protocol
}  // namespace ultra
