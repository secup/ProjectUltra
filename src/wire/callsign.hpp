#pragma once
// Callsigns on the air (INV-CALLSIGN-CODEC-001): the text rules every entry applies, the two packed
// forms (call64, call48) and the 24-bit address hash every v2 frame carries.
//
// Part of the wire home (src/wire/, ARCHITECTURE_PLAN Layer 4): every byte and bit layout on the
// air lives here. The names keep their namespaces (ultra::protocol, ultra::protocol::v2).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <cctype>
#include <string>
#include <string_view>

namespace ultra {
namespace protocol {

// Callsigns (INV-CALLSIGN-CODEC-001). A callsign is a BASE - 3 to 11 of A-Z, 0-9 and '/', a '/'
// only between two parts (VE3ABC/P, VP2V/VE2ABC, VE3/W1ABC/P) - and an optional SSID, -0 to -15
// as a host writes it ("-0" is not "none"; no leading zero). Every path carries a callsign exactly:
// what the codec cannot carry is refused at entry with its reason, never cut or altered.
inline constexpr size_t kMinCallsignBaseChars = 3;
inline constexpr size_t kMaxCallsignBaseChars = 11;   // call64: the CONNECT frames and IDENT
inline constexpr size_t kMaxCallsign48BaseChars = 9;  // call48: a DISCONNECT / close ACK payload
inline constexpr int kMaxCallsignSsid = 15;
inline constexpr size_t kMaxCallsignTextChars = kMaxCallsignBaseChars + 3;  // "-15"

struct Callsign {
    std::string base;
    int ssid = -1;  // -1: none
    std::string text() const { return ssid < 0 ? base : base + "-" + std::to_string(ssid); }
};
struct CallsignParse {
    std::optional<Callsign> call;
    std::string reason;  // why it is refused, when !call
};
// Upper case and surrounding blanks are the only liberties taken; anything else is refused.
CallsignParse parseCallsign(std::string_view text);

// Upper case, the callsign alphabet only (A-Z, 0-9, '/', '-'). Never shortens a callsign: a caller
// refuses what parseCallsign refuses.
inline std::string sanitizeCallsign(const std::string& call) {
    std::string result;
    result.reserve(call.size());
    for (char c : call) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '/' || c == '-') {
            result += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        }
    }
    return result;
}

inline bool isValidCallsign(const std::string& call) { return parseCallsign(call).call.has_value(); }

// A station whose base does not fit a DISCONNECT / close ACK (call48) identifies at the close with
// an IDENT keyed at the head of each of those frames (INV-CALLSIGN-CODEC-001).
inline bool callsignNeedsTeardownIdentLead(const std::string& call) {
    const auto parsed = parseCallsign(call);
    return parsed.call && parsed.call->base.size() > kMaxCallsign48BaseChars;
}

namespace v2 {

// 24-bit callsign hash (DJB2). Never returns a reserved address (isAssignableCallsignHash).
uint32_t hashCallsign(const std::string& callsign);

// The callsign codec (INV-CALLSIGN-CODEC-001). Base characters A-Z 0-9 '/' are digits 1..37 of base
// 38 (0 = past the end), the first character most significant; big-endian bytes.
//  - call64 (8 bytes; the CONNECT frames, IDENT): 11 base digits x 17 + the SSID code (0 = none,
//    1..16 = -0..-15). 38^11 x 17 < 2^62: the full callsign text.
//  - call48 (6 bytes; a DISCONNECT / close ACK payload): 9 base digits, no SSID (it is no part of the
//    licensed call; stationIdOf recovers it from the source hash). 38^9 < 2^47.3, so bytes 0-1 never
//    read 0xFFFF (a selective ACK's echoed base at DISCONNECT_SEQ). The value 38^9 itself is
//    kLongCallsignMarker48: a base of 10-11 characters, identified by the IDENT keyed ahead.
// pack: false for a callsign parseCallsign refuses (or a base too long for call48).
inline constexpr size_t kCallsign64Bytes = 8;
inline constexpr size_t kCallsign48Bytes = 6;
bool packCallsign64(const std::string& callsign, uint8_t out[8]);
std::optional<std::string> unpackCallsign64(const uint8_t in[8]);
bool packCallsignBase48(const std::string& callsign, uint8_t out[6]);
std::optional<std::string> unpackCallsignBase48(const uint8_t in[6]);
void packLongCallsignMarker48(uint8_t out[6]);
bool isLongCallsignMarker48(const uint8_t in[6]);

// The 24-bit address values no callsign may take: 0 = no address / no session, 0xFFFFFF = broadcast.
inline constexpr uint32_t kNoAddressHash = 0;
inline constexpr uint32_t kBroadcastHash = 0xFFFFFF;
inline constexpr bool isAssignableCallsignHash(uint32_t hash24) {
    return hash24 != kNoAddressHash && hash24 != kBroadcastHash;
}

}  // namespace v2
}  // namespace protocol
}  // namespace ultra
