#pragma once

// Station addressing. A frame names its stations by 24-bit callsign hashes, and every CRC on the
// air is seeded from the sender's and the receiver's: a frame of another pair of stations, or of
// another wire version, fails the check exactly as noise does (false accept 2^-32 per check),
// without spending a byte on addresses in a data frame.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace ultra::wire {

// The air format's version. It seeds every CRC, so stations of different
// versions never act on each other's frames.
inline constexpr std::uint8_t kWireVersion = 3;

// A callsign: a base of 3..11 characters of A-Z, 0-9 and '/', and an optional SSID 0..15
// ("K1ABC-10"). On the air it takes 10 bytes: 6 bits per character, then 4 for the SSID.
inline constexpr std::size_t kMinCallsignChars = 3;
inline constexpr std::size_t kMaxCallsignChars = 11;
inline constexpr std::uint8_t kMaxSsid = 15;
inline constexpr std::size_t kCallsignBytes = 10;

// A valid callsign: its base upper case and NUL-padded, and its SSID (0: none).
struct Callsign {
    std::array<char, kMaxCallsignChars> chars;
    std::uint8_t ssid;
    friend bool operator==(const Callsign&, const Callsign&) = default;
};

// The callsign of a text ("ve2abc", "K1ABC-10"), case-folded; empty when the text is not a valid
// callsign. "-0" is refused: SSID 0 is written without a suffix.
std::optional<Callsign> makeCallsign(std::string_view text);

// A callsign's kCallsignBytes on the air: 6 bits per character, MSB first (0 padding, 1-26 A-Z,
// 27-36 0-9, 37 '/'), then the SSID's 4 bits, then zeros.
void packCallsign(const Callsign& callsign, std::span<std::uint8_t, kCallsignBytes> out);

// The callsign of its bytes; empty when a character code is out of range, a character follows the
// padding, the base is shorter than kMinCallsignChars, or a trailing bit is set.
std::optional<Callsign> unpackCallsign(std::span<const std::uint8_t, kCallsignBytes> in);

// A station's 24-bit address. Two values are reserved: 0 (none) and 0xFFFFFF (every station).
struct StationHash {
    std::uint32_t value;
    friend bool operator==(StationHash, StationHash) = default;
};
inline constexpr StationHash kNoStation{0};
inline constexpr StationHash kEveryStation{0xFFFFFF};

// The hash of a callsign. Never one of the two reserved values.
StationHash hashCallsign(const Callsign& callsign);

// The 32-bit key that seeds the CRC of a frame sent from `from` to `to`. It depends on the
// direction (a station never accepts its own frames as its peer's) and on kWireVersion.
std::uint32_t pairKey(StationHash from, StationHash to);

// The key an Ident is sealed with: fixed, so any station opens it (a monitor names a call's two
// ends from it), bound to kWireVersion. pairKey of the reserved no-station on both ends, a pair no
// frame between stations has.
std::uint32_t publicKey();

// A 32-bit key of a full callsign, independent of its 24-bit hash: a station whose callsign
// shares another's hash (a twin) shares this key only at odds 2^-32.
std::uint32_t callsignKey(const Callsign& callsign);

// The key of a call's frames from `from` to `to`: their pair key bound to the called station's
// callsignKey. A call request (Connect, ShortConnect) is sealed to the station it calls, and every
// other frame of the call - control, DATA and ACK - to the call's callee: the caller typed that
// callsign, and the callee is that station. A twin of the callee, which the hashes alone let
// through, fails every check of the call as noise does.
std::uint32_t callPairKey(StationHash from, StationHash to, std::uint32_t callee_key);

// The callee keys among the `count` from `first` on that give `pair_key` in callPairKey. The mix
// does not invert, so a listener that read one direction's key finds the callee's, and with it the
// other direction's, by trying all 2^32: about one false one comes with the right one.
std::vector<std::uint32_t> calleeKeysOf(StationHash from, StationHash to, std::uint32_t pair_key,
                                        std::uint64_t first, std::uint64_t count);

// A call's key for one kind of block: the pair key mixed with the call's seq (its Connect's, which
// the ConnectAck echoes) under a 16-bit domain tag. Two calls between the same stations share a
// pair key; a block sealed with its call's key fails like noise in a call of another seq. ackKey
// and dataKey are its two uses.
std::uint32_t callKey(std::uint32_t pair_key, std::uint16_t call_seq, std::uint16_t domain);

// The pair key of a call's turn `turn` (link.md, Turn hand-over), for the dataKey and ackKey of its
// transfer: a late frame or ACK of another turn fails like noise. Turn 0, the caller's first
// transfer, keeps the pair key itself.
std::uint32_t turnPairKey(std::uint32_t pair_key, std::uint16_t turn);

}  // namespace ultra::wire
