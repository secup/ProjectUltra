#pragma once

// Station addressing. A frame names its stations by 24-bit callsign hashes, and every CRC on the
// air is seeded from the sender's and the receiver's: a frame of another pair of stations, or of
// another wire version, fails the check exactly as noise does (false accept 2^-32), without
// spending a byte on addresses in a data frame.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace ultra::wire {

// The air format's version. It rides every frame and seeds every CRC, so stations of different
// versions never act on each other's frames.
inline constexpr std::uint8_t kWireVersion = 1;

// A callsign: 1..10 characters of A-Z, 0-9 and '/', upper case on the air.
inline constexpr std::size_t kMaxCallsignChars = 10;

// A valid callsign's text, upper case, NUL-padded.
struct Callsign {
    std::array<char, kMaxCallsignChars> chars;
    friend bool operator==(const Callsign&, const Callsign&) = default;
};

// The callsign of a text, case-folded; empty when the text is not a valid callsign.
std::optional<Callsign> makeCallsign(std::string_view text);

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

}  // namespace ultra::wire
