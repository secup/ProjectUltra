#pragma once

// The short call's signatures (docs/design/session.md, A short call): frame 1, the call, names
// its callee and the caller's deaf-after class; frame 2, the answer, names its sender, its
// deaf-after class and frame 3's code. Neither has a header, a seq or a CRC: the Reed-Solomon code
// (fec's signature codes) is the whole protection, and a receiver accepts one only with the hash
// it expects pinned. Info: 4 bytes, MSB-first; the hash first, so it can be pinned.
//   call:   hash (24) | deaf-after class (4) | 0 (4, unsent: RS(14, 7) carries 7 symbols)
//   answer: hash (24) | deaf-after class (4) | frame 3's chirp Short (1) | ControlCode (3)

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

enum class SignatureKind : std::uint8_t { Call, Answer };

inline constexpr std::size_t kSignatureInfoBytes = 4;

struct Signature {
    SignatureKind kind;
    StationHash station;                    // the call's callee; the answer's sender
    std::uint8_t deaf_after_class;          // deafAfterClass of the sender's announced deaf-after
    std::optional<ControlCode> reply_code;  // the answer's: frame 3's code; a call has none
    // The answer's: it names frame 3's chirp Short (a request; wire.md, Chirp length requests).
    bool reply_short = false;
};

// A deaf-after class's upper bound: what a receiver of the class waits for.
constexpr std::uint16_t deafAfterClassMs(std::uint8_t deaf_after_class) {
    return static_cast<std::uint16_t>(deaf_after_class * kDeafClassTicks * kDeafTickMs);
}

// Whether a sender could key it: a known kind, a unicast station (1 to 0xFFFFFE), a class of 0
// to 15, and a reply code and a Short request on an answer only, the code an assigned one (1 or
// 2).
bool validSignature(const Signature& signature);

// The info a signature carries. Only for a valid one (asserted).
std::array<std::uint8_t, kSignatureInfoBytes> packSignature(const Signature& signature);

// A signature from its decoded info; empty when the station is reserved, a call's unsent nibble is
// set, or an answer's code is not an assigned ControlCode.
std::optional<Signature> parseSignature(std::span<const std::uint8_t, kSignatureInfoBytes> info,
                                        SignatureKind kind);
// The same from a decoded block of any size: empty unless it is a signature's.
std::optional<Signature> openSignature(std::span<const std::uint8_t> info, SignatureKind kind);

}  // namespace ultra::wire
