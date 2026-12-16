#pragma once

// The short call's signatures (docs/design/session.md, A short call): frame 1, the call, names
// its callee and the caller's deaf-after class; frame 2, the answer, names its sender, its
// deaf-after class and frame 3's code. Neither has a header, a seq or a CRC: the Reed-Solomon code
// (fec's signature codes) is the whole protection, and a receiver accepts one only with the hash
// it expects pinned. Info: 4 bytes, MSB-first; the hash first, so it can be pinned.
//   call:   hash (24) | deaf-after class (4) | 0 (4, unsent: RS(14, 7) carries 7 symbols)
//   answer: hash (24) | deaf-after class (4) | ControlCode (4)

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
};

// A deaf-after class's upper bound: what a receiver of the class waits for.
constexpr std::uint16_t deafAfterClassMs(std::uint8_t deaf_after_class) {
    return static_cast<std::uint16_t>(deaf_after_class * 170);
}

// The info a signature carries. A caller error (asserted): a reserved station, a class past 15, a
// call with a reply code or an answer without one.
std::array<std::uint8_t, kSignatureInfoBytes> packSignature(const Signature& signature);

// A signature from its decoded info; empty when the station is reserved, a call's unsent nibble is
// set, or an answer's code is not an assigned ControlCode.
std::optional<Signature> parseSignature(std::span<const std::uint8_t, kSignatureInfoBytes> info,
                                        SignatureKind kind);

}  // namespace ultra::wire
