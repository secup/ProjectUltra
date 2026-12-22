#pragma once

// The short call's signatures (docs/design/session.md, A short call): frame 1, the call, names
// its callee and the caller's deaf-after class; frame 2, the answer, names its sender, its
// deaf-after class and frame 3's code, or the rung a first burst may take in frame 3's place.
// Neither has a header, a seq or a CRC: the Reed-Solomon code (fec's signature codes) is the whole
// protection, and a receiver accepts one only with the hash it expects pinned. Info: 4 bytes,
// MSB-first; the hash first, so it can be pinned.
//   call:   hash (24) | deaf-after class (4) | 0 (4, unsent: RS(14, 7) carries 7 symbols)
//   answer: hash (24) | deaf-after class (4) | the next chirp Short (1) | choice (3)
//   choice: a ControlCode, frame 3's; or kFirstBurstChoice + i, the i-th of kFirstBurstCaps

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

// The caps an answer can name for a first burst (session.md, A short call): coarse, since the
// caller picks the rung and its header names it. A cap between two is sent as the lower.
inline constexpr std::array kFirstBurstCaps{RungCode{4}, RungCode{5}, RungCode{6}, RungCode{8},
                                            RungCode{10}};
inline constexpr std::uint8_t kFirstBurstChoice = 3;
// The code of the frame 3 a caller may send all the same, beside a cap.
inline constexpr ControlCode kDecliningCode = ControlCode::Bits224;

struct Signature {
    SignatureKind kind;
    StationHash station;                    // the call's callee; the answer's sender
    std::uint8_t deaf_after_class;          // deafAfterClass of the sender's announced deaf-after
    std::optional<ControlCode> reply_code;  // the answer's: frame 3's code; a call has none
    // The answer's: it names frame 3's chirp Short (a request; wire.md, Chirp length requests).
    bool reply_short = false;
    // The answer's, one of kFirstBurstCaps: the caller may send DATA at once, at this rung or a
    // slower one, behind the chirp reply_short names. reply_code is then kDecliningCode.
    std::optional<RungCode> first_burst_cap = std::nullopt;
    friend bool operator==(const Signature&, const Signature&) = default;
};

// The cap an answer names for `cap`: the fastest of kFirstBurstCaps not above it; none below them.
std::optional<RungCode> namedFirstBurstCap(RungCode cap);

// A deaf-after class's upper bound: what a receiver of the class waits for.
constexpr std::uint16_t deafAfterClassMs(std::uint8_t deaf_after_class) {
    return static_cast<std::uint16_t>(deaf_after_class * kDeafClassTicks * kDeafTickMs);
}

// Whether a sender could key it: a known kind, a unicast station (1 to 0xFFFFFE), a class of 0
// to 15, and a reply code, a Short request and a cap on an answer only, the code an assigned one (1
// or 2), the cap one of kFirstBurstCaps beside kDecliningCode.
bool validSignature(const Signature& signature);

// The info a signature carries. Only for a valid one (asserted).
std::array<std::uint8_t, kSignatureInfoBytes> packSignature(const Signature& signature);

// A signature from its decoded info; empty when the station is reserved, a call's unsent nibble is
// set, or an answer's choice is neither a ControlCode nor a cap.
std::optional<Signature> parseSignature(std::span<const std::uint8_t, kSignatureInfoBytes> info,
                                        SignatureKind kind);
// The same from a decoded block of any size: empty unless it is a signature's.
std::optional<Signature> openSignature(std::span<const std::uint8_t> info, SignatureKind kind);

}  // namespace ultra::wire
