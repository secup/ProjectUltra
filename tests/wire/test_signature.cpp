// The short call's signature info (wire/signature.hpp).

#include <array>
#include <cstdint>
#include <optional>

#include "check.hpp"
#include "wire/signature.hpp"

namespace ultra::wire {

namespace {

constexpr StationHash kHash{0x123456};

}  // namespace

// Codex's vectors start with these info nibbles: hash, class, then the code (none on a call).
ULTRA_TEST(aSignaturePacksItsHashFirstThenTheClassAndTheCode) {
    const Signature call{SignatureKind::Call, kHash, 7, std::nullopt};
    CHECK((packSignature(call) == std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, 0x70}));
    const Signature answer{SignatureKind::Answer, kHash, 7, ControlCode::Bits336};
    CHECK((packSignature(answer) == std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, 0x72}));
}

ULTRA_TEST(aSignatureRoundTripsAtEveryClassAndCode) {
    for (std::uint8_t c = 0; c <= 15; ++c) {
        const Signature call{SignatureKind::Call, kHash, c, std::nullopt};
        const auto info = packSignature(call);
        const auto parsed = parseSignature(info, SignatureKind::Call);
        CHECK(parsed && parsed->station == kHash && parsed->deaf_after_class == c &&
              !parsed->reply_code);
        for (const ControlCode code : {ControlCode::Bits224, ControlCode::Bits336}) {
            const auto bytes = packSignature({SignatureKind::Answer, kHash, c, code});
            const auto answer = parseSignature(bytes, SignatureKind::Answer);
            CHECK(answer && answer->reply_code == code && answer->deaf_after_class == c);
        }
    }
}

// The unsent nibble, an unassigned code and the reserved stations are refused.
ULTRA_TEST(aSignatureRefusesWhatNoSenderCouldKey) {
    CHECK(
        !parseSignature(std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, 0x71}, SignatureKind::Call));
    for (const int code : {0, 3, 15})
        CHECK(!parseSignature(
            std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, static_cast<std::uint8_t>(0x70 | code)},
            SignatureKind::Answer));
    CHECK(!parseSignature(std::array<std::uint8_t, 4>{0, 0, 0, 0x70}, SignatureKind::Call));
    CHECK(
        !parseSignature(std::array<std::uint8_t, 4>{0xFF, 0xFF, 0xFF, 0x70}, SignatureKind::Call));
}

// A class covers its deaf-after: the class's bound is never below the deaf-after it encodes.
ULTRA_TEST(aDeafAfterClassNeverPromisesAnEarlierReply) {
    for (int ticks = 0; ticks <= 255; ++ticks) {
        const std::uint8_t c = deafAfterClass(static_cast<std::uint8_t>(ticks));
        CHECK(c <= 15 && deafAfterClassMs(c) >= ticks * 10);
    }
}

}  // namespace ultra::wire
