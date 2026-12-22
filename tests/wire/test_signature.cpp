// The short call's signature info (wire/signature.hpp).

#include <array>
#include <cstdint>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "check.hpp"
#include "wire/control_frame.hpp"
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
    for (const int code : {0, 8})
        CHECK(!parseSignature(
            std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, static_cast<std::uint8_t>(0x70 | code)},
            SignatureKind::Answer));
    CHECK(!parseSignature(std::array<std::uint8_t, 4>{0, 0, 0, 0x70}, SignatureKind::Call));
    CHECK(
        !parseSignature(std::array<std::uint8_t, 4>{0xFF, 0xFF, 0xFF, 0x70}, SignatureKind::Call));
}

// What a sender may key, as tx checks it before rendering.
ULTRA_TEST(aSignatureIsValidOnlyAsASenderCouldKeyIt) {
    CHECK(validSignature({SignatureKind::Call, kHash, 15, std::nullopt}));
    CHECK(validSignature({SignatureKind::Answer, kHash, 0, ControlCode::Bits224}));
    CHECK(!validSignature({SignatureKind::Call, kHash, 7, ControlCode::Bits224}));
    CHECK(!validSignature({SignatureKind::Answer, kHash, 7, std::nullopt}));
    CHECK(!validSignature({SignatureKind::Answer, kHash, 7, static_cast<ControlCode>(3)}));
    CHECK(!validSignature({SignatureKind::Call, kHash, 16, std::nullopt}));
    CHECK(!validSignature({SignatureKind::Call, kNoStation, 7, std::nullopt}));
    CHECK(!validSignature({SignatureKind::Call, kEveryStation, 7, std::nullopt}));
    CHECK(!validSignature({SignatureKind::Call, StationHash{0x1000000}, 7, std::nullopt}));
    CHECK(!validSignature({static_cast<SignatureKind>(2), kHash, 7, std::nullopt}));
    CHECK(validSignature({SignatureKind::Call, StationHash{0xFFFFFE}, 7, std::nullopt}));
    CHECK(validSignature({SignatureKind::Answer, kHash, 7, ControlCode::Bits336, true}));
    CHECK(!validSignature({SignatureKind::Call, kHash, 7, std::nullopt, true}));
}

// An answer's Short request for frame 3 is its code nibble's top bit, the code below it.
ULTRA_TEST(anAnswersShortRequestIsTheCodeNibblesTopBit) {
    const Signature named{SignatureKind::Answer, kHash, 7, ControlCode::Bits336, true};
    CHECK((packSignature(named) == std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, 0x7A}));
    for (const ControlCode code : {ControlCode::Bits224, ControlCode::Bits336}) {
        for (const bool reply_short : {false, true}) {
            const auto bytes = packSignature({SignatureKind::Answer, kHash, 3, code, reply_short});
            const auto answer = parseSignature(bytes, SignatureKind::Answer);
            CHECK(answer && answer->reply_code == code && answer->reply_short == reply_short);
        }
    }
    CHECK(
        !parseSignature(std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, 0x78}, SignatureKind::Call));
}

// A cap takes the choices above the two codes, with frame 3's code implied, and its Short request
// stays the bit above.
ULTRA_TEST(anAnswerNamesAFirstBurstsCapInTheCodesPlace) {
    const Signature fastest{SignatureKind::Answer, kHash, 7, kDecliningCode, true, RungCode{10}};
    CHECK((packSignature(fastest) == std::array<std::uint8_t, 4>{0x12, 0x34, 0x56, 0x7F}));
    std::uint8_t choice = 3;
    for (const RungCode cap : kFirstBurstCaps) {
        const auto bytes =
            packSignature({SignatureKind::Answer, kHash, 7, kDecliningCode, false, cap});
        CHECK(bytes[3] == (0x70 | choice++));
        const auto answer = parseSignature(bytes, SignatureKind::Answer);
        CHECK(answer && answer->first_burst_cap == cap && answer->reply_code == kDecliningCode &&
              !answer->reply_short);
    }
    CHECK(choice == 8);
    // Frame 3's two codes name no cap.
    for (const ControlCode code : {ControlCode::Bits224, ControlCode::Bits336}) {
        const auto bytes = packSignature({SignatureKind::Answer, kHash, 7, code});
        const auto answer = parseSignature(bytes, SignatureKind::Answer);
        CHECK(answer && !answer->first_burst_cap);
    }
    CHECK(!validSignature({SignatureKind::Answer, kHash, 7, kDecliningCode, false, RungCode{7}}));
    CHECK(!validSignature({SignatureKind::Answer, kHash, 7, kDecliningCode, false, RungCode{3}}));
    CHECK(!validSignature(
        {SignatureKind::Answer, kHash, 7, ControlCode::Bits336, false, RungCode{4}}));
    CHECK(!validSignature({SignatureKind::Call, kHash, 7, std::nullopt, false, RungCode{4}}));
}

// The cap sent is never above the one meant, and none is sent below the slowest.
ULTRA_TEST(aCapBetweenTwoIsSentAsTheLower) {
    for (std::uint8_t rung = 0; rung <= kMaxRungCode; ++rung) {
        const auto named = namedFirstBurstCap(RungCode{rung});
        CHECK(named.has_value() == (rung >= 4));
        if (!named) continue;
        CHECK(named->value <= rung);
        for (const RungCode cap : kFirstBurstCaps)
            CHECK(cap.value <= named->value || cap.value > rung);
    }
}

// A class covers its deaf-after: the class's bound is never below the deaf-after it encodes.
ULTRA_TEST(aDeafAfterClassNeverPromisesAnEarlierReply) {
    for (int ticks = 0; ticks <= 255; ++ticks) {
        const std::uint8_t c = deafAfterClass(static_cast<std::uint8_t>(ticks));
        CHECK(c <= 15 && deafAfterClassMs(c) >= ticks * 10);
    }
}

// A decoded block opens as a signature only at a signature's size.
ULTRA_TEST(aSignatureOpensOnlyAtItsSize) {
    const auto info = packSignature({SignatureKind::Call, kHash, 7, std::nullopt});
    const auto opened = openSignature(info, SignatureKind::Call);
    CHECK(opened && opened->station == kHash && opened->deaf_after_class == 7);
    CHECK(!openSignature(std::span(info).first(3), SignatureKind::Call));
    const std::array<std::uint8_t, kSignatureInfoBytes + 1> longer{0x12, 0x34, 0x56, 0x70, 0};
    CHECK(!openSignature(longer, SignatureKind::Call));
}

}  // namespace ultra::wire
