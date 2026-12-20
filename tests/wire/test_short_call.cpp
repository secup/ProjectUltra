// Short-call study. Independent sealed vectors use
// the nine-byte whitening head and a bit-at-a-time reflected CRC-32C.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <variant>

#include "base/splitmix64.hpp"
#include "check.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/known_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

using Content = std::array<std::uint8_t, kShortContentBytes>;
using Block = std::array<std::uint8_t, kShortContentBytes + kCrcBytes>;

constexpr StationHash kCaller{0xb4dc2c};
constexpr StationHash kAnswerer{0xeffaa8};
constexpr std::uint16_t kSeq = 0x0102;

constexpr ControlFrame kCall{kSeq, kCaller, kAnswerer,
                             ShortConnect{0x0a, kNoRung, 0, 450, ControlCode::Bits224}};
constexpr ControlFrame kAnswer{
    kSeq, kAnswerer, kCaller,
    ShortConnectAck{RungCode{1}, 1, 0.0F, ChannelVerdict::Unmeasured, 170}};

std::uint32_t calleeKey() {
    return callsignKey(makeCallsign("W1AW").value_or(Callsign{}));
}

Content packed(const ControlFrame& frame) {
    Content out{};
    packControl(frame, out);
    return out;
}

void checkVector(const ControlFrame& frame, std::uint32_t expected_key, const Content& content,
                 const Block& expected) {
    CHECK(packed(frame) == content);
    const auto read = parseControl(content);
    CHECK(read && read->body.index() == frame.body.index() && packed(*read) == content);
    Block block{};
    const auto key = controlKey(frame, calleeKey());
    CHECK(key == expected_key);
    const auto other = callPairKey(frame.to, frame.from, calleeKey());
    sealInfoBlock(content, key, block);
    CHECK(block == expected);
    CHECK(infoBlockAccepts(block, &key) && !infoBlockAccepts(block, &other));
    const CalledStation station{frame.to, key};  // a short block, whatever the station's key
    CHECK(!firstContactAccepts(block, &station));
}

bool acceptedWith(Content content, std::size_t at, std::uint8_t value) {
    content[at] = value;
    return parseControl(content).has_value();
}

bool agrees(const KnownBits& known, const ControlFrame& frame) {
    Block block{};
    sealInfoBlock(packed(frame), controlKey(frame, calleeKey()), block);
    if (known.mask.size() != block.size() || known.values.size() != block.size()) return false;
    for (std::size_t i = 0; i < block.size(); ++i)
        if ((block[i] & known.mask[i]) != known.values[i]) return false;
    return true;
}

}  // namespace

ULTRA_TEST(theShortCallAndAnswerMatchThePinnedBytes) {
    checkVector(kCall, 0xf2b8741bU,
                {0x0a, 0x01, 0x02, 0xb4, 0xdc, 0x2c, 0xef, 0xfa, 0xa8, 0x0a, 0x00, 0x00, 0x2d, 0x01,
                 0x00, 0x00},
                {0x59, 0xc3, 0xbc, 0x38, 0x9d, 0x6c, 0xa3, 0x0e, 0x75, 0xe2,
                 0x50, 0xbf, 0xbb, 0x5a, 0xc7, 0xce, 0x42, 0x27, 0x04, 0x59});
    checkVector(kAnswer, 0xb49b075eU,
                {0x0b, 0x01, 0x02, 0xef, 0xfa, 0xa8, 0xb4, 0xdc, 0x2c, 0x01, 0x01, 0x50, 0x00, 0x11,
                 0x00, 0x00},
                {0x58, 0xc3, 0xbc, 0x63, 0xbb, 0xe8, 0xf8, 0x28, 0xf1, 0xed,
                 0x08, 0x9b, 0x9a, 0x23, 0xc0, 0xb7, 0xd9, 0xc1, 0xad, 0xd6});
}

// Each chirp request is its byte's top bit, set alone: the rest of the frame packs as before.
ULTRA_TEST(aShortCallsChirpRequestsMatchThePinnedBytes) {
    auto call = kCall;
    std::get<ShortConnect>(call.body).reply_short = true;
    checkVector(call, 0xf2b8741bU,
                {0x0a, 0x01, 0x02, 0xb4, 0xdc, 0x2c, 0xef, 0xfa, 0xa8, 0x0a, 0x00, 0x00, 0x2d, 0x81,
                 0x00, 0x00},
                {0x59, 0xc3, 0xbc, 0x38, 0x9d, 0x6c, 0xa3, 0x0e, 0x75, 0xe2,
                 0x50, 0xbf, 0xbb, 0xda, 0xc7, 0xce, 0xc9, 0x00, 0x73, 0x1a});
    auto answer = kAnswer;
    std::get<ShortConnectAck>(answer.body).data_short = true;
    checkVector(answer, 0xb49b075eU,
                {0x0b, 0x01, 0x02, 0xef, 0xfa, 0xa8, 0xb4, 0xdc, 0x2c, 0x81, 0x01, 0x50, 0x00, 0x11,
                 0x00, 0x00},
                {0x58, 0xc3, 0xbc, 0x63, 0xbb, 0xe8, 0xf8, 0x28, 0xf1, 0x6d,
                 0x08, 0x9b, 0x9a, 0x23, 0xc0, 0xb7, 0x2c, 0xaf, 0xa3, 0x22});
    for (const ControlCode code : {ControlCode::Bits224, ControlCode::Bits336}) {
        for (const bool named : {false, true}) {
            auto third = kCall;
            auto& request = std::get<ShortConnect>(third.body);
            request.answer_code = code;
            request.reply_short = named;
            const auto read = parseControl(packed(third));
            const auto* got = read ? std::get_if<ShortConnect>(&read->body) : nullptr;
            CHECK(got && got->answer_code == code && got->reply_short == named);
        }
    }
    for (const auto& rung : kRungs) {
        for (const bool named : {false, true}) {
            auto fourth = kAnswer;
            auto& reply = std::get<ShortConnectAck>(fourth.body);
            reply.rung = rung.code;
            reply.data_short = named;
            const auto read = parseControl(packed(fourth));
            const auto* got = read ? std::get_if<ShortConnectAck>(&read->body) : nullptr;
            CHECK(got && got->rung == rung.code && got->data_short == named);
        }
    }
}

ULTRA_TEST(aShortCallRequiresAnAssignedCodeAndTheAnswerNamesARealRung) {
    const Content call = packed(kCall);
    const Content answer = packed(kAnswer);
    for (unsigned i = 0; i < 256; ++i) {
        const auto byte = static_cast<std::uint8_t>(i);
        CHECK(acceptedWith(call, 9, byte) == ((i & 0xf1U) == 0));
        CHECK(acceptedWith(call, 10, byte) == (i <= kMaxRungCode));
        // Bit 7 of each is the chirp request; bits 5 and 6 of the rung byte stay refused.
        const auto low = static_cast<std::uint8_t>(i & 0x7fU);
        CHECK(acceptedWith(call, 13, byte) == (low == 1 || low == 2));
        CHECK(acceptedWith(answer, 9, byte) == (rungOfCode(RungCode{low}) != nullptr));
        CHECK(acceptedWith(answer, 12, byte) == (i <= 3));
    }
    CHECK(!acceptedWith(answer, 14, 1) && !acceptedWith(answer, 15, 1));
    for (const auto& content : {call, answer}) {
        Content crossed = content;
        std::copy_n(content.begin() + 3, 3, crossed.begin() + 6);
        CHECK(!parseControl(crossed));
        std::fill(crossed.begin() + 6, crossed.begin() + 9, std::uint8_t{0xff});
        CHECK(!parseControl(crossed));
        std::fill(crossed.begin() + 6, crossed.begin() + 9, std::uint8_t{0});
        CHECK(!parseControl(crossed));
        Content silent = content;
        std::fill(silent.begin() + 3, silent.begin() + 6, std::uint8_t{0});
        CHECK(!parseControl(silent));
    }
}

ULTRA_TEST(theDeafTimeUsesTheWholeByteAndRoundsUpToTheFirstSafeClass) {
    for (unsigned i = 0; i < 256; ++i) {
        const auto value = static_cast<std::uint8_t>(i);
        const unsigned group = deafAfterClass(value);
        CHECK(group <= 15 && group * 17 >= i);
        CHECK(group == 0 ? i == 0 : (group - 1) * 17 < i);
        auto call = kCall;
        auto answer = kAnswer;
        const auto ms = static_cast<std::uint16_t>(i == 0 ? 0 : 10 * i - 9);
        std::get<ShortConnect>(call.body).deaf_after_ms = ms;
        std::get<ShortConnectAck>(answer.body).deaf_after_ms = ms;
        const Content third = packed(call);
        const Content fourth = packed(answer);
        CHECK(third[12] == value && fourth[13] == value);
        const auto a = parseControl(third);
        const auto b = parseControl(fourth);
        CHECK(a && std::get<ShortConnect>(a->body).deaf_after_ms == i * 10);
        CHECK(b && std::get<ShortConnectAck>(b->body).deaf_after_ms == i * 10);
    }
}

// The kind and destination survive an unknown whitening seed. The payload size varies by call.
ULTRA_TEST(aShortRequestPinsOnlyThirtyTwoBits) {
    Content mask{};
    mask[0] = mask[6] = mask[7] = mask[8] = 0xff;
    const KnownBits known = knownBlock(packed(kCall), mask, controlKey(kCall, calleeKey()));
    const Block expected{0xff, 0, 0, 0, 0, 0, 0xff, 0xff, 0xff};
    const Block values{0x59, 0, 0, 0, 0, 0, 0xa3, 0x0e, 0x75};
    CHECK(std::ranges::equal(known.mask, expected));
    CHECK(std::ranges::equal(known.values, values));
    std::uint64_t seed = 1;
    for (unsigned i = 0; i < 256; ++i) {
        ControlFrame call = kCall;
        call.from = StationHash{1U + i};
        call.seq = static_cast<std::uint16_t>(splitmix64Next(seed));
        auto& fields = std::get<ShortConnect>(call.body);
        fields.forced_codewords = static_cast<std::uint8_t>(splitmix64Next(seed));
        fields.deaf_after_ms = static_cast<std::uint16_t>(10 * i);
        fields.answer_code = i % 2 == 0 ? ControlCode::Bits224 : ControlCode::Bits336;
        fields.payload_bytes = static_cast<std::uint16_t>(splitmix64Next(seed));
        CHECK(agrees(known, call));
    }
    auto other = kCall;
    other.to = StationHash{1};
    CHECK(!agrees(known, other));
    CHECK(!agrees(known, kAnswer));
}

// The caller knows the entire reply header, so its padding is predictable too.
// The four CRC bytes stay free in both directions.
ULTRA_TEST(aShortReplyPinsOnlyEightyEightBits) {
    Content mask{};
    std::fill_n(mask.begin(), 9, std::uint8_t{0xff});
    mask[14] = mask[15] = 0xff;
    const auto hint = knownShortConnectAck(kSeq, kAnswerer, kCaller, calleeKey());
    CHECK(hint);
    if (!hint) return;
    const KnownBits& known = *hint;
    Block expected{};
    std::copy(mask.begin(), mask.end(), expected.begin());
    const Block values{0x58, 0xc3, 0xbc, 0x63, 0xbb, 0xe8, 0xf8, 0x28,
                       0xf1, 0,    0,    0,    0,    0,    0xc0, 0xb7};
    CHECK(std::ranges::equal(known.mask, expected));
    CHECK(std::ranges::equal(known.values, values));
    std::uint64_t seed = 2;
    for (unsigned i = 0; i < 256; ++i) {
        auto answer = kAnswer;
        auto& fields = std::get<ShortConnectAck>(answer.body);
        fields.rung = kRungs[i % kRungs.size()].code;
        fields.codewords = static_cast<std::uint8_t>(splitmix64Next(seed));
        fields.selection_snr_db = kMinFrameSnrDb + static_cast<float>(i) * 0.25F;
        fields.channel = static_cast<ChannelVerdict>(i % 4);
        fields.deaf_after_ms = static_cast<std::uint16_t>(splitmix64Next(seed) % 2551);
        CHECK(agrees(known, answer));
    }
    auto stale = kAnswer;
    ++stale.seq;
    CHECK(!agrees(known, stale));
    auto echo = kAnswer;
    std::swap(echo.from, echo.to);
    CHECK(!agrees(known, echo));
}

ULTRA_TEST(aZeroSequenceStillPinsTheShortAnswersWhitenedPadding) {
    // Independently sealed with whitening_reference.py. Changing the sequence changes
    // the body stream even though both padding bytes are still zero before whitening.
    constexpr Block kSealed{0x58, 0xc2, 0xbe, 0x63, 0xbb, 0xe8, 0xf8, 0x28, 0xf1, 0x02,
                            0xc6, 0x27, 0x5b, 0x39, 0x09, 0xf8, 0x85, 0xa7, 0x81, 0x55};
    const ControlFrame answer{
        0, kAnswerer, kCaller,
        ShortConnectAck{RungCode{13}, 70, 43.75F, ChannelVerdict::FastFading, 2550}};
    checkVector(answer, 0xb49b075eU,
                {0x0b, 0, 0, 0xef, 0xfa, 0xa8, 0xb4, 0xdc, 0x2c, 13, 70, 255, 3, 255, 0, 0},
                kSealed);
    const auto hint = knownShortConnectAck(0, kAnswerer, kCaller, calleeKey());
    CHECK(hint && agrees(*hint, answer) && !agrees(*hint, kAnswer));
    if (!hint) return;
    for (std::size_t i = 0; i < kSealed.size(); ++i) {
        const bool pinned = i < 9 || i == 14 || i == 15;
        CHECK(hint->mask.at(i) == (pinned ? 0xff : 0));
        CHECK(hint->values.at(i) == (pinned ? kSealed[i] : 0));
    }
}

ULTRA_TEST(aShortReplyHintRequiresTwoDistinctUnicastAddresses) {
    for (const auto invalid : {kNoStation, kEveryStation, StationHash{0x1000000}}) {
        CHECK(!knownShortConnectAck(kSeq, invalid, kCaller, calleeKey()));
        CHECK(!knownShortConnectAck(kSeq, kAnswerer, invalid, calleeKey()));
    }
    CHECK(!knownShortConnectAck(kSeq, kCaller, kCaller, calleeKey()));
}

// A sealed short call opens to the frame it carries; a block of another size opens to nothing,
// so a DATA block that passed the same key is never read as control.
ULTRA_TEST(aControlBlockOpensOnlyAtAControlSize) {
    Block block{};
    sealInfoBlock(packed(kCall), controlKey(kCall, calleeKey()), block);
    const std::optional<ControlFrame> opened = openControl(block);
    CHECK(opened && packed(*opened) == packed(kCall));
    CHECK(!openControl(std::span(block).first(block.size() - 1)));
    const std::array<std::uint8_t, kShortBlockBytes + 1> longer{};
    CHECK(!openControl(longer));
}

}  // namespace ultra::wire
