// The turn hand-over's frame and keys (docs/design/link.md, Turn hand-over).

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <variant>

#include "base/rung.hpp"
#include "check.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

constexpr StationHash kGranter{0x123456};
constexpr StationHash kGrantee{0x654321};
constexpr TurnOver kGrant{TurnWord::Grant, 0x0102, 3, RungCode{9}, 460};

using Content = std::array<std::uint8_t, kShortContentBytes>;

ControlFrame frameOf(const TurnOver& turn) {
    return {0x0A0B, kGranter, kGrantee, turn};
}

Content packed(const TurnOver& turn) {
    Content content{};
    packControl(frameOf(turn), content);
    return content;
}

}  // namespace

ULTRA_TEST(aTurnOverMatchesItsLayout) {
    const Content expected{6,    0x0A, 0x0B, 0x12, 0x34, 0x56, 0x65, 0x43,
                           0x21, 0,    0x01, 0x02, 3,    9,    46,   0};
    CHECK(packed(kGrant) == expected);
    TurnOver empty = kGrant;
    empty.word = TurnWord::Empty;
    empty.turn = 0xFFFF;
    empty.attempt = 255;
    for (const TurnOver& sent : {kGrant, empty}) {
        const auto frame = parseControl(packed(sent));
        const TurnOver* read = frame ? std::get_if<TurnOver>(&frame->body) : nullptr;
        CHECK(read != nullptr);
        if (read == nullptr) continue;
        CHECK(read->word == sent.word && read->turn == sent.turn && read->attempt == sent.attempt);
        CHECK(read->rung == sent.rung && read->deaf_after_ms == sent.deaf_after_ms);
    }
}

ULTRA_TEST(aTurnOverNobodyCouldKeyIsRefused) {
    const auto refused = [](std::size_t at, std::uint8_t value) {
        Content content = packed(kGrant);
        content[at] = value;
        return !parseControl(content);
    };
    CHECK(refused(9, 2));    // no such word
    CHECK(refused(12, 0));   // attempts count from 1
    CHECK(refused(13, 0));   // kNoRung
    CHECK(refused(13, 31));  // no rung of the catalog
    CHECK(refused(15, 1));   // the spare byte
    CHECK(!refused(10, 0));  // turn 2
    Content first = packed(kGrant);
    first[10] = first[11] = 0;
    CHECK(!parseControl(first));  // turn 0 is never granted
    ControlFrame frame = frameOf(kGrant);
    CHECK(validTurnOver(frame));
    frame.to = kGranter;
    CHECK(!validTurnOver(frame));
    frame.to = kEveryStation;
    CHECK(!validTurnOver(frame));
}

// The transmitter refuses what no receiver would take, rather than key it.
ULTRA_TEST(aTurnOverNobodyWouldReadIsNotSent) {
    const auto sent = [](const TurnOver& turn, StationHash to = kGrantee) {
        ControlFrame frame = frameOf(turn);
        frame.to = to;
        CHECK(validTurnOver(frame) == validCallFrame(frame));
        return validTurnOver(frame);
    };
    const auto with = [](auto field, auto value) {
        TurnOver turn = kGrant;
        turn.*field = value;
        return turn;
    };
    CHECK(sent(kGrant) && sent(with(&TurnOver::word, TurnWord::Empty)));
    CHECK(!sent(with(&TurnOver::word, static_cast<TurnWord>(2))));
    CHECK(!sent(with(&TurnOver::turn, std::uint16_t{0})));
    CHECK(!sent(with(&TurnOver::attempt, std::uint8_t{0})));
    CHECK(!sent(with(&TurnOver::rung, kNoRung)));
    CHECK(!sent(with(&TurnOver::deaf_after_ms, std::uint16_t{kMaxDeafMs + 1})));
    CHECK(!sent(kGrant, kGranter));
}

// A block sealed in one turn of a call fails in every other, 255 to 256 included, and turn 0's
// keys are the call's.
ULTRA_TEST(everyTurnHasItsOwnKeys) {
    constexpr std::uint16_t kSeq = 7;
    const std::uint32_t pair = pairKey(kGranter, kGrantee);
    CHECK(turnPairKey(pair, 0) == pair);
    std::set<std::uint32_t> data;
    std::set<std::uint32_t> acks;
    constexpr std::uint16_t kTurns = 600;
    for (std::uint16_t turn = 0; turn < kTurns; ++turn) {
        const std::uint32_t key = turnPairKey(pair, turn);
        data.insert(dataKey(key, kSeq));
        acks.insert(ackKey(key, kSeq) & 0xFFFFFFU);
    }
    CHECK(data.size() == kTurns && acks.size() == kTurns);
    const std::uint32_t now = ackKey(turnPairKey(pair, 256), kSeq);
    const std::uint32_t before = ackKey(turnPairKey(pair, 255), kSeq);
    const auto block = sealAck(AckWord{}, now);
    CHECK(ackAccepts(block, &now) && !ackAccepts(block, &before));
}

}  // namespace ultra::wire
