// What a listener takes for a block without its key, and the blocks it keeps for a late one.

#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "check.hpp"
#include "monitor/block_judge.hpp"
#include "monitor/key_ring.hpp"
#include "rx/data_shape.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::monitor {

namespace {

constexpr std::uint32_t kPair = 0x12345678;
constexpr std::uint16_t kSeq = 7;
constexpr RungCode kRung{6};

std::vector<std::uint8_t> sealed(std::span<const std::uint8_t> content, std::uint32_t key) {
    std::vector<std::uint8_t> block(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, key, block);
    return block;
}

wire::ControlFrame burstHead() {
    return {.seq = kSeq,
            .from = {100},
            .to = {200},
            .body = wire::CallBurst{
                .frames = 2, .rung = kRung, .deaf_after_ms = 100, .payload_bytes = 600}};
}

std::vector<std::uint8_t> headBlock() {
    const wire::ControlFrame frame = burstHead();
    std::vector<std::uint8_t> content(wire::controlContentBytes(frame.body));
    wire::packControl(frame, content);
    return sealed(content, kPair);
}

fec::CodeSpec dataCode() {
    return rx::dataShapeOf(*rungOfCode(kRung)).code;
}

std::vector<std::uint8_t> dataBlock(std::uint16_t seq) {
    std::vector<std::uint8_t> content(wire::contentBytes(dataCode().info_bits / 8));
    const std::vector<std::uint8_t> payload(wire::dataCapacityBytes(content.size()), 0x5A);
    wire::packData({.seq = seq, .offset = 0, .from_origin = 0, .move_epoch = 0}, payload, content);
    return sealed(content, wire::dataKey(kPair, kSeq));
}

std::function<bool(std::uint32_t)> sealedWith(std::uint32_t key) {
    return [key](std::uint32_t k) { return k == key; };
}

}  // namespace

// A call request is taken once the decoder gives it twice running, and its members then open under
// the key it shows, before any ring holds it.
ULTRA_TEST(aCallRequestIsTakenWhenItStands) {
    const KeyRing keys;
    BlockJudge judge(Band::Wide, keys);
    const std::vector<std::uint8_t> head = headBlock();
    std::vector<std::uint8_t> wrong = head;
    wrong.back() ^= 1U;  // another key, the same frame: a block still moving
    CHECK(!judge.openHead(head));
    CHECK(!judge.openHead(wrong));
    CHECK(!judge.openHead(head));
    const std::optional<rx::FirstBurst> burst = judge.openHead(head);
    CHECK(burst && burst->from == wire::StationHash{100} && burst->descriptor.frames == 2);
    if (!burst) return;
    CHECK(burst->accepts(dataBlock(0), dataCode()));
    CHECK(judge.openHead(head).has_value());  // asked again of the same block, the same answer
    CHECK(judge.takeSettled().empty());
}

// DATA no key opens is never accepted; a block that stands is set aside once, and a late key opens
// it, and only what it sealed.
ULTRA_TEST(dataWithoutAKeyWaitsForOne) {
    const KeyRing keys;
    BlockJudge judge(Band::Wide, keys);
    const std::vector<std::uint8_t> block = dataBlock(0);
    std::vector<std::uint8_t> wrong = dataBlock(1);
    wrong[40] ^= 8U;
    for (int pass = 0; pass < 3; ++pass)
        CHECK(!judge.accepts(block, dataCode()));
    for (int pass = 0; pass < 3; ++pass)
        CHECK(!judge.accepts(wrong, dataCode()));
    const auto settled = judge.takeSettled();
    CHECK(settled.size() == 2);
    UnopenedBlocks held;
    for (const auto& info : settled) {
        CHECK(held.hold(info, 48'000));
        CHECK(!held.hold(info, 48'000));
    }
    CHECK(held.bytes() == 2 * block.size());
    CHECK(held.open(sealedWith(wire::dataKey(kPair, kSeq + 1))).empty());
    const auto opened = held.open(sealedWith(wire::dataKey(kPair, kSeq)));
    CHECK(opened.size() == 1 && opened.front().info == block && opened.front().at == 48'000);
    CHECK(held.bytes() == block.size());
}

ULTRA_TEST(theBlocksHeldAreBounded) {
    UnopenedBlocks held;
    std::vector<std::uint8_t> block(1000);
    for (std::uint32_t i = 0; i < 1500; ++i) {
        block[0] = static_cast<std::uint8_t>(i);
        block[1] = static_cast<std::uint8_t>(i >> 8U);
        held.hold(block, 0);
    }
    CHECK(held.bytes() == UnopenedBlocks::kMaxBytes);
}

}  // namespace ultra::monitor
