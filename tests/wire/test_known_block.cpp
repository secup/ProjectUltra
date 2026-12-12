// The known bits of a block hold for every block sealed from a content that agrees with them.

#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/known_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

Callsign callsignOf(const char* text) {
    return makeCallsign(text).value_or(Callsign{});
}

std::vector<std::uint8_t> sealedFrame(const ControlFrame& frame) {
    std::vector<std::uint8_t> content(controlContentBytes(frame.body));
    packControl(frame, content);
    std::vector<std::uint8_t> block(content.size() + kCrcBytes);
    sealInfoBlock(content, pairKey(frame.from, frame.to), block);
    return block;
}

// Whether `block` has every known bit's value.
bool agrees(const std::vector<std::uint8_t>& block, const KnownBits& known) {
    for (std::size_t i = 0; i < block.size(); ++i)
        if ((block[i] & known.mask[i]) != known.values[i]) return false;
    return true;
}

int knownCount(const KnownBits& known) {
    int bits = 0;
    for (const std::uint8_t m : known.mask)
        bits += std::popcount(m);
    return bits;
}

// A ConnectAck from W1AW to VE2ABC, its five fields drawn at random within their ranges.
ControlFrame randomAnswer(std::uint16_t seq, std::uint64_t& rng) {
    ConnectAck ack{};
    ack.answerer = callsignOf("W1AW");
    ack.rung = RungCode{static_cast<std::uint8_t>(splitmix64Next(rng) % (kMaxRungCode + 1))};
    ack.codewords = static_cast<std::uint8_t>(splitmix64Next(rng));
    ack.selection_snr_db = -20.0F + 0.25F * static_cast<float>(splitmix64Next(rng) % 256);
    ack.channel = static_cast<ChannelVerdict>(splitmix64Next(rng) % 4);
    ack.deaf_after_ms = static_cast<std::uint16_t>(10 * (splitmix64Next(rng) % 256));
    return ControlFrame{seq, hashCallsign(ack.answerer), hashCallsign(callsignOf("VE2ABC")), ack};
}

}  // namespace

ULTRA_TEST(aCallerKnows248BitsOfItsAnswer) {
    // 31 of the 36 content bytes: all but the five fields; the CRC hangs on them.
    const KnownBits known =
        knownConnectAck(0x1234, callsignOf("W1AW"), hashCallsign(callsignOf("VE2ABC")));
    CHECK(known.values.size() == kLongContentBytes + kCrcBytes);
    CHECK(knownCount(known) == 248);
}

ULTRA_TEST(theKnownBitsHoldForEveryAnswer) {
    const KnownBits known =
        knownConnectAck(0x1234, callsignOf("W1AW"), hashCallsign(callsignOf("VE2ABC")));
    std::uint64_t rng = 5;
    for (int trial = 0; trial < 2000; ++trial) {
        const ControlFrame answer = randomAnswer(0x1234, rng);
        CHECK(agrees(sealedFrame(answer), known));
    }
}

ULTRA_TEST(anotherCallsAnswerBreaksThem) {
    // Another seq, another answerer, or an answer to another station: some known bit differs.
    const KnownBits known =
        knownConnectAck(0x1234, callsignOf("W1AW"), hashCallsign(callsignOf("VE2ABC")));
    std::uint64_t rng = 6;
    const ControlFrame other_seq = randomAnswer(0x1235, rng);
    CHECK(!agrees(sealedFrame(other_seq), known));
    ControlFrame other_to = randomAnswer(0x1234, rng);
    other_to.to = hashCallsign(callsignOf("K1ABC"));
    CHECK(!agrees(sealedFrame(other_to), known));
    ControlFrame other_from = randomAnswer(0x1234, rng);
    std::get<ConnectAck>(other_from.body).answerer = callsignOf("N0CALL");
    other_from.from = hashCallsign(callsignOf("N0CALL"));
    CHECK(!agrees(sealedFrame(other_from), known));
}

ULTRA_TEST(aWhollyKnownContentKnowsItsCrc) {
    // A Connect retry repeats the first: every bit, the CRC included, is the sealed block's.
    ControlFrame connect{};
    connect.seq = 77;
    connect.from = hashCallsign(callsignOf("VE2ABC"));
    connect.to = hashCallsign(callsignOf("W1AW"));
    connect.body = Connect{callsignOf("VE2ABC"), 3, kNoRung, 0, 500};
    std::vector<std::uint8_t> content(kLongContentBytes);
    packControl(connect, content);
    const std::vector<std::uint8_t> all(content.size(), 0xFF);
    const KnownBits known = knownBlock(content, all, pairKey(connect.from, connect.to));
    CHECK(knownCount(known) == static_cast<int>(8 * (kLongContentBytes + kCrcBytes)));
    CHECK(known.values == sealedFrame(connect));
    // One unknown content bit, and the CRC is unknown too.
    std::vector<std::uint8_t> one = all;
    one[20] = 0x7F;
    const KnownBits partial = knownBlock(content, one, pairKey(connect.from, connect.to));
    CHECK(knownCount(partial) == static_cast<int>(8 * kLongContentBytes - 1));
    CHECK(agrees(sealedFrame(connect), partial));
}

}  // namespace ultra::wire
