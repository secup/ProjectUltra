// The known bits of a block hold for every block sealed from a content that agrees with them.

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <variant>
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

ULTRA_TEST(theCrcIsNeverPinned) {
    // A Connect retry repeats the first: every content bit is known, and the CRC is still left
    // to the decode - pinned, it would check nothing.
    ControlFrame connect{};
    connect.seq = 77;
    connect.from = hashCallsign(callsignOf("VE2ABC"));
    connect.to = hashCallsign(callsignOf("W1AW"));
    connect.body = Connect{callsignOf("VE2ABC"), robustWaveformMask(), kNoRung, 0, 500, 0x1234};
    std::vector<std::uint8_t> content(kLongContentBytes);
    packControl(connect, content);
    const std::vector<std::uint8_t> all(content.size(), 0xFF);
    const KnownBits known = knownBlock(content, all, pairKey(connect.from, connect.to));
    CHECK(knownCount(known) == static_cast<int>(8 * kLongContentBytes));
    CHECK(agrees(sealedFrame(connect), known));
    CHECK(std::all_of(known.mask.end() - static_cast<std::ptrdiff_t>(kCrcBytes), known.mask.end(),
                      [](std::uint8_t m) { return m == 0; }));
    // Only the kind and destination are known at first contact. A different size still matches
    // those bits, but a retry of the same request must repeat the size.
    std::vector<std::uint8_t> mask(content.size(), 0);
    mask[0] = mask[6] = mask[7] = mask[8] = 0xff;
    const KnownBits first = knownBlock(content, mask, pairKey(connect.from, connect.to));
    CHECK(knownCount(first) == 32);
    std::get<Connect>(connect.body).payload_bytes = 0xffff;
    CHECK(agrees(sealedFrame(connect), first));
    CHECK(!agrees(sealedFrame(connect), known));
}

ULTRA_TEST(aKnownHeadKeepsItsBitsWhateverTheBody) {
    // A descriptor whose receiver knows both stations knows its head (kind, seq 0, both hashes):
    // 72 bits, true of every descriptor body (Codex on #135).
    std::uint64_t rng = 0x5EED;
    const StationHash from = hashCallsign(callsignOf("VE2ABC"));
    const StationHash to = hashCallsign(callsignOf("W1AW"));
    const auto descriptor = [&](std::uint64_t& r) {
        const Descriptor d{static_cast<std::uint8_t>(1 + splitmix64Next(r) % 16),
                           static_cast<std::uint8_t>(1 + splitmix64Next(r) % 8),
                           RungCode{static_cast<std::uint8_t>(splitmix64Next(r) % 13)},
                           splitmix64Next(r) % 2 == 0,
                           static_cast<std::uint16_t>(splitmix64Next(r) % 8192),
                           static_cast<std::uint8_t>(splitmix64Next(r) % 4)};
        return ControlFrame{0, from, to, d};
    };
    const ControlFrame first = descriptor(rng);
    std::vector<std::uint8_t> content(controlContentBytes(first.body));
    packControl(first, content);
    std::vector<std::uint8_t> mask(content.size(), 0);
    std::fill_n(mask.begin(), kHeadBytes, std::uint8_t{0xFF});
    const KnownBits known = knownBlock(content, mask, pairKey(from, to));
    CHECK(knownCount(known) == static_cast<int>(8 * kHeadBytes));
    bool all_agree = true;
    for (int i = 0; i < 500; ++i)
        all_agree = all_agree && agrees(sealedFrame(descriptor(rng)), known);
    CHECK(all_agree);
}

ULTRA_TEST(anUnknownHeadBitLeavesTheBodyUnknown) {
    // The body's whitening is keyed by the head: with one head bit unknown, a body bit pinned
    // under the template's head would pin the wrong value on every other head. Only the head's
    // other known bits stay.
    std::uint64_t rng = 0xBEEF;
    const ControlFrame answer = randomAnswer(77, rng);
    std::vector<std::uint8_t> content(kLongContentBytes);
    packControl(answer, content);
    std::vector<std::uint8_t> mask(content.size(), 0xFF);
    mask[2] = 0xFE;  // the seq's lowest bit
    const KnownBits known = knownBlock(content, mask, pairKey(answer.from, answer.to));
    CHECK(knownCount(known) == static_cast<int>(8 * kHeadBytes) - 1);
    // Both seqs the template allows agree with it.
    CHECK(agrees(sealedFrame(answer), known));
    ControlFrame other = answer;
    other.seq = 76;
    CHECK(agrees(sealedFrame(other), known));
}

}  // namespace ultra::wire
