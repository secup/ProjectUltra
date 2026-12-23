// The data frame's content and its call key. Vectors pinned from an independent Python
// implementation.

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

constexpr DataHeader kHeader{.seq = 0xBEEF, .offset = 0x123456, .from_origin = 19, .move_epoch = 2};

std::vector<std::uint8_t> packed(const DataHeader& header, const std::vector<std::uint8_t>& payload,
                                 std::size_t content_bytes) {
    std::vector<std::uint8_t> content(content_bytes);
    packData(header, payload, content);
    return content;
}

bool sameHeader(const DataHeader& a, const DataHeader& b) {
    return a.seq == b.seq && a.offset == b.offset && a.from_origin == b.from_origin &&
           a.move_epoch == b.move_epoch;
}

bool roundTrips(const DataHeader& header, const std::vector<std::uint8_t>& payload,
                std::size_t content_bytes) {
    const std::vector<std::uint8_t> content = packed(header, payload, content_bytes);
    const auto frame = parseData(content);
    return frame && sameHeader(frame->header, header) &&
           std::vector<std::uint8_t>(frame->payload.begin(), frame->payload.end()) == payload;
}

}  // namespace

// A partial frame: its payload holds a zero and a 0x80 of its own, then the mark and zeros.
ULTRA_TEST(aPackedFrameMatchesThePinnedVector) {
    const std::vector<std::uint8_t> expected = {0xb3, 0xbe, 0xef, 0x12, 0x34, 0x56, 0x00,
                                                0x80, 0x01, 0x80, 0x00, 0x00, 0x00};
    CHECK(packed(kHeader, {0x00, 0x80, 0x01}, 13) == expected);
    CHECK(roundTrips(kHeader, {0x00, 0x80, 0x01}, 13));
}

ULTRA_TEST(everyHeaderFieldRoundTrips) {
    const std::vector<std::uint8_t> payload = {1, 2, 3};
    for (int n = 0; n < 64; ++n) {
        DataHeader header = kHeader;
        header.move_epoch = static_cast<std::uint8_t>(n % 4);
        header.from_origin = static_cast<std::uint8_t>(n % 32);
        header.seq = static_cast<std::uint16_t>(0xFFFF - n * 1031);
        header.offset = static_cast<std::uint32_t>(n * 262139) % (kStreamLimit - 3);
        CHECK(roundTrips(header, payload, 12));
    }
}

// The distance counts across the seq wrap and saturates: past 30 a frame says only that its epoch
// started further back.
ULTRA_TEST(theDistanceFromTheEpochsStartSaturates) {
    for (const std::uint16_t origin : {std::uint16_t{0}, std::uint16_t{65530}})
        for (unsigned ahead = 0; ahead < 70; ++ahead)
            CHECK(fromOrigin(static_cast<std::uint16_t>(origin + ahead), origin) ==
                  std::min(ahead, 31U));
    CHECK(fromOrigin(0, 1) == kFarFromOrigin);
}

// Full and partial at every payload length, payloads ending in zeros and in 0x80 included.
ULTRA_TEST(everyPayloadLengthRoundTrips) {
    constexpr std::size_t kContent = 60;
    for (std::size_t length = 0; length <= dataCapacityBytes(kContent); ++length) {
        for (const std::uint8_t fill : {std::uint8_t{0x00}, std::uint8_t{0x80}, std::uint8_t{0x5A}})
            CHECK(roundTrips(kHeader, std::vector<std::uint8_t>(length, fill), kContent));
    }
    CHECK(dataCapacityBytes(kContent) == 54);
    CHECK(roundTrips(kHeader, {}, kDataHeaderBytes));  // no room for a payload: full, empty
}

ULTRA_TEST(aMalformedFrameIsRefused) {
    const std::vector<std::uint8_t> good = packed(kHeader, {0x00, 0x80, 0x01}, 13);
    CHECK(parseData(good).has_value());
    CHECK(!parseData(std::span(good).first(kDataHeaderBytes - 1)));  // shorter than its header
    auto no_mark = good;
    no_mark[9] = 0x00;  // the payload's own 0x01 is then its last nonzero byte
    CHECK(!parseData(no_mark));
    auto all_zero = packed(kHeader, {}, 13);
    std::fill(all_zero.begin() + kDataHeaderBytes, all_zero.end(), std::uint8_t{0});
    CHECK(!parseData(all_zero));
}

// The offset's 24 bits (S2): its two ends round trip, and a frame whose interval passes them is
// refused (the sender never makes one; a false CRC pass may).
ULTRA_TEST(theStreamOffsetIsBoundedAt24Bits) {
    DataHeader header = kHeader;
    header.offset = 0;
    CHECK(roundTrips(header, {1, 2, 3}, 12));
    header.offset = kStreamLimit - 3;  // the last three bytes of the stream
    CHECK(roundTrips(header, {1, 2, 3}, 9));
    header.offset = kStreamLimit - 1;
    CHECK(roundTrips(header, {7}, 7));
    header.offset = kStreamLimit - 2;
    auto over = packed(header, {1, 2}, 8);
    over[3] = over[4] = over[5] = 0xFF;  // the same two bytes at 2^24 - 1: one past the limit
    CHECK(!parseData(over));
}

// A call's data frames are sealed with its dataKey: another call between the same stations, the
// other direction, and the call's ACK key all refuse them.
ULTRA_TEST(aDataFrameIsSealedWithItsCallsKey) {
    CHECK(dataKey(0x12345678U, 0x1234) == 0x81AA7CB7U);
    CHECK(ackKey(0x12345678U, 0x1234) == 0x77069701U);  // the same mixing, another domain
    const std::uint32_t pair = pairKey(StationHash{0x123456}, StationHash{0x654321});
    const std::uint32_t key = dataKey(pair, 0x0100);
    const std::vector<std::uint8_t> content = packed(kHeader, {1, 2, 3}, 20);
    std::vector<std::uint8_t> block(content.size() + kCrcBytes);
    sealInfoBlock(content, key, block);
    CHECK(infoBlockAccepts(block, &key));
    for (const std::uint32_t other :
         {dataKey(pair, 0x0101),
          dataKey(pairKey(StationHash{0x654321}, StationHash{0x123456}), 0x0100),
          ackKey(pair, 0x0100), pair})
        CHECK(!infoBlockAccepts(block, &other));
}

}  // namespace ultra::wire
