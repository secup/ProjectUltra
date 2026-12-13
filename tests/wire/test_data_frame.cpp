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

constexpr DataHeader kHeader{.seq = 0xBEEF,
                             .index = 3,
                             .count = 5,
                             .last_of_turn = true,
                             .epoch_rebase = false,
                             .move_epoch = 2};

std::vector<std::uint8_t> packed(const DataHeader& header, const std::vector<std::uint8_t>& payload,
                                 std::size_t content_bytes) {
    std::vector<std::uint8_t> content(content_bytes);
    packData(header, payload, content);
    return content;
}

bool sameHeader(const DataHeader& a, const DataHeader& b) {
    return a.seq == b.seq && a.index == b.index && a.count == b.count &&
           a.last_of_turn == b.last_of_turn && a.epoch_rebase == b.epoch_rebase &&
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
    const std::vector<std::uint8_t> expected = {0x85, 0xbe, 0xef, 0x34, 0x00,
                                                0x80, 0x01, 0x80, 0x00, 0x00};
    CHECK(packed(kHeader, {0x00, 0x80, 0x01}, 10) == expected);
    CHECK(roundTrips(kHeader, {0x00, 0x80, 0x01}, 10));
}

ULTRA_TEST(everyHeaderFieldRoundTrips) {
    const std::vector<std::uint8_t> payload = {1, 2, 3};
    for (int count = 1; count <= 16; ++count) {
        for (int index = 0; index < count; ++index) {
            DataHeader header = kHeader;
            header.count = static_cast<std::uint8_t>(count);
            header.index = static_cast<std::uint8_t>(index);
            header.move_epoch = static_cast<std::uint8_t>(index % 4);
            header.last_of_turn = index % 2 == 0;
            header.epoch_rebase = index % 3 == 0;
            header.seq = static_cast<std::uint16_t>(0xFFFF - index * 4099);
            CHECK(roundTrips(header, payload, 12));
        }
    }
}

// Full and partial at every payload length, payloads ending in zeros and in 0x80 included.
ULTRA_TEST(everyPayloadLengthRoundTrips) {
    constexpr std::size_t kContent = 60;
    for (std::size_t length = 0; length <= dataCapacityBytes(kContent); ++length) {
        for (const std::uint8_t fill : {std::uint8_t{0x00}, std::uint8_t{0x80}, std::uint8_t{0x5A}})
            CHECK(roundTrips(kHeader, std::vector<std::uint8_t>(length, fill), kContent));
    }
    CHECK(dataCapacityBytes(kContent) == 56);
    CHECK(roundTrips(kHeader, {}, kDataHeaderBytes));  // no room for a payload: full, empty
}

ULTRA_TEST(aMalformedFrameIsRefused) {
    const std::vector<std::uint8_t> good = packed(kHeader, {0x00, 0x80, 0x01}, 10);
    CHECK(parseData(good).has_value());
    CHECK(!parseData(std::span(good).first(kDataHeaderBytes - 1)));  // shorter than its header
    for (const std::uint8_t bit : {std::uint8_t{0x08}, std::uint8_t{0x10}, std::uint8_t{0x20}}) {
        auto reserved = good;
        reserved[0] = static_cast<std::uint8_t>(reserved[0] | bit);
        CHECK(!parseData(reserved));
    }
    auto index = good;
    index[3] = 0x44;  // index 4 of 5 is fine; index 5 of 5 is not
    CHECK(parseData(index).has_value());
    index[3] = 0x54;
    CHECK(!parseData(index));
    auto no_mark = good;
    no_mark[7] = 0x00;  // the payload's own 0x01 is then its last nonzero byte
    CHECK(!parseData(no_mark));
    auto all_zero = packed(kHeader, {}, 10);
    std::fill(all_zero.begin() + kDataHeaderBytes, all_zero.end(), std::uint8_t{0});
    CHECK(!parseData(all_zero));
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
