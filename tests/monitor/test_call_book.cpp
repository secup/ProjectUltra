// The calls a listener follows: which one a frame belongs to, and what they may hold.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "check.hpp"
#include "link/item_header.hpp"
#include "monitor/call_book.hpp"
#include "wire/data_frame.hpp"

namespace ultra::monitor {

namespace {

constexpr wire::StationHash kCaller{0x123456};
constexpr wire::StationHash kCallee{0x654321};

PathKey keyOf(std::uint16_t seq, std::uint16_t turn = 0) {
    return {.call = {kCaller, kCallee, seq},
            .from_caller = true,
            .pair = 1,
            .turn = turn,
            .proven = true};
}

}  // namespace

// Behind a silence longer than a station would wait a descriptor names both ends and no call. What
// it opened is the old call's once a frame names that, another call's where it names another.
ULTRA_TEST(aCallGivenUpForLostGoesOnOrMakesWay) {
    for (const std::uint16_t seq : {std::uint16_t{7}, std::uint16_t{8}}) {
        CallBook book;
        const CallNumber first = book.of(keyOf(7), Band::Wide, 0).record.number;
        CallRecord& lost = book.find(first)->record;
        lost.end = CallEnd::Lost;
        CallRecord& since = book.ofBurst(kCallee, kCaller, Band::Wide, 1000).record;
        const CallNumber unknown = since.number;
        since.frames_missed = 2;
        CHECK(unknown != first && book.ofSeq(kCaller, kCallee, 9) == nullptr);
        CHECK(book.calls().size() == 2);
        const CallNumber heard = book.of(keyOf(seq), Band::Wide, 2000).record.number;
        const std::vector<CallBook::Resumed> resumed = book.takeResumed();
        CHECK(heard == (seq == 7 ? first : unknown));
        CHECK(resumed.size() == (seq == 7 ? 1 : 0) && book.calls().size() == 2 - resumed.size());
        CHECK(book.find(first)->record.frames_missed == (seq == 7 ? 2 : 0));
        if (seq == 7)
            CHECK(resumed.front().was == unknown && book.between(kCaller, kCallee) == nullptr);
        if (seq == 8) CHECK(book.find(first)->record.end == CallEnd::Lost);
    }
}

// However long one call goes on, what its streams hold is bounded; the one being read stays.
ULTRA_TEST(whatTheCallsHoldIsBounded) {
    // The start of one item as long as a stream can be.
    std::vector<std::uint8_t> bytes(wire::kStreamLimit - 1000);
    link::item::putBigEndian(wire::kStreamLimit - 1000, bytes);
    CallBook book;
    for (std::uint16_t turn = 0; turn < 5; ++turn) {
        const PathKey key = keyOf(7, turn);
        Call& call = book.of(key, Band::Wide, turn);
        const wire::DataFrame frame{
            .header = {.seq = 0, .offset = 0, .from_origin = 0, .move_epoch = 0}, .payload = bytes};
        CHECK(!book.place(call, key, frame).again);
        CHECK(book.place(call, key, frame).again);
        CHECK(book.heldBytes() <= CallBook::kMaxHeldBytes && book.heldBytes() >= bytes.size());
        CHECK(call.streams.back().heldBytes() == bytes.size());
    }
    const CallRecord& told = book.calls().front().record;
    CHECK(told.streams.size() == 5 && told.streams.front().held == bytes.size());
}

}  // namespace ultra::monitor
