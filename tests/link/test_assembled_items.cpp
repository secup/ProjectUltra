// Finite streams are judged at burst boundaries, with one delivery per logical item
// (docs/design/link.md, The stream).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>
#include <vector>

#include "check.hpp"
#include "link/callsign_item.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/item_header.hpp"
#include "link/queued_content.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::link {
namespace {

using Bytes = std::vector<std::uint8_t>;
using Status = FileAssembler::Status;
constexpr auto kSaturated = std::numeric_limits<std::uint16_t>::max();

Bytes join(std::span<const std::uint8_t> first, std::span<const std::uint8_t> second) {
    Bytes both(first.size() + second.size());
    const auto middle = std::ranges::copy(first, both.begin()).out;
    std::ranges::copy(second, middle);
    return both;
}

// Build receiver inputs even when the sender refuses that type or name.
Bytes metadataRecord(const Bytes& body) {
    Bytes header(kFileHeaderBytes);
    item::seal(header, item::kMetadataKind, body);
    return join(header, body);
}

void rejects(const Bytes& stream) {
    FileAssembler sink(wire::kNoStation, wire::announcedPayloadBytes(stream.size()));
    sink.add(0, stream);
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Corrupt);
    sink.add(0, stream);
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Corrupt);
}

void enqueue(ContentQueue& queue, const ItemMetadata& metadata, const Bytes& bytes) {
    auto content = encodeItem(metadata, bytes);
    CHECK(content.has_value());
    if (content) CHECK(queue.push(std::move(*content)));
}

void checkItem(const DeliveredItem& item, const ItemMetadata& metadata, const Bytes& original,
               std::size_t end) {
    CHECK(item.metadata.type == metadata.type && item.metadata.name == metadata.name);
    CHECK(item.bytes == original && item.end == end);
}

}  // namespace

ULTRA_TEST(oneFilledHoleReleasesTheShortCallsItemsInReceiptOrder) {
    const auto caller = wire::makeCallsign("VE2ABC");
    CHECK(caller.has_value());
    if (!caller) return;
    const Bytes original(4096, 'A');
    const ItemMetadata file{ContentType::File, "test.bin"};
    const ItemMetadata opaque{ContentType::Opaque, ""};
    ContentQueue queue;
    enqueue(queue, file, original);
    enqueue(queue, {}, {'Q'});
    enqueue(queue, opaque, {});
    const auto batch = queue.take();
    CHECK(batch.ends.size() == 3 && batch.stream.bytes.size() < original.size());
    if (batch.ends.size() != 3) return;
    const auto stream = join(encodeCallsignItem(*caller), batch.stream.bytes);
    const auto input = std::span(stream);
    FileAssembler sink(wire::hashCallsign(*caller), wire::announcedPayloadBytes(input.size()));
    // Hold all but the last callsign byte, including every content record.
    sink.add(kCallsignItemBytes, input.subspan(kCallsignItemBytes));
    sink.add(0, input.first(kCallsignItemBytes - 1));
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Receiving && !sink.caller());
    sink.add(kCallsignItemBytes - 2, input.subspan(kCallsignItemBytes - 2, 4));
    const auto items = sink.finishBurst();
    CHECK(sink.caller() == caller && sink.status() == Status::Complete);
    CHECK(items.size() == 3);
    if (items.size() != 3) return;
    checkItem(items[0], file, original, kCallsignItemBytes + batch.ends[0]);
    checkItem(items[1], {}, {'Q'}, kCallsignItemBytes + batch.ends[1]);
    checkItem(items[2], opaque, {}, stream.size());
    sink.add(0, input);
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Complete);
}

ULTRA_TEST(metadataWaitsForItsContentEvenAcrossBursts) {
    const auto header = metadataRecord({0, 1, 'x'});
    const auto message = link_fixture::encodedFile(Bytes{'a'}).bytes;
    const auto both = join(header, message);
    FileAssembler sink(wire::kNoStation, wire::announcedPayloadBytes(both.size()));
    sink.add(0, header);
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Receiving);
    sink.add(0, std::span(both).first(both.size() - 1));
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Receiving);
    sink.add(static_cast<std::uint32_t>(header.size()), message);
    const auto items = sink.finishBurst();
    CHECK(items.size() == 1 && sink.status() == Status::Complete);
    if (!items.empty()) checkItem(items.front(), {ContentType::Message, "x"}, {'a'}, both.size());
}

ULTRA_TEST(metadataRequiresOneValidDescriptionFollowedByContent) {
    const auto header = metadataRecord({1, 1, 'x'});
    const auto plain = link_fixture::encodedFile(Bytes{'b'}).bytes;
    const auto caller = wire::makeCallsign("VE2ABC");
    CHECK(caller.has_value());
    if (!caller) return;
    rejects(header);
    rejects(join(header, join(header, plain)));
    rejects(join(header, join(encodeCallsignItem(*caller), plain)));
    rejects(join(metadataRecord({1, 1, '/'}), plain));
    rejects(join(metadataRecord({1, 0}), plain));
    rejects(join(metadataRecord({3, 0}), plain));
    auto damaged = header;
    damaged[4] ^= 1;  // valid type and name, wrong metadata CRC
    rejects(join(damaged, plain));
    auto compressed = header;
    compressed.front() |= 0x80;
    rejects(join(compressed, plain));
}

ULTRA_TEST(aLaterFailureWithholdsOnlyItemsCompletedInItsOwnBurst) {
    const auto first = link_fixture::encodedFile(Bytes{'a'}).bytes;
    const auto last = link_fixture::encodedFile(Bytes(4096, 'B')).bytes;
    auto bad = last;
    bad.back() ^= 1;
    const auto offset = static_cast<std::uint32_t>(first.size());
    const auto count = wire::announcedPayloadBytes(first.size() + last.size());
    for (const bool separate : {false, true}) {
        FileAssembler sink(wire::kNoStation, count);
        sink.add(0, first);
        if (separate) {
            const auto items = sink.finishBurst();
            CHECK(items.size() == 1 && sink.status() == Status::Receiving);
            if (!items.empty()) checkItem(items.front(), {}, {'a'}, offset);
        }
        sink.add(offset, bad);
        CHECK(sink.finishBurst().empty() && sink.status() == Status::Corrupt);
        sink.add(0, join(first, last));
        CHECK(sink.finishBurst().empty() && sink.status() == Status::Corrupt);
    }
    rejects(join(first, bad));
}

ULTRA_TEST(aRecutCrossingADeliveredItemMustMatchItAndNeverDeliversItTwice) {
    const auto first = link_fixture::encodedFile(Bytes{'a'}).bytes;
    const auto stream = join(first, link_fixture::encodedFile(Bytes{'b'}).bytes);
    const auto overlap = static_cast<std::uint32_t>(first.size() - 1);
    FileAssembler sink(wire::kNoStation, wire::announcedPayloadBytes(stream.size()));
    sink.add(0, first);
    CHECK(sink.finishBurst().size() == 1);
    sink.add(overlap, std::span(stream).subspan(overlap));
    const auto items = sink.finishBurst();
    CHECK(items.size() == 1 && sink.status() == Status::Complete);
    if (!items.empty()) checkItem(items.front(), {}, {'b'}, stream.size());
    sink.add(overlap, Bytes{'x'});
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Corrupt);
    sink.add(0, stream);
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Corrupt);
}

// The last item is already held when the first burst ends. It belongs to the verdict
// of the burst that fills the hole and proves its boundary.
ULTRA_TEST(aHoleInTheMiddleDefersJudgementOfTheLaterItem) {
    const auto first = link_fixture::encodedFile(Bytes{'a'}).bytes;
    const auto middle = link_fixture::encodedFile(Bytes{'b'}).bytes;
    const auto prefix = join(first, middle);
    for (const bool damaged : {false, true}) {
        auto tail = link_fixture::encodedFile(Bytes{'c'}).bytes;
        if (damaged) tail.back() ^= 1;
        const auto count = wire::announcedPayloadBytes(prefix.size() + tail.size());
        FileAssembler sink(wire::kNoStation, count);
        sink.add(0, std::span(prefix).first(prefix.size() - 1));
        sink.add(static_cast<std::uint32_t>(prefix.size()), tail);
        const auto early = sink.finishBurst();
        CHECK(early.size() == 1 && sink.status() == Status::Receiving);
        if (!early.empty()) checkItem(early.front(), {}, {'a'}, first.size());
        sink.add(static_cast<std::uint32_t>(first.size()), middle);
        const auto late = sink.finishBurst();
        if (damaged) {
            CHECK(late.empty() && sink.status() == Status::Corrupt);
            continue;
        }
        CHECK(late.size() == 2 && sink.status() == Status::Complete);
        if (late.size() != 2) continue;
        checkItem(late[0], {}, {'b'}, prefix.size());
        checkItem(late[1], {}, {'c'}, count);
    }
}

ULTRA_TEST(anExactPromiseBoundsEveryByteAndZeroAcceptsOnlyOneRecord) {
    const auto first = link_fixture::encodedFile(Bytes{'a'}).bytes;
    const auto both = join(first, first);
    FileAssembler too_short(wire::kNoStation, wire::announcedPayloadBytes(both.size() - 1));
    // Every byte fits the promise but the second record's header points one byte past it.
    too_short.add(0, std::span(both).first(both.size() - 1));
    CHECK(too_short.finishBurst().empty() && too_short.status() == Status::Corrupt);
    FileAssembler no_room(wire::kNoStation, wire::announcedPayloadBytes(first.size() + 1));
    no_room.add(0, first);
    CHECK(no_room.finishBurst().empty() && no_room.status() == Status::Corrupt);
    FileAssembler past_end(wire::kNoStation, wire::announcedPayloadBytes(first.size()));
    past_end.add(static_cast<std::uint32_t>(first.size()), Bytes{0});
    CHECK(past_end.finishBurst().empty() && past_end.status() == Status::Corrupt);
    FileAssembler unknown(wire::kNoStation, 0);
    unknown.add(0, first);
    CHECK(unknown.finishBurst().size() == 1 && unknown.status() == Status::Complete);
    unknown.add(static_cast<std::uint32_t>(first.size()), first);
    CHECK(unknown.finishBurst().empty() && unknown.status() == Status::Corrupt);
    FileAssembler together(wire::kNoStation, 0);
    together.add(0, both);
    CHECK(together.finishBurst().empty() && together.status() == Status::Corrupt);
}

// A later turn's stream: items follow one another, each burst's released with it, and what comes
// after a complete item opens it again.
ULTRA_TEST(anOpenStreamTakesItemsOneAfterAnother) {
    const auto first = link_fixture::encodedFile(Bytes{'a'}).bytes;
    const auto last = link_fixture::encodedFile(Bytes{'b'}).bytes;
    const auto middle = static_cast<std::uint32_t>(first.size());
    FileAssembler sink = FileAssembler::openEnded();
    CHECK(sink.status() == Status::Receiving && !sink.streamBytes());
    sink.add(0, first);
    CHECK(sink.finishBurst().size() == 1 && sink.status() == Status::Complete);
    sink.observeEnd(middle + last.size());
    CHECK(sink.status() == Status::Receiving);
    sink.add(middle, std::span(last).first(4));
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Receiving);
    sink.add(middle, last);
    const auto items = sink.finishBurst();
    CHECK(items.size() == 1 && sink.status() == Status::Complete);
    if (items.size() == 1) checkItem(items[0], {}, {'b'}, middle + last.size());
    // The next record's header fails its check: the stream is lost.
    sink.add(static_cast<std::uint32_t>(middle + last.size()), Bytes(kFileHeaderBytes, 0xFF));
    CHECK(sink.finishBurst().empty() && sink.status() == Status::Corrupt);
}

// A staged third item keeps the batch open even if the gap ends at the second
// item's boundary. A duplicate within the released prefix leaves it complete.
ULTRA_TEST(anObservedSuffixStaysOpenAcrossEarlierItemBoundaries) {
    const auto first =
        link_fixture::encodedFile(link_fixture::noiseFile(kSaturated - kFileHeaderBytes)).bytes;
    CHECK(first.size() == kSaturated);
    const auto middle = link_fixture::encodedFile(Bytes{'b'}).bytes;
    const auto last = link_fixture::encodedFile(Bytes{'c'}).bytes;
    const auto third = static_cast<std::uint32_t>(first.size() + middle.size());
    FileAssembler sink(wire::kNoStation, kSaturated);
    sink.add(0, first);
    CHECK(sink.finishBurst().size() == 1 && sink.status() == Status::Complete);
    sink.observeEnd(first.size());
    CHECK(sink.status() == Status::Complete);
    sink.observeEnd(third + last.size());
    sink.observeEnd(third);
    CHECK(sink.status() == Status::Receiving && sink.finishBurst().empty());
    sink.add(kSaturated, middle);
    const auto two = sink.finishBurst();
    CHECK(two.size() == 1 && two.front().bytes == Bytes{'b'} && sink.status() == Status::Receiving);
    sink.add(third, last);
    const auto three = sink.finishBurst();
    CHECK(three.size() == 1 && three.front().bytes == Bytes{'c'} &&
          sink.status() == Status::Complete);
    sink.observeEnd(third);
    CHECK(sink.status() == Status::Complete && sink.finishBurst().empty());
}

ULTRA_TEST(aSaturatedCountIsALowerBoundAndRequiresAnItemBoundary) {
    for (const std::size_t size : {65534U, 65535U, 65536U}) {
        const auto original = link_fixture::noiseFile(size - kFileHeaderBytes);
        const auto first = link_fixture::encodedFile(original).bytes;
        CHECK(first.size() == size);
        FileAssembler sink(wire::kNoStation, kSaturated);
        sink.add(0, first);
        const auto items = sink.finishBurst();
        CHECK(items.size() == 1);
        if (!items.empty()) checkItem(items.front(), {}, original, size);
        CHECK(sink.status() == (size < kSaturated ? Status::Receiving : Status::Complete));
        const auto next = link_fixture::encodedFile(Bytes{'b'}).bytes;
        const auto offset = static_cast<std::uint32_t>(size);
        sink.add(offset, std::span(next).first(1));
        CHECK(sink.finishBurst().empty() && sink.status() == Status::Receiving);
        sink.add(offset, next);
        const auto tail = sink.finishBurst();
        CHECK(tail.size() == 1 && sink.status() == Status::Complete);
        if (!tail.empty()) checkItem(tail.front(), {}, {'b'}, size + next.size());
    }
}

ULTRA_TEST(theOriginalBudgetSurvivesDeliveryAndAppliesBeforeAnotherExpansion) {
    const auto packed = link_fixture::encodedFile(Bytes(kMaxFileBytes, 'A')).bytes;
    const auto room = wire::kStreamLimit - kMaxFileBytes;
    const auto exact = link_fixture::encodedFile(Bytes(room, 'B')).bytes;
    const auto over = link_fixture::encodedFile(Bytes(room + 1, 'B')).bytes;
    CHECK(packed.size() + over.size() < kSaturated);
    rejects(join(packed, over));
    rejects(join(packed, packed));
    for (const bool fits : {true, false}) {
        const auto& tail = fits ? exact : over;
        FileAssembler sink(wire::kNoStation,
                           wire::announcedPayloadBytes(packed.size() + tail.size()));
        sink.add(0, packed);
        CHECK(sink.finishBurst().size() == 1 && sink.status() == Status::Receiving);
        sink.add(static_cast<std::uint32_t>(packed.size()), tail);
        const auto items = sink.finishBurst();
        CHECK(items.size() == (fits ? 1U : 0U));
        CHECK(sink.status() == (fits ? Status::Complete : Status::Corrupt));
    }
}

}  // namespace ultra::link
