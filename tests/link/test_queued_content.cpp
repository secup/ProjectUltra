#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "check.hpp"
#include "link/file_fixture.hpp"
#include "link/item_header.hpp"
#include "link/queued_content.hpp"
#include "link/receipts.hpp"
#include "wire/data_frame.hpp"

namespace ultra::link {
namespace {

using Bytes = std::vector<std::uint8_t>;
using Ends = std::vector<std::uint32_t>;

FileStream prepared(const ItemMetadata& metadata, const Bytes& content) {
    auto encoded = encodeItem(metadata, content);
    CHECK(encoded.has_value());
    if (!encoded) return {};
    return std::move(*encoded);
}

// Construct a valid raw record of exactly this size without a large compression trial.
FileStream rawRecord(std::size_t bytes) {
    FileStream record{Bytes(bytes)};
    const auto content = std::span(record.bytes).subspan(kFileHeaderBytes);
    record.original_bytes = content.size();
    item::seal(record.bytes, 0, content);
    return record;
}

}  // namespace

// The CRC-32Cs here are computed independently, bit by bit with polynomial 0x82F63B78.
ULTRA_TEST(metadataAndItsContentHaveSeparateHeadersAndOneReceipt) {
    const auto file = prepared({ContentType::File, "x"}, {'Q'});
    const Bytes expected{2,   0, 0, 3, 0x2d, 0xc6, 0xa5, 0xb1, 1,    1,
                         'x', 0, 0, 0, 1,    0xf1, 0x33, 0x0a, 0x81, 'Q'};
    CHECK(file.bytes == expected);
    const auto opaque = prepared({ContentType::Opaque, ""}, {});
    const Bytes empty{2, 0, 0, 2, 0xd6, 0x24, 0x47, 0x3c, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    CHECK(opaque.bytes == empty);
    const auto plain = prepared({}, {});
    CHECK(plain.bytes == Bytes(8, 0));

    ContentQueue queue;
    CHECK(queue.push(file) && queue.push(opaque) && queue.push(plain));
    CHECK(queue.plannedBytes() == 46 && !queue.empty());
    const auto batch = queue.take();
    CHECK((batch.ends == Ends{20, 38, 46}));
    CHECK(batch.stream.original_bytes == 1);
    CHECK(ReceiptTracker::make(batch.ends).has_value());
    auto all = expected;
    all.insert(all.end(), empty.begin(), empty.end());
    all.insert(all.end(), 8, 0);
    CHECK(batch.stream.bytes == all && queue.empty());
}

ULTRA_TEST(aNamedMessageKeepsTheSameCompressedContentAsAnUnnamedOne) {
    const Bytes original(4096, 'A');
    const auto plain = prepared({}, original);
    CHECK(plain.bytes == link_fixture::encodedFile(original).bytes);
    CHECK(plain.original_bytes == original.size());
    CHECK(plain.bytes.size() < original.size());
    const auto named = prepared({ContentType::Message, "Q?"}, original);
    Bytes expected{2, 0, 0, 4, 0xba, 0x88, 0xc3, 0xad, 0, 2, 'Q', '?'};
    expected.insert(expected.end(), plain.bytes.begin(), plain.bytes.end());
    CHECK(named.bytes == expected);
    ContentQueue queue;
    CHECK(queue.push(named));
    CHECK(queue.plannedBytes() == expected.size());
    const auto batch = queue.take();
    CHECK(batch.stream.bytes == expected);
    CHECK(batch.stream.original_bytes == original.size());
    CHECK(batch.ends == Ends{static_cast<std::uint32_t>(expected.size())});
}

ULTRA_TEST(aMetadataHeaderCountsAgainstTheEncodedLimit) {
    const ItemMetadata file{ContentType::File, "x"};
    // The metadata record costs 11 bytes. A raw content record with ten left over misses by one.
    auto original = link_fixture::noiseFile(kMaxFileBytes - 10);
    CHECK(!encodeItem(file, original));
    // Opaque without a name needs exactly those ten bytes.
    ContentQueue queue;
    CHECK(queue.push(prepared({ContentType::Opaque, ""}, original)));
    CHECK(queue.plannedBytes() == wire::kStreamLimit);
    CHECK(queue.take().ends == Ends{wire::kStreamLimit});
    std::ranges::fill(original, std::uint8_t{0});
    const auto compressed = encodeItem(file, original);
    CHECK(compressed && compressed->bytes.size() < original.size());
}

ULTRA_TEST(impossibleItemsCannotStallTheQueue) {
    CHECK(!encodeItem({ContentType::File, ""}, {}));
    CHECK(!encodeItem({ContentType::Message, "../x"}, {}));
    CHECK(!encodeItem({}, Bytes(kMaxFileBytes + 1)));
    ContentQueue queue;
    CHECK(!queue.push({}));
    CHECK(!queue.push(FileStream{Bytes(kFileHeaderBytes - 1)}));
    CHECK(!queue.push(FileStream{Bytes(wire::kStreamLimit + 1)}));
    CHECK(!queue.push(FileStream{Bytes(kFileHeaderBytes), wire::kStreamLimit + 1}));
    CHECK(queue.empty() && queue.plannedBytes() == 0);
    const auto batch = queue.take();
    CHECK(batch.stream.bytes.empty() && batch.ends.empty());
    CHECK(queue.push(prepared({}, {})));
    CHECK(queue.take().ends == Ends{8});
}

ULTRA_TEST(aFullBatchMayUseTheVeryLastStreamByte) {
    ContentQueue queue;
    constexpr auto kFirst = wire::kStreamLimit - 20;
    CHECK(queue.push(rawRecord(kFirst)));
    CHECK(queue.push(prepared({ContentType::File, "x"}, {'Q'})));
    CHECK(queue.push(prepared({}, {})));
    CHECK(queue.plannedBytes() == wire::kStreamLimit);
    const auto batch = queue.take();
    CHECK(batch.stream.bytes.size() == wire::kStreamLimit);
    CHECK((batch.ends == Ends{kFirst, wire::kStreamLimit}));
    CHECK(ReceiptTracker::make(batch.ends).has_value());
    CHECK(queue.plannedBytes() == 8);
    CHECK(queue.take().ends == Ends{8});
    CHECK(queue.empty());
}

ULTRA_TEST(theFirstItemOneByteOverDefersItsMetadataAndEverythingBehindIt) {
    ContentQueue queue;
    constexpr auto kFirst = wire::kStreamLimit - 19;
    CHECK(queue.push(rawRecord(kFirst)));
    const auto file = prepared({ContentType::File, "x"}, {'Q'});
    CHECK(queue.push(file));
    CHECK(queue.plannedBytes() == kFirst);
    CHECK(queue.push(prepared({}, {})));  // would fit alone in the remaining 19 bytes
    CHECK(queue.plannedBytes() == kFirst);
    const auto first = queue.take();
    CHECK(first.ends == Ends{kFirst} && first.stream.bytes.size() == kFirst);
    CHECK(queue.plannedBytes() == 28);
    const auto second = queue.take();
    auto expected = file.bytes;
    expected.insert(expected.end(), 8, 0);
    CHECK((second.ends == Ends{20, 28}));
    CHECK(second.stream.bytes == expected && queue.empty());
}

ULTRA_TEST(compressedItemsShareAnOriginalByteBudgetAcrossEachBatch) {
    const auto file = prepared({ContentType::File, "x"}, Bytes(kMaxFileBytes, 'A'));
    const auto fill = prepared({}, Bytes(wire::kStreamLimit - kMaxFileBytes, 'B'));
    const auto extra = prepared({}, {'Q'});
    const auto empty = prepared({}, {});
    CHECK(file.original_bytes == kMaxFileBytes);
    CHECK(2 * file.bytes.size() + fill.bytes.size() + extra.bytes.size() + empty.bytes.size() <=
          wire::kStreamLimit);

    ContentQueue queue;
    CHECK(queue.push(file) && queue.push(file) && queue.push(fill));
    CHECK(queue.push(extra) && queue.push(empty));
    CHECK(queue.plannedBytes() == file.bytes.size());
    const auto first = queue.take();
    CHECK(first.stream.bytes == file.bytes && first.stream.original_bytes == kMaxFileBytes);
    const auto encoded = file.bytes.size() + fill.bytes.size();
    CHECK(queue.plannedBytes() == encoded);
    const auto second = queue.take();
    CHECK(second.stream.bytes.size() == encoded &&
          second.stream.original_bytes == wire::kStreamLimit);
    CHECK((second.ends == Ends{static_cast<std::uint32_t>(file.bytes.size()),
                               static_cast<std::uint32_t>(encoded)}));
    // The next byte defers the zero-length item behind it too.
    CHECK(queue.plannedBytes() == extra.bytes.size() + empty.bytes.size());
    const auto third = queue.take();
    CHECK((third.ends == Ends{9, 17}));
    CHECK(third.stream.original_bytes == 1 && queue.empty());
}

}  // namespace ultra::link
