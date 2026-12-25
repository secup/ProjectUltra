// The items of a stream heard in part: whole ones found at a boundary or behind a hole, no other.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "base/splitmix64.hpp"
#include "check.hpp"
#include "link/callsign_item.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/item_metadata.hpp"
#include "link/item_search.hpp"
#include "link/queued_content.hpp"
#include "wire/station.hpp"

namespace {

using namespace ultra;
using namespace ultra::link;
using link_fixture::encodedFile;
using link_fixture::noiseFile;

wire::Callsign caller() {
    return wire::makeCallsign("VE2ABC").value_or(wire::Callsign{});
}

void append(std::vector<std::uint8_t>& stream, std::span<const std::uint8_t> bytes) {
    stream.insert(stream.end(), bytes.begin(), bytes.end());
}

// The caller's callsign, a raw file with its name, a message that compresses, a raw file.
struct Sent {
    std::vector<std::uint8_t> stream;
    std::vector<std::vector<std::uint8_t>> items;
    std::vector<std::size_t> starts;  // each item's record, its metadata's before it
};

Sent sent() {
    const std::string text(300, 'A');
    Sent out{.stream = {},
             .items = {noiseFile(700), {text.begin(), text.end()}, noiseFile(500)},
             .starts = {}};
    append(out.stream, encodeCallsignItem(caller()));
    for (std::size_t i = 0; i < out.items.size(); ++i) {
        out.starts.push_back(out.stream.size());
        const ItemMetadata named{.type = ContentType::File, .name = "notes.bin"};
        append(
            out.stream,
            encodeItem(i == 0 ? named : ItemMetadata{}, out.items[i]).value_or(FileStream{}).bytes);
    }
    return out;
}

// Adds [from, to) of the stream in pieces of a frame's size.
void hear(ItemSearch& search, const Sent& s, std::size_t from, std::size_t to) {
    constexpr std::size_t kPiece = 50;
    for (std::size_t at = from; at < to; at += kPiece)
        search.add(static_cast<std::uint32_t>(at),
                   std::span(s.stream).subspan(at, std::min(kPiece, to - at)));
}

ItemSearch searchOf() {
    return ItemSearch(wire::hashCallsign(caller()));
}

}  // namespace

ULTRA_TEST(aStreamHeardWholeGivesEveryItemOnce) {
    const Sent s = sent();
    ItemSearch search = searchOf();
    std::vector<FoundItem> items;
    for (std::size_t at = 0; at < s.stream.size(); at += 50) {
        search.add(
            static_cast<std::uint32_t>(at),
            std::span(s.stream).subspan(at, std::min<std::size_t>(50, s.stream.size() - at)));
        for (FoundItem& item : search.take())
            items.push_back(std::move(item));
    }
    CHECK(items.size() == 3);
    for (std::size_t i = 0; i < std::min(items.size(), s.items.size()); ++i)
        CHECK(items[i].item.bytes == s.items[i]);
    CHECK(!items.empty() && items.front().item.metadata.name == "notes.bin");
    CHECK(search.sender() == caller());
    CHECK(search.heldBytes() == s.stream.size() && search.holes() == 0);
}

// Each item behind a hole is found where its bytes begin, with nothing known of the ones before it;
// the damaged one is not, until a resend fills the hole, and then it is given alone.
ULTRA_TEST(itemsBehindAHoleAreFound) {
    const Sent s = sent();
    const std::size_t hole = s.starts[0] + 300;
    ItemSearch search = searchOf();
    hear(search, s, 0, hole);
    hear(search, s, hole + 50, s.stream.size());
    std::vector<FoundItem> items = search.take();
    CHECK(items.size() == 2 && search.holes() == 1);
    CHECK(items.size() == 2 && items[0].item.bytes == s.items[1] &&
          items[1].item.bytes == s.items[2]);
    CHECK(search.take().empty());
    hear(search, s, hole, hole + 50);
    items = search.take();
    CHECK(items.size() == 1 && items.front().item.bytes == s.items[0]);
    CHECK(items.size() == 1 && items.front().item.metadata.name == "notes.bin");
    CHECK(search.holes() == 0);
}

// Heard from the middle on, at every place it can begin: each item whose record is whole, no other.
ULTRA_TEST(aLateListenerGetsTheItemsThatFollow) {
    const Sent s = sent();
    for (std::size_t from = 1; from < s.stream.size(); from += 7) {
        ItemSearch search = searchOf();
        search.add(static_cast<std::uint32_t>(from), std::span(s.stream).subspan(from));
        const std::vector<FoundItem> items = search.take();
        // Item 0 is whole without its name's record too.
        const std::size_t content = s.starts[1] - (kFileHeaderBytes + s.items[0].size());
        const std::size_t whole = (from <= content ? 1U : 0U) + (from <= s.starts[1] ? 1U : 0U) +
                                  (from <= s.starts[2] ? 1U : 0U);
        CHECK(items.size() == whole);
        for (std::size_t i = 0; i < std::min(items.size(), whole); ++i)
            CHECK(items[i].item.bytes == s.items[3 - whole + i]);
    }
}

// A stream of items stored inside a file, or a file's zeros, are the file's bytes, not items.
ULTRA_TEST(aFilesOwnBytesAreNoItems) {
    // Noise that never repeats, or the file would be sent compressed.
    const std::vector<std::uint8_t> noise = noiseFile(900);
    std::vector<std::uint8_t> file(noise.begin(), noise.begin() + 400);
    append(file, encodedFile(std::span(noise).subspan(400, 100)).bytes);
    append(file, std::span(noise).subspan(500));
    const std::vector<std::uint8_t> stream = encodedFile(file).bytes;
    CHECK(stream.size() == kFileHeaderBytes + file.size());
    ItemSearch search(wire::kNoStation);
    search.add(0, std::span(stream).first(700));
    CHECK(search.take().empty());
    search.add(700, std::span(stream).subspan(700));
    const std::vector<FoundItem> items = search.take();
    CHECK(items.size() == 1 && items.front().item.bytes == file);

    ItemSearch zeros(wire::kNoStation);
    zeros.add(1000, std::vector<std::uint8_t>(500, 0));
    CHECK(zeros.take().empty());
}

// A name missed at first and repeated later is given afterwards, for the item it belongs to; one
// whose stream's start was read has it from the outset.
ULTRA_TEST(aNameHeardLateIsGivenAfterwards) {
    const Sent s = sent();
    const std::size_t content = s.starts[1] - (kFileHeaderBytes + s.items[0].size());
    ItemSearch search = searchOf();
    hear(search, s, content, s.stream.size());
    std::vector<FoundItem> items = search.take();
    CHECK(items.size() == 3 && !items[0].described && items[1].described && items[2].described);
    if (items.size() != 3) return;
    CHECK(items[0].item.metadata.name.empty() && search.takeDescribed().empty());
    hear(search, s, 0, content);
    CHECK(search.take().empty());
    const std::vector<DescribedItem> late = search.takeDescribed();
    CHECK(late.size() == 1 && late.front().end == items[0].item.end);
    CHECK(late.size() == 1 && late.front().metadata.name == "notes.bin");
    CHECK(search.sender() == caller() && search.takeDescribed().empty());
}

// A resend is cut into other frames, so the prefix can bring part of the item again, or all of it.
ULTRA_TEST(aPrefixThatOverlapsItsItemGivesItOnce) {
    const Sent s = sent();
    const std::size_t record = kFileHeaderBytes + s.items[0].size();
    const std::size_t content = s.starts[1] - record;
    for (const std::size_t overlap :
         {std::size_t{0}, kFileHeaderBytes - 1, kFileHeaderBytes, kFileHeaderBytes + 1, record}) {
        ItemSearch search = searchOf();
        hear(search, s, content, s.starts[1]);
        CHECK(search.take().size() == 1);
        hear(search, s, 0, content + overlap);
        CHECK(search.take().empty());
        const std::vector<DescribedItem> late = search.takeDescribed();
        CHECK(late.size() == 1 && late.front().metadata.name == "notes.bin");
    }
}

// Whatever order the frames come in and however they overlap, each item is given once and no other
// is.
ULTRA_TEST(theOrderHeardDoesNotMatter) {
    const Sent s = sent();
    constexpr std::size_t kPiece = 37;
    const std::size_t pieces = (s.stream.size() + kPiece - 1) / kPiece;
    for (std::uint64_t seed = 1; seed <= 200; ++seed) {
        std::vector<std::size_t> order(pieces);
        std::iota(order.begin(), order.end(), std::size_t{0});
        std::uint64_t state = seed;
        for (std::size_t i = pieces; i > 1; --i)
            std::swap(order[i - 1], order[splitmix64Next(state) % i]);
        ItemSearch search = searchOf();
        std::vector<std::vector<std::uint8_t>> given;
        for (const std::size_t piece : order) {
            const std::size_t overlap = splitmix64Next(state) % kPiece;
            hear(search, s, piece * kPiece,
                 std::min((piece + 1) * kPiece + overlap, s.stream.size()));
            for (FoundItem& found : search.take())
                given.push_back(std::move(found.item.bytes));
        }
        std::ranges::sort(given);
        std::vector<std::vector<std::uint8_t>> wanted = s.items;
        std::ranges::sort(wanted);
        CHECK(given == wanted && search.holes() == 0);
    }
}

// A megabyte of noise entered behind its first frame, a frame at a time. One byte in 256 looks like
// the head of a raw item, one in 32 of those ends within the file: 125 checks over the whole
// stream, 0.1 kB each beside one pass over it, where a search begun again at every frame would
// check them thousands of times.
ULTRA_TEST(aLongFileBehindAHoleIsCheckedOnce) {
    constexpr std::size_t kFile = 1'000'000;
    constexpr std::size_t kFrame = 400;
    const std::vector<std::uint8_t> stream = encodedFile(noiseFile(kFile)).bytes;
    ItemSearch search(wire::kNoStation);
    for (std::size_t at = kFrame; at < stream.size(); at += kFrame) {
        search.add(static_cast<std::uint32_t>(at),
                   std::span(stream).subspan(at, std::min(kFrame, stream.size() - at)));
        CHECK(search.take().empty());
    }
    std::printf("%.1f MB read\n", static_cast<double>(search.workBytes()) / 1e6);
    CHECK(search.workBytes() < 2 * kFile);
    search.add(0, std::span(stream).first(kFrame));
    CHECK(search.take().size() == 1);
}

namespace {

// Heads all through `bytes`, each of a record that ends where the last one does; compressed ones of
// a right checksum, which claim the most a record can hold and do not open.
std::vector<std::uint8_t> nestedHeads(std::size_t bytes, bool sealed) {
    const std::size_t step = sealed ? kCompressedHeader : sizeof(std::uint32_t);
    std::vector<std::uint8_t> out(bytes);
    for (std::size_t at = (bytes / step - 4) * step + step; at != 0;) {
        at -= step;
        const std::span<std::uint8_t> record = std::span(out).subspan(at);
        if (!sealed) {
            item::putBigEndian(static_cast<std::uint32_t>(record.size() - kFileHeaderBytes),
                               record);
            continue;
        }
        const std::size_t stored = record.size() - kCompressedHeader;
        item::putBigEndian(static_cast<std::uint32_t>(std::min(kMaxFileBytes, 1000 * stored)),
                           record.subspan(kFileHeaderBytes));
        item::seal(record, kCompressedItem, record.subspan(kCompressedHeader));
    }
    return out;
}

}  // namespace

// Whatever is sent costs no more than some reads of it: 100 kB of heads that all end with the last
// byte cost 1.2 GB when each record was read by itself, and four times the bytes sixteen times
// that.
ULTRA_TEST(nestedHeadsCostWhatTheirBytesDo) {
    constexpr std::size_t kFrame = 500;
    for (const std::size_t size : {std::size_t{25'000}, std::size_t{100'000}}) {
        const std::vector<std::uint8_t> stream = nestedHeads(size, false);
        ItemSearch search(wire::kNoStation);
        for (std::size_t at = 0; at < size; at += kFrame) {
            search.add(static_cast<std::uint32_t>(1000 + at),
                       std::span(stream).subspan(at, std::min(kFrame, size - at)));
            CHECK(search.take().empty());
        }
        CHECK(search.workBytes() < 2 * StretchCrc::kSpacing / sizeof(std::uint32_t) * size + size);
    }
    const std::vector<std::uint8_t> sealed = nestedHeads(24'000, true);
    ItemSearch search(wire::kNoStation);
    search.add(1000, sealed);
    CHECK(search.take().empty());
    CHECK(search.workBytes() < 2 * kMaxFileBytes);
}
