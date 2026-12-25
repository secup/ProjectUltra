// The items of a stream heard in part: whole ones found at a boundary or behind a hole, no other.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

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
    std::vector<DeliveredItem> items;
    for (std::size_t at = 0; at < s.stream.size(); at += 50) {
        search.add(
            static_cast<std::uint32_t>(at),
            std::span(s.stream).subspan(at, std::min<std::size_t>(50, s.stream.size() - at)));
        for (DeliveredItem& item : search.take())
            items.push_back(std::move(item));
    }
    CHECK(items.size() == 3);
    for (std::size_t i = 0; i < std::min(items.size(), s.items.size()); ++i)
        CHECK(items[i].bytes == s.items[i]);
    CHECK(!items.empty() && items.front().metadata.name == "notes.bin");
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
    std::vector<DeliveredItem> items = search.take();
    CHECK(items.size() == 2 && search.holes() == 1);
    CHECK(items.size() == 2 && items[0].bytes == s.items[1] && items[1].bytes == s.items[2]);
    CHECK(search.take().empty());
    hear(search, s, hole, hole + 50);
    items = search.take();
    CHECK(items.size() == 1 && items.front().bytes == s.items[0]);
    CHECK(items.size() == 1 && items.front().metadata.name == "notes.bin");
    CHECK(search.holes() == 0);
}

// Heard from the middle on, at every place it can begin: each item whose record is whole, no other.
ULTRA_TEST(aLateListenerGetsTheItemsThatFollow) {
    const Sent s = sent();
    for (std::size_t from = 1; from < s.stream.size(); from += 7) {
        ItemSearch search = searchOf();
        search.add(static_cast<std::uint32_t>(from), std::span(s.stream).subspan(from));
        const std::vector<DeliveredItem> items = search.take();
        // Item 0 is whole without its name's record too.
        const std::size_t content = s.starts[1] - (kFileHeaderBytes + s.items[0].size());
        const std::size_t whole = (from <= content ? 1U : 0U) + (from <= s.starts[1] ? 1U : 0U) +
                                  (from <= s.starts[2] ? 1U : 0U);
        CHECK(items.size() == whole);
        for (std::size_t i = 0; i < std::min(items.size(), whole); ++i)
            CHECK(items[i].bytes == s.items[3 - whole + i]);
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
    const std::vector<DeliveredItem> items = search.take();
    CHECK(items.size() == 1 && items.front().bytes == file);

    ItemSearch zeros(wire::kNoStation);
    zeros.add(1000, std::vector<std::uint8_t>(500, 0));
    CHECK(zeros.take().empty());
}
