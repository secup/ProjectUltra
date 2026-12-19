#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "check.hpp"
#include "link/callsign_item.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/item_header.hpp"
#include "link/stream_piece.hpp"
#include "wire/station.hpp"

namespace ultra::link {
namespace {

// VE2ABC in six-bit codes 22, 5, 29, 1, 2, 3 and zero padding. Reflected CRC-32C of
// those ten packed bytes, checked independently with polynomial 0x82f63b78.
constexpr CallsignItem kItem{0x01, 0x00, 0x00, 0x0a, 0x2e, 0xfd, 0x71, 0x56, 0x58,
                             0x57, 0x41, 0x08, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00};
constexpr wire::StationHash kPeer{0xB4DC2C};
using Status = FileAssembler::Status;
using Bytes = std::vector<std::uint8_t>;

Bytes withPrefix(const Bytes& original) {
    const auto file = link_fixture::encodedFile(original);
    Bytes stream(kItem.begin(), kItem.end());
    stream.insert(stream.end(), file.bytes.begin(), file.bytes.end());
    return stream;
}

}  // namespace

ULTRA_TEST(aCallsignIsACanonicalUncompressedTenByteRecord) {
    const auto caller = wire::makeCallsign("VE2ABC");
    CHECK(caller.has_value());
    if (!caller) return;
    CHECK(encodeCallsignItem(*caller) == kItem);
    CHECK(decodeCallsignItem(kItem, kPeer) == caller);
    CHECK(!decodeCallsignItem(kItem, wire::StationHash{1}));
    for (std::size_t byte = 0; byte < kItem.size(); ++byte) {
        auto damaged = kItem;
        damaged[byte] ^= 1;
        CHECK(!decodeCallsignItem(damaged, kPeer));
    }
    auto bad_padding = kItem;
    bad_padding.back() = 1;
    item::seal(bad_padding, std::uint32_t{1} << 24, std::span(bad_padding).last<10>());
    CHECK(!decodeCallsignItem(bad_padding, kPeer));
}

ULTRA_TEST(theFirstCutWithACallsignMatchesEveryOffsetOfACutAfterReassembly) {
    for (const auto& original :
         std::array{Bytes{}, Bytes(4096, 'A'), link_fixture::noiseFile(100)}) {
        const auto file = link_fixture::encodedFile(original);
        const auto stream = withPrefix(original);
        for (const std::size_t capacity : std::array<std::size_t, 6>{1, 17, 18, 19, 50, 1448})
            CHECK(cutRun(0, file.bytes, capacity, kItem) == cutRun(0, stream, capacity));
    }
}

ULTRA_TEST(theCallsignNeedsEveryPrefixByteEvenIfAllContentHasArrived) {
    for (const auto& original :
         std::array{Bytes{}, Bytes(4096, 'A'), link_fixture::noiseFile(100)}) {
        const auto bytes = withPrefix(original);
        const auto stream = std::span(bytes);
        for (std::size_t hole = 0; hole < kItem.size(); ++hole) {
            FileAssembler file(kPeer);
            file.add(static_cast<std::uint32_t>(hole + 1), stream.subspan(hole + 1));
            file.add(0, stream.first(hole));
            CHECK(!file.caller() && file.status() == Status::Receiving);
            file.add(static_cast<std::uint32_t>(hole), stream.subspan(hole, 1));
            CHECK(file.caller() == wire::makeCallsign("VE2ABC"));
            CHECK(file.status() == Status::Complete);
            if (file.status() == Status::Complete) CHECK(std::ranges::equal(file.file(), original));
            file.add(0, stream.first(20));
            CHECK(file.status() == Status::Complete);
        }
    }
}

ULTRA_TEST(aConflictInAnIdentifiedPrefixPoisonsTheTransferAcrossRetries) {
    FileAssembler file(kPeer);
    file.add(0, kItem);
    CHECK(file.caller() == wire::makeCallsign("VE2ABC") && file.status() == Status::Receiving);
    auto different = kItem;
    different.back() ^= 1;
    file.add(0, different);
    CHECK(file.status() == Status::Corrupt);
    file.add(0, withPrefix(Bytes{42}));
    CHECK(file.status() == Status::Corrupt);
}

ULTRA_TEST(onlyAPromisedShortStreamCanStartWithACallsign) {
    const auto bytes = withPrefix(Bytes{7});
    FileAssembler long_call;
    long_call.add(0, bytes);
    CHECK(long_call.status() == Status::Corrupt);
    FileAssembler wrong_peer(wire::StationHash{1});
    wrong_peer.add(0, bytes);
    CHECK(wrong_peer.status() == Status::Corrupt && !wrong_peer.caller());
    FileAssembler missing(kPeer);
    missing.add(0, std::span(bytes).subspan(kCallsignItemBytes));
    CHECK(missing.status() == Status::Corrupt && !missing.caller());
    FileAssembler twice(kPeer);
    twice.add(0, kItem);
    twice.add(kCallsignItemBytes, bytes);
    CHECK(twice.status() == Status::Corrupt);
}

ULTRA_TEST(aBadCallsignHeaderFailsEvenBeforeTheRestOfTheRecord) {
    for (const std::uint8_t flag : std::array<std::uint8_t, 5>{0x81, 0x41, 0x21, 0x11, 0x02}) {
        FileAssembler file(kPeer);
        file.add(0, std::span(&flag, 1));
        CHECK(file.status() == Status::Corrupt);
    }
    FileAssembler too_large(kPeer);
    too_large.add(0, kItem);
    const std::array<std::uint8_t, 8> header{0, 0xff, 0xff, 0xf8};
    too_large.add(kCallsignItemBytes, header);
    CHECK(too_large.status() == Status::Corrupt);
}

}  // namespace ultra::link
