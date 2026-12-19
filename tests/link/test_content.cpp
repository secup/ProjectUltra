#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "check.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "wire/info_block.hpp"

namespace ultra::link {
namespace {

using Bytes = std::vector<std::uint8_t>;

void appendWord(Bytes& bytes, std::uint32_t word) {
    for (int shift = 24; shift >= 0; shift -= 8)
        bytes.push_back(static_cast<std::uint8_t>(word >> shift));
}

// A raw DEFLATE record produced independently with Python zlib.compress(b'A' * 100, wbits=-15).
Bytes deflated() {
    return {0x73, 0x74, 0xa4, 0x3d, 0x00, 0x00};
}

Bytes record(const Bytes& compressed, std::uint32_t original) {
    Bytes bytes;
    appendWord(bytes, 0x80000000U | static_cast<std::uint32_t>(compressed.size()));
    appendWord(bytes, wire::crc32c(compressed));
    appendWord(bytes, original);
    bytes.insert(bytes.end(), compressed.begin(), compressed.end());
    return bytes;
}

void rejects(const Bytes& bytes) {
    FileAssembler sink;
    sink.add(0, bytes);
    CHECK(sink.status() == FileAssembler::Status::Corrupt);
    sink.add(0, record(deflated(), 100));
    CHECK(sink.status() == FileAssembler::Status::Corrupt);
}

void delivers(const FileAssembler& sink, const Bytes& file) {
    CHECK(sink.status() == FileAssembler::Status::Complete);
    if (sink.status() == FileAssembler::Status::Complete)
        CHECK(std::ranges::equal(sink.file(), file));
}

}  // namespace

ULTRA_TEST(aDeflateItemCrossesHolesAndRepeatedCutsWithoutChangingItsOffsets) {
    const Bytes file(4096, 'A');
    const auto encoded = encodeFile(file);
    CHECK(encoded.has_value());
    if (!encoded) return;
    const std::span<const std::uint8_t> stream(encoded->bytes);
    CHECK(stream.size() > 12 && stream.size() < file.size() + kFileHeaderBytes);
    if (stream.size() <= 12) return;
    CHECK(stream.front() == 0x80);
    CHECK(record(Bytes(stream.begin() + 12, stream.end()), 4096) == encoded->bytes);
    FileAssembler sink;
    sink.add(10, stream.subspan(10));
    sink.add(0, stream.first(9));
    CHECK(sink.status() == FileAssembler::Status::Receiving);
    sink.add(8, stream.subspan(8, 5));
    delivers(sink, file);
    sink.add(0, stream);
    delivers(sink, file);
    const Bytes changed{static_cast<std::uint8_t>(stream.back() ^ 1U)};
    sink.add(static_cast<std::uint32_t>(stream.size() - 1), changed);
    CHECK(sink.status() == FileAssembler::Status::Corrupt);
}

ULTRA_TEST(anIndependentDeflateBlockMustEndAtBothDeclaredLengths) {
    FileAssembler sink;
    sink.add(0, record(deflated(), 100));
    delivers(sink, Bytes(100, 'A'));
    for (const std::uint32_t length : {0U, 10U, 99U, 101U, 0xffffffffU})
        rejects(record(deflated(), length));
    auto block = deflated();
    block.pop_back();
    rejects(record(block, 100));  // matching CRC, truncated DEFLATE
    block = deflated();
    block.push_back(0);
    rejects(record(block, 100));  // matching CRC, bytes after the final block
    rejects(record({}, 100));
    auto damaged = record(deflated(), 100);
    damaged[4] ^= 1;
    rejects(damaged);
}

ULTRA_TEST(aSingleFileRefusesUnsupportedFlagsAndAnUnreachableStreamEnd) {
    for (const std::uint8_t flag : Bytes{1, 2, 4, 8, 16, 32, 64}) {
        auto item = record(deflated(), 100);
        item.front() |= flag;
        rejects(item);
    }
    rejects({0, 0xff, 0xff, 0xff, 0, 0, 0, 0});
    rejects({0x80, 0xff, 0xff, 0xff, 0, 0, 0, 0});
}

ULTRA_TEST(theEncoderPaysForTheOriginalLengthBeforeChoosingCompression) {
    bool raw = false;
    bool compressed = false;
    for (std::size_t n = 0; n <= 64; ++n) {
        const Bytes file(n, 'A');
        const auto encoded = encodeFile(file);
        CHECK(encoded.has_value());
        if (!encoded) continue;
        const Bytes& bytes = encoded->bytes;
        CHECK(bytes.size() <= n + kFileHeaderBytes);
        if ((bytes.front() & 0x80U) == 0) {
            raw = true;
            CHECK(encoded->headerBytes() == 8);
            CHECK(bytes.size() == n + kFileHeaderBytes);
        } else {
            compressed = true;
            CHECK(encoded->headerBytes() == 12);
            CHECK(bytes.size() < n + kFileHeaderBytes);
        }
        FileAssembler sink;
        sink.add(0, bytes);
        delivers(sink, file);
    }
    CHECK(raw && compressed);
}

ULTRA_TEST(theFileLimitAppliesBeforeCompressionAndAfterExpansion) {
    CHECK(!encodeFile(Bytes(kMaxFileBytes + 1, 0)));
    const Bytes file(kMaxFileBytes, 0);
    const auto encoded = encodeFile(file);
    CHECK(encoded && encoded->bytes.size() < file.size());
    if (!encoded) return;
    FileAssembler sink;
    sink.add(0, encoded->bytes);
    delivers(sink, file);
}

}  // namespace ultra::link
