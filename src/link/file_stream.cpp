#include "link/file_stream.hpp"

#include <algorithm>
#include <cassert>

#include "wire/info_block.hpp"

namespace ultra::link {

namespace {

constexpr int kByteBits = 8;

// Into four bytes already in place: no push_back after a reserve, which GCC 14 at -O2 reports as
// a free of a non-heap object (-Wfree-nonheap-object, a false positive on vector's growth path).
void putBigEndian(std::uint32_t value, std::span<std::uint8_t> out) {
    for (std::size_t i = 0; i < 4; ++i)
        out[i] = static_cast<std::uint8_t>(value >> ((3 - i) * kByteBits));
}

std::uint32_t readBigEndian(std::span<const std::uint8_t> bytes) {
    std::uint32_t value = 0;
    for (std::size_t i = 0; i < 4; ++i)
        value = (value << kByteBits) | bytes[i];
    return value;
}

}  // namespace

std::vector<std::vector<std::uint8_t>> cutFile(std::span<const std::uint8_t> file,
                                               std::size_t capacity) {
    assert(capacity > 0 && file.size() <= UINT32_MAX);
    std::vector<std::uint8_t> stream(kFileHeaderBytes + file.size());
    const std::span<std::uint8_t> header(stream.data(), kFileHeaderBytes);
    putBigEndian(static_cast<std::uint32_t>(file.size()), header.first(4));
    putBigEndian(wire::crc32c(file), header.subspan(4));
    std::copy(file.begin(), file.end(),
              stream.begin() + static_cast<std::ptrdiff_t>(kFileHeaderBytes));
    std::vector<std::vector<std::uint8_t>> payloads;
    for (std::size_t at = 0; at < stream.size(); at += capacity) {
        const std::size_t end = std::min(stream.size(), at + capacity);
        payloads.emplace_back(stream.begin() + static_cast<std::ptrdiff_t>(at),
                              stream.begin() + static_cast<std::ptrdiff_t>(end));
    }
    return payloads;
}

void FileAssembler::add(std::span<const std::uint8_t> payload) {
    if (status_ != Status::Receiving) {
        status_ = Status::Corrupt;
        return;
    }
    stream_.insert(stream_.end(), payload.begin(), payload.end());
    settle();
}

void FileAssembler::settle() {
    if (stream_.size() < kFileHeaderBytes) return;
    const std::span<const std::uint8_t> stream(stream_);
    const std::size_t total = kFileHeaderBytes + readBigEndian(stream.first(4));
    if (stream_.size() < total) return;
    const bool exact = stream_.size() == total;
    status_ = exact && wire::crc32c(stream.subspan(kFileHeaderBytes)) ==
                           readBigEndian(stream.subspan(4, 4))
                  ? Status::Complete
                  : Status::Corrupt;
}

std::span<const std::uint8_t> FileAssembler::file() const {
    assert(status_ == Status::Complete);
    return std::span<const std::uint8_t>(stream_).subspan(kFileHeaderBytes);
}

}  // namespace ultra::link
