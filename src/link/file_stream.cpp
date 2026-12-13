#include "link/file_stream.hpp"

#include <algorithm>
#include <cassert>

#include "wire/info_block.hpp"

namespace ultra::link {

namespace {

constexpr int kByteBits = 8;

void putBigEndian(std::uint32_t value, std::vector<std::uint8_t>& out) {
    for (int shift = 3 * kByteBits; shift >= 0; shift -= kByteBits)
        out.push_back(static_cast<std::uint8_t>(value >> shift));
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
    std::vector<std::uint8_t> stream;
    stream.reserve(kFileHeaderBytes + file.size());
    putBigEndian(static_cast<std::uint32_t>(file.size()), stream);
    putBigEndian(wire::crc32c(file), stream);
    stream.insert(stream.end(), file.begin(), file.end());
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
