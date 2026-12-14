#include "link/file_stream.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <span>
#include <vector>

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

std::vector<StreamPiece> cutFile(std::span<const std::uint8_t> file, std::size_t capacity) {
    assert(capacity > 0 && file.size() <= kMaxFileBytes);
    std::vector<std::uint8_t> stream(kFileHeaderBytes + file.size());
    const std::span<std::uint8_t> header(stream.data(), kFileHeaderBytes);
    putBigEndian(static_cast<std::uint32_t>(file.size()), header.first(4));
    putBigEndian(wire::crc32c(file), header.subspan(4));
    std::copy(file.begin(), file.end(),
              stream.begin() + static_cast<std::ptrdiff_t>(kFileHeaderBytes));
    std::vector<StreamPiece> pieces;
    pieces.reserve((stream.size() + capacity - 1) / capacity);
    for (std::size_t at = 0; at < stream.size(); at += capacity) {
        const std::size_t end = std::min(stream.size(), at + capacity);
        pieces.push_back({.offset = static_cast<std::uint32_t>(at),
                          .bytes = std::vector<std::uint8_t>(
                              stream.begin() + static_cast<std::ptrdiff_t>(at),
                              stream.begin() + static_cast<std::ptrdiff_t>(end))});
    }
    return pieces;
}

void FileAssembler::add(std::uint32_t offset, std::span<const std::uint8_t> bytes) {
    if (status_ == Status::Corrupt) return;
    if (bytes.size() > wire::kStreamLimit - std::min<std::size_t>(offset, wire::kStreamLimit) ||
        !place(offset, bytes)) {
        status_ = Status::Corrupt;
        return;
    }
    settle();
}

bool FileAssembler::place(std::size_t offset, std::span<const std::uint8_t> bytes) {
    const std::size_t end = offset + bytes.size();
    if (bytes.empty()) return true;
    if (stream_.size() < end) stream_.resize(end, 0);
    // Compare every held byte the piece covers; write the rest.
    std::vector<bool> held(bytes.size(), false);
    auto it = held_.upper_bound(offset);
    if (it != held_.begin()) --it;
    for (; it != held_.end() && it->first < end; ++it)
        for (std::size_t at = std::max(it->first, offset); at < std::min(it->second, end); ++at) {
            if (stream_[at] != bytes[at - offset]) return false;
            held[at - offset] = true;
        }
    for (std::size_t i = 0; i < bytes.size(); ++i)
        if (!held[i]) stream_[offset + i] = bytes[i];
    // Merge [offset, end) into the held intervals.
    std::size_t start = offset;
    std::size_t stop = end;
    it = held_.upper_bound(offset);
    if (it != held_.begin() && std::prev(it)->second >= offset) --it;
    while (it != held_.end() && it->first <= stop) {
        start = std::min(start, it->first);
        stop = std::max(stop, it->second);
        it = held_.erase(it);
    }
    held_.emplace(start, stop);
    return true;
}

void FileAssembler::settle() {
    const auto covered = [this](std::size_t bytes) {
        return !held_.empty() && held_.begin()->first == 0 && held_.begin()->second >= bytes;
    };
    if (!covered(kFileHeaderBytes)) return;
    const std::span<const std::uint8_t> stream(stream_);
    const std::size_t total = kFileHeaderBytes + readBigEndian(stream.first(4));
    if (stream_.size() > total) {
        status_ = Status::Corrupt;  // a byte past the stream's end
        return;
    }
    if (!covered(total)) return;
    status_ = wire::crc32c(stream.subspan(kFileHeaderBytes)) == readBigEndian(stream.subspan(4, 4))
                  ? Status::Complete
                  : Status::Corrupt;
}

std::span<const std::uint8_t> FileAssembler::file() const {
    assert(status_ == Status::Complete);
    return std::span<const std::uint8_t>(stream_).subspan(kFileHeaderBytes);
}

}  // namespace ultra::link
