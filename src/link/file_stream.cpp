#include "link/file_stream.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <miniz.h>
#include <optional>
#include <span>
#include <vector>

#include "link/callsign_item.hpp"
#include "link/item_header.hpp"
#include "wire/station.hpp"

namespace ultra::link {

namespace {

constexpr std::uint32_t kCompressed = std::uint32_t{1} << 31;
constexpr std::uint32_t kLengthMask = wire::kStreamLimit - 1;
constexpr std::size_t kOriginalBytes = sizeof(std::uint32_t);
constexpr std::size_t kCompressedHeader = kFileHeaderBytes + kOriginalBytes;

// A DEFLATE match represents at most 258 bytes and needs a length code and a distance
// code of at least one bit each. The item limit bounds the allocation independently.
constexpr std::size_t kMaxExpansion = 258 * item::kByteBits / 2;

struct Trial {
    std::span<std::uint8_t> remaining;
    bool full = false;
};

// Stop at a tie. Distinguish reaching that cutoff from a compressor failure.
mz_bool append(const void* data, int count, void* context) {
    auto& trial = *static_cast<Trial*>(context);
    const auto bytes = static_cast<std::size_t>(count);
    if (bytes >= trial.remaining.size()) {
        trial.full = true;
        return MZ_FALSE;
    }
    std::copy_n(static_cast<const std::uint8_t*>(data), bytes, trial.remaining.begin());
    trial.remaining = trial.remaining.subspan(bytes);
    return MZ_TRUE;
}

bool inflateExact(std::span<const std::uint8_t> source, std::span<std::uint8_t> target) {
    tinfl_decompressor state{};
    tinfl_init(&state);
    std::size_t consumed = source.size();
    std::size_t produced = target.size();
    const auto status =
        tinfl_decompress(&state, source.data(), &consumed, target.data(), target.data(), &produced,
                         TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
    return status == TINFL_STATUS_DONE && consumed == source.size() && produced == target.size();
}

}  // namespace

std::size_t FileStream::headerBytes() const {
    assert(bytes.size() >= kFileHeaderBytes);
    return (item::readBigEndian(bytes) & kCompressed) != 0 ? kCompressedHeader : kFileHeaderBytes;
}

std::optional<FileStream> encodeFile(std::span<const std::uint8_t> file) {
    if (file.size() > kMaxFileBytes) return std::nullopt;
    FileStream stream;
    stream.bytes.resize(kFileHeaderBytes + file.size());
    std::span<std::uint8_t> bytes(stream.bytes);
    bool compressed = false;
    if (file.size() > kOriginalBytes) {
        Trial trial{bytes.subspan(kCompressedHeader)};
        compressed = tdefl_compress_mem_to_output(file.data(), file.size(), append, &trial,
                                                  TDEFL_DEFAULT_MAX_PROBES) != MZ_FALSE;
        if (!compressed && !trial.full) return std::nullopt;
        if (compressed) {
            bytes = bytes.first(bytes.size() - trial.remaining.size());
            item::putBigEndian(static_cast<std::uint32_t>(file.size()),
                               bytes.subspan(kFileHeaderBytes));
        }
    }
    if (!compressed) std::ranges::copy(file, bytes.subspan(kFileHeaderBytes).begin());
    const auto content = bytes.subspan(compressed ? kCompressedHeader : kFileHeaderBytes);
    const auto flags = compressed ? kCompressed : std::uint32_t{0};
    item::seal(bytes, flags, content);
    stream.bytes.resize(bytes.size());
    stream.original_bytes = file.size();
    return stream;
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
    if (held_.empty() || held_.begin()->first != 0) return;
    const auto covered = held_.begin()->second;
    if (expected_ == wire::kNoStation) {
        settleContent(0, covered);
        return;
    }
    if (!caller_) {
        const std::span<const std::uint8_t> head(stream_.data(), covered);
        if (!matchesCallsignHead(head)) {
            status_ = Status::Corrupt;
            return;
        }
        if (covered < kCallsignItemBytes) return;
        caller_ = decodeCallsignItem(head.first<kCallsignItemBytes>(), expected_);
        if (!caller_) {
            status_ = Status::Corrupt;
            return;
        }
    }
    settleContent(kCallsignItemBytes, covered);
}

void FileAssembler::settleContent(std::size_t prefix, std::size_t covered) {
    if (covered < prefix + kFileHeaderBytes) return;
    const auto stream = std::span<const std::uint8_t>(stream_).subspan(prefix);
    const std::uint32_t word = item::readBigEndian(stream.first(4));
    const bool compressed = (word & kCompressed) != 0;
    const std::size_t header = compressed ? kCompressedHeader : kFileHeaderBytes;
    const std::size_t stored = word & kLengthMask;
    const std::size_t total = prefix + header + stored;
    if ((word & ~(kCompressed | kLengthMask)) != 0 || total > wire::kStreamLimit ||
        stream_.size() > total || (compressed && stored == 0)) {
        status_ = Status::Corrupt;
        return;
    }
    // An overlapping retransmission must compare against the encoded bytes, but a complete
    // file pays for the CRC and inflate once.
    if (status_ == Status::Complete || covered < total) return;
    const auto content = stream.subspan(header);
    status_ = Status::Corrupt;
    if (!item::crcMatches(stream, content)) return;
    if (compressed) {
        const std::size_t original =
            item::readBigEndian(stream.subspan(kFileHeaderBytes, kOriginalBytes));
        if (original > kMaxFileBytes || original <= stored + kOriginalBytes ||
            original > static_cast<std::uint64_t>(stored) * kMaxExpansion)
            return;
        expanded_.resize(original);
        if (!inflateExact(content, expanded_)) return;
    }
    status_ = Status::Complete;
}

std::span<const std::uint8_t> FileAssembler::file() const {
    assert(status_ == Status::Complete);
    if (!expanded_.empty()) return expanded_;
    const std::size_t prefix = caller_ ? kCallsignItemBytes : 0;
    return std::span<const std::uint8_t>(stream_).subspan(prefix + kFileHeaderBytes);
}

}  // namespace ultra::link
