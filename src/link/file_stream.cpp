#include "link/file_stream.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <miniz.h>
#include <numeric>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "link/callsign_item.hpp"
#include "link/item_header.hpp"
#include "link/item_metadata.hpp"
#include "wire/station.hpp"

namespace ultra::link {

namespace {

constexpr auto kSaturated = std::numeric_limits<std::uint16_t>::max();
constexpr std::size_t kMaxMetadataBytes = 2 + std::numeric_limits<std::uint8_t>::max();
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

void FileAssembler::observeEnd(std::size_t end) {
    if (advertised_ == kSaturated) observed_end_ = std::max(observed_end_, end);
}

void FileAssembler::add(std::uint32_t offset, std::span<const std::uint8_t> bytes) {
    if (status_ == Status::Corrupt) return;
    if (offset > limit() || bytes.size() > limit() - offset || !place(offset, bytes)) {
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

std::optional<std::size_t> FileAssembler::missingBytes(
    std::span<const StreamInterval> claimed) const {
    const std::optional<std::vector<std::size_t>> runs = missingRuns(claimed);
    if (!runs) return std::nullopt;
    return std::accumulate(runs->begin(), runs->end(), std::size_t{0});
}

std::optional<std::vector<std::size_t>> FileAssembler::missingRuns(
    std::span<const StreamInterval> claimed) const {
    if (advertised_ == 0 || advertised_ == kSaturated) return std::nullopt;
    std::vector<std::pair<std::size_t, std::size_t>> held(held_.begin(), held_.end());
    for (const StreamInterval& piece : claimed)
        if (piece.length > 0)
            held.emplace_back(piece.offset, std::size_t{piece.offset} + piece.length);
    std::ranges::sort(held);
    held.emplace_back(advertised_, advertised_);
    std::vector<std::size_t> runs;
    std::size_t covered = 0;
    for (const auto& [from, to] : held) {
        const std::size_t start = std::min<std::size_t>(from, advertised_);
        if (start > covered) runs.push_back(start - covered);
        covered = std::max(covered, std::min<std::size_t>(to, advertised_));
    }
    return runs;
}

std::uint32_t FileAssembler::heldBytes() const {
    std::size_t bytes = 0;
    for (const auto& [from, to] : held_)
        bytes += to - from;
    return static_cast<std::uint32_t>(bytes);
}

std::optional<std::uint32_t> FileAssembler::streamBytes() const {
    if (advertised_ == 0 || advertised_ == kSaturated) return std::nullopt;
    return advertised_;
}

std::size_t FileAssembler::limit() const {
    if (advertised_ == 0 || advertised_ == kSaturated) return wire::kStreamLimit;
    return advertised_;
}

void FileAssembler::settle() {
    if (held_.empty() || held_.begin()->first != 0) return;
    const auto covered = held_.begin()->second;
    if (expected_ != wire::kNoStation && !caller_) {
        const std::span<const std::uint8_t> head(stream_.data(), covered);
        if (limit() < kCallsignItemBytes + kFileHeaderBytes || !matchesCallsignHead(head)) {
            status_ = Status::Corrupt;
            return;
        }
        if (covered < kCallsignItemBytes) return;
        caller_ = decodeCallsignItem(head.first<kCallsignItemBytes>(), expected_);
        if (!caller_) {
            status_ = Status::Corrupt;
            return;
        }
        cursor_ = kCallsignItemBytes;
    }
    if (!settleContent(covered)) status_ = Status::Corrupt;
}

// Only a contiguous prefix can prove a boundary. Parse each completed record once, keeping
// its original bytes for overlap checks. A saturated count can reach further records after
// a complete boundary. An unannounced single item cannot.
bool FileAssembler::settleContent(std::size_t covered) {
    if (advertised_ == 0 && status_ == Status::Complete) return stream_.size() == cursor_;
    status_ = Status::Receiving;
    while (covered - cursor_ >= kFileHeaderBytes) {
        const auto rest = std::span<const std::uint8_t>(stream_).subspan(cursor_);
        const auto word = item::readBigEndian(rest);
        const auto flags = word & ~kLengthMask;
        const auto stored = word & kLengthMask;
        const bool metadata = flags == item::kMetadataKind;
        if (metadata && (metadata_ || stored < 2 || stored > kMaxMetadataBytes)) return false;
        if (!metadata && flags != 0 && flags != kCompressed) return false;
        if (flags == kCompressed && stored == 0) return false;
        const auto size = (flags == kCompressed ? kCompressedHeader : kFileHeaderBytes) + stored;
        const auto end = cursor_ + size;
        if (end > limit() || (metadata && limit() - end < kFileHeaderBytes)) return false;
        if (advertised_ == 0 && !metadata && stream_.size() > end) return false;
        if (end > covered) break;
        if (!accept(rest.first(size), flags)) return false;
        cursor_ = end;
    }
    const bool boundary =
        cursor_ == stream_.size() && !metadata_ && cursor_ > (caller_ ? kCallsignItemBytes : 0);
    if (advertised_ != 0 && advertised_ != kSaturated) {
        if (limit() == cursor_ && !boundary) return false;
        if (limit() != cursor_ && limit() - cursor_ < kFileHeaderBytes) return false;
    }
    if (boundary && cursor_ >= advertised_) status_ = Status::Complete;
    return true;
}

bool FileAssembler::accept(std::span<const std::uint8_t> record, std::uint32_t flags) {
    const bool compressed = flags == kCompressed;
    const auto content = record.subspan(compressed ? kCompressedHeader : kFileHeaderBytes);
    if (!item::crcMatches(record, content)) return false;
    if (flags == item::kMetadataKind) {
        metadata_ = decodeMetadata(content);
        return metadata_.has_value();
    }
    const std::size_t original =
        compressed ? item::readBigEndian(record.subspan(kFileHeaderBytes)) : content.size();
    if (original > kMaxFileBytes || original > wire::kStreamLimit - original_bytes_) return false;
    std::vector<std::uint8_t> bytes;
    if (compressed) {
        if (original <= content.size() + kOriginalBytes ||
            original > static_cast<std::uint64_t>(content.size()) * kMaxExpansion)
            return false;
        bytes.resize(original);
        if (!inflateExact(content, bytes)) return false;
    } else {
        bytes.assign(content.begin(), content.end());
    }
    original_bytes_ += original;
    pending_.push_back({.metadata = metadata_.value_or(ItemMetadata{}),
                        .bytes = std::move(bytes),
                        .end = static_cast<std::uint32_t>(cursor_ + record.size())});
    metadata_.reset();
    return true;
}

std::vector<DeliveredItem> FileAssembler::finishBurst() {
    if (status_ == Status::Corrupt) pending_.clear();
    return std::exchange(pending_, {});
}

std::span<const std::uint8_t> FileAssembler::file() const {
    assert(status() == Status::Complete && pending_.size() == 1);
    return pending_.front().bytes;
}

}  // namespace ultra::link
