#include "link/queued_content.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "link/item_header.hpp"
#include "wire/data_frame.hpp"

namespace ultra::link {
namespace {

// Both the dial and the accepted batch stop at the first item that cannot fit, or at `limit`.
std::size_t plan(const std::deque<FileStream>& items, PreparedBatch* batch,
                 std::size_t limit = SIZE_MAX) {
    std::size_t total = 0;
    std::size_t original = 0;
    std::size_t count = 0;
    BatchRoom room;
    for (const auto& content : items) {
        if (count++ == limit) break;
        if (!room.take(content.bytes.size(), content.original_bytes)) break;
        total += content.bytes.size();
        original += content.original_bytes;
        if (batch) batch->ends.push_back(static_cast<std::uint32_t>(total));
    }
    if (batch) batch->stream.original_bytes = original;
    return total;
}

}  // namespace

bool BatchRoom::take(std::size_t encoded_bytes, std::size_t original_bytes) {
    if (encoded_bytes > wire::kStreamLimit - encoded_ ||
        original_bytes > wire::kStreamLimit - original_)
        return false;
    encoded_ += encoded_bytes;
    original_ += original_bytes;
    return true;
}

std::optional<FileStream> encodeItem(const ItemMetadata& metadata,
                                     std::span<const std::uint8_t> original) {
    std::optional<std::vector<std::uint8_t>> description;
    if (metadata.type != ContentType::Message || !metadata.name.empty()) {
        description = encodeMetadata(metadata);
        if (!description) return std::nullopt;
    }
    auto stream = encodeFile(original);
    if (!stream || !description) return stream;

    const auto prefix = kFileHeaderBytes + description->size();
    if (stream->bytes.size() > wire::kStreamLimit - prefix) return std::nullopt;
    FileStream combined;
    combined.original_bytes = stream->original_bytes;
    combined.bytes.resize(prefix + stream->bytes.size());
    const auto bytes = std::span(combined.bytes);
    item::seal(bytes, item::kMetadataKind, *description);
    std::ranges::copy(*description, bytes.subspan(kFileHeaderBytes).begin());
    std::ranges::copy(stream->bytes, bytes.subspan(prefix).begin());
    return combined;
}

bool ContentQueue::push(FileStream content) {
    if (content.bytes.size() < kFileHeaderBytes || content.bytes.size() > wire::kStreamLimit ||
        content.original_bytes > wire::kStreamLimit)
        return false;
    // Compression can leave a small queued item holding space for its entire original.
    content.bytes.shrink_to_fit();
    items_.push_back(std::move(content));
    return true;
}

std::size_t ContentQueue::plannedBytes() const {
    return plan(items_, nullptr);
}

std::size_t ContentQueue::plannedItems() const {
    PreparedBatch batch;
    plan(items_, &batch);
    return batch.ends.size();
}

std::vector<std::uint8_t> ContentQueue::plannedContent() const {
    std::vector<std::uint8_t> bytes;
    const std::size_t total = plannedBytes();
    bytes.reserve(total);
    for (auto item = items_.begin(); bytes.size() < total; ++item)
        bytes.insert(bytes.end(), item->bytes.begin(), item->bytes.end());
    return bytes;
}

std::size_t ContentQueue::keep(std::size_t items) {
    std::size_t gone = 0;
    for (; items_.size() > items; ++gone)
        items_.pop_back();
    return gone;
}

PreparedBatch ContentQueue::take(std::size_t items) {
    PreparedBatch batch;
    const auto total = plan(items_, &batch, items);
    if (batch.ends.empty()) return batch;
    if (batch.ends.size() == 1) {
        batch.stream = std::move(items_.front());
        items_.pop_front();
        return batch;
    }
    auto& bytes = batch.stream.bytes;
    bytes.reserve(total);
    while (bytes.size() < total) {
        const auto& next = items_.front().bytes;
        bytes.insert(bytes.end(), next.begin(), next.end());
        items_.pop_front();
    }
    return batch;
}

}  // namespace ultra::link
