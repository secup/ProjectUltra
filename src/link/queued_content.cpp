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

constexpr std::uint32_t kMetadataKind = std::uint32_t{2} << 24;

// Both the dial and the accepted batch stop at the first item that cannot fit.
std::size_t plan(const std::deque<FileStream>& items, std::vector<std::uint32_t>* ends) {
    std::size_t total = 0;
    for (const auto& content : items) {
        if (content.bytes.size() > wire::kStreamLimit - total) break;
        total += content.bytes.size();
        if (ends) ends->push_back(static_cast<std::uint32_t>(total));
    }
    return total;
}

}  // namespace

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
    combined.bytes.resize(prefix + stream->bytes.size());
    const auto bytes = std::span(combined.bytes);
    item::seal(bytes, kMetadataKind, *description);
    std::ranges::copy(*description, bytes.subspan(kFileHeaderBytes).begin());
    std::ranges::copy(stream->bytes, bytes.subspan(prefix).begin());
    return combined;
}

bool ContentQueue::push(FileStream content) {
    if (content.bytes.size() < kFileHeaderBytes || content.bytes.size() > wire::kStreamLimit)
        return false;
    // Compression can leave a small queued item holding space for its entire original.
    content.bytes.shrink_to_fit();
    items_.push_back(std::move(content));
    return true;
}

std::size_t ContentQueue::plannedBytes() const {
    return plan(items_, nullptr);
}

PreparedBatch ContentQueue::take() {
    PreparedBatch batch;
    const auto total = plan(items_, &batch.ends);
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
