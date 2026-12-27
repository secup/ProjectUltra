#pragma once

// Finite content for one peer (docs/design/link.md, The stream). Preparation and
// batching run off the audio path. Session decides whether a callsign item fits.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

#include "link/file_stream.hpp"
#include "link/item_metadata.hpp"

namespace ultra::link {

// One logical item, including its metadata when needed. None on invalid metadata,
// an encoding error or a combined size beyond the stream's reach.
std::optional<FileStream> encodeItem(const ItemMetadata& metadata,
                                     std::span<const std::uint8_t> original);

// What one batch has room for: the stream's reach, and as many original bytes, since filling one
// hole at the receiver can release every original at once.
class BatchRoom {
   public:
    // Room for one more item; false, and nothing taken, when it does not fit.
    bool take(std::size_t encoded_bytes, std::size_t original_bytes);

   private:
    std::size_t encoded_ = 0;
    std::size_t original_ = 0;
};

struct PreparedBatch {
    FileStream stream;
    // One exclusive end per logical item, measured before any caller's callsign item.
    std::vector<std::uint32_t> ends;
};

class ContentQueue {
   public:
    // Each entry is the whole result of encodeItem. Reject an impossible size up front
    // so the head can always leave in the next batch.
    bool push(FileStream content);
    bool empty() const { return items_.empty(); }

    // Encoded bytes in the largest ordered prefix that fits the stream and the receiver's
    // original-byte budget, and its item count. Take it only once the batch is sent: items queued
    // later only append, so the first `items` are still that prefix.
    std::size_t plannedBytes() const;
    std::size_t plannedItems() const;
    std::vector<std::uint8_t> plannedContent() const;
    PreparedBatch take() { return take(plannedItems()); }
    PreparedBatch take(std::size_t items);
    // Drops all but the first `items`; returns how many went.
    std::size_t keep(std::size_t items);

   private:
    std::deque<FileStream> items_;
};

}  // namespace ultra::link
