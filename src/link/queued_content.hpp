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
    PreparedBatch take() { return take(plannedItems()); }
    PreparedBatch take(std::size_t items);
    // The same prefix, still queued.
    PreparedBatch batch(std::size_t items) const;

   private:
    std::deque<FileStream> items_;
};

}  // namespace ultra::link
