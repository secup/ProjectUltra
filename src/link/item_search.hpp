#pragma once

// The items of a stream heard in part (docs/design/link.md, The stream): a listener misses frames
// and cannot ask again. Items are found wherever their bytes are whole: at a known boundary, or
// behind a hole by trying every byte as a header until the length fits what is held and the
// content's CRC-32C passes.

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <vector>

#include "link/file_stream.hpp"
#include "link/item_metadata.hpp"
#include "link/item_record.hpp"
#include "wire/station.hpp"

namespace ultra::link {

class ItemSearch {
   public:
    // `sender`: the stream's, whose callsign item it may begin with.
    explicit ItemSearch(wire::StationHash sender) : sender_(sender) {}

    // A frame's payload at its offset. A byte already held keeps its first value: both frames'
    // checksums passed, so the two differ only by a false pass, and the item's own CRC decides.
    void add(std::uint32_t offset, std::span<const std::uint8_t> bytes);
    // The items made whole since the last call, in stream order.
    std::vector<DeliveredItem> take();

    // The sender's callsign, once its item was read.
    std::optional<wire::Callsign> sender() const { return callsign_; }
    std::size_t heldBytes() const;
    // The gaps before and between the bytes held: what a resend could still fill.
    std::size_t holes() const;

   private:
    void search(std::size_t start, std::span<const std::uint8_t> run,
                std::vector<DeliveredItem>& found);
    std::optional<std::size_t> readCallsign(std::span<const std::uint8_t> run);
    // Whether a whole record at `offset` is an item: remembered, and given if it is content.
    bool takeRecord(std::size_t offset, std::span<const std::uint8_t> record, const ItemHead& head,
                    std::vector<DeliveredItem>& found);

    wire::StationHash sender_;
    std::optional<wire::Callsign> callsign_;
    std::map<std::size_t, std::vector<std::uint8_t>> runs_;  // by first offset, none touching
    std::set<std::size_t> changed_;                          // runs not searched since they grew
    std::map<std::size_t, std::size_t> records_;             // the items read, start -> end
    // What a metadata record says of the item that begins at its end.
    std::map<std::size_t, ItemMetadata> metadata_;
};

}  // namespace ultra::link
