#pragma once

// The items of a stream heard in part (docs/design/link.md, Read in part): a listener misses frames
// and cannot ask again. Items are found wherever their bytes are whole: at a known boundary, or
// behind a hole by trying every byte as a header until the length fits what is held and the
// content's CRC-32C passes. Each byte is tried once, however the stream arrives, and what a try
// costs does not grow with the length its header claims: others decide what is on the air.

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
#include "link/stretch_crc.hpp"
#include "wire/station.hpp"

namespace ultra::link {

struct FoundItem {
    DeliveredItem item;
    // Whether what stands before it was read, so that its metadata is known to be its own. False:
    // its name and type may have been missed, and a DescribedItem may follow.
    bool described;
};
// What an item given undescribed is, known since the bytes before it came.
struct DescribedItem {
    std::uint32_t end;  // the item's DeliveredItem::end
    ItemMetadata metadata;
};

class ItemSearch {
   public:
    // `sender`: the stream's, whose callsign item it may begin with.
    explicit ItemSearch(wire::StationHash sender) : sender_(sender) {}

    // A frame's payload at its offset. A byte already held keeps its first value: both frames'
    // checksums passed, so the two differ only by a false pass, and the item's own CRC decides.
    void add(std::uint32_t offset, std::span<const std::uint8_t> bytes);
    // The items made whole since the last call.
    std::vector<FoundItem> take();
    // Those given before that were described since the last call.
    std::vector<DescribedItem> takeDescribed();

    // The sender's callsign, once its item was read.
    std::optional<wire::Callsign> sender() const { return callsign_; }
    std::size_t heldBytes() const;
    // The gaps before and between the bytes held: what a resend could still fill.
    std::size_t holes() const;
    // The bytes read for checksums, and made of compressed ones, so far: the search's work.
    std::uint64_t workBytes() const { return work_; }

   private:
    // A head that may be an item's, its record not whole yet.
    struct Waiting {
        std::size_t start;
        ItemHead head;
    };
    // Bytes held without a gap. Offsets are the stream's.
    struct Run {
        std::size_t start = 0;
        std::vector<std::uint8_t> bytes{};
        std::map<std::size_t, std::size_t> untried{};   // [from, to) not tried as a header
        std::multimap<std::size_t, Waiting> waiting{};  // by the record's end
        bool grown = true;
        StretchCrc crc{};  // of `bytes`

        std::size_t end() const { return start + bytes.size(); }
        // One past the last offset whose header is held.
        std::size_t headsEnd() const;
        std::span<const std::uint8_t> from(std::size_t offset) const {
            return std::span(bytes).subspan(offset - start);
        }
    };
    struct Record {
        std::size_t end;
        bool content;
        bool described;
    };
    enum class Tried : std::uint8_t { NoItem, Taken, Incomplete };

    void join(Run& run, Run next) const;
    void search(Run& run, std::vector<FoundItem>& found);
    void takeWaiting(Run& run, std::vector<FoundItem>& found);
    std::size_t believedUntil(const Run& run) const;
    Tried tryAt(Run& run, std::size_t offset, std::vector<FoundItem>& found);
    Tried tryCallsign(Run& run);
    bool takeRecord(Run& run, const Waiting& at, std::vector<FoundItem>& found);
    void close(Run& run, std::size_t start, Record record);
    ItemMetadata describe(std::size_t start) const;

    wire::StationHash sender_;
    std::optional<wire::Callsign> callsign_;
    std::map<std::size_t, Run> runs_;               // by first offset, none touching
    std::map<std::size_t, Record> records_;         // the items read, by their start
    std::set<std::size_t> boundaries_{0};           // where an item is known to begin
    std::map<std::size_t, ItemMetadata> metadata_;  // by the end of the record that holds it
    std::vector<DescribedItem> described_;
    std::uint64_t work_ = 0;
};

}  // namespace ultra::link
