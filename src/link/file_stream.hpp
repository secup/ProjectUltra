#pragma once

// Finite stream items (docs/design/link.md). The caller measures the encoded stream
// before setup. Each piece and each re-cut names an offset in those same bytes. The receiver
// checks the CRC of the transmitted content before expanding it.

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <vector>

#include "link/item_header.hpp"
#include "link/item_metadata.hpp"
#include "link/item_record.hpp"
#include "link/stream_piece.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::link {

struct FileStream {
    std::vector<std::uint8_t> bytes;  // header included, ready to cut at the negotiated capacity
    std::size_t original_bytes = 0;   // uncompressed content only, summed across a batch
    // Offset of the first encoded content byte in a stream from encodeFile.
    std::size_t headerBytes() const;
};

// Off the audio path. None on a size or compressor error. Raw when deflate plus its
// original-length field cannot save a byte.
std::optional<FileStream> encodeFile(std::span<const std::uint8_t> file);

struct DeliveredItem {
    ItemMetadata metadata;
    std::vector<std::uint8_t> bytes;
    std::uint32_t end;  // exclusive encoded offset, including any callsign and metadata
};

// What an interrupted stream left at its receiver: its bytes up to the first one missing, of which
// [0, delivered) are items the operator has.
struct KeptStream {
    std::vector<std::uint8_t> bytes;
    std::uint32_t delivered = 0;
};

class FileAssembler {
   public:
    enum class Status : std::uint8_t { Receiving, Complete, Corrupt };

    FileAssembler() = default;
    // A short call with content must open with its caller's callsign item.
    // A finite count names the whole encoded stream. Zero leaves a single self-delimiting
    // content item. The saturated count names a lower bound, never an offset limit.
    explicit FileAssembler(wire::StationHash caller, std::uint16_t payload_bytes = 0)
        : expected_(caller), advertised_(payload_bytes) {}
    // A later turn's stream, of no announced size: any number of items, complete at each item's end
    // until a further byte is seen.
    static FileAssembler openEnded() {
        FileAssembler sink;
        sink.open_ = true;
        return sink;
    }
    // The interrupted stream goes on, at its own offsets, in a call that names its caller. The
    // count is the whole stream's, `kept` included. What was delivered is not delivered again.
    FileAssembler(KeptStream kept, std::uint16_t payload_bytes);
    // None of a corrupt stream, nor of one whose first byte is missing.
    std::optional<KeptStream> kept() const;
    std::optional<wire::Callsign> caller() const { return caller_; }
    // Whether the stream itself names its caller, at offset zero.
    bool namesCaller() const { return expected_ != wire::kNoStation; }

    // A piece ARQ delivered, placed at its offset. Corrupt on a byte past the stream's end, or on
    // a byte held already with another value (a bug or a false CRC pass: Mac, S2); a byte held
    // already with the same value is placed once.
    void add(std::uint32_t offset, std::span<const std::uint8_t> bytes);

    // A held or staged frame can prove the stream continues past a completed item.
    // Record only its extent. ARQ still decides when add() may see the bytes.
    void observeEnd(std::size_t end);
    // Bytes of the stream placed so far, and all of them where the announcement names an end.
    std::uint32_t heldBytes() const;
    std::optional<std::uint32_t> streamBytes() const;
    // The announced stream's bytes neither placed nor in `claimed`, the disjoint pieces ARQ holds
    // and its ACK claims; nullopt where the announcement names no end (absent or saturated). A
    // claimed piece may lie over bytes an adoption placed (a re-cut sends those again): they count
    // once. A frame staged for an epoch not yet adopted still counts as missing.
    std::optional<std::size_t> missingBytes(std::span<const StreamInterval> claimed = {}) const;
    // The same bytes as the lengths of their unbroken runs, in stream order.
    std::optional<std::vector<std::size_t>> missingRuns(
        std::span<const StreamInterval> claimed = {}) const;
    Status status() const {
        return status_ == Status::Complete && cursor_ < observed_end_ ? Status::Receiving : status_;
    }
    // Release everything this burst completed together. A failure in the same burst
    // invalidates the entire pending group. Earlier groups stay delivered.
    std::vector<DeliveredItem> finishBurst();
    // Single-item view after completion and before finishBurst().
    std::span<const std::uint8_t> file() const;

   private:
    // One item, whose own header gives the stream's end.
    bool single() const { return advertised_ == 0 && !open_; }
    // Writes [offset, offset + bytes.size()) where not held, comparing where held; false on a
    // mismatch.
    bool place(std::size_t offset, std::span<const std::uint8_t> bytes);
    void settle();
    bool accept(std::span<const std::uint8_t> record, const ItemHead& head);
    bool settleContent(std::size_t covered);
    std::size_t limit() const;

    wire::StationHash expected_ = wire::kNoStation;
    std::optional<wire::Callsign> caller_;

    std::uint16_t advertised_ = 0;
    bool open_ = false;
    std::size_t observed_end_ = 0;    // lower bound where no exact end is announced
    std::size_t cursor_ = 0;          // first unparsed byte
    std::uint32_t delivered_ = 0;     // the end of what finishBurst() released
    std::size_t original_bytes_ = 0;  // checked before each allocation, across bursts
    std::optional<ItemMetadata> metadata_;
    std::vector<DeliveredItem> pending_;
    std::vector<std::uint8_t> stream_;
    std::map<std::size_t, std::size_t> held_;  // the held intervals, start -> end, disjoint
    Status status_ = Status::Receiving;
};

}  // namespace ultra::link
