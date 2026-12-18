#pragma once

// A file as one content item (docs/design/link.md). The caller measures the encoded stream
// before setup. Each piece and each re-cut names an offset in those same bytes. The receiver
// checks the CRC of the transmitted content before expanding it.

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <vector>

#include "link/item_header.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::link {

// The largest file a stream carries: the offset field's reach less the header.
inline constexpr std::size_t kMaxFileBytes = wire::kStreamLimit - kFileHeaderBytes;

struct FileStream {
    std::vector<std::uint8_t> bytes;  // header included, ready to cut at the negotiated capacity
    std::size_t original_bytes = 0;   // uncompressed content only, summed across a batch
    // Offset of the first encoded content byte in a stream from encodeFile.
    std::size_t headerBytes() const;
};

// Off the audio path. None on a size or compressor error. Raw when deflate plus its
// original-length field cannot save a byte.
std::optional<FileStream> encodeFile(std::span<const std::uint8_t> file);

class FileAssembler {
   public:
    enum class Status : std::uint8_t { Receiving, Complete, Corrupt };

    FileAssembler() = default;
    // A short call with content must open with its caller's callsign item.
    explicit FileAssembler(wire::StationHash caller) : expected_(caller) {}
    std::optional<wire::Callsign> caller() const { return caller_; }

    // A piece ARQ delivered, placed at its offset. Corrupt on a byte past the stream's end, or on
    // a byte held already with another value (a bug or a false CRC pass: Mac, S2); a byte held
    // already with the same value is placed once.
    void add(std::uint32_t offset, std::span<const std::uint8_t> bytes);

    Status status() const { return status_; }
    // The file's bytes, once Complete.
    std::span<const std::uint8_t> file() const;

   private:
    // Writes [offset, offset + bytes.size()) where not held, comparing where held; false on a
    // mismatch.
    bool place(std::size_t offset, std::span<const std::uint8_t> bytes);
    void settle();
    void settleContent(std::size_t prefix, std::size_t covered);

    wire::StationHash expected_ = wire::kNoStation;
    std::optional<wire::Callsign> caller_;

    std::vector<std::uint8_t> stream_;
    std::vector<std::uint8_t> expanded_;       // only for a complete compressed item
    std::map<std::size_t, std::size_t> held_;  // the held intervals, start -> end, disjoint
    Status status_ = Status::Receiving;
};

}  // namespace ultra::link
