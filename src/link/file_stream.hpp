#pragma once

// A file as a stream (docs/design/link.md): an 8-byte header, the file's length and its CRC-32C
// (both big-endian), then its bytes, cut into pieces of a frame's capacity, each carrying its
// offset in the stream (docs/design/wire.md). Only the stream's last piece may be short (wire pads
// it). The receiver places each piece ARQ delivers at its offset and checks the length and the CRC.

#include <cstddef>
#include <cstdint>
#include <map>
#include <span>
#include <vector>

#include "link/stream_piece.hpp"
#include "wire/data_frame.hpp"

namespace ultra::link {

inline constexpr std::size_t kFileHeaderBytes = 8;
// The largest file a stream carries: the offset field's reach less the header.
inline constexpr std::size_t kMaxFileBytes = wire::kStreamLimit - kFileHeaderBytes;

// The pieces of `file` (file.size() <= kMaxFileBytes), each `capacity` bytes (> 0) but the last,
// at their offsets from 0.
std::vector<StreamPiece> cutFile(std::span<const std::uint8_t> file, std::size_t capacity);

class FileAssembler {
   public:
    enum class Status : std::uint8_t { Receiving, Complete, Corrupt };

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

    std::vector<std::uint8_t> stream_;
    std::map<std::size_t, std::size_t> held_;  // the held intervals, start -> end, disjoint
    Status status_ = Status::Receiving;
};

}  // namespace ultra::link
