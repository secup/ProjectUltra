#pragma once

// A file as a stream of frame payloads (docs/design/link.md): an 8-byte header, the file's length
// and its CRC-32C (both big-endian), then its bytes, cut into payloads of a frame's capacity. Only
// the stream's last payload may be short (wire pads it). The receiver concatenates the payloads ARQ
// delivers in order and checks the length and the CRC.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ultra::link {

inline constexpr std::size_t kFileHeaderBytes = 8;

// The payloads of `file`, each `capacity` bytes (> 0) but the last.
std::vector<std::vector<std::uint8_t>> cutFile(std::span<const std::uint8_t> file,
                                               std::size_t capacity);

class FileAssembler {
   public:
    enum class Status : std::uint8_t { Receiving, Complete, Corrupt };

    // The next payload ARQ delivered. A payload after the stream's end makes it Corrupt.
    void add(std::span<const std::uint8_t> payload);

    Status status() const { return status_; }
    // The file's bytes, once Complete.
    std::span<const std::uint8_t> file() const;

   private:
    void settle();

    std::vector<std::uint8_t> stream_;
    Status status_ = Status::Receiving;
};

}  // namespace ultra::link
