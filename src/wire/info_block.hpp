#pragma once

// The information block every coded frame carries: its content, whitened, then a CRC-32C of the
// whitened content XORed with the frame's pair key. One layout for every frame of every waveform:
// fec encodes the block as it is and calls infoBlockAccepts on each decoding iteration.

#include <cstddef>
#include <cstdint>
#include <span>

namespace ultra::wire {

inline constexpr std::size_t kCrcBytes = 4;

// The content bytes a block of `info_bytes` holds.
constexpr std::size_t contentBytes(std::size_t info_bytes) {
    return info_bytes - kCrcBytes;
}

// CRC-32C (Castagnoli; reflected, initial and final value 0xFFFFFFFF): "123456789" gives
// 0xE3069283. The CRC is stored after the content big-endian.
std::uint32_t crc32c(std::span<const std::uint8_t> bytes);

// XORs the whitening stream onto `bytes`: whitening and de-whitening are the same operation. Every
// block's content uses it, from its first byte.
void whiten(std::span<std::uint8_t> bytes);

// Writes `content` whitened, then its CRC seeded with `key`, into `block`
// (block.size() == content.size() + kCrcBytes).
void sealInfoBlock(std::span<const std::uint8_t> content, std::uint32_t key,
                   std::span<std::uint8_t> block);

// Whether a candidate block is a frame sealed with `key`. Its signature fits fec's InfoCheck,
// with `key` (a const std::uint32_t*) as the context.
bool infoBlockAccepts(std::span<const std::uint8_t> block, const void* key);

// The content of an accepted block, de-whitened (content.size() == contentBytes(block.size())).
void openInfoBlock(std::span<const std::uint8_t> block, std::span<std::uint8_t> content);

// The key a block was sealed with, read from its own CRC: valid only for a block the decoder
// converged on (block.size() > kCrcBytes). A listener that knows neither station of a session
// recovers its key this way and confirms it on the session's next frame.
std::uint32_t keyOfBlock(std::span<const std::uint8_t> block);

}  // namespace ultra::wire
