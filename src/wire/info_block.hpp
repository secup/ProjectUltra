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
// Of bytes in two parts, the first one's checksum `before`.
std::uint32_t crc32cAfter(std::uint32_t before, std::span<const std::uint8_t> bytes);
// Of the last `count` bytes of a stretch, from the checksum of all of it and that of what stands in
// front of them. Its cost does not depend on `count`.
std::uint32_t crc32cOfLast(std::uint32_t whole, std::uint32_t front, std::uint32_t count);

// A block content's head: a control frame's kind, seq and two station hashes (control_frame.hpp);
// a data frame's header (flags, seq) and its first six payload bytes (data_frame.hpp).
inline constexpr std::size_t kHeadBytes = 9;

// A block's content is whitened in two streams: its head by a fixed stream, the rest by a stream
// keyed by the head's plain bytes. Whitening, the CRC and the code are linear, so under one fixed
// stream two frames differing in a few bits (seqs a and a+1 of equal payload, a Connect and its
// next retry) shared 70-85 % of their air bits, past what rx's copy test can tell from a
// copy. Keyed by the head, frames differing there (in seq, kind or either station) share about
// half: a copy is bit-identical, a distinct frame is not. Not keyed by the CRC: a head known in
// advance (a ConnectAck's) keeps its whole stream known, so its known bits stay pinnable
// (known_block.hpp); a CRC is never known.

// XORs the fixed whitening stream onto `bytes`: whitening and de-whitening are the same
// operation. The tone ACK's content uses it alone (ack_word.hpp); a block's head uses its start.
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
