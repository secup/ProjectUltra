#pragma once

// What a station knows of a block before decoding it: the bits a known-bits decoder may pin
// (docs/design/wire.md, Known bits). Laid out as the sealed block fec decodes - the whitened
// content, then the CRC - with bit i of a block at (byte[i / 8] >> (7 - i % 8)) & 1.

#include <cstdint>
#include <span>
#include <vector>

#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

struct KnownBits {
    std::vector<std::uint8_t> values;  // the known bits' values; 0 where unknown
    std::vector<std::uint8_t> mask;    // 1 where known
};

// The block sealed from `content` under `key`, known where `content_mask` is set: the whitened
// content there. The body's whitening is keyed by the head (kHeadBytes), so a mask that leaves any
// head bit unknown leaves the whole body unknown too; the head's own known bits stay known.
// The CRC is never known: a decoder that pins it checks nothing, and its template would win on any
// waveform; a fully known content still leaves the CRC as the decode's evidence.
KnownBits knownBlock(std::span<const std::uint8_t> content,
                     std::span<const std::uint8_t> content_mask, std::uint32_t key);

// The answer a caller expects: a ConnectAck with its seq, from the peer `answerer` to `caller`.
// Everything but its five fields (rung, codewords, SNR, verdict, deaf-after) and the CRC is known.
KnownBits knownConnectAck(std::uint16_t seq, const Callsign& answerer, StationHash caller);

}  // namespace ultra::wire
