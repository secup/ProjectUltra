#include "wire/known_block.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>

#include "wire/info_block.hpp"

namespace ultra::wire {

namespace {

// The ConnectAck's fields: bytes 19-23 of the long frame (docs/design/wire.md).
constexpr std::size_t kAckFieldsFrom = 19;
constexpr std::size_t kAckFields = 5;

}  // namespace

KnownBits knownBlock(std::span<const std::uint8_t> content,
                     std::span<const std::uint8_t> content_mask, std::uint32_t key) {
    assert(content_mask.size() == content.size());
    // An unknown head bit would leave the body's whitening stream, so every body bit, unknown.
    assert(std::all_of(
        content_mask.begin(),
        content_mask.begin() + static_cast<std::ptrdiff_t>(std::min(content.size(), kHeadBytes)),
        [](std::uint8_t byte) { return byte == 0xFF; }));
    KnownBits known;
    known.values.resize(content.size() + kCrcBytes);
    known.mask.assign(content.size() + kCrcBytes, 0);
    // With the head known, whitening XORs a known stream: each content bit lands whitened in its
    // own place.
    sealInfoBlock(content, key, known.values);
    // The CRC is never pinned: it is the decode's own check. With every bit pinned, a decoder
    // could only return the template, and would accept it on any waveform with any evidence.
    std::copy(content_mask.begin(), content_mask.end(), known.mask.begin());
    for (std::size_t i = 0; i < known.values.size(); ++i)
        known.values[i] &= known.mask[i];
    return known;
}

KnownBits knownConnectAck(std::uint16_t seq, const Callsign& answerer, StationHash caller) {
    ControlFrame frame{};
    frame.seq = seq;
    frame.from = hashCallsign(answerer);
    frame.to = caller;
    ConnectAck ack{};
    ack.answerer = answerer;
    frame.body = ack;
    std::vector<std::uint8_t> content(kLongContentBytes);
    packControl(frame, content);
    std::vector<std::uint8_t> mask(kLongContentBytes, 0xFF);
    std::fill_n(mask.begin() + kAckFieldsFrom, kAckFields, std::uint8_t{0});
    return knownBlock(content, mask, pairKey(frame.from, caller));
}

}  // namespace ultra::wire
