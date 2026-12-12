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
    KnownBits known;
    known.values.resize(content.size() + kCrcBytes);
    known.mask.assign(content.size() + kCrcBytes, 0);
    // Whitening XORs a fixed stream: each content bit lands whitened in its own place.
    sealInfoBlock(content, key, known.values);
    std::copy(content_mask.begin(), content_mask.end(), known.mask.begin());
    const bool all = std::all_of(content_mask.begin(), content_mask.end(),
                                 [](std::uint8_t m) { return m == 0xFF; });
    if (all)
        std::fill(known.mask.begin() + static_cast<std::ptrdiff_t>(content.size()),
                  known.mask.end(), std::uint8_t{0xFF});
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
