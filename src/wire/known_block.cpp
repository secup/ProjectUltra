#include "wire/known_block.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <optional>

#include "base/rung.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::wire {

namespace {

// Both answers carry the same five variable bytes (packAnswer in control_frame.cpp).
// Only the long answer puts a callsign between the head and those fields.
constexpr std::size_t kAckFields = 5;

template <std::size_t N>
KnownBits knownAnswer(const ControlFrame& frame, std::size_t fields_from, std::uint32_t key) {
    std::array<std::uint8_t, N> content{};
    packControl(frame, content);
    std::array<std::uint8_t, N> mask{};
    mask.fill(0xFF);
    std::ranges::fill(std::span(mask).subspan(fields_from, kAckFields), std::uint8_t{0});
    return knownBlock(content, mask, key);
}

}  // namespace

KnownBits knownBlock(std::span<const std::uint8_t> content,
                     std::span<const std::uint8_t> content_mask, std::uint32_t key) {
    assert(content_mask.size() == content.size());
    const std::size_t head = std::min(content.size(), kHeadBytes);
    // The body's whitening stream is keyed by the head: with any head bit unknown, so is every body
    // bit. The head's own known bits ride the fixed stream and stay known.
    const bool head_known =
        std::all_of(content_mask.begin(), content_mask.begin() + static_cast<std::ptrdiff_t>(head),
                    [](std::uint8_t byte) { return byte == 0xFF; });
    KnownBits known;
    known.values.resize(content.size() + kCrcBytes);
    known.mask.assign(content.size() + kCrcBytes, 0);
    // With the head known, whitening XORs a known stream: each content bit lands whitened in its
    // own place.
    sealInfoBlock(content, key, known.values);
    // The CRC is never pinned: it is the decode's own check. With every bit pinned, a decoder
    // could only return the template, and would accept it on any waveform with any evidence.
    const std::size_t known_through = head_known ? content.size() : head;
    std::copy_n(content_mask.begin(), known_through, known.mask.begin());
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
    return knownAnswer<kLongContentBytes>(frame, kHeadBytes + kCallsignBytes,
                                          pairKey(frame.from, caller));
}

std::optional<KnownBits> knownShortConnectAck(std::uint16_t seq, StationHash answerer,
                                              StationHash caller, std::uint32_t callee_key) {
    ShortConnectAck ack{};
    ack.rung = kRungs.front().code;  // pack a valid answer even though its rung stays free
    const ControlFrame frame{seq, answerer, caller, ack};
    if (!validShortCall(frame)) return std::nullopt;
    return knownAnswer<kShortContentBytes>(frame, kHeadBytes, controlKey(frame, callee_key));
}

KnownBits knownCallBurst(std::uint16_t seq, StationHash caller, StationHash callee,
                         std::uint32_t callee_key) {
    const ControlFrame frame{
        seq, caller, callee,
        CallBurst{
            .frames = 1, .rung = kOfdmRungCodes.front(), .deaf_after_ms = 0, .payload_bytes = 0}};
    std::array<std::uint8_t, kShortContentBytes> content{};
    packControl(frame, content);
    std::array<std::uint8_t, kShortContentBytes> mask{};
    std::fill_n(mask.begin(), kHeadBytes, std::uint8_t{0xFF});
    return knownBlock(content, mask, controlKey(frame, callee_key));
}

}  // namespace ultra::wire
