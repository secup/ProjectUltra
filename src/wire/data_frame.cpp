#include "wire/data_frame.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "wire/station.hpp"

namespace ultra::wire {

namespace {

constexpr std::uint16_t kDataKeyDomain = 0x444B;  // "DK"

// Byte 0: bit 0 last of turn, bit 1 epoch rebase, bit 2 partial, bits 3-5 zero, bits 6-7 move
// epoch. Byte 3: index in the high nibble, count - 1 in the low.
constexpr std::uint8_t kLastOfTurn = 0x01;
constexpr std::uint8_t kEpochRebase = 0x02;
constexpr std::uint8_t kPartial = 0x04;
constexpr std::uint8_t kReservedBits = 0x38;
constexpr int kEpochShift = 6;
constexpr std::uint8_t kPadMark = 0x80;
constexpr int kNibbleBits = 4;
constexpr std::uint8_t kCountMask = 0x0F;  // count - 1, the low nibble: 1..16 frames

}  // namespace

std::uint32_t dataKey(std::uint32_t pair_key, std::uint16_t call_seq) {
    return callKey(pair_key, call_seq, kDataKeyDomain);
}

void packData(const DataHeader& header, std::span<const std::uint8_t> payload,
              std::span<std::uint8_t> content) {
    assert(content.size() >= kDataHeaderBytes);
    assert(payload.size() <= dataCapacityBytes(content.size()));
    assert(header.count >= 1 && header.count - 1 <= kCountMask && header.index < header.count);
    assert(header.move_epoch < 4);
    const bool partial = payload.size() < dataCapacityBytes(content.size());
    content[0] = static_cast<std::uint8_t>(
        (header.last_of_turn ? kLastOfTurn : 0U) | (header.epoch_rebase ? kEpochRebase : 0U) |
        (partial ? kPartial : 0U) | (static_cast<unsigned>(header.move_epoch) << kEpochShift));
    content[1] = static_cast<std::uint8_t>(header.seq >> 8);
    content[2] = static_cast<std::uint8_t>(header.seq);
    content[3] = static_cast<std::uint8_t>((header.index << kNibbleBits) | (header.count - 1));
    const std::span<std::uint8_t> body = content.subspan(kDataHeaderBytes);
    std::copy(payload.begin(), payload.end(), body.begin());
    if (!partial) return;
    body[payload.size()] = kPadMark;
    std::fill(body.begin() + static_cast<std::ptrdiff_t>(payload.size()) + 1, body.end(),
              std::uint8_t{0});
}

std::optional<DataFrame> parseData(std::span<const std::uint8_t> content) {
    if (content.size() < kDataHeaderBytes) return std::nullopt;
    const std::uint8_t flags = content[0];
    if ((flags & kReservedBits) != 0) return std::nullopt;
    const DataHeader header{.seq = static_cast<std::uint16_t>((content[1] << 8) | content[2]),
                            .index = static_cast<std::uint8_t>(content[3] >> kNibbleBits),
                            .count = static_cast<std::uint8_t>((content[3] & kCountMask) + 1),
                            .last_of_turn = (flags & kLastOfTurn) != 0,
                            .epoch_rebase = (flags & kEpochRebase) != 0,
                            .move_epoch = static_cast<std::uint8_t>(flags >> kEpochShift)};
    if (header.index >= header.count) return std::nullopt;
    std::span<const std::uint8_t> payload = content.subspan(kDataHeaderBytes);
    if ((flags & kPartial) != 0) {
        // The payload ends at the last nonzero byte, which must be the mark.
        const auto mark =
            std::find_if(payload.rbegin(), payload.rend(), [](std::uint8_t b) { return b != 0; });
        if (mark == payload.rend() || *mark != kPadMark) return std::nullopt;
        payload = payload.first(static_cast<std::size_t>(payload.rend() - mark) - 1);
    }
    return DataFrame{header, payload};
}

}  // namespace ultra::wire
