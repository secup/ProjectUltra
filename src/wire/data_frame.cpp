#include "wire/data_frame.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "wire/field_widths.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

constexpr std::uint16_t kDataKeyDomain = 0x444B;  // "DK"

// Byte 0: bit 1 epoch rebase, bit 2 partial, bits 6-7 move epoch; bits 0 and 3-5 zero (bit 0
// was the turn flag, bit-for-bit the old layout's other flags).
constexpr std::uint8_t kEpochRebase = 0x02;
constexpr std::uint8_t kPartial = 0x04;
constexpr std::uint8_t kReservedBits = 0x39;
constexpr int kEpochShift = 6;
constexpr std::uint8_t kPadMark = 0x80;

}  // namespace

std::uint32_t dataKey(std::uint32_t pair_key, std::uint16_t call_seq) {
    return callKey(pair_key, call_seq, kDataKeyDomain);
}

void packData(const DataHeader& header, std::span<const std::uint8_t> payload,
              std::span<std::uint8_t> content) {
    assert(content.size() >= kDataHeaderBytes);
    assert(payload.size() <= dataCapacityBytes(content.size()));
    assert(header.move_epoch < kEpochs);
    assert(header.offset < kStreamLimit && payload.size() <= kStreamLimit - header.offset);
    const bool partial = payload.size() < dataCapacityBytes(content.size());
    content[0] = static_cast<std::uint8_t>(
        (header.epoch_rebase ? kEpochRebase : 0U) | (partial ? kPartial : 0U) |
        (static_cast<unsigned>(header.move_epoch) << kEpochShift));
    content[1] = static_cast<std::uint8_t>(header.seq >> 8);
    content[2] = static_cast<std::uint8_t>(header.seq);
    content[3] = static_cast<std::uint8_t>(header.offset >> 16);
    content[4] = static_cast<std::uint8_t>(header.offset >> 8);
    content[5] = static_cast<std::uint8_t>(header.offset);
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
    const DataHeader header{
        .seq = static_cast<std::uint16_t>((content[1] << 8) | content[2]),
        .offset = (std::uint32_t{content[3]} << 16) | (std::uint32_t{content[4]} << 8) | content[5],
        .epoch_rebase = (flags & kEpochRebase) != 0,
        .move_epoch = static_cast<std::uint8_t>(flags >> kEpochShift)};
    std::span<const std::uint8_t> payload = content.subspan(kDataHeaderBytes);
    if ((flags & kPartial) != 0) {
        // The payload ends at the last nonzero byte, which must be the mark.
        const auto mark =
            std::find_if(payload.rbegin(), payload.rend(), [](std::uint8_t b) { return b != 0; });
        if (mark == payload.rend() || *mark != kPadMark) return std::nullopt;
        payload = payload.first(static_cast<std::size_t>(payload.rend() - mark) - 1);
    }
    if (payload.size() > kStreamLimit - header.offset) return std::nullopt;
    return DataFrame{header, payload};
}

}  // namespace ultra::wire
