#include "wire/signature.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>

namespace ultra::wire {

namespace {

// The answer's low nibble: its top bit names the next chirp Short, its choices take the rest.
constexpr std::uint8_t kReplyShortBit = 0x8;

bool unicast(StationHash station) {
    return station != kNoStation && station.value < kEveryStation.value;
}

bool assigned(std::uint8_t code) {
    return code == static_cast<std::uint8_t>(ControlCode::Bits224) ||
           code == static_cast<std::uint8_t>(ControlCode::Bits336);
}

static_assert(kFirstBurstChoice + kFirstBurstCaps.size() == kReplyShortBit);

std::uint8_t choiceOf(const Signature& answer) {
    if (!answer.first_burst_cap)
        return static_cast<std::uint8_t>(answer.reply_code.value_or(kDecliningCode));
    const auto at = std::ranges::find(kFirstBurstCaps, *answer.first_burst_cap);
    return static_cast<std::uint8_t>(kFirstBurstChoice + (at - kFirstBurstCaps.begin()));
}

}  // namespace

std::optional<RungCode> namedFirstBurstCap(RungCode cap) {
    std::optional<RungCode> named;
    for (const RungCode rung : kFirstBurstCaps)
        if (rung.value <= cap.value) named = rung;
    return named;
}

bool validSignature(const Signature& signature) {
    if (!unicast(signature.station) || signature.deaf_after_class > 0xF) return false;
    switch (signature.kind) {
        case SignatureKind::Call:
            return !signature.reply_code && !signature.reply_short && !signature.first_burst_cap;
        case SignatureKind::Answer:
            if (signature.first_burst_cap)
                return signature.reply_code == kDecliningCode &&
                       std::ranges::count(kFirstBurstCaps, *signature.first_burst_cap) == 1;
            return signature.reply_code &&
                   assigned(static_cast<std::uint8_t>(*signature.reply_code));
    }
    return false;  // an unassigned kind
}

std::array<std::uint8_t, kSignatureInfoBytes> packSignature(const Signature& signature) {
    assert(validSignature(signature));
    const std::uint32_t code =
        (signature.kind == SignatureKind::Answer ? std::uint32_t{choiceOf(signature)} : 0U) |
        (signature.reply_short ? kReplyShortBit : 0U);
    const std::uint32_t word =
        (signature.station.value << 8) | (std::uint32_t{signature.deaf_after_class} << 4) | code;
    return {static_cast<std::uint8_t>(word >> 24), static_cast<std::uint8_t>(word >> 16),
            static_cast<std::uint8_t>(word >> 8), static_cast<std::uint8_t>(word)};
}

std::optional<Signature> parseSignature(std::span<const std::uint8_t, kSignatureInfoBytes> info,
                                        SignatureKind kind) {
    const StationHash station{(std::uint32_t{info[0]} << 16) | (std::uint32_t{info[1]} << 8) |
                              std::uint32_t{info[2]}};
    if (!unicast(station)) return std::nullopt;
    const auto deaf_after_class = static_cast<std::uint8_t>(info[3] >> 4);
    const auto low = static_cast<std::uint8_t>(info[3] & 0xFU);
    if (kind == SignatureKind::Call)
        return low == 0 ? std::optional(Signature{kind, station, deaf_after_class, std::nullopt})
                        : std::nullopt;
    const auto choice = static_cast<std::uint8_t>(low & ~kReplyShortBit);
    Signature answer{kind, station, deaf_after_class, kDecliningCode, (low & kReplyShortBit) != 0};
    if (choice >= kFirstBurstChoice)
        answer.first_burst_cap = kFirstBurstCaps[std::size_t{choice} - kFirstBurstChoice];
    else if (assigned(choice))
        answer.reply_code = static_cast<ControlCode>(choice);
    else
        return std::nullopt;
    return answer;
}

std::optional<Signature> openSignature(std::span<const std::uint8_t> info, SignatureKind kind) {
    if (info.size() != kSignatureInfoBytes) return std::nullopt;
    return parseSignature(info.first<kSignatureInfoBytes>(), kind);
}

}  // namespace ultra::wire
