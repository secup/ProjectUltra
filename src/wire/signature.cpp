#include "wire/signature.hpp"

#include <cassert>

namespace ultra::wire {

namespace {

bool unicast(StationHash station) {
    return station != kNoStation && station != kEveryStation;
}

bool assigned(std::uint8_t code) {
    return code == static_cast<std::uint8_t>(ControlCode::Bits224) ||
           code == static_cast<std::uint8_t>(ControlCode::Bits336);
}

}  // namespace

std::array<std::uint8_t, kSignatureInfoBytes> packSignature(const Signature& signature) {
    assert(unicast(signature.station) && signature.station.value <= 0xFFFFFFU);
    assert(signature.deaf_after_class <= 0xF);
    assert((signature.kind == SignatureKind::Answer) == signature.reply_code.has_value());
    const std::uint32_t code =
        signature.reply_code ? static_cast<std::uint32_t>(*signature.reply_code) : 0U;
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
    if (!assigned(low)) return std::nullopt;
    return Signature{kind, station, deaf_after_class, static_cast<ControlCode>(low)};
}

}  // namespace ultra::wire
