#include "fec/codec.hpp"

#include <cassert>
#include <variant>

#include "fec/rs16.hpp"
#include "fec/turbo.hpp"

namespace ultra::fec {

bool decodesWithoutKnownBits(const CodeSpec& spec) {
    return spec.family != CodeFamily::ReedSolomon16 || spec.info_bits <= kRs16MaxFreeBits;
}

bool isValid(const CodeSpec& spec) {
    return spec.family == CodeFamily::ReedSolomon16 ? isValidRs16(spec) : isValidTurbo(spec);
}

// The spec's family's code; every call goes to it.
struct Codec::Impl {
    using Code = std::variant<TurboCode, Rs16Code>;

    explicit Impl(const CodeSpec& spec) : code(make(spec)) {}

    static Code make(const CodeSpec& spec) {
        assert(isValid(spec));
        if (spec.family == CodeFamily::ReedSolomon16)
            return Code(std::in_place_type<Rs16Code>, spec);
        return Code(std::in_place_type<TurboCode>, spec);
    }

    Code code;
};

Codec::Codec(const CodeSpec& spec) : impl_(std::make_unique<Impl>(spec)) {}
Codec::~Codec() = default;
Codec::Codec(Codec&&) noexcept = default;
Codec& Codec::operator=(Codec&&) noexcept = default;

const CodeSpec& Codec::spec() const {
    return std::visit([](const auto& code) -> const CodeSpec& { return code.spec(); }, impl_->code);
}

std::size_t Codec::systematicAirBits() const {
    return std::visit([](const auto& code) { return code.systematicAirBits(); }, impl_->code);
}

void Codec::encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const {
    std::visit([&](const auto& code) { code.encode(info, air); }, impl_->code);
}

DecodeOutcome Codec::decode(std::span<const Llr> air_llrs, InfoCheck check,
                            std::span<std::uint8_t> info, KnownBits known,
                            std::span<Llr> air_posterior) {
    return std::visit(
        [&](auto& code) { return code.decode(air_llrs, check, info, known, air_posterior); },
        impl_->code);
}

}  // namespace ultra::fec
