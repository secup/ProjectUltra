#pragma once

#include <cstdint>
#include <functional>
#include <span>

#include "fec/codec.hpp"

namespace ultra::rx {

// Each frame keeps the acceptance in force at its start. Equal information lengths can use
// different codes. The judge needs the actual code before a decode can end the search.
using Acceptance =
    std::function<bool(std::span<const std::uint8_t> info, const fec::CodeSpec& code)>;

constexpr bool sameCode(const fec::CodeSpec& a, const fec::CodeSpec& b) {
    return a.info_bits == b.info_bits && a.air_bits == b.air_bits;
}

// The codec owns its code. Bind it to the judge for the duration of this synchronous decode,
// including every iteration, without copying the function or retaining a pointer to a candidate.
struct CheckedDecoder {
    fec::Codec& codec;
    const Acceptance& accepts;

    fec::DecodeOutcome decode(std::span<const fec::Llr> llrs, std::span<std::uint8_t> info,
                              fec::KnownBits known = {}, std::span<fec::Llr> posterior = {}) const {
        return codec.decode(llrs, {.accepts = check, .context = this}, info, known, posterior);
    }

   private:
    static bool check(std::span<const std::uint8_t> info, const void* context) {
        const auto& decoder = *static_cast<const CheckedDecoder*>(context);
        return decoder.accepts(info, decoder.codec.spec());
    }
};

}  // namespace ultra::rx
