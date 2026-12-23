#pragma once

// The forward-error-correction code of every frame: one turbo codeword per frame, its information
// block rate-matched to exactly the frame's air bits. The codec knows no frame types, no CRC and no
// whitening: the caller passes an InfoCheck, which says whether a candidate information block is
// the one that was sent, and may pass the bits of the block it already knows.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

#include "fec/llr.hpp"

namespace ultra::fec {

// The code's family: the turbo code of every frame, or the Reed-Solomon code of the short call's
// signatures (rs16.hpp).
enum class CodeFamily : std::uint8_t { Turbo, ReedSolomon16 };

// A code: `info_bits` (CRC included, whatever the caller puts there) carried in `air_bits`.
struct CodeSpec {
    std::size_t info_bits;
    std::size_t air_bits;
    CodeFamily family = CodeFamily::Turbo;
    bool operator==(const CodeSpec&) const = default;
};

// The bytes an information block takes, MSB-first: a turbo block's info_bits are whole bytes; a
// signature's (whole nibbles) leave the last byte's low bits unused.
constexpr std::size_t infoBytes(const CodeSpec& spec) {
    return (spec.info_bits + 7) / 8;
}

// The bytes a frame's air bits take, MSB-first: a turbo frame's are whole bytes; a signature's
// 196 leave the last byte's low 4 bits unused.
constexpr std::size_t airBytes(const CodeSpec& spec) {
    return (spec.air_bits + 7) / 8;
}

// Whether a candidate information block (MSB-first bytes) is the one that was sent. The decoder
// asks it on each iteration's hard decisions and stops at the first yes. `context` is the
// caller's, passed back unchanged.
struct InfoCheck {
    bool (*accepts)(std::span<const std::uint8_t> info, const void* context);
    const void* context;
};

// Information bits the receiver knows before decoding: where a bit of `mask` is 1, the block's bit
// equals that of `values` (both infoBytes(spec) bytes, MSB-first, like the block; empty: nothing
// known). The decoder holds them as certain a-priori evidence, wherever rate matching places,
// repeats or omits them on the air.
struct KnownBits {
    std::span<const std::uint8_t> values;
    std::span<const std::uint8_t> mask;
};

enum class DecodeStop : std::uint8_t {
    Accepted,   // the InfoCheck accepted an iteration's decisions
    Converged,  // decisions stopped changing, and the check refused them
    Exhausted,  // the iteration limit, decisions still moving
    NoEnergy,   // the soft bits carry no information (a missing or zeroed frame)
};

struct DecodeOutcome {
    DecodeStop stop;
    int iterations;
    // Sign agreement of the two constituent decoders' extrinsic information on the information
    // bits, 0.5..1: evidence that the soft bits hold a real codeword even when the check refuses.
    float half_agreement;
    // RS16 only, in nats. The acceptance statistic minus its threshold (zero
    // passes). Empty for turbo, for no energy, too many free bits or no eligible
    // word. Reports the comparison without participating in the decision.
    std::optional<double> margin{};
};

// A spec a Codec can be built from. Turbo: info_bits, up to 65536, and air_bits whole bytes, and
// info_bits + 12 <= air_bits <= 6 info_bits + 12. The lower end sends no parity beyond the 12 tail
// bits; the upper sends every systematic and parity bit (rate 1/3) and then one more copy of each.
// ReedSolomon16: isValidRs16.
bool isValid(const CodeSpec& spec);

// Whether a decode can accept with no information bit known: a turbo frame's can; a signature's
// cannot (its decode searches at most kRs16MaxFreeBits free bits, rs16.hpp). A receiver need not
// read a frame of a code that cannot, unless it knows some of its bits.
bool decodesWithoutKnownBits(const CodeSpec& spec);

// One code's tables and workspaces, built once per session configuration, for either family (the
// calls below are the family's: rs16.hpp gives the signatures' decode). encode and decode
// allocate nothing, so they run on the receiver's real-time path. Each has its own workspace: one
// thread may encode while another decodes, but neither call is reentrant.
class Codec {
   public:
    explicit Codec(const CodeSpec& spec);  // spec must be isValid
    ~Codec();
    Codec(Codec&&) noexcept;
    Codec& operator=(Codec&&) noexcept;
    Codec(const Codec&) = delete;
    Codec& operator=(const Codec&) = delete;

    const CodeSpec& spec() const;

    // Air bits that carry an information bit, repeats included. Two blocks that differ in a few
    // information bits share these and about half the rest (a recursive encoder's parity differs
    // at random after the first difference): what rx's copy test must tell a copy from.
    std::size_t systematicAirBits() const;

    // info: infoBytes(spec) bytes, MSB-first. air: airBytes(spec) bytes, MSB-first, in air order.
    void encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const;

    // air_llrs: air_bits soft bits in air order (positive = bit 0, any uniform scale). info
    // receives the final hard decisions whatever the outcome, so a caller may inspect a refused
    // block; known bits come back as given.
    // air_posterior (air_bits entries, or empty: not computed) receives the decoder's final
    // a-posteriori LLR of every air bit, on air_llrs' scale, whatever the stop (0 on NoEnergy): its
    // slot's (systematic, either parity, a tail bit), the same on every copy of a repeated slot; a
    // known bit's is infinite. air_posterior[a] - air_llrs[a] removes the bit's own reading from
    // the direct term only: it fed the other bits over the iterations, and that comes back. Asking
    // for it changes neither the decisions nor the outcome. A max-log posterior overstates its
    // confidence: calibrate it before reading it as a probability.
    DecodeOutcome decode(std::span<const Llr> air_llrs, InfoCheck check,
                         std::span<std::uint8_t> info, KnownBits known = {},
                         std::span<Llr> air_posterior = {});

   private:
    struct Impl;  // the family's code: TurboCode (turbo.hpp) or Rs16Code (rs16.hpp)
    std::unique_ptr<Impl> impl_;
};

}  // namespace ultra::fec
