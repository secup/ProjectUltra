#pragma once

// The forward-error-correction code of every frame: one turbo codeword per frame, its information
// block rate-matched to exactly the frame's air bits. The codec knows no frame types, no CRC and no
// whitening: the caller passes an InfoCheck, which says whether a candidate information block is
// the one that was sent, and may pass the bits of the block it already knows.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>

#include "fec/llr.hpp"

namespace ultra::fec {

// A code: `info_bits` (CRC included, whatever the caller puts there) carried in `air_bits`.
struct CodeSpec {
    std::size_t info_bits;
    std::size_t air_bits;
    bool operator==(const CodeSpec&) const = default;
};

// Whether a candidate information block (MSB-first bytes) is the one that was sent. The decoder
// asks it on each iteration's hard decisions and stops at the first yes. `context` is the
// caller's, passed back unchanged.
struct InfoCheck {
    bool (*accepts)(std::span<const std::uint8_t> info, const void* context);
    const void* context;
};

// Information bits the receiver knows before decoding: where a bit of `mask` is 1, the block's bit
// equals that of `values` (both info_bits / 8 bytes, MSB-first, like the block; empty: nothing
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
};

// A spec a Codec can be built from: info_bits and air_bits whole bytes, and info_bits + 12 <=
// air_bits <= 6 info_bits + 12. The lower end sends no parity beyond the 12 tail bits; the upper
// sends every systematic and parity bit (rate 1/3) and then one more copy of each.
bool isValid(const CodeSpec& spec);

// One code's tables and workspaces, built once per session configuration. encode and decode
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

    // info: info_bits / 8 bytes, MSB-first. air: air_bits / 8 bytes, MSB-first, in air order.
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
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace ultra::fec
