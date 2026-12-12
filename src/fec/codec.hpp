#pragma once

// The one forward-error-correction interface: a Codec turns an information block into the air
// bits of one frame and decodes soft air bits back. Two code families sit behind it - a turbo
// code rate-matched to any frame length, and the N = 648 LDPC code - and callers never branch on
// which. The codec knows no frame types, no CRC and no whitening: the caller passes an
// InfoCheck, which says whether a candidate information block is the one that was sent.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <variant>

#include "fec/llr.hpp"

namespace ultra::fec {

// LDPC code rates, the information share of each 648-bit codeword: the rates a control frame uses
// (docs/design/fec.md lists which frame uses which).
enum class LdpcRate : std::uint8_t { R1_4, R1_2 };

// The most codewords one LDPC frame holds: the longest control frame at R1/4.
inline constexpr std::size_t kMaxLdpcCodewords = 2;

// A turbo code: one codeword per frame, its information block (CRC included, whatever the
// caller puts there) rate-matched to exactly `air_bits`.
struct TurboCode {
    std::size_t info_bits;
    std::size_t air_bits;
};

// An LDPC frame: `codewords` codewords of 648 bits, interleaved across each other when more than
// one, so a burst error spreads over all of them. Its information block is the whole bytes of the
// codewords' information bits; the leftover bits (162 is not a multiple of 8) are zero, written by
// the encoder and pinned as known by the decoder.
struct LdpcCode {
    LdpcRate rate;
    std::size_t codewords;
};

using CodeSpec = std::variant<TurboCode, LdpcCode>;

// Whether a candidate information block (MSB-first bytes) is the one that was sent. The decoder
// asks it on each iteration's hard decisions and stops at the first yes. `context` is the
// caller's, passed back unchanged.
struct InfoCheck {
    bool (*accepts)(std::span<const std::uint8_t> info, const void* context);
    const void* context;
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
    // Agreement of the two halves of the decoder on the information bits, 0.5..1: evidence that
    // the soft bits hold a real codeword even when the check refuses them.
    float half_agreement;
};

// Validity of a spec, checked before a Codec is built: a turbo code needs info_bits and air_bits
// as whole bytes and room for its tail bits; an LDPC frame needs 1..kMaxLdpcCodewords codewords.
// infoBits is a whole number of bytes for both families.
bool isValid(const CodeSpec& spec);
std::size_t infoBits(const CodeSpec& spec);
std::size_t airBits(const CodeSpec& spec);

// One code's tables and decoder workspace, built once per session configuration. encode and
// decode allocate nothing, so they run on the receiver's real-time path.
class Codec {
   public:
    explicit Codec(const CodeSpec& spec);  // spec must be isValid
    ~Codec();
    Codec(Codec&&) noexcept;
    Codec& operator=(Codec&&) noexcept;
    Codec(const Codec&) = delete;
    Codec& operator=(const Codec&) = delete;

    const CodeSpec& spec() const;

    // info: infoBits / 8 bytes, MSB-first. air: airBits / 8 bytes, MSB-first, in air order.
    void encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const;

    // air_llrs: airBits soft bits in air order (positive = bit 0, any uniform scale). info
    // receives the final hard decisions whatever the outcome, so a caller may inspect a refused
    // block.
    DecodeOutcome decode(std::span<const Llr> air_llrs, InfoCheck check,
                         std::span<std::uint8_t> info);

   private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace ultra::fec
