#pragma once

// The frames' code (CodeFamily::Turbo): two recursive systematic constituents in parallel, rate
// 1/3, punctured or repeated to the spec's air bits (turbo_tables.hpp), decoded by max-log-MAP
// iterations (siso.hpp). Codec (codec.hpp) is its interface; rs16.hpp is the other family's.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "fec/codec.hpp"
#include "fec/siso.hpp"
#include "fec/turbo_tables.hpp"

namespace ultra::fec {

// A Turbo spec: info_bits and air_bits whole bytes, and info_bits + 12 <= air_bits <=
// 6 info_bits + 12 (codec.hpp's isValid).
bool isValidTurbo(const CodeSpec& spec);

// Codec's calls, for a turbo spec (codec.hpp says what each does).
class TurboCode {
   public:
    explicit TurboCode(const CodeSpec& spec);  // spec must be isValidTurbo

    const CodeSpec& spec() const { return spec_; }
    std::size_t systematicAirBits() const;
    void encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const;
    DecodeOutcome decode(std::span<const Llr> air_llrs, InfoCheck check,
                         std::span<std::uint8_t> info, KnownBits known,
                         std::span<Llr> air_posterior);

   private:
    bool gatherSlots(std::span<const Llr> air_llrs);
    void prepare(KnownBits known);
    int iterate(DecodeOutcome& outcome, std::span<std::uint8_t> info);
    float slotPosterior(std::uint32_t slot) const;
    void writePosterior(std::span<Llr> air_posterior);

    CodeSpec spec_;
    TurboTables tables_;
    // The encoder's workspace: the systematic, both parity streams and the tails.
    mutable std::vector<std::uint8_t> code_bits_;
    // The decoder's workspace.
    std::vector<float> slots_;                      // channel LLR per decoder slot
    std::vector<float> sys1_, par1_, sys2_, par2_;  // K + 3 each
    std::vector<float> prior_, extrinsic_, app1_, app2_, alpha_;
    std::vector<BitConstraint> known1_, known2_;
    std::vector<std::uint8_t> previous_;
    std::vector<std::uint32_t> inverse_;  // information bit j is decoder 2's step inverse[j]
    // The coded bits' posteriors, K + 3 each: decoder 1's (from one more pass after the loop) and
    // decoder 2's (from its last pass); written only when a decode asks for them.
    std::vector<float> sys1_out_, par1_out_, sys2_out_, par2_out_;
    bool coded_wanted_ = false;
};

}  // namespace ultra::fec
