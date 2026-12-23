#pragma once

// The turbo code's tables for one (K, N): the interleaver of the second constituent encoder and
// the map from each air bit to the decoder slot it carries. Built once per code, from integer-only
// generators, so every station builds the same tables.
//
// Decoder slots: [0, K) systematic, [K, 2K) first parity, [2K, 3K) second parity, then the 12
// tail bits (x1 z1 x1 z1 x1 z1, then the same for the second encoder).

#include <cstddef>
#include <cstdint>
#include <vector>

namespace ultra::fec {

inline constexpr std::size_t kTailBits = 12;
// The longest block: well past any frame, and every distance in it fits an int.
inline constexpr std::size_t kMaxTurboInfoBits = 65536;

struct TurboTables {
    std::size_t info_bits;  // K
    std::size_t air_bits;   // N
    std::size_t spread;     // the S-random interleaver's achieved spread S
    // The second encoder's step i reads information bit interleaver[i].
    std::vector<std::uint32_t> interleaver;
    // Air bit a carries decoder slot air_slot[a]; a slot may appear more than once (repetition)
    // or not at all (puncturing).
    std::vector<std::uint32_t> air_slot;
    // FNV-1a over interleaver then air_slot: two builds of a code agree iff their digests do.
    std::uint64_t digest;
};

// Whether (K, N) has tables: K from 1 to kMaxTurboInfoBits and K + 12 <= N <= 6K + 12, the rate
// matching's range (whole bytes are the codec's requirement, not the tables').
constexpr bool hasTurboTables(std::size_t info_bits, std::size_t air_bits) {
    return info_bits > 0 && info_bits <= kMaxTurboInfoBits && air_bits >= info_bits + kTailBits &&
           air_bits <= 6 * info_bits + kTailBits;
}

// The tables of a code that has them. Asserted, not refused: a spec from outside the program goes
// through the codec's isValid first.
TurboTables buildTurboTables(std::size_t info_bits, std::size_t air_bits);

}  // namespace ultra::fec
