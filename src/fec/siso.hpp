#pragma once

// One constituent decoder's soft-in soft-out pass: max-log-MAP over the K information steps and
// the 3 terminating steps. Inputs and outputs are log-likelihood ratios, positive = 0.

#include <cstdint>
#include <span>
#include <vector>

namespace ultra::fec {

// A bit's prior constraint: free, or known to be 0 or 1 (the trellis then takes only that
// branch, as it does on a terminating step).
enum class BitConstraint : std::int8_t { Free = -1, Zero = 0, One = 1 };

struct SisoInput {
    std::span<const float> systematic;          // K + 3: channel plus a-priori, then the tail's
    std::span<const float> parity;              // K + 3
    std::span<const BitConstraint> constraint;  // K
};

// Writes the a-posteriori LLR of each of the K information bits into `app`. `alpha` is the
// forward-metric workspace, at least (K + 4) * 8 entries, sized by the caller.
void siso(const SisoInput& in, std::span<float> alpha, std::span<float> app);

}  // namespace ultra::fec
