#pragma once

// The noncoherent waveforms' soft-bit arithmetic: the law of a received bin that carries a signal
// through a Rician path (h = line + scatter), and bit LLRs from hypotheses (docs/design/phy.md).

#include <cstddef>
#include <span>
#include <vector>

namespace ultra::phy {

// The line's power a2, and v = scatter power + noise per bin: |Y|^2 has mean a2 + v and variance
// 2 a2 v + v^2. AWGN is scatter 0 (v = noise); Rayleigh fading is a2 = 0.
struct RicianLaw {
    double a2;
    double v;
};

// A signal bin's |Y|^2 over a frame.
struct EnergyMoments {
    double mean;
    double variance;
};

// Each bin's law from its moments and the noise per bin. Every bin keeps its own power
// P = mean - noise (a two-path channel fades each frequency differently), and all share one line
// fraction rho, the channel's Rician character (its Doppler is the same at every frequency):
// a2 = rho P, v = (1 - rho) P + noise. Then variance = (1 - rho^2) P^2 + 2 P noise + noise^2,
// summed over the bins for rho. laws.size() must equal bins.size().
void ricianLaws(std::span<const EnergyMoments> bins, double noise, std::span<RicianLaw> laws);

// ln I0(x) for any x >= 0, without overflow.
double logBesselI0(double x);

// ln(e^a + e^b).
double logSumExp(double a, double b);

// Bit LLRs (positive: 0) from each hypothesis's log-likelihood, marginalised exactly: hypothesis h
// carries the bits of labels[h], MSB first, llrs.size() of them. Given a priori LLRs on the same
// bits (prior.size() == llrs.size(); positive: 0, infinite: certain; empty: none), each
// hypothesis is weighed by the prior of its label's other bits, never of the bit it reads, so a
// bit's own prior does not come back to it: its extrinsic information (the turbo principle), which
// plus its own prior is its exact posterior. A group of one bit reads the same under any prior.
void marginalise(std::span<const double> metric, std::span<const std::size_t> labels,
                 std::span<const float> prior, std::span<float> llrs);
void marginalise(std::span<const double> metric, std::span<const std::size_t> labels,
                 std::span<float> llrs);  // no prior

// A frame's evidence before its bits: for each group (a 16-FSK symbol, a DPSK carrier step), the
// log-likelihood of each hypothesis, up to a constant per group. Two receptions of one frame,
// each with its own noise, combine by adding these: their likelihoods multiply. A group with no
// evidence holds zeros.
struct SoftSymbols {
    std::span<const std::size_t> labels;  // hypothesis h carries the bits of labels[h]
    std::size_t bits_per_group = 0;
    std::vector<double> metric;  // labels.size() per group, groups in bit order

    // Resets to `groups` groups of no evidence.
    void reset(std::span<const std::size_t> group_labels, std::size_t bits, std::size_t groups);
    // Adds another reception of the same frame shape.
    void add(const SoftSymbols& other);
};

// Every group's bit LLRs through marginalise: llrs.size() is groups * bits_per_group. Given a
// prior on every soft bit (the decoder's extrinsic information, iterative demapping; empty: none),
// each group reads its own bits' priors.
void softBits(const SoftSymbols& symbols, std::span<const float> prior, std::span<float> llrs);
void softBits(const SoftSymbols& symbols, std::span<float> llrs);  // no prior

// The soft bits' mean information per coded bit, in bits: 1 - H_b(p) for each bit, p = 1 / (1 +
// e^|L|) the chance its sign is wrong when L is its log posterior odds. A code of rate R decodes
// only where this exceeds R (the channel coding theorem), at the same value on every channel
// when the LLRs are calibrated: rate reads its codes' thresholds in it (docs/design/rate.md).
// 0 for no bits.
double bitInformation(std::span<const float> llrs);

}  // namespace ultra::phy
