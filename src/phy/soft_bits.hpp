#pragma once

// The noncoherent waveforms' soft-bit arithmetic: the law of a received bin that carries a signal
// through a Rician path (h = line + scatter), and bit LLRs from hypotheses (docs/design/phy.md).

#include <cstddef>
#include <span>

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
// carries the bits of labels[h], MSB first, llrs.size() of them.
void marginalise(std::span<const double> metric, std::span<const std::size_t> labels,
                 std::span<float> llrs);

}  // namespace ultra::phy
