#pragma once

// The channel estimate's prior, read from the frame itself: its observations, the model's
// correlations, the mean delay and the mean channel power (docs/design/phy.md, Channel estimate).
// Internal to phy: estimateChannel and residualNoise build on it; nothing outside phy includes it.

#include <complex>
#include <cstddef>
#include <span>
#include <vector>

#include "phy/ofdm_rx.hpp"

namespace ultra::phy::prior {

// One observation of the channel: its place (time in half symbols from the first LTS symbol, so
// the LTS pair's mean sits on the grid; its carrier), its value with the mean delay's phase removed
// and the variance of its noise.
struct Observation {
    std::size_t half_symbol;
    std::size_t carrier;
    std::complex<double> value;
    double noise;
    double known_power = 1.0;  // |known cell|^2: a pilot's noise in the cell is noise * this
};

inline std::size_t distance(std::size_t a, std::size_t b) {
    return a > b ? a - b : b - a;
}

// The model's correlations on the frame's grid: R_t by distance in half symbols, R_f by distance
// in carriers.
struct Correlations {
    std::vector<double> time;
    std::vector<double> frequency;

    double between(std::size_t half_a, std::size_t carrier_a, std::size_t half_b,
                   std::size_t carrier_b) const {
        return time[distance(half_a, half_b)] * frequency[distance(carrier_a, carrier_b)];
    }
};

Correlations correlationsFor(const ChannelPrior& prior, std::size_t half_symbols,
                             std::size_t carriers, double half_symbol_s, double spacing_hz);

// The mean delay from the LTS channel's phase slope, each step weighted by its LMMSE share of
// signal at the frame's power (ofdm_prior.cpp); 0 at power 0.
double meanDelay(const LtsReading& lts, std::span<const double> noise, double power,
                 double spacing_hz);

// The mean delay's phase at a carrier, and every observation turned by it.
std::complex<double> centring(std::size_t carrier, double spacing_hz, double mean_delay_s);
void centre(std::vector<Observation>& observations, double spacing_hz, double mean_delay_s);

// The frame's mean channel power per cell from each observation's power less its stated noise:
// a stated noise too high reads the power low, to 0 (the start of crossPower and the first delay).
double meanPower(std::span<const Observation> observations);

// The frame's mean channel power per cell from pairs of observations, which no noise reading
// biases: the pairs' fit's mean given P >= 0, so never 0 where the pairs have any spread
// (ofdm_prior.cpp). Observations centred on the mean delay; `start` seeds the weights.
double crossPower(std::span<const Observation> observations, const Correlations& r, double start);

}  // namespace ultra::phy::prior
