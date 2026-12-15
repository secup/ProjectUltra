#include "phy/ofdm_prior.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"

namespace ultra::phy::prior {

namespace {

constexpr double kPi = std::numbers::pi;
// A uniform delay profile's width over its RMS: sqrt(12).
constexpr double kUniformWidth = 2.0 * std::numbers::sqrt3;

// One pair's product Re(o_a conj(o_b)), the model's correlation R between them (its mean is R P)
// and their stated noises (its variance).
struct Pair {
    double product;
    double correlation;
    double noise_a;
    double noise_b;
};

// P from the pairs by weighted least squares, and the fit's variance: the weights 1 / variance
// iterated from `start`, each at the fit's power (at least 0). The fit itself is not clamped.
struct Fit {
    double power = 0.0;
    double variance = 0.0;  // 0: no pair has any spread (exact zeros) or there is no pair
};

Fit fittedPower(std::span<const Pair> pairs, double start) {
    constexpr int kSteps = 16;           // converges in a few; bounded
    constexpr double kConverged = 1e-9;  // relative change
    Fit fit{.power = std::max(start, 0.0)};
    for (int step = 0; step < kSteps; ++step) {
        const double power = std::max(fit.power, 0.0);
        double weighted = 0.0;
        double weights = 0.0;
        for (const Pair& p : pairs) {
            const double explained = p.correlation * power;
            const double variance =
                0.5 * ((power + p.noise_a) * (power + p.noise_b) + explained * explained);
            if (!(variance > 0.0)) continue;
            weighted += p.correlation * p.product / variance;
            weights += p.correlation * p.correlation / variance;
        }
        const Fit next = weights > 0.0 ? Fit{weighted / weights, 1.0 / weights} : Fit{};
        const bool settled = std::abs(next.power - fit.power) <=
                             kConverged * std::max(std::abs(next.power), std::abs(fit.power));
        fit = next;
        if (settled) break;
    }
    return fit;
}

// E[P | the fit, P >= 0]: a normal of mean m and deviation s truncated at 0 has mean
// m + s phi(z) / Phi(z), z = m / s. Far in the lower tail phi / Phi runs to -z - 1 / z, and the
// mean to s^2 / |m| (above z = -8 the ratio is computed directly; Phi(-8) is 6e-16).
double positiveMean(const Fit& fit) {
    if (!(fit.variance > 0.0)) return std::max(fit.power, 0.0);
    const double s = std::sqrt(fit.variance);
    const double z = fit.power / s;
    if (z < -8.0) return s * (-1.0 / z);
    const double phi = std::exp(-0.5 * z * z) / std::sqrt(2.0 * kPi);
    const double cdf = 0.5 * std::erfc(-z / std::numbers::sqrt2);
    return fit.power + s * phi / cdf;
}

// A data symbol whose mean has less power than this, of the constellation's unit mean, says almost
// nothing of the channel and would only add a near-singular row: left out.
constexpr double kMinDataMeanPower = 1e-3;

// Each heard data cell a decode knows, divided by its symbol's mean as a pilot is by its value:
// y / m = h + (h e + n) / m, its noise (N + P var) / |m|^2 with P the channel's mean power read
// from the observations before it (the pilots, spares and LTS pair).
void addDataObservations(const OfdmTables& tables, const OfdmCells& cells,
                         const ChannelInputs& inputs, std::vector<Observation>& observations) {
    const double power = meanPower(observations);
    const std::size_t carriers = tables.shape.geometry.carriers;
    const std::size_t read = (cells.symbols() - kLtsSymbols) * carriers;
    for (std::size_t i = 0; i < read && i < tables.roles.size(); ++i) {
        const std::int32_t role = tables.roles[i];
        const std::size_t s = i / carriers;
        if (role < 0 || cells.heard[kLtsSymbols + s] == 0) continue;
        const DataSymbol& d = inputs.data[static_cast<std::size_t>(role)];
        const std::complex<double> mean(d.mean);
        const double mean_power = std::norm(mean);
        if (!(mean_power > kMinDataMeanPower)) continue;
        const std::size_t c = i % carriers;
        observations.push_back(
            {.half_symbol = 2 * (kLtsSymbols + s),
             .carrier = c,
             .value = std::complex<double>(cells.at(kLtsSymbols + s, c)) / mean,
             .noise = (inputs.noise[c] + power * static_cast<double>(d.variance)) / mean_power,
             .known_power = mean_power});
    }
}

// The frame's observations: the LTS pair's mean (noise sigma^2 / 2), every heard pilot and spare
// cell divided by its known value (noise sigma^2 / |p|^2) and the data cells a decode knows
// (addDataObservations). Not yet centred (centre()).
std::vector<Observation> observationsOf(const OfdmTables& tables, const OfdmCells& cells,
                                        const ChannelInputs& inputs) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    const std::size_t symbols = cells.symbols() - kLtsSymbols;
    std::vector<Observation> observations;
    for (std::size_t c = 0; inputs.lts->heard && c < carriers; ++c)
        observations.push_back({.half_symbol = 1,
                                .carrier = c,
                                .value = std::complex<double>(inputs.lts->channel[c]),
                                .noise = 0.5 * inputs.noise[c]});
    for (std::size_t s = 0; s < symbols; ++s) {
        if (cells.heard[kLtsSymbols + s] == 0) continue;
        for (std::size_t c = 0; c < carriers; ++c) {
            const std::int32_t role = tables.roles[s * carriers + c];
            if (role >= 0) continue;
            const std::complex<double> known(
                knownCell(tables.constellation, s, c, role == kPilotCell));
            observations.push_back(
                {.half_symbol = 2 * (kLtsSymbols + s),
                 .carrier = c,
                 .value = std::complex<double>(cells.at(kLtsSymbols + s, c)) / known,
                 .noise = inputs.noise[c] / std::norm(known),
                 .known_power = std::norm(known)});
        }
    }
    if (!inputs.data.empty()) addDataObservations(tables, cells, inputs, observations);
    return observations;
}

// Every observation's noise at least the cells' rounding of the frame's mean power: a noise
// reading of 0 would leave the solve only the channel's correlation, singular to rounding.
void floorNoise(double rounding, std::vector<Observation>& observations) {
    double power = 0.0;
    for (const Observation& o : observations)
        power += std::norm(o.value);
    const double floor =
        observations.empty() ? 0.0 : rounding * power / static_cast<double>(observations.size());
    for (Observation& o : observations)
        o.noise = std::max(o.noise, floor);
}

}  // namespace

Correlations correlationsFor(const ChannelPrior& prior, std::size_t half_symbols,
                             std::size_t carriers, double half_symbol_s, double spacing_hz) {
    Correlations r;
    for (std::size_t d = 0; d < half_symbols; ++d) {
        const double x = kPi * prior.doppler_hz * static_cast<double>(d) * half_symbol_s;
        r.time.push_back(std::exp(-0.5 * x * x));
    }
    for (std::size_t d = 0; d < carriers; ++d) {
        const double x =
            kPi * static_cast<double>(d) * spacing_hz * kUniformWidth * prior.delay_rms_s;
        r.frequency.push_back(d == 0 || x == 0.0 ? 1.0 : std::sin(x) / x);
    }
    return r;
}

// The mean delay from the LTS channel's phase slope: H(f) turns by -2 pi df tau from one carrier
// to the next. The sum of H_c H*_(c-1) weights each step by the channel's power there, the
// power-weighted mean delay the window is centred on; each product read through noise counts for
// its LMMSE share of signal under the frame's prior, P^2 / ((P + N_c / 2)(P + N_(c-1) / 2)) (the
// LTS mean's noise is half a cell's). Flat noise gives every step one factor below 1, which
// leaves the phase as it was; at P = 0 no step counts and the delay reads 0. A stated noisy
// carrier's edge-noise times neighbour-signal term, with P fixed, is at most half a signal step's,
// sqrt(x) / (1 + x) P <= P / 2 with x = N / (2 P); the reading as a whole has no such bound (its
// phase is a weighted random sum's, P is estimated, other noise terms add), and the test holds it
// to a regression budget.
double meanDelay(const LtsReading& lts, std::span<const double> noise, double power,
                 double spacing_hz) {
    std::complex<double> sum = 0.0;
    for (std::size_t c = 1; c < lts.channel.size(); ++c) {
        const double spread = (power + 0.5 * noise[c]) * (power + 0.5 * noise[c - 1]);
        if (spread <= 0.0) continue;
        sum += power * power / spread * std::complex<double>(lts.channel[c]) *
               std::conj(std::complex<double>(lts.channel[c - 1]));
    }
    return sum == 0.0 ? 0.0 : -std::arg(sum) / (2.0 * kPi * spacing_hz);
}

// The mean delay's phase at a carrier: H's slope across the band, removed from every observation
// so the delay window the model assumes sits on the channel.
std::complex<double> centring(std::size_t carrier, double spacing_hz, double mean_delay_s) {
    return std::polar(1.0, 2.0 * kPi * static_cast<double>(carrier) * spacing_hz * mean_delay_s);
}

// The mean delay's phase taken out of every observation.
void centre(std::vector<Observation>& observations, double spacing_hz, double mean_delay_s) {
    for (Observation& o : observations)
        o.value *= centring(o.carrier, spacing_hz, mean_delay_s);
}

// The frame's mean channel power per cell: the prior's P, the same at every carrier (a WSSUS
// channel's). Each observation's power less its noise reads P unbiased, with a spread P + noise
// (|o|^2 is exponential with mean P + noise), so the readings are weighted by 1 / (P + noise)^2:
// the exponential likelihood's scoring step, iterated from the plain mean. Where every
// observation's noise is the same the weights are equal and the plain mean stands (flat bin
// noise is not that: an LTS mean carries half of it); a carrier of QRM 40 dB over the noise,
// stated, counts for what it says, where in the plain mean its spread alone made P 0 in some
// frames.
double meanPower(std::span<const Observation> observations) {
    constexpr int kSteps = 16;           // converges in a few; bounded
    constexpr double kConverged = 1e-9;  // relative change
    double sum = 0.0;
    for (const Observation& o : observations)
        sum += std::norm(o.value) - o.noise;
    if (observations.empty()) return 0.0;
    double power = std::max(sum / static_cast<double>(observations.size()), 0.0);
    for (int step = 0; step < kSteps; ++step) {
        double weighted = 0.0;
        double weights = 0.0;
        for (const Observation& o : observations) {
            const double spread = power + o.noise;
            if (spread <= 0.0) continue;
            const double weight = 1.0 / (spread * spread);
            weighted += weight * (std::norm(o.value) - o.noise);
            weights += weight;
        }
        const double next = weights > 0.0 ? std::max(weighted / weights, 0.0) : 0.0;
        const bool settled = std::abs(next - power) <= kConverged * std::max(next, power);
        power = next;
        if (settled) break;
    }
    return power;
}

// The frame's mean channel power per cell from pairs of observations. Noise is independent from
// cell to cell, so for i != j E[o_i conj(o_j)] = R_ij P: a pair's product reads P with no noise
// reading in its mean. Each observation's power less its stated noise (meanPower) reads P low by
// as much as the noise reading is high: one LTS pair reads the noise with 2 N_c degrees of
// freedom, and at 500 Hz (42) a reading of twice the noise, at -1.4 dB per cell, made P 0, then
// the estimate 0 and every cell's g 20 dB low on a frame its bits still decoded. Each observation
// is paired once with the one the model correlates most with it (its nearest neighbour in the
// grid: under any channel up to the design's the pair's true correlation is within a few percent
// of R_ij), and the products are fitted by weighted least squares: Re(o_i conj(o_j)) has mean
// R_ij P and variance ((P + n_i)(P + n_j) + R_ij^2 P^2) / 2. Pairs sharing an observation are
// taken as independent, so the fit's variance is somewhat optimistic. The stated noise weighs the
// pairs only. The fit is a reading of P with a spread, not P: the prior's P is its mean given
// P >= 0 (positiveMean), never 0 where the pairs have spread. A clamped fit was 0 on a tail draw,
// and an estimate whose P is too low shrinks every cell toward 0, where one whose P is too high
// only averages less. A frame of exact zeros (no spread) reads 0.
double crossPower(std::span<const Observation> observations, const Correlations& r, double start) {
    const std::size_t n = observations.size();
    std::vector<Pair> pairs;
    pairs.reserve(n);
    std::vector<std::size_t> nearest(n, n);
    for (std::size_t i = 0; i < n; ++i) {
        const Observation& a = observations[i];
        double best_r = 0.0;
        for (std::size_t j = 0; j < n; ++j) {
            const Observation& b = observations[j];
            const double rij = r.between(a.half_symbol, a.carrier, b.half_symbol, b.carrier);
            if (j != i && rij > best_r) {
                best_r = rij;
                nearest[i] = j;
            }
        }
        const std::size_t j = nearest[i];
        if (j == n || (j < i && nearest[j] == i)) continue;  // none, or this pair already in
        const Observation& b = observations[j];
        pairs.push_back({std::real(a.value * std::conj(b.value)), best_r, a.noise, b.noise});
    }
    return positiveMean(fittedPower(pairs, start));
}

Prepared prepare(const OfdmTables& tables, const OfdmCells& cells, const ChannelInputs& inputs) {
    const OfdmGeometry& g = tables.shape.geometry;
    const double spacing_hz = carrierSpacingHz(g);
    Prepared prepared;
    prepared.observations = observationsOf(tables, cells, inputs);
    floorNoise(cellRounding(g), prepared.observations);
    prepared.r = prior::correlationsFor(inputs.prior, 2 * cells.symbols(), g.carriers,
                                        0.5 * inputs.stride / kSampleRateHz, spacing_hz);
    // The power from observation pairs, which no noise reading biases (prior::crossPower). The
    // pairs across carriers need the delay out first: a first delay at the stated noise's power
    // (0 when a reading too high makes that power 0), then the delay again at the pairs' power.
    const auto delay_at = [&](double power) {
        return inputs.lts->heard ? prior::meanDelay(*inputs.lts, inputs.noise, power, spacing_hz)
                                 : 0.0;
    };
    const double first = prior::meanPower(prepared.observations);
    const double first_delay = delay_at(first);
    centre(prepared.observations, spacing_hz, first_delay);
    prepared.power = prior::crossPower(prepared.observations, prepared.r, first);
    prepared.mean_delay_s = delay_at(prepared.power);
    centre(prepared.observations, spacing_hz, prepared.mean_delay_s - first_delay);
    return prepared;
}

}  // namespace ultra::phy::prior
