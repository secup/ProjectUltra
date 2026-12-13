#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

constexpr double kPi = std::numbers::pi;
// A uniform delay profile's width over its RMS: sqrt(12).
constexpr double kUniformWidth = 2.0 * std::numbers::sqrt3;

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

std::size_t distance(std::size_t a, std::size_t b) {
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

// Solves the symmetric positive-definite system a x = b in place (b becomes x) by Cholesky; a is
// n x n, row-major, and is overwritten by its factor.
void solveSpd(std::span<double> a, std::span<double> b) {
    const std::size_t n = b.size();
    for (std::size_t j = 0; j < n; ++j) {
        double diagonal = a[j * n + j];
        for (std::size_t k = 0; k < j; ++k)
            diagonal -= a[j * n + k] * a[j * n + k];
        // The noise on the diagonal keeps it positive; only rounding can take it to 0.
        const double root = std::sqrt(std::max(diagonal, 1e-300));
        a[j * n + j] = root;
        for (std::size_t i = j + 1; i < n; ++i) {
            double sum = a[i * n + j];
            for (std::size_t k = 0; k < j; ++k)
                sum -= a[i * n + k] * a[j * n + k];
            a[i * n + j] = sum / root;
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        double sum = b[i];
        for (std::size_t k = 0; k < i; ++k)
            sum -= a[i * n + k] * b[k];
        b[i] = sum / a[i * n + i];
    }
    for (std::size_t i = n; i-- > 0;) {
        double sum = b[i];
        for (std::size_t k = i + 1; k < n; ++k)
            sum -= a[k * n + i] * b[k];
        b[i] = sum / a[i * n + i];
    }
}

// The mean delay from the LTS channel's phase slope: H(f) turns by -2 pi df tau from one carrier
// to the next. The sum of H_c H*_(c-1) weights each step by the channel's power there, the
// power-weighted mean delay the window is centred on; each product read through noise counts for
// its LMMSE share of signal under the frame's prior, P^2 / ((P + N_c / 2)(P + N_(c-1) / 2)) (the
// LTS mean's noise is half a cell's). Flat noise gives every step one factor below 1, which
// leaves the phase as it was; at P = 0 no step counts and the delay reads 0. A step whose noise
// is stated adds at most half a signal step's error, sqrt(x) / (1 + x) P with x = N / (2 P).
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

// The frame's observations: the LTS pair's mean (noise sigma^2 / 2) and every heard pilot and
// spare cell divided by its known value (noise sigma^2 / |p|^2). Not yet centred (centre()).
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

// One cell's Wiener estimate from the observations the model correlates most with it.
class CellEstimator {
   public:
    CellEstimator(std::span<const Observation> observations, const Correlations& r, double power,
                  std::size_t budget)
        : observations_(observations),
          r_(r),
          power_(power),
          budget_(std::min(budget, observations.size())),
          ranked_(observations.size()) {}

    // The estimate at (half_symbol, carrier) and its error variance, P - w^T P r, from every
    // observation but `left_out` (an index; none by default).
    double estimate(std::size_t half_symbol, std::size_t carrier, std::complex<double>& value,
                    std::size_t left_out = kNone) {
        value = 0.0;
        const std::size_t n =
            std::min(budget_, observations_.size() - (left_out < observations_.size() ? 1 : 0));
        if (n == 0) return power_;
        choose(half_symbol, carrier, left_out, n);
        matrix_.assign(n * n, 0.0);
        target_.resize(n);
        weights_.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            const Observation& a = observations_[chosen_[i]];
            for (std::size_t j = 0; j <= i; ++j) {
                const Observation& b = observations_[chosen_[j]];
                matrix_[i * n + j] = matrix_[j * n + i] =
                    power_ * r_.between(a.half_symbol, a.carrier, b.half_symbol, b.carrier);
            }
            matrix_[i * n + i] += a.noise;
            target_[i] = power_ * r_.between(a.half_symbol, a.carrier, half_symbol, carrier);
            weights_[i] = target_[i];
        }
        solveSpd(matrix_, weights_);
        double explained = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            value += weights_[i] * observations_[chosen_[i]].value;
            explained += weights_[i] * target_[i];
        }
        return std::max(0.0, power_ - explained);
    }

    static constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

   private:
    struct Ranked {
        double correlation;
        std::size_t index;
    };

    // The budget's most correlated observations, ties to the earlier one so every platform
    // chooses the same set, in index order so every platform sums in the same order.
    void choose(std::size_t half_symbol, std::size_t carrier, std::size_t left_out, std::size_t n) {
        for (std::size_t i = 0; i < observations_.size(); ++i) {
            const Observation& o = observations_[i];
            ranked_[i] = {i == left_out
                              ? -std::numeric_limits<double>::infinity()
                              : r_.between(o.half_symbol, o.carrier, half_symbol, carrier),
                          i};
        }
        const auto before = [](const Ranked& a, const Ranked& b) {
            return a.correlation > b.correlation ||
                   (a.correlation == b.correlation && a.index < b.index);
        };
        std::nth_element(ranked_.begin(), ranked_.begin() + static_cast<std::ptrdiff_t>(n),
                         ranked_.end(), before);
        chosen_.clear();
        for (std::size_t i = 0; i < n; ++i)
            chosen_.push_back(ranked_[i].index);
        std::sort(chosen_.begin(), chosen_.end());
    }

    std::span<const Observation> observations_;
    const Correlations& r_;
    double power_;
    std::size_t budget_;
    std::vector<Ranked> ranked_;
    std::vector<std::size_t> chosen_;
    std::vector<double> matrix_;
    std::vector<double> target_;
    std::vector<double> weights_;
};

// A frame's observations ready for the estimator: floored, centred on the mean delay, with the
// prior's power and the model's correlations.
struct Prepared {
    std::vector<Observation> observations;
    double power = 0.0;
    double mean_delay_s = 0.0;
    Correlations r;
};

Prepared prepare(const OfdmTables& tables, const OfdmCells& cells, const ChannelInputs& inputs) {
    const OfdmGeometry& g = tables.shape.geometry;
    const double spacing_hz = carrierSpacingHz(g);
    Prepared prepared;
    prepared.observations = observationsOf(tables, cells, inputs);
    floorNoise(cellRounding(g), prepared.observations);
    prepared.power = meanPower(prepared.observations);
    prepared.mean_delay_s =
        inputs.lts->heard ? meanDelay(*inputs.lts, inputs.noise, prepared.power, spacing_hz) : 0.0;
    centre(prepared.observations, spacing_hz, prepared.mean_delay_s);
    prepared.r = correlationsFor(inputs.prior, 2 * cells.symbols(), g.carriers,
                                 0.5 * inputs.stride / kSampleRateHz, spacing_hz);
    return prepared;
}

}  // namespace

std::vector<double> residualNoise(const OfdmTables& tables, const OfdmCells& cells,
                                  const ChannelInputs& inputs) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    assert(cells.symbols() >= kLtsSymbols && inputs.noise.size() == carriers);
    const Prepared prepared = prepare(tables, cells, inputs);
    CellEstimator cell(prepared.observations, prepared.r, prepared.power, inputs.observations);
    std::vector<double> sums(carriers, 0.0);
    std::vector<double> predicted(carriers, 0.0);
    std::vector<std::size_t> counts(carriers, 0);
    for (std::size_t i = 0; i < prepared.observations.size(); ++i) {
        const Observation& o = prepared.observations[i];
        if (o.half_symbol < 2 * kLtsSymbols) continue;  // the LTS pair's mean: not a data symbol
        std::complex<double> value;
        const double error = cell.estimate(o.half_symbol, o.carrier, value, i);
        sums[o.carrier] += std::norm(o.value - value) * o.known_power;
        predicted[o.carrier] += error * o.known_power;
        ++counts[o.carrier];
    }
    if (std::find(counts.begin(), counts.end(), std::size_t{0}) != counts.end()) return {};
    std::vector<double> noise = segmentedNoise(sums, counts, predicted);
    // Never below the LTS pair's reading: what moves with the data only adds to the noise, and
    // the prediction's error, priced at the band's channel power, can exceed a cut carrier's
    // whole residual.
    for (std::size_t k = 0; k < noise.size(); ++k)
        noise[k] = std::max(noise[k], inputs.noise[k]);
    return noise;
}

void estimateChannel(const OfdmTables& tables, const OfdmCells& cells, const ChannelInputs& inputs,
                     ChannelEstimate& estimate) {
    const OfdmGeometry& g = tables.shape.geometry;
    const std::size_t carriers = g.carriers;
    assert(cells.symbols() >= kLtsSymbols && inputs.noise.size() == carriers);
    const std::size_t symbols = cells.symbols() - kLtsSymbols;
    const double spacing_hz = carrierSpacingHz(g);
    const Prepared prepared = prepare(tables, cells, inputs);
    estimate.power = prepared.power;
    estimate.mean_delay_s = prepared.mean_delay_s;
    CellEstimator cell(prepared.observations, prepared.r, estimate.power, inputs.observations);

    estimate.h.assign(symbols * carriers, {});
    estimate.error.assign(symbols * carriers, estimate.power);
    for (std::size_t s = 0; s < symbols; ++s) {
        for (std::size_t c = 0; c < carriers; ++c) {
            std::complex<double> value;
            estimate.error[s * carriers + c] = cell.estimate(2 * (kLtsSymbols + s), c, value);
            estimate.h[s * carriers + c] =
                dsp::Complex(value * std::conj(centring(c, spacing_hz, estimate.mean_delay_s)));
        }
    }
}

}  // namespace ultra::phy
