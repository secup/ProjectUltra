#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "dsp/cholesky.hpp"
#include "phy/ofdm_prior.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

using prior::centre;
using prior::centring;
using prior::Correlations;
using prior::Observation;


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
        dsp::solveSpd(matrix_, weights_);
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
    prepared.r = prior::correlationsFor(inputs.prior, 2 * cells.symbols(), g.carriers,
                                        0.5 * inputs.stride / kSampleRateHz, spacing_hz);
    // The power from observation pairs, which no noise reading biases (prior::crossPower). The
    // pairs across carriers need the delay out first: a first delay at the stated noise's power
    // (0 when a reading too high makes that power 0), then the delay again at the pairs' power.
    const auto delayAt = [&](double power) {
        return inputs.lts->heard ? prior::meanDelay(*inputs.lts, inputs.noise, power, spacing_hz)
                                 : 0.0;
    };
    const double first = prior::meanPower(prepared.observations);
    const double first_delay = delayAt(first);
    centre(prepared.observations, spacing_hz, first_delay);
    prepared.power = prior::crossPower(prepared.observations, prepared.r, first);
    prepared.mean_delay_s = delayAt(prepared.power);
    centre(prepared.observations, spacing_hz, prepared.mean_delay_s - first_delay);
    return prepared;
}

}  // namespace

namespace {

// How many readings each carrier's LTS noise is the mean of: its piece's in the LTS pair's own
// segmentation (ltsNoiseReading), which production's inputs.noise is. One a carrier where that
// does not cover the band.
std::vector<std::size_t> ltsReadings(const ChannelInputs& inputs) {
    NoiseReading reading = ltsNoiseReading(*inputs.lts);
    if (reading.readings.size() != inputs.noise.size())
        return std::vector<std::size_t>(inputs.noise.size(), 1);
    return std::move(reading.readings);
}

// The residuals' reading of a carrier against the LTS pair's, each the mean of its readings
// (`readings`, exponential: one law under one noise). Under one noise the residuals' share of the
// two sums is Beta(k_r, k_l); pooled where it is not improbable (kNoiseTail a side). Significantly
// low, the LTS pair's: the prediction's error, priced at the band's channel power, can exceed a cut
// carrier's whole residual. Significantly high, the residuals': what moves with the data (an IF
// filter's skirt) adds to the noise, and the LTS pair cannot see it. Not the larger of the two: an
// LTS pair reads 2 N_c real degrees of freedom (42 at 500 Hz), and the larger read the noise 5-8 %
// high on average, and the pair's own spread, not the noise, set half the carriers' readings.
double combined(double residual, std::size_t k_r, double lts, std::size_t k_l) {
    const double r_sum = residual * static_cast<double>(k_r);
    const double total = r_sum + lts * static_cast<double>(k_l);
    if (!(total > 0.0)) return 0.0;  // both read nothing: digital silence
    const double share = r_sum / total;
    const std::size_t n = k_r + k_l;
    if (shareCdf(k_r, n, share) < kNoiseTail) return lts;
    if (shareCdf(k_l, n, 1.0 - share) < kNoiseTail) return residual;
    return total / static_cast<double>(n);
}

// One pass of the residual reading: the residuals with inputs.noise weighting the estimate's
// observations, segmented, then combined with the LTS pair's reading `floor` of `floor_readings`
// readings a carrier (combined()). A carrier with no residual (a frame shorter than its pilot
// period, or its symbols not heard) keeps the LTS reading, and the others are segmented as
// neighbours across it. Empty when the segmentation gives no reading.
ResidualNoise residualPass(const OfdmTables& tables, const OfdmCells& cells,
                           const ChannelInputs& inputs, std::span<const double> floor,
                           std::span<const std::size_t> floor_readings) {
    const std::size_t carriers = tables.shape.geometry.carriers;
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
    ResidualNoise out{.noise = std::vector<double>(floor.begin(), floor.end())};
    std::vector<std::size_t> covered;
    for (std::size_t k = 0; k < carriers; ++k) {
        if (counts[k] == 0) continue;
        sums[covered.size()] = sums[k];
        predicted[covered.size()] = predicted[k];
        counts[covered.size()] = counts[k];
        covered.push_back(k);
    }
    const std::size_t n = covered.size();
    out.uncovered = carriers - n;
    if (n == 0) return out;
    const NoiseReading read = segmentedReading(
        std::span(sums).first(n), std::span(counts).first(n), std::span(predicted).first(n));
    if (read.noise.size() != n) return {};
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t k = covered[i];
        out.noise[k] = combined(read.noise[i], read.readings[i], floor[k], floor_readings[k]);
    }
    return out;
}

}  // namespace

ResidualNoise residualNoise(const OfdmTables& tables, const OfdmCells& cells,
                            const ChannelInputs& inputs) {
    if (!channelInputsFit(tables, cells, inputs)) return {};
    const std::vector<std::size_t> floor_readings = ltsReadings(inputs);
    ResidualNoise out = residualPass(tables, cells, inputs, inputs.noise, floor_readings);
    for (int pass = 1; pass < kResidualPasses && !out.noise.empty(); ++pass) {
        ChannelInputs again = inputs;
        again.noise = out.noise;
        ResidualNoise next = residualPass(tables, cells, again, inputs.noise, floor_readings);
        const bool same = next.noise == out.noise;
        out = std::move(next);
        if (same) break;
    }
    return out;
}

std::vector<std::vector<double>> residualTrace(const OfdmTables& tables, const OfdmCells& cells,
                                               const ChannelInputs& inputs, int passes) {
    std::vector<std::vector<double>> trace;
    if (!channelInputsFit(tables, cells, inputs) || passes < 1) return trace;
    trace.reserve(static_cast<std::size_t>(passes));  // weights views the last: no reallocation
    const std::vector<std::size_t> floor_readings = ltsReadings(inputs);
    std::span<const double> weights = inputs.noise;
    for (int pass = 0; pass < passes; ++pass) {
        ChannelInputs again = inputs;
        again.noise = weights;
        ResidualNoise next = residualPass(tables, cells, again, inputs.noise, floor_readings);
        if (next.noise.empty()) return {};
        trace.push_back(std::move(next.noise));
        weights = trace.back();
    }
    return trace;
}

bool estimateChannel(const OfdmTables& tables, const OfdmCells& cells, const ChannelInputs& inputs,
                     ChannelEstimate& estimate) {
    if (!channelInputsFit(tables, cells, inputs)) {
        estimate = {};
        return false;
    }
    const std::size_t carriers = tables.shape.geometry.carriers;
    const std::size_t symbols = cells.symbols() - kLtsSymbols;
    const double spacing_hz = carrierSpacingHz(tables.shape.geometry);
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
    return true;
}

}  // namespace ultra::phy
