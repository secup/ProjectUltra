#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "phy/ofdm_prior.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

using prior::CellEstimator;
using prior::centring;
using prior::Observation;
using prior::prepare;
using prior::Prepared;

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
    const NoiseReading read = segmentedReading(std::span(sums).first(n), std::span(counts).first(n),
                                               std::span(predicted).first(n));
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

namespace {

// A prior's leave-one-out prediction errors over the frame: each pilot and spare cell of the data
// symbols predicted from every other observation, its residual's power over its noise, in the
// observations' order (the same cells under every prior).
std::vector<double> predictionErrors(const OfdmTables& tables, const OfdmCells& cells,
                                     const ChannelInputs& inputs) {
    const Prepared prepared = prepare(tables, cells, inputs);
    CellEstimator cell(prepared.observations, prepared.r, prepared.power, inputs.observations);
    std::vector<double> errors;
    for (std::size_t i = 0; i < prepared.observations.size(); ++i) {
        const Observation& o = prepared.observations[i];
        if (o.half_symbol < 2 * kLtsSymbols) continue;  // the LTS pair's mean: not a data symbol
        std::complex<double> value;
        cell.estimate(o.half_symbol, o.carrier, value, i);
        errors.push_back(o.noise > 0.0 ? std::norm(o.value - value) / o.noise : 0.0);
    }
    return errors;
}

// The ladder's steps, wide to narrow: the design channel's term doubled, then halved three times.
constexpr std::array<double, 5> kPriorScales{2.0, 1.0, 0.5, 0.25, 0.125};
constexpr std::size_t kDesignStep = 1;  // the design channel's own term

// How far `a`'s errors sum above `b`'s, in standard errors of the paired difference (cell by
// cell, so the noise both priors see cancels); 0 where they do not differ at all.
double excessInErrors(std::span<const double> a, std::span<const double> b) {
    const auto n = static_cast<double>(a.size());
    double sum = 0.0;
    double squares = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const double d = a[i] - b[i];
        sum += d;
        squares += d * d;
    }
    if (n < 2.0) return 0.0;
    const double variance = (squares - sum * sum / n) / (n - 1.0);
    const double error = std::sqrt(std::max(0.0, variance) * n);
    return error > 0.0 ? sum / error : (sum > 0.0 ? std::numeric_limits<double>::infinity() : 0.0);
}

// The scale of one of the prior's two terms, the other held at `base`. Narrower than the design
// channel's: the widest step whose prediction errors sum at most one standard error above the
// least (Breiman's one-standard-error rule); the least alone favours whichever narrow step drew
// lucky residuals, and a prior narrower than the channel underprices the estimate's error and
// loses the fade. Wider: only where its errors sum more than one standard error below the design
// channel's (ITU Poor took the doubled Doppler on a tie and estimated 5 % worse).
struct Scales {
    double chosen;
    double least;  // the step whose errors summed least
};

Scales bestScale(const OfdmTables& tables, const OfdmCells& cells, ChannelInputs inputs,
                 ChannelPrior base, bool doppler) {
    std::vector<std::vector<double>> errors;
    std::vector<double> sums;
    for (const double scale : kPriorScales) {
        inputs.prior = base;
        (doppler ? inputs.prior.doppler_hz : inputs.prior.delay_rms_s) *= scale;
        errors.push_back(channelInputsFit(tables, cells, inputs)
                             ? predictionErrors(tables, cells, inputs)
                             : std::vector<double>{});
        sums.push_back(errors.back().empty()
                           ? std::numeric_limits<double>::infinity()
                           : std::accumulate(errors.back().begin(), errors.back().end(), 0.0));
    }
    const auto least =
        static_cast<std::size_t>(std::min_element(sums.begin(), sums.end()) - sums.begin());
    const auto comparable = [&](std::size_t i, std::size_t j) {
        return !errors[i].empty() && errors[i].size() == errors[j].size();
    };
    if (!std::isfinite(sums[least]) || !comparable(kDesignStep, kDesignStep)) return {1.0, 1.0};
    const double fit = kPriorScales[least];
    if (least < kDesignStep)
        return {comparable(least, kDesignStep) &&
                        excessInErrors(errors[kDesignStep], errors[least]) > 1.0
                    ? fit
                    : 1.0,
                fit};
    for (std::size_t i = kDesignStep; i < least; ++i)
        if (comparable(i, least) && excessInErrors(errors[i], errors[least]) <= 1.0)
            return {kPriorScales[i], fit};
    return {fit, fit};
}

// The estimate regressed on the channel as the frame's best-fitting prior describes it, where
// that prior is narrower than the estimate's. The one-standard-error rule keeps a prior wider
// than the best fit, which averages fewer pilots than the channel allows; its estimate carries
// noise the soft cells would count as signal (Codex, 2000 white frames at wideband QPSK R1/4:
// the channel's regression on the estimate 0.948, the meter 0.26 dB optimistic). Each cell's
// beta = P w^T r / w^T (P R + N) w under the fit's correlations; shrink only (beta above 1 is an
// estimate smoother than the fit, kept as it is), and the error never below the claim. Under its
// own prior a Wiener estimate gives beta 1. The power P cancels from beta but for the noise.
void regressCell(const CellEstimator& cell, const prior::Correlations& fit, std::size_t half_symbol,
                 std::size_t carrier, double power, std::complex<double>& value, double& error) {
    double cross = 0.0;
    double estimate_power = 0.0;
    cell.regression(fit, half_symbol, carrier, cross, estimate_power);
    if (!(estimate_power > 0.0) || !(cross > 0.0)) return;
    const double beta = cross / estimate_power;
    if (!(beta < 1.0)) return;
    value *= beta;
    error = std::max(error, power - cross * cross / estimate_power);
}

}  // namespace

ChannelPrior choosePrior(const OfdmTables& tables, const OfdmCells& cells,
                         const ChannelInputs& inputs, ChannelPrior* fit) {
    ChannelInputs read = inputs;
    read.prior = kDesignChannel;  // the caller's is not read, not even by the fit check
    read.fit = std::nullopt;
    if (fit != nullptr) *fit = kDesignChannel;
    if (!channelInputsFit(tables, cells, read)) return kDesignChannel;
    ChannelPrior chosen = kDesignChannel;
    const Scales delay = bestScale(tables, cells, read, chosen, false);
    chosen.delay_rms_s *= delay.chosen;
    const Scales doppler = bestScale(tables, cells, read, chosen, true);
    chosen.doppler_hz *= doppler.chosen;
    if (fit != nullptr)
        *fit = {.doppler_hz = kDesignChannel.doppler_hz * std::min(doppler.chosen, doppler.least),
                .delay_rms_s = kDesignChannel.delay_rms_s * std::min(delay.chosen, delay.least)};
    return chosen;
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
    const bool regressing = inputs.fit.has_value() &&
                            (inputs.fit->doppler_hz < inputs.prior.doppler_hz ||
                             inputs.fit->delay_rms_s < inputs.prior.delay_rms_s) &&
                            inputs.fit->doppler_hz >= 0.0 && inputs.fit->delay_rms_s >= 0.0;
    const prior::Correlations fit_r =
        regressing ? prior::correlationsFor(*inputs.fit, 2 * cells.symbols(), carriers,
                                            0.5 * inputs.stride / kSampleRateHz, spacing_hz)
                   : prior::Correlations{};
    for (std::size_t s = 0; s < symbols; ++s) {
        for (std::size_t c = 0; c < carriers; ++c) {
            std::complex<double> value;
            double& error = estimate.error[s * carriers + c];
            error = cell.estimate(2 * (kLtsSymbols + s), c, value);
            if (regressing)
                regressCell(cell, fit_r, 2 * (kLtsSymbols + s), c, estimate.power, value, error);
            estimate.h[s * carriers + c] =
                dsp::Complex(value * std::conj(centring(c, spacing_hz, estimate.mean_delay_s)));
        }
    }
    return true;
}

}  // namespace ultra::phy
