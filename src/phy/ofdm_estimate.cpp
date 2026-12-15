#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <optional>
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

// The fit prior's correlations on the frame's grid, where inputs.fit is narrower than the prior
// in a term (the estimate is regressed on it, and the residuals' predicted error priced under it).
std::optional<prior::Correlations> fitCorrelations(const OfdmTables& tables, const OfdmCells& cells,
                                                   const ChannelInputs& inputs) {
    if (!inputs.fit || !(inputs.fit->doppler_hz >= 0.0) || !(inputs.fit->delay_rms_s >= 0.0) ||
        (inputs.fit->doppler_hz >= inputs.prior.doppler_hz &&
         inputs.fit->delay_rms_s >= inputs.prior.delay_rms_s))
        return std::nullopt;
    const OfdmGeometry& g = tables.shape.geometry;
    return prior::correlationsFor(*inputs.fit, 2 * cells.symbols(), g.carriers,
                                  0.5 * inputs.stride / kSampleRateHz, carrierSpacingHz(g));
}

// A left-out observation's predicted error under the fit prior, with the estimate's own (the
// prior's) weights: E|H - h|^2 = P - 2 cross + w^T (P R + N) w. The prior's claim would price
// the roughness of a channel as wide as the prior, which a channel nearer the fit has not: the
// residual less that claim read the noise low (Codex, white wideband QPSK R1/4: the first
// residual 0.981 of the noise). Equal to the claim where the fit is the prior.
double fitError(const CellEstimator& cell, const prior::Correlations& fit, const Observation& o,
                double power, double claim) {
    double cross = 0.0;
    double estimate_power = 0.0;
    cell.regression(fit, o.half_symbol, o.carrier, cross, estimate_power);
    const double error = power - 2.0 * cross + estimate_power;
    return std::isfinite(error) ? std::clamp(error, 0.0, claim) : claim;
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
    const std::optional<prior::Correlations> fit = fitCorrelations(tables, cells, inputs);
    std::vector<double> sums(carriers, 0.0);
    std::vector<double> predicted(carriers, 0.0);
    std::vector<std::size_t> counts(carriers, 0);
    for (std::size_t i = 0; i < prepared.observations.size(); ++i) {
        const Observation& o = prepared.observations[i];
        if (o.half_symbol < 2 * kLtsSymbols) continue;  // the LTS pair's mean: not a data symbol
        std::complex<double> value;
        const double claim = cell.estimate(o.half_symbol, o.carrier, value, i);
        const double error = fit ? fitError(cell, *fit, o, prepared.power, claim) : claim;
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

// The estimate regressed on the channel as the frame's best-fitting prior describes it, where
// that prior is narrower than the estimate's. The one-standard-error rule keeps a prior wider
// than the best fit, which averages fewer pilots than the channel allows; its estimate carries
// noise the soft cells would count as signal (Codex, 2000 white frames at wideband QPSK R1/4:
// the channel's regression on the estimate 0.948, the meter 0.26 dB optimistic). Each cell's
// beta = P w^T r / w^T (P R + N) w under the fit's correlations; shrink only (beta above 1 is an
// estimate smoother than the fit, kept as it is), and the error never below the claim. Under its
// own prior a Wiener estimate gives beta 1. The power P cancels from beta but for the noise.
struct CellAt {
    std::size_t half_symbol;
    std::size_t carrier;
};

struct CellValue {
    std::complex<double> value;
    double error;
};

void regressCell(const CellEstimator& cell, const prior::Correlations& fit, CellAt at, double power,
                 CellValue& out) {
    double cross = 0.0;
    double estimate_power = 0.0;
    cell.regression(fit, at.half_symbol, at.carrier, cross, estimate_power);
    if (!(estimate_power > 0.0) || !(cross > 0.0)) return;
    const double beta = cross / estimate_power;
    if (!(beta < 1.0)) return;
    out.value *= beta;
    out.error = std::max(out.error, power - cross * cross / estimate_power);
}

// Each data cell's own observation among the prepared ones (CellEstimator::kNone where it has
// none): its estimate leaves it out, so a decode's symbol never confirms itself through the
// channel it is then equalised with. Empty without data.
std::vector<std::size_t> ownObservations(const OfdmTables& tables, const ChannelInputs& inputs,
                                         std::span<const Observation> observations,
                                         std::size_t symbols) {
    if (inputs.data.empty()) return {};
    const std::size_t carriers = tables.shape.geometry.carriers;
    std::vector<std::size_t> own(symbols * carriers, CellEstimator::kNone);
    for (std::size_t i = 0; i < observations.size(); ++i) {
        const Observation& o = observations[i];
        if (o.half_symbol < 2 * kLtsSymbols || o.half_symbol % 2 != 0) continue;
        const std::size_t cell = (o.half_symbol / 2 - kLtsSymbols) * carriers + o.carrier;
        if (cell < own.size() && tables.roles[cell] >= 0) own[cell] = i;
    }
    return own;
}

}  // namespace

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
    CellEstimator cell(
        prepared.observations, prepared.r, estimate.power, inputs.observations,
        inputs.data.empty() ? prior::Ranking::Correlation : prior::Ranking::Information);
    estimate.h.assign(symbols * carriers, {});
    estimate.error.assign(symbols * carriers, estimate.power);
    const std::optional<prior::Correlations> fit_r = fitCorrelations(tables, cells, inputs);
    const std::vector<std::size_t> own =
        ownObservations(tables, inputs, prepared.observations, symbols);
    for (std::size_t s = 0; s < symbols; ++s) {
        for (std::size_t c = 0; c < carriers; ++c) {
            const CellAt at{.half_symbol = 2 * (kLtsSymbols + s), .carrier = c};
            CellValue cell_value{};
            const std::size_t left_out = own.empty() ? CellEstimator::kNone : own[s * carriers + c];
            cell_value.error = cell.estimate(at.half_symbol, c, cell_value.value, left_out);
            if (fit_r) regressCell(cell, *fit_r, at, estimate.power, cell_value);
            estimate.error[s * carriers + c] = cell_value.error;
            estimate.h[s * carriers + c] = dsp::Complex(
                cell_value.value * std::conj(centring(c, spacing_hz, estimate.mean_delay_s)));
        }
    }
    return true;
}

}  // namespace ultra::phy
