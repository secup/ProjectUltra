#pragma once

// The channel-estimate tests' shared pieces (test_ofdm_estimate.cpp, test_ofdm_qrm.cpp,
// test_ofdm_residual.cpp): a
// frame's estimate scored against the truth, the tables and the window, and a QRM carrier's arms.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "ofdm_trial.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/random.hpp"

namespace ultra::phy::test {

struct Score {
    double true_error = 0.0;       // mean |H^ - K H|^2 over the noise per bin (K: readFactor)
    double fitted_error = 0.0;     // the same with one complex gain per frame fitted instead of K
    double predicted_error = 0.0;  // the mean of the estimate's own error, over the noise per bin
    double cells = 0.0;
    double reading = 1.0;  // the noise the soft bits use (noise and ICI), over the noise per bin
    double cross = 0.0;    // sum Re(K H conj(H^)): with `power`, the regression of K H on H^
    double power = 0.0;    // sum |H^|^2
};

// One frame's errors added to `score`: against the absolute target K H, and against the target
// fitted with one complex gain (which hides a common gain or phase error; printed alongside).
// Carriers within one of `skip` (a QRM carrier) are left out of the errors.
inline void addFrame(const ChannelEstimate& estimate, const Trial& trial,
                     std::span<const std::complex<double>> factor, Score& score,
                     std::optional<std::size_t> skip = std::nullopt) {
    const std::size_t carriers = factor.size();
    std::complex<double> cross = 0.0;
    double truth_power = 0.0;
    for (std::size_t i = 0; i < estimate.h.size(); ++i) {
        cross += std::complex<double>(estimate.h[i]) * std::conj(trial.truth[i]);
        truth_power += std::norm(trial.truth[i]);
    }
    const std::complex<double> common = cross / truth_power;
    for (std::size_t i = 0; i < estimate.h.size(); ++i) {
        const std::size_t carrier = i % carriers;
        if (skip && carrier + 1 >= *skip && carrier <= *skip + 1) continue;
        const std::complex<double> h(estimate.h[i]);
        score.true_error +=
            std::norm(h - factor[i % carriers] * trial.truth[i]) / trial.noise_per_bin;
        score.fitted_error += std::norm(h - common * trial.truth[i]) / trial.noise_per_bin;
        score.predicted_error += estimate.error[i] / trial.noise_per_bin;
        score.cross += std::real(factor[i % carriers] * trial.truth[i] * std::conj(h));
        score.power += std::norm(h);
        score.cells += 1.0;
    }
}

inline OfdmTables qpskTables(const OfdmGeometry& g) {
    return ofdmTables({.geometry = g,
                       .modulation = Modulation::Qpsk,
                       .pilot_spacing = 8,
                       .air_bits = std::size_t{648} * 4});
}

// The window at the centre of the CP the channel leaves free.
inline double backoffFor(const OfdmGeometry& g, const Case& c) {
    const double tau = c.fading ? c.fading->delay_s * kSampleRateHz : 0.0;
    return std::floor((static_cast<double>(g.cp_samples) - tau) / 2.0);
}

// A narrowband interferer on one carrier, `power` more noise in its cells, independently redrawn
// in every symbol; where it is: every symbol, or the data symbols alone.
enum class Span : std::uint8_t { Everywhere, AfterLts };

// The QRM's second draw over the LTS pair: independent (as in every other symbol), equal to the
// first (coherent across the pair: it cancels in the pair's difference, the reading's blind spot)
// or its opposite (the difference doubles it).
enum class LtsDraws : std::uint8_t { Independent, Equal, Opposite };

struct Qrm {
    std::size_t carrier;
    double power;  // over the noise per bin
    std::uint64_t seed;
    Span span = Span::Everywhere;
    LtsDraws pair = LtsDraws::Independent;
};

// The noise the estimate is given: the model's (the true noise and ICI, plus a QRM carrier's
// known power), the frame's own LTS reading (noisePerCarrier), as a receiver has it, or the
// pilots' residuals read from that (residualNoise).
enum class NoiseSource : std::uint8_t { Model, Measured, Residual };

// What a frame's estimate read, for the QRM tests.
struct Read {
    ChannelEstimate estimate;
    LtsReading lts;
};

// The QRM carrier's draws added to its cells (drawn for every symbol, so each span's cells hold
// the same draws) and its known power to the model's noise.
inline void addQrm(const Qrm& qrm, double noise_per_bin, OfdmCells& cells,
                   std::vector<double>& noise) {
    sim::Random random(qrm.seed);
    const double amplitude = std::sqrt(qrm.power * noise_per_bin);
    dsp::Complex first{};
    for (std::size_t s = 0; s < cells.symbols(); ++s) {
        dsp::Complex draw(amplitude * random.complexGaussian());  // drawn in every symbol
        if (s == 0) first = draw;
        if (s == 1 && qrm.pair != LtsDraws::Independent)
            draw = qrm.pair == LtsDraws::Equal ? first : -first;
        if (qrm.span == Span::Everywhere || s >= kLtsSymbols)
            cells.y[s * cells.carriers + qrm.carrier] += draw;
    }
    noise[qrm.carrier] += qrm.power * noise_per_bin;
}

// One arm of a QRM comparison: the QRM carrier, if any, and the noise the estimate is given.
struct Arm {
    std::optional<Qrm> qrm;
    NoiseSource source = NoiseSource::Model;
};

// The frame's estimate and LTS reading for one arm.
inline Read readOf(const OfdmTables& tables, const Case& c, const Trial& trial,
                   OfdmFrontEnd& front_end, const Arm& arm) {
    const std::optional<Qrm>& qrm = arm.qrm;
    const NoiseSource source = arm.source;
    const OfdmGeometry& g = tables.shape.geometry;
    OfdmCells cells;
    front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), cells);
    std::vector<double> noise(g.carriers, noiseReading(g, c, trial.noise_per_bin));
    if (qrm) addQrm(*qrm, trial.noise_per_bin, cells, noise);
    Read out;
    out.lts = readLts(cells, tables.lts, trial.grid.stride);
    if (source != NoiseSource::Model) noise = noisePerCarrier(out.lts);
    if (source == NoiseSource::Residual) {
        ResidualNoise residual = residualNoise(
            tables, cells,
            {.lts = &out.lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride});
        CHECK(residual.noise.size() == g.carriers);
        if (residual.noise.size() == g.carriers) noise = std::move(residual.noise);
    }
    CHECK(estimateChannel(
        tables, cells,
        {.lts = &out.lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride},
        out.estimate));
    return out;
}

// The frame's estimate, from the noise a receiver's reading would hold.
inline ChannelEstimate estimateOf(const OfdmTables& tables, const Case& c, const Trial& trial,
                                  OfdmFrontEnd& front_end, std::optional<Qrm> qrm = std::nullopt) {
    return readOf(tables, c, trial, front_end, {.qrm = qrm}).estimate;
}

}  // namespace ultra::phy::test
