#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_trial.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::phy {

namespace {

using test::Case;
using test::cellScale;
using test::kOfdmCases;
using test::noiseReading;
using test::runTrial;
using test::Trial;

constexpr int kFrames = 20;

struct Score {
    double true_error = 0.0;       // mean |H^ - c H|^2 over the noise per bin
    double predicted_error = 0.0;  // the mean of the estimate's own error, over the noise per bin
};

Score score(const OfdmGeometry& g, const Case& c, double snr_db) {
    const OfdmTables tables = ofdmTables({.geometry = g,
                                          .modulation = Modulation::Qpsk,
                                          .pilot_spacing = 8,
                                          .air_bits = std::size_t{648} * 4});
    // The window at the centre of the CP the channel leaves free.
    const double tau = c.fading ? c.fading->delay_s * kSampleRateHz : 0.0;
    const double backoff = std::floor((static_cast<double>(g.cp_samples) - tau) / 2.0);
    OfdmFrontEnd front_end(g);
    Score total;
    double cells = 0.0;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const Trial trial =
            runTrial(tables, c, snr_db, backoff, 100 + static_cast<std::uint64_t>(frame));
        OfdmCells read;
        front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), read);
        const LtsReading lts = readLts(read, tables.lts, trial.grid.stride);
        const std::vector<double> noise(g.carriers, noiseReading(g, c, trial.noise_per_bin));
        ChannelEstimate estimate;
        estimateChannel(
            tables, read,
            {.lts = &lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride}, estimate);
        // The read's common factor: the cell scale and the frame's phase.
        std::complex<double> cross = 0.0;
        double truth_power = 0.0;
        for (std::size_t i = 0; i < estimate.h.size(); ++i) {
            cross += std::complex<double>(estimate.h[i]) * std::conj(trial.truth[i]);
            truth_power += std::norm(trial.truth[i]);
        }
        const std::complex<double> common = cross / truth_power;
        for (std::size_t i = 0; i < estimate.h.size(); ++i) {
            total.true_error +=
                std::norm(std::complex<double>(estimate.h[i]) - common * trial.truth[i]) /
                trial.noise_per_bin;
            total.predicted_error += estimate.error[i] / trial.noise_per_bin;
            cells += 1.0;
        }
    }
    total.true_error /= cells;
    total.predicted_error /= cells;
    return total;
}

// One channel at one SNR: the estimate's error is what it says it is, on the scale the soft bits
// use (noise plus channel error, within 1 dB), and at the robust rungs' SNR small against the
// noise (under 0.25 of it, 1 dB).
void checkEstimate(const OfdmGeometry& g, const Case& c, double snr_db) {
    const Score s = score(g, c, snr_db);
    const double scale_db = 10.0 * std::log10((1.0 + s.predicted_error) / (1.0 + s.true_error));
    std::printf(
        "estimate %zu carriers %-8s %2.0f dB: true error %.3f, predicted %.3f of the "
        "noise; noise plus error %+.2f dB\n",
        g.carriers, c.name, snr_db, s.true_error, s.predicted_error, scale_db);
    CHECK(std::abs(scale_db) < 1.0);
    if (snr_db < 20.0) CHECK(s.true_error < 0.25);
}

// The estimate against the path's true response, both geometries at 10 and 25 dB, one ITU channel
// per test (so their shards run them in parallel).
void checkChannel(const Case& c) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm})
        for (const double snr : {10.0, 25.0})
            checkEstimate(g, c, snr);
}

}  // namespace

ULTRA_TEST(theChannelEstimateOnAwgnIsWhatItSays) {
    checkChannel(kOfdmCases[0]);
}
ULTRA_TEST(theChannelEstimateOnItuGoodIsWhatItSays) {
    checkChannel(kOfdmCases[1]);
}
ULTRA_TEST(theChannelEstimateOnItuModerateIsWhatItSays) {
    checkChannel(kOfdmCases[2]);
}
ULTRA_TEST(theChannelEstimateOnItuPoorIsWhatItSays) {
    checkChannel(kOfdmCases[3]);
}

}  // namespace ultra::phy
