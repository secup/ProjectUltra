#pragma once

// The OFDM tests' frame through the simulated air: random air bits, the modulator, the
// transmitter's analytic signal, a path (whose true response is recorded at every data symbol's
// window centre), a receiver and its analytic filter; and the noise reading a receiver would
// make on it.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "dsp/analytic.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::phy::test {

inline constexpr double kOfdmRms = 0.05;
inline constexpr std::size_t kOfdmLead = 3000;
inline constexpr double kOfdmDialHz = 7.3;

inline double cellScale(const OfdmGeometry& g) {
    return kOfdmRms * static_cast<double>(g.fft_size) *
           std::sqrt(2.0 / static_cast<double>(g.carriers));
}

struct Case {
    const char* name;
    std::optional<sim::FadingProfile> fading;
    ChannelPrior prior;
};

// The priors the channels' readings would give: ITU's two equal paths tau apart, RMS tau / 2.
inline constexpr Case kOfdmCases[] = {
    {.name = "AWGN", .fading = std::nullopt, .prior = {.doppler_hz = 0.1, .delay_rms_s = 0.00025}},
    {.name = "Good", .fading = sim::kItuGood, .prior = {.doppler_hz = 0.1, .delay_rms_s = 0.00025}},
    {.name = "Moderate",
     .fading = sim::kItuModerate,
     .prior = {.doppler_hz = 0.5, .delay_rms_s = 0.0005}},
    {.name = "Poor", .fading = sim::kItuPoor, .prior = {.doppler_hz = 1.0, .delay_rms_s = 0.001}},
};

// A frame through a path at a per-carrier SNR, the path's true response at every data symbol's
// window centre (symbol-major, one per carrier), and the read's grid.
struct Trial {
    std::vector<std::uint8_t> air;
    std::vector<dsp::Complex> analytic;
    std::vector<std::complex<double>> truth;
    OfdmGridRead grid;
    double noise_per_bin;
};

inline Trial runTrial(const OfdmTables& tables, const Case& c, double snr_db, double backoff,
                      std::uint64_t seed) {
    const OfdmGeometry& g = tables.shape.geometry;
    sim::Random random(seed);
    std::vector<std::uint8_t> air((tables.shape.air_bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    std::vector<float> audio(kOfdmLead, 0.0F);
    ofdmModulate(tables, air, kOfdmRms, audio);
    dsp::AnalyticFilter tx_analytic(kAnalytic, kSampleRateHz);
    const std::size_t delay = tx_analytic.delaySamples();
    // The tail holds the frame's last symbol through both analytic filters' delays.
    audio.resize(audio.size() + kOfdmLead + 2 * delay, 0.0F);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    Trial trial;
    trial.air = air;
    trial.noise_per_bin = std::pow(cellScale(g), 2) / powerRatioFromDb(snr_db);
    sim::Path path({.gain = 1.0, .fading = c.fading, .dial_offset_hz = kOfdmDialHz},
                   random.child("path"));
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma =
        std::sqrt(trial.noise_per_bin / (4.0 * static_cast<double>(g.fft_size)));
    sim::Receiver receiver(receiver_config, random.child("noise"));
    std::vector<std::size_t> centres;
    centres.reserve(dataSymbols(tables.shape));
    for (std::size_t s = 0; s < dataSymbols(tables.shape); ++s)
        centres.push_back(kOfdmLead + delay + (kLtsSymbols + s) * symbolSamples(g) + g.cp_samples +
                          g.fft_size / 2 - static_cast<std::size_t>(backoff));
    std::vector<float> heard(audio.size());
    std::size_t next = 0;
    for (std::size_t n = 0; n < audio.size(); ++n) {
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
        for (; next < centres.size() && centres[next] == n; ++next)
            for (std::size_t k = 0; k < g.carriers; ++k)
                trial.truth.push_back(path.frequencyResponse(static_cast<double>(carrierBin(g, k)) *
                                                             carrierSpacingHz(g)));
    }
    dsp::AnalyticFilter rx_analytic(kAnalytic, kSampleRateHz);
    trial.analytic.resize(audio.size());
    rx_analytic.process(heard, trial.analytic);
    trial.grid = {.first = static_cast<double>(kOfdmLead + delay + rx_analytic.delaySamples()),
                  .stride = static_cast<double>(symbolSamples(g)),
                  .cfo_hz = kOfdmDialHz,
                  .backoff = backoff};
    return trial;
}

// The read's own factor on each carrier: the cell scale, the filters' response and the phase the
// dial and the window leave, from a noiseless frame on a flat path (its LTS pair's mean: no
// estimate is involved). The estimate's absolute target is this times the path's true response,
// so nothing is fitted from the estimate itself: a fitted common gain would hide the estimate's
// own common gain or phase error.
inline std::vector<std::complex<double>> readFactor(const OfdmTables& tables, double backoff) {
    const Trial flat =
        runTrial(tables, kOfdmCases[0], std::numeric_limits<double>::infinity(), backoff, 1);
    OfdmFrontEnd front_end(tables.shape.geometry);
    OfdmCells cells;
    front_end.read(flat.grid, flat.analytic, kLtsSymbols, cells);
    const LtsReading lts = readLts(cells, tables.lts, flat.grid.stride);
    return {lts.channel.begin(), lts.channel.end()};
}

// What the receiver's noise reading holds: the noise and the Doppler's ICI, the share of a cell's
// power its window-long motion spreads to the others, 1 - (1/T^2) int int R_t = (pi sigma_f T)^2 /
// 3 for a Gaussian spectrum of two-sigma spread 2 sigma_f.
inline double noiseReading(const OfdmGeometry& g, const Case& c, double noise_per_bin) {
    const double sigma_f = c.fading ? c.fading->spread_hz / 2.0 : 0.0;
    const double window_s = static_cast<double>(g.fft_size) / kSampleRateHz;
    return noise_per_bin +
           std::pow(std::numbers::pi * sigma_f * window_s, 2) / 3.0 * std::pow(cellScale(g), 2);
}

}  // namespace ultra::phy::test
