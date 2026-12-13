#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::phy {

namespace {

constexpr double kRms = 0.05;
constexpr std::size_t kLead = 3000;
constexpr double kDialHz = 7.3;
constexpr int kFrames = 20;

double cellScale(const OfdmGeometry& g) {
    return kRms * static_cast<double>(g.fft_size) *
           std::sqrt(2.0 / static_cast<double>(g.carriers));
}

struct Case {
    const char* name;
    std::optional<sim::FadingProfile> fading;
    ChannelPrior prior;
};

// The priors the channels' readings would give: ITU's two equal paths tau apart, RMS tau / 2.
constexpr Case kCases[] = {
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
    std::vector<dsp::Complex> analytic;
    std::vector<std::complex<double>> truth;
    OfdmGridRead grid;
    double noise_per_bin;
};

Trial runTrial(const OfdmTables& tables, const Case& c, double snr_db, double backoff,
               std::uint64_t seed) {
    const OfdmGeometry& g = tables.shape.geometry;
    sim::Random random(seed);
    std::vector<std::uint8_t> air((tables.shape.air_bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    std::vector<float> audio(kLead, 0.0F);
    ofdmModulate(tables, air, kRms, audio);
    dsp::AnalyticFilter tx_analytic(test::kAnalytic, kSampleRateHz);
    const std::size_t delay = tx_analytic.delaySamples();
    // The tail holds the frame's last symbol through both analytic filters' delays.
    audio.resize(audio.size() + kLead + 2 * delay, 0.0F);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    Trial trial;
    trial.noise_per_bin = std::pow(cellScale(g), 2) / powerRatioFromDb(snr_db);
    sim::Path path({.gain = 1.0, .fading = c.fading, .dial_offset_hz = kDialHz},
                   random.child("path"));
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma =
        std::sqrt(trial.noise_per_bin / (4.0 * static_cast<double>(g.fft_size)));
    sim::Receiver receiver(receiver_config, random.child("noise"));
    std::vector<std::size_t> centres;
    centres.reserve(dataSymbols(tables.shape));
    for (std::size_t s = 0; s < dataSymbols(tables.shape); ++s)
        centres.push_back(kLead + delay + (kLtsSymbols + s) * symbolSamples(g) + g.cp_samples +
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
    dsp::AnalyticFilter rx_analytic(test::kAnalytic, kSampleRateHz);
    trial.analytic.resize(audio.size());
    rx_analytic.process(heard, trial.analytic);
    trial.grid = {.first = static_cast<double>(kLead + delay + rx_analytic.delaySamples()),
                  .stride = static_cast<double>(symbolSamples(g)),
                  .cfo_hz = kDialHz,
                  .backoff = backoff};
    return trial;
}

// What the receiver's noise reading holds: the noise and the Doppler's ICI, the share of a cell's
// power its window-long motion spreads to the others, 1 - (1/T^2) int int R_t = (pi sigma_f T)^2 /
// 3 for a Gaussian spectrum of two-sigma spread 2 sigma_f.
double noiseReading(const OfdmGeometry& g, const Case& c, double noise_per_bin) {
    const double sigma_f = c.fading ? c.fading->spread_hz / 2.0 : 0.0;
    const double window_s = static_cast<double>(g.fft_size) / kSampleRateHz;
    return noise_per_bin +
           std::pow(std::numbers::pi * sigma_f * window_s, 2) / 3.0 * std::pow(cellScale(g), 2);
}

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

}  // namespace

// The estimate against the path's true response, on every ITU channel and both geometries.
ULTRA_TEST(theChannelEstimatesErrorIsItsPrediction) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm})
        for (const Case& c : kCases)
            for (const double snr : {10.0, 25.0})
                checkEstimate(g, c, snr);
}

}  // namespace ultra::phy
