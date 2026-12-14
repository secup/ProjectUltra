#include "ofdm_fer/frame.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/constellation.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::ofdmfer {

const char* noiseName(NoiseSource source) {
    switch (source) {
        case NoiseSource::Truth:
            return "truth";
        case NoiseSource::Read:
            return "read";
        case NoiseSource::Flat:
            return "flat";
        case NoiseSource::Residual:
            return "residual";
    }
    return "?";
}

namespace {

constexpr double kRms = 0.05;
constexpr std::size_t kLead = 3000;
constexpr dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};
constexpr std::size_t kDataCells = 2592;

double cellScale(const phy::OfdmGeometry& g) {
    return kRms * static_cast<double>(g.fft_size) *
           std::sqrt(2.0 / static_cast<double>(g.carriers));
}

struct Expected {
    const std::vector<std::uint8_t>* info;
};

bool sameInfo(std::span<const std::uint8_t> info, const void* context) {
    const auto* expected = static_cast<const Expected*>(context);
    return std::equal(info.begin(), info.end(), expected->info->begin(), expected->info->end());
}

// The IF filter's power response at each carrier as received, from its taps (1 without a
// filter): a model of what the filter leaves of the noise in the carrier's bin.
std::vector<double> filterPower(const FrameSetup& setup) {
    const phy::OfdmGeometry& g = setup.geometry;
    std::vector<double> power(g.carriers, 1.0);
    if (!setup.if_filter) return power;
    const std::span<const dsp::Complex> taps = setup.if_filter->taps();
    for (std::size_t k = 0; k < g.carriers; ++k) {
        // The carrier reaches the IF filter at its frequency plus the dial offset.
        const double f =
            static_cast<double>(phy::carrierBin(g, k)) * phy::carrierSpacingHz(g) + setup.dial_hz;
        std::complex<double> response = 0.0;
        for (std::size_t n = 0; n < taps.size(); ++n)
            response += static_cast<double>(taps[n].real()) *
                        std::polar(1.0, -2.0 * std::numbers::pi * f * static_cast<double>(n) /
                                            kSampleRateHz);
        power[k] = std::norm(response);
    }
    return power;
}

}  // namespace

std::size_t airBitsOf(const Rung& rung) {
    return kDataCells * static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
}

std::size_t infoBitsOf(const Rung& rung) {
    const std::size_t bytes = airBitsOf(rung) * rung.rate.numerator / rung.rate.denominator / 8;
    return bytes * 8;
}

struct FrameRunner::State {
    explicit State(const FrameSetup& setup)
        : tables(phy::ofdmTables({.geometry = setup.geometry,
                                  .modulation = setup.rung.modulation,
                                  .pilot_spacing = setup.pilot_spacing,
                                  .air_bits = airBitsOf(setup.rung)})),
          codec({.info_bits = infoBitsOf(setup.rung), .air_bits = airBitsOf(setup.rung)}),
          front_end(setup.geometry),
          filter_power(filterPower(setup)) {}

    phy::OfdmTables tables;
    fec::Codec codec;
    phy::OfdmFrontEnd front_end;
    std::vector<double> filter_power;  // per carrier, the IF filter's |H|^2 (1 without one)
};

FrameRunner::FrameRunner(const FrameSetup& setup)
    : setup_(setup), state_(std::make_unique<State>(setup)) {}

FrameRunner::~FrameRunner() = default;

namespace {

// The frame on the air: its information, the receiver's analytic signal and its noise per bin.
struct Received {
    std::vector<std::uint8_t> info;
    std::vector<dsp::Complex> analytic;
    double noise_per_bin;
    double first;  // the first LTS symbol's start in `analytic`
};

Received transmit(const FrameSetup& setup, const phy::OfdmTables& tables, const fec::Codec& codec,
                  std::uint64_t seed) {
    const phy::OfdmGeometry& g = setup.geometry;
    sim::Random random(seed);
    Received out;
    out.info.resize(infoBitsOf(setup.rung) / 8);
    for (std::uint8_t& byte : out.info)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    std::vector<std::uint8_t> air(airBitsOf(setup.rung) / 8);
    codec.encode(out.info, air);
    out.noise_per_bin = std::pow(cellScale(g), 2) / powerRatioFromDb(setup.snr_db);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma =
        std::sqrt(out.noise_per_bin / (4.0 * static_cast<double>(g.fft_size)));
    receiver_config.if_filter = setup.if_filter;
    sim::Receiver receiver(receiver_config, random.child("noise"));
    std::vector<float> audio(kLead, 0.0F);
    phy::ofdmModulate(tables, air, kRms, audio);
    dsp::AnalyticFilter tx_analytic(kAnalytic, kSampleRateHz);
    const std::size_t delay = tx_analytic.delaySamples();
    // The tail holds the last symbol through both analytic filters and the IF filter.
    audio.resize(audio.size() + kLead + 2 * delay + receiver.latencySamples(), 0.0F);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    sim::Path path({.gain = 1.0, .fading = setup.fading, .dial_offset_hz = setup.dial_hz},
                   random.child("path"));
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    dsp::AnalyticFilter rx_analytic(kAnalytic, kSampleRateHz);
    out.analytic.resize(audio.size());
    rx_analytic.process(heard, out.analytic);
    out.first =
        static_cast<double>(kLead + delay + rx_analytic.delaySamples() + receiver.latencySamples());
    return out;
}

// The noise a receiver's reading would hold: the noise and the Doppler's ICI, (pi sigma_f T)^2 / 3
// of a cell's power (until rx reads it: docs/design/phy.md, Channel estimate).
double noiseReading(const FrameSetup& setup, double noise_per_bin) {
    const phy::OfdmGeometry& g = setup.geometry;
    const double sigma_f = setup.fading ? setup.fading->spread_hz / 2.0 : 0.0;
    const double window_s = static_cast<double>(g.fft_size) / kSampleRateHz;
    return noise_per_bin +
           std::pow(std::numbers::pi * sigma_f * window_s, 2) / 3.0 * std::pow(cellScale(g), 2);
}

std::vector<double> noiseOf(const FrameSetup& setup, const std::vector<double>& filter_power,
                            const phy::LtsReading& lts, double noise_per_bin) {
    switch (setup.noise) {
        case NoiseSource::Read:
        case NoiseSource::Residual:
            return phy::noisePerCarrier(lts);
        case NoiseSource::Flat: {
            double sum = 0.0;
            for (const double d : lts.difference) {
                if (!std::isfinite(d) || d < 0.0) return {};
                sum += d;
            }
            if (lts.difference.empty() || !std::isfinite(sum)) return {};
            return std::vector<double>(lts.difference.size(),
                                       sum / static_cast<double>(lts.difference.size()));
        }
        case NoiseSource::Truth:
            break;
    }
    std::vector<double> noise(filter_power.size());
    for (std::size_t k = 0; k < noise.size(); ++k)
        noise[k] = noiseReading(setup, noise_per_bin) * filter_power[k];
    return noise;
}

}  // namespace

namespace {

// The mean over the carriers of 10 log10(read / base), over the carriers where both are above 0.
double meanRiseDb(std::span<const double> read, std::span<const double> base) {
    double sum = 0.0;
    std::size_t n = 0;
    for (std::size_t k = 0; k < read.size() && k < base.size(); ++k) {
        if (!(read[k] > 0.0 && base[k] > 0.0)) continue;
        sum += 10.0 * std::log10(read[k] / base[k]);
        ++n;
    }
    return n == 0 ? 0.0 : sum / static_cast<double>(n);
}

}  // namespace

double windowAdvance(const FrameSetup& setup) {
    const double design_delay = phy::kDesignDelayS * kSampleRateHz;
    const double centre = std::max(
        0.0, std::floor((static_cast<double>(setup.geometry.cp_samples) - design_delay) / 2.0));
    return setup.advance.value_or(centre);
}

FrameResult FrameRunner::run(std::uint64_t seed) {
    const phy::OfdmGeometry& g = setup_.geometry;
    const phy::OfdmTables& tables = state_->tables;
    const Received received = transmit(setup_, tables, state_->codec, seed);
    const phy::OfdmGridRead grid{.first = received.first + setup_.lock_error,
                                 .stride = static_cast<double>(phy::symbolSamples(g)),
                                 .cfo_hz = setup_.dial_hz,
                                 .backoff = windowAdvance(setup_)};
    phy::OfdmCells cells;
    state_->front_end.read(grid, received.analytic,
                           phy::kLtsSymbols + phy::dataSymbols(tables.shape), cells);
    const phy::LtsReading lts = phy::readLts(cells, tables.lts, grid.stride);
    // A frame whose LTS pair was not heard, or gave no noise reading, is lost here.
    if (!lts.heard) return {.decoded = false, .iterations = 0};
    std::vector<double> noise = noiseOf(setup_, state_->filter_power, lts, received.noise_per_bin);
    if (noise.size() != g.carriers) return {.decoded = false, .iterations = 0};
    FrameResult result{.decoded = false, .iterations = 0};
    if (setup_.noise == NoiseSource::Residual) {
        phy::ResidualNoise where_the_data_is = phy::residualNoise(
            tables, cells,
            {.lts = &lts, .noise = noise, .prior = setup_.prior, .stride = grid.stride});
        // A frame the residuals cover nowhere is read as with the LTS alone.
        if (phy::coverageOf(where_the_data_is, g.carriers) != phy::ResidualCoverage::None) {
            result.residual_read = true;
            result.uncovered = where_the_data_is.uncovered;
            result.residual_rise_db = meanRiseDb(where_the_data_is.noise, noise);
            noise = std::move(where_the_data_is.noise);
        }
    }
    phy::ChannelEstimate estimate;
    if (!phy::estimateChannel(
            tables, cells,
            {.lts = &lts, .noise = noise, .prior = setup_.prior, .stride = grid.stride}, estimate))
        return result;
    phy::OfdmSoftCells soft;
    phy::ofdmSoftCells(tables, cells, estimate, {.per_carrier = noise}, soft);
    std::vector<float> llrs(tables.shape.air_bits);
    phy::ofdmLlrs(tables, soft, llrs);
    std::vector<std::uint8_t> decoded(received.info.size());
    const Expected expected{&received.info};
    const fec::DecodeOutcome outcome =
        state_->codec.decode(llrs, {.accepts = sameInfo, .context = &expected}, decoded);
    result.decoded = outcome.stop == fec::DecodeStop::Accepted;
    result.iterations = outcome.iterations;
    return result;
}

}  // namespace ultra::ofdmfer
