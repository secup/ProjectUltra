#include "ofdm_fer/frame.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/constellation.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::ofdmfer {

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
          front_end(setup.geometry) {}

    phy::OfdmTables tables;
    fec::Codec codec;
    phy::OfdmFrontEnd front_end;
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
    std::vector<float> audio(kLead, 0.0F);
    phy::ofdmModulate(tables, air, kRms, audio);
    dsp::AnalyticFilter tx_analytic(kAnalytic, kSampleRateHz);
    const std::size_t delay = tx_analytic.delaySamples();
    audio.resize(audio.size() + kLead + 2 * delay, 0.0F);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    out.noise_per_bin = std::pow(cellScale(g), 2) / powerRatioFromDb(setup.snr_db);
    sim::Path path({.gain = 1.0, .fading = setup.fading, .dial_offset_hz = setup.dial_hz},
                   random.child("path"));
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma =
        std::sqrt(out.noise_per_bin / (4.0 * static_cast<double>(g.fft_size)));
    sim::Receiver receiver(receiver_config, random.child("noise"));
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    dsp::AnalyticFilter rx_analytic(kAnalytic, kSampleRateHz);
    out.analytic.resize(audio.size());
    rx_analytic.process(heard, out.analytic);
    out.first = static_cast<double>(kLead + delay + rx_analytic.delaySamples());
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

}  // namespace

FrameResult FrameRunner::run(std::uint64_t seed) {
    const phy::OfdmGeometry& g = setup_.geometry;
    const phy::OfdmTables& tables = state_->tables;
    const Received received = transmit(setup_, tables, state_->codec, seed);
    // The window at the centre of the CP the design channel (2 ms) leaves free.
    const double design_delay = 2.0 * phy::kDesignChannel.delay_rms_s * kSampleRateHz;
    const phy::OfdmGridRead grid{
        .first = received.first,
        .stride = static_cast<double>(phy::symbolSamples(g)),
        .cfo_hz = setup_.dial_hz,
        .backoff =
            std::max(0.0, std::floor((static_cast<double>(g.cp_samples) - design_delay) / 2.0))};
    phy::OfdmCells cells;
    state_->front_end.read(grid, received.analytic,
                           phy::kLtsSymbols + phy::dataSymbols(tables.shape), cells);
    const phy::LtsReading lts = phy::readLts(cells, tables.lts, grid.stride);
    const std::vector<double> noise(g.carriers, noiseReading(setup_, received.noise_per_bin));
    phy::ChannelEstimate estimate;
    phy::estimateChannel(
        tables, cells, {.lts = &lts, .noise = noise, .prior = setup_.prior, .stride = grid.stride},
        estimate);
    phy::OfdmSoftCells soft;
    phy::ofdmSoftCells(tables, cells, estimate, {.per_carrier = noise}, soft);
    std::vector<float> llrs(tables.shape.air_bits);
    phy::ofdmLlrs(tables, soft, llrs);
    std::vector<std::uint8_t> decoded(received.info.size());
    const Expected expected{&received.info};
    const fec::DecodeOutcome outcome =
        state_->codec.decode(llrs, {.accepts = sameInfo, .context = &expected}, decoded);
    return {.decoded = outcome.stop == fec::DecodeStop::Accepted, .iterations = outcome.iterations};
}

}  // namespace ultra::ofdmfer
