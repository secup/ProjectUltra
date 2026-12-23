#include "ofdm_fer/frame.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "fec/codec.hpp"
#include "ofdm_fer/decode.hpp"
#include "ofdm_fer/genie.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm_prior_choice.hpp"
#include "rx/data_shape.hpp"
#include "sim/card.hpp"
#include "sim/noise.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::ofdmfer {

namespace {

constexpr double kRms = 0.05;
constexpr std::size_t kLead = 3000;
constexpr dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

double cellScale(const phy::OfdmGeometry& g) {
    return kRms * static_cast<double>(g.fft_size) *
           std::sqrt(2.0 / static_cast<double>(g.carriers));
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

phy::OfdmShape FrameSetup::shape() const {
    return {.geometry = geometry,
            .modulation = rung.modulation,
            .pilot_spacing = pilot_spacing,
            .air_bits = rx::ofdmDataCode(rung, data_cells).air_bits};
}

struct FrameRunner::State {
    explicit State(const FrameSetup& setup)
        : tables(phy::ofdmTables(setup.shape())),
          codec({.info_bits = rx::ofdmDataCode(setup.rung, setup.data_cells).info_bits,
                 .air_bits = rx::ofdmDataCode(setup.rung, setup.data_cells).air_bits}),
          front_end(setup.geometry),
          filter_power(filterPower(setup)) {
        if (takesPath(setup.estimate, setup.noise)) learnChain(setup);
    }

    void learnChain(const FrameSetup& setup);

    phy::OfdmTables tables;
    fec::Codec codec;
    phy::OfdmFrontEnd front_end;
    std::vector<double> filter_power;  // per carrier, the IF filter's |H|^2 (1 without one)
    Chain chain;                       // --estimate truth
};

FrameRunner::FrameRunner(const FrameSetup& setup)
    : setup_(setup), state_(std::make_unique<State>(setup)) {}

FrameRunner::~FrameRunner() = default;

namespace {

// The frame on the air: its information, the receiver's analytic signal and its noise per bin.
struct Received {
    std::vector<std::uint8_t> info;
    std::vector<dsp::Complex> analytic;
    std::optional<PathRecord> path;  // --estimate truth
    double path_lag = 0.0;           // the analytic signal's position of the path's first step
    double noise_per_bin;
    double first;           // first LTS position predicted with the nominal clock
    double cell_power;      // a data cell's mean power at the receiver's FFT (the ICI's scale)
    double es_n0_db = 0.0;  // with tx: the data cells' coherent power over noise_per_bin
    double evm_db = 0.0;    // with tx: their distortion over their coherent power
};

// The measurement recording and its first LTS symbol's position. With tx the noise is set
// from the rendered peak and the delivered Es/N0 read against phy's own frame.
struct OnAir {
    std::vector<float> audio;
    std::size_t frame_at;
    double sigma;
    double cell_power;
    double es_n0_db = 0.0;
    double evm_db = 0.0;
};

OnAir onAir(const FrameSetup& setup, const phy::OfdmTables& tables,
            std::span<const std::uint8_t> air, double noise_per_bin) {
    const phy::OfdmGeometry& g = setup.geometry;
    OnAir out{.audio = std::vector<float>(kLead, 0.0F),
              .frame_at = kLead,
              .sigma = 0.0,
              .cell_power = std::pow(cellScale(g), 2)};
    if (!setup.tx) {
        phy::ofdmModulate(tables, air, kRms, out.audio);
        out.sigma = std::sqrt(noise_per_bin / (4.0 * static_cast<double>(g.fft_size)));
        return out;
    }
    const tx::OfdmFrameOnAir frame = setup.tx->render(tables, air);
    out.frame_at = setup.tx->interval.append(frame, out.audio);
    out.sigma = sim::noiseSigmaForSnr(setup.snr_db, kTxPeak);
    std::vector<float> reference;
    phy::ofdmModulate(tables, air, kRms, reference);
    const tx::DataCellPowers cells = tx::dataCellPowers(
        tables, std::span<const float>(frame.samples).subspan(frame.frame_start), reference);
    // The ICI leaks every cell's power, the distortion's too.
    out.cell_power = cells.total * std::pow(cellScale(g), 2);
    const double delivered_noise = 4.0 * static_cast<double>(g.fft_size) * out.sigma * out.sigma;
    out.es_n0_db = 10.0 * std::log10(cells.coherent * std::pow(cellScale(g), 2) / delivered_noise);
    // At -120 dB at least: a frame without distortion rounds to 0, or just under it.
    out.evm_db = 10.0 * std::log10(std::max(cells.total - cells.coherent, 1e-12 * cells.coherent) /
                                   cells.coherent);
    return out;
}

// The card samples the radio's output. Only delays before the card scale with its clock.
// A perfect lock fixes the midpoint of the sweep centres. The first LTS is another
// 2P - (P + T)/2 samples later by the nominal clock (spacing P, sweep length T).
double recordOnCard(const FrameSetup& setup, std::vector<float>& heard, double first) {
    if (setup.clock_ppm == 0.0) return first;
    const double ratio = 1.0 + fractionFromPpm(setup.clock_ppm);
    std::vector<float> recorded;
    dsp::Resampler(sim::kCardResampler, kSampleRateHz, 1.0 / ratio).process(heard, recorded);
    heard = std::move(recorded);
    const auto& chirp = sync::ofdmChirp(setup.geometry);
    const double to_lts = 1.5 * static_cast<double>(sync::sweepSpacingSamples(chirp)) -
                          0.5 * static_cast<double>(sync::sweepSamples(chirp));
    return (first - to_lts) * ratio + to_lts;
}

// The recording on the card and its analytic signal; the first LTS's position in it.
double analyticOf(const FrameSetup& setup, std::vector<float>& heard, double first,
                  std::vector<dsp::Complex>& analytic) {
    const double on_card = recordOnCard(setup, heard, first);
    dsp::AnalyticFilter rx_analytic(kAnalytic, kSampleRateHz);
    analytic.resize(heard.size());
    rx_analytic.process(heard, analytic);
    return on_card + static_cast<double>(rx_analytic.delaySamples());
}

enum class Noise : std::uint8_t { Drawn, None };

Received transmit(const FrameSetup& setup, const phy::OfdmTables& tables, const fec::Codec& codec,
                  std::uint64_t seed, Noise noise) {
    const phy::OfdmGeometry& g = setup.geometry;
    sim::Random random(seed);
    Received out;
    out.info.resize(rx::ofdmDataCode(setup.rung, setup.data_cells).info_bits / 8);
    for (std::uint8_t& byte : out.info)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    std::vector<std::uint8_t> air(rx::ofdmDataCode(setup.rung, setup.data_cells).air_bits / 8);
    codec.encode(out.info, air);
    OnAir on_air =
        onAir(setup, tables, air, std::pow(cellScale(g), 2) / powerRatioFromDb(setup.snr_db));
    const double rx_gain = powerRatioFromDb(setup.rx_gain_db);
    out.noise_per_bin =
        rx_gain * 4.0 * static_cast<double>(g.fft_size) * on_air.sigma * on_air.sigma;
    out.cell_power = rx_gain * on_air.cell_power;
    out.es_n0_db = on_air.es_n0_db;
    out.evm_db = on_air.evm_db;
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = noise == Noise::Drawn ? on_air.sigma : 0.0;
    receiver_config.rx_gain_db = setup.rx_gain_db;
    receiver_config.if_filter = setup.if_filter;
    sim::Receiver receiver(receiver_config, random.child("noise"));
    std::vector<float> audio = std::move(on_air.audio);
    dsp::AnalyticFilter tx_analytic(kAnalytic, kSampleRateHz);
    const std::size_t delay = tx_analytic.delaySamples();
    // The tail holds the last symbol through both analytic filters and the IF filter.
    audio.resize(audio.size() + kLead + 2 * delay + receiver.latencySamples(), 0.0F);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    sim::Path path({.gain = 1.0, .fading = setup.fading, .dial_offset_hz = setup.dial_hz},
                   random.child("path"));
    std::vector<float> heard(audio.size());
    if (takesPath(setup.estimate, setup.noise)) out.path.emplace(g);
    for (std::size_t n = 0; n < audio.size(); ++n) {
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
        if (out.path) out.path->step(path);
    }
    const double first = static_cast<double>(on_air.frame_at + delay + receiver.latencySamples());
    out.first = analyticOf(setup, heard, first, out.analytic);
    out.path_lag = out.first - static_cast<double>(on_air.frame_at + delay);
    return out;
}

// The noise a receiver's reading would hold: the noise and the Doppler's ICI, (pi sigma_f T)^2 / 3
// of a cell's power (until rx reads it: docs/design/phy.md, Channel estimate). The cell power is
// the frame's own as it arrives (with tx the rendered frame's, not phy's at kRms), its mean over
// the data cells: the ICI's average over the carriers and symbols.
double noiseReading(const FrameSetup& setup, double noise_per_bin, double cell_power) {
    const phy::OfdmGeometry& g = setup.geometry;
    const double sigma_f = setup.fading ? setup.fading->spread_hz / 2.0 : 0.0;
    const double window_s = static_cast<double>(g.fft_size) / kSampleRateHz;
    return noise_per_bin + std::pow(std::numbers::pi * sigma_f * window_s, 2) / 3.0 * cell_power;
}

std::vector<double> noiseOf(const FrameSetup& setup, const std::vector<double>& filter_power,
                            const phy::LtsReading& lts, const Received& received) {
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
        case NoiseSource::Full:
            break;
    }
    std::vector<double> noise(filter_power.size());
    for (std::size_t k = 0; k < noise.size(); ++k)
        noise[k] =
            noiseReading(setup, received.noise_per_bin, received.cell_power) * filter_power[k];
    return noise;
}

// The transmitter's distortion fades with the signal: on each carrier its power through the frame's
// mean path.
void addDistortion(const Chain& chain, const phy::ChannelEstimate& truth,
                   std::vector<double>& noise) {
    const std::size_t carriers = noise.size();
    const std::size_t symbols = truth.h.size() / carriers;
    for (std::size_t c = 0; c < carriers; ++c) {
        double power = 0.0;
        for (std::size_t i = c; i < truth.h.size(); i += carriers)
            power += std::norm(std::complex<double>(truth.h[i]));
        noise[c] +=
            chain.distortion(c) * power / static_cast<double>(symbols) / std::norm(chain.gain(c));
    }
}

// The tool draws each frame independently, so only this frame informs its prior.
void chooseFramePrior(const phy::OfdmTables& tables, Heard& heard) {
    const phy::PriorChoice choice = phy::choosePrior(tables, *heard.cells,
                                                     {.lts = heard.lts,
                                                      .noise = heard.noise,
                                                      .prior = heard.prior,
                                                      .stride = heard.stride,
                                                      .observations = heard.observations});
    heard.prior = choice.chosen;
    heard.fit = choice.fit;
}

phy::OfdmGridRead gridOf(const FrameSetup& setup, const Received& received) {
    return {.first = received.first + setup.lock_error,
            .stride = static_cast<double>(phy::symbolSamples(setup.geometry)),
            .cfo_hz = setup.dial_hz / (1.0 + fractionFromPpm(setup.clock_ppm)),
            .backoff = windowAdvance(setup)};
}

std::vector<dsp::Complex> sentCellsOf(const phy::OfdmTables& tables, const fec::Codec& codec,
                                      std::span<const std::uint8_t> info) {
    std::vector<std::uint8_t> air((tables.shape.air_bits + 7) / 8);
    codec.encode(info, air);
    return phy::sentCells(tables, air);
}

}  // namespace

void FrameRunner::State::learnChain(const FrameSetup& setup) {
    // 16 frames hold ~700 cells a carrier: the clip's distortion, 15 dB or more under the cells,
    // is averaged to 40 dB under them.
    constexpr std::uint64_t kFrames = 16;
    constexpr std::uint64_t kSeed = 1ULL << 41U;  // past every measured frame's
    FrameSetup still = setup;
    still.fading.reset();
    for (std::uint64_t frame = 0; frame < kFrames; ++frame) {
        const Received received = transmit(still, tables, codec, kSeed + frame, Noise::None);
        phy::OfdmCells cells;
        front_end.read(gridOf(still, received), received.analytic,
                       phy::kLtsSymbols + phy::dataSymbols(tables.shape), cells);
        chain.add(cells, sentCellsOf(tables, codec, received.info), tables.roles);
    }
}

double windowAdvance(const FrameSetup& setup) {
    return setup.advance.value_or(static_cast<double>(phy::defaultOfdmAdvance(setup.geometry)));
}

FrameResult FrameRunner::run(std::uint64_t seed) {
    const phy::OfdmGeometry& g = setup_.geometry;
    const phy::OfdmTables& tables = state_->tables;
    const Received received = transmit(setup_, tables, state_->codec, seed, Noise::Drawn);
    const phy::OfdmGridRead grid = gridOf(setup_, received);
    phy::OfdmCells cells;
    state_->front_end.read(grid, received.analytic,
                           phy::kLtsSymbols + phy::dataSymbols(tables.shape), cells);
    const phy::LtsReading lts = phy::readLts(cells, tables.lts, grid.stride);
    FrameResult result{.decoded = false,
                       .iterations = 0,
                       .es_n0_db = received.es_n0_db,
                       .evm_db = received.evm_db};
    result.carrier_snr_db = phy::ltsCarrierSnrDb(lts, phy::noisePerCarrier(lts));
    // A frame whose LTS pair was not heard, or gave no noise reading, is lost here.
    if (!lts.heard) return result;
    Heard heard{.cells = &cells,
                .lts = &lts,
                .noise = noiseOf(setup_, state_->filter_power, lts, received),
                .stride = grid.stride,
                .prior = setup_.prior,
                .fit = std::nullopt,
                .observations = setup_.observations,
                .extrinsic_scale = setup_.extrinsic_scale};
    if (heard.noise.size() != g.carriers) return result;
    phy::ChannelEstimate truth;
    std::vector<phy::DataSymbol> oracle;
    if (setup_.estimate == EstimateSource::Oracle) {
        oracle = knownData(tables, state_->codec, received.info);
        heard.data = oracle;
    }
    if (received.path) {
        std::vector<double> windows(phy::dataSymbols(tables.shape));
        for (std::size_t m = 0; m < windows.size(); ++m)
            windows[m] =
                state_->front_end.windowStart(grid, phy::kLtsSymbols + m) - received.path_lag;
        truth = trueEstimate(g, state_->chain, *received.path, windows);
        if (setup_.estimate == EstimateSource::Truth) heard.given = &truth;
        if (setup_.noise == NoiseSource::Full) addDistortion(state_->chain, truth, heard.noise);
    }
    result.noise_given = std::accumulate(heard.noise.begin(), heard.noise.end(), 0.0) /
                         static_cast<double>(heard.noise.size());
    if (setup_.choose_prior) chooseFramePrior(tables, heard);
    if (setup_.noise == NoiseSource::Residual) readResiduals(tables, heard, result);
    if (heard.given != nullptr) result.symbol_error = errorProfile(tables, heard, truth);
    const Redecode redecode = setup_.estimate == EstimateSource::Redecode ? Redecode::Hard
                              : setup_.estimate == EstimateSource::Resoft ? Redecode::Soft
                                                                          : Redecode::None;
    decodeHeard({tables, state_->codec}, heard, received.info, redecode, result);
    return result;
}

}  // namespace ultra::ofdmfer
