// A narrow DATA frame whose two training symbols substantially overstate the noise.
// Keep the payload, clipping, filter delay and random streams together: the power
// estimate, the residual passes and the CRC must all refer to the same samples.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "ofdm_air.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_prior_choice.hpp"
#include "phy/ofdm_rx.hpp"
#include "phy/residual_passes.hpp"
#include "phy/soft_bits.hpp"
#include "rx/data_shape.hpp"
#include "rx/ofdm_frame_reader.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx {
namespace {

constexpr auto kBand = phy::kNarrowOfdm;
constexpr RungCode kData{4};
constexpr std::uint16_t kSeed = 1308;
constexpr double kSnrDb = -5.281818181818181;  // 500 Hz development grid, 3 kHz reference
constexpr double kPeak = 0.025;                // leave room for noise at negative SNR
constexpr double kDialHz = 7.3;                // off the carrier grid

std::vector<std::uint8_t> block(const fec::Codec& codec, std::uint32_t key) {
    sim::Random random(kSeed);
    std::vector<std::uint8_t> info(codec.spec().info_bits / 8);
    std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
    std::vector<std::uint8_t> payload(wire::dataCapacityBytes(content.size()));
    for (auto& byte : payload)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.);
    wire::packData(
        {.seq = kSeed, .offset = 0, .from_origin = wire::kFarFromOrigin, .move_epoch = 0}, payload,
        content);
    wire::sealInfoBlock(content, key, info);
    return info;
}

std::optional<tx::OfdmFrameOnAir> send(const phy::OfdmTables& tables,
                                       std::span<const std::uint8_t> air) {
    const auto clip = tx::ofdmClip(kBand, kData);
    const auto taps = tx::bandFilterTaps(tx::ofdmBand(kBand, sync::ofdmChirp(kBand)));
    if (!clip || !taps) return std::nullopt;
    return tx::ofdmFrameOnAir(tables, air,
                              {.peak = kPeak,
                               .control = {.clip_ratio = clip->clip_ratio,
                                           .iterations = tx::kClipPasses,
                                           .unit_gain = true},
                               .taps = *taps,
                               .final_limit = clip->limit});
}

struct Reception {
    double first;
    std::vector<dsp::Complex> quiet;
    std::vector<dsp::Complex> heard;
};

Reception receive(const tx::OfdmFrameOnAir& frame, double sigma) {
    dsp::AnalyticFilter tx_filter(test::kOfdmAnalytic, kSampleRateHz);
    const auto delay = tx_filter.delaySamples();
    std::vector<float> audio(test::kOfdmLead, 0.F);
    audio.insert(audio.end(), frame.samples.begin(), frame.samples.end());
    audio.resize(audio.size() + test::kOfdmLead + 2 * delay, 0.F);
    std::vector<dsp::Complex> sent(audio.size());
    tx_filter.process(audio, sent);
    const sim::Random random(kSeed);
    sim::Path path({.gain = 1., .fading = std::nullopt, .dial_offset_hz = kDialHz},
                   random.child("path"));
    sim::ReceiverConfig config;
    config.noise_sigma = sigma;
    sim::Receiver receiver(config, random.child("noise"));
    CHECK(receiver.latencySamples() == 0);
    std::vector<float> heard(audio.size());
    for (std::size_t i = 0; i < audio.size(); ++i) {
        audio[i] = path.step(std::complex<double>(sent[i]));
        heard[i] = receiver.step(audio[i], false);
    }
    Reception pair;
    pair.first = static_cast<double>(test::kOfdmLead + frame.frame_start + 2 * delay);
    pair.quiet.resize(audio.size());
    pair.heard.resize(audio.size());
    dsp::AnalyticFilter reference(test::kOfdmAnalytic, kSampleRateHz);
    dsp::AnalyticFilter rx_filter(test::kOfdmAnalytic, kSampleRateHz);
    reference.process(audio, pair.quiet);
    rx_filter.process(heard, pair.heard);
    return pair;
}

// Project the noiseless received pilots on their known symbols, one gain per
// carrier. This includes the filter and the peak control of this payload.
double referencePower(const phy::OfdmTables& tables, const phy::OfdmCells& quiet) {
    double total = 0.;
    for (std::size_t k = 0; k < kBand.carriers; ++k) {
        std::complex<double> cross{};
        double energy = 0.;
        for (std::size_t s = 0; s < phy::dataSymbols(tables.shape); ++s) {
            if (tables.roles[s * kBand.carriers + k] != phy::kPilotCell) continue;
            const std::complex<double> known(phy::knownCell(tables.constellation, s, k, true));
            cross += std::conj(known) * std::complex<double>(quiet.at(phy::kLtsSymbols + s, k));
            energy += std::norm(known);
        }
        CHECK(energy > 0.);
        if (energy > 0.) total += std::norm(cross / energy);
    }
    return total / static_cast<double>(kBand.carriers);
}

OfdmDecision decode(const phy::OfdmTables& tables, fec::Codec& codec, const Reception& pair,
                    std::uint32_t key) {
    const OfdmOrigin origin{.first = pair.first,
                            .stride = static_cast<double>(phy::symbolSamples(kBand)),
                            .chirp_cfo_hz = kDialHz,
                            .phantom_bound_hz = sync::phantomBoundHz(sync::ofdmChirp(kBand))};
    phy::OfdmFrontEnd front(kBand);
    const OfdmCandidate candidate{.tables = &tables, .codec = &codec};
    const auto accepts = [&key](std::span<const std::uint8_t> block, const fec::CodeSpec&) {
        return wire::infoBlockAccepts(block, &key);
    };
    OfdmFrameReader reader(front, std::span(&candidate, 1), origin, accepts);
    return reader.finish(pair.heard, 0);
}

double mean(std::span<const double> values) {
    return std::accumulate(values.begin(), values.end(), 0.) / static_cast<double>(values.size());
}

// With N set by this high training draw the fit must still see the signal.
// The error budget is the frame's own average interpolation error power.
// For Wiener weights w and target covariance r, P - error = w^T r.
// Here the first weights should explain more power than they leave unexplained.
void checkFirstWeights(const phy::OfdmTables& tables, const phy::OfdmCells& cells,
                       const phy::ChannelInputs& first, double reference, double n0) {
    phy::ChannelEstimate estimate;
    const bool ok = phy::estimateChannel(tables, cells, first, estimate);
    CHECK(ok);
    if (!ok) return;
    const double error = mean(estimate.error);
    CHECK(estimate.power > 0.);
    CHECK(std::abs(estimate.power - reference) < error);
    CHECK(estimate.power - error > error);

    // Changing only the noise supplied to the weights should change their
    // uncertainty without moving the power by even one error budget.
    const std::vector<double> injected(kBand.carriers, n0);
    auto known = first;
    known.noise = injected;
    phy::ChannelEstimate control;
    const bool measured = phy::estimateChannel(tables, cells, known, control);
    CHECK(measured);
    if (!measured) return;
    CHECK(mean(control.error) < error);
    CHECK(std::abs(estimate.power - control.power) < mean(control.error));
}

// The training pair reads far above the noise on this draw, and the residuals read below it, too
// close to be told apart from it: the two are pooled, and every pass lands between the added noise
// `n0` (the transmitter's distortion adds to it) and the pair's reading. Reproduce the selected
// decode's soft evidence from the final noise on the very same grid.
void checkResiduals(const phy::OfdmTables& tables, const phy::OfdmCells& cells,
                    const phy::ChannelInputs& first, double n0, const OfdmDecision& decision) {
    const auto trace = phy::test::residualTrace(tables, cells, first, phy::kResidualPasses);
    CHECK(trace.size() == phy::kResidualPasses);
    if (trace.empty()) return;
    for (const auto& pass : trace) {
        CHECK(pass.size() == first.noise.size());
        CHECK(std::ranges::all_of(pass, [n0](double noise) { return noise > n0; }));
        CHECK(std::ranges::equal(pass, first.noise, std::ranges::less{}));
    }
    const auto residual = phy::residualNoise(tables, cells, first);
    CHECK(phy::coverageOf(residual, kBand.carriers) == phy::ResidualCoverage::Full);
    CHECK(residual.noise == trace.back());
    auto final_inputs = first;
    final_inputs.noise = residual.noise;
    phy::ChannelEstimate estimate;
    const bool ok = phy::estimateChannel(tables, cells, final_inputs, estimate);
    CHECK(ok);
    if (!ok) return;
    phy::OfdmSoftCells soft;
    phy::ofdmSoftCells(tables, cells, estimate, {.per_carrier = residual.noise}, soft);
    std::vector<float> llrs(tables.shape.air_bits);
    phy::ofdmLlrs(tables, soft, llrs);
    CHECK(phy::bitInformation(llrs) == decision.bit_information);
}

void checkGrid(const phy::OfdmTables& tables, const Reception& pair, double sigma,
               const OfdmDecision& decision) {
    const phy::OfdmGridRead grid{.first = pair.first,
                                 .stride = static_cast<double>(phy::symbolSamples(kBand)),
                                 .cfo_hz = kDialHz,
                                 .backoff = static_cast<double>(phy::defaultOfdmAdvance(kBand))};
    phy::OfdmFrontEnd front(kBand);
    const auto symbols = phy::kLtsSymbols + phy::dataSymbols(tables.shape);
    phy::OfdmCells cells, quiet;
    front.read(grid, pair.heard, symbols, cells);
    front.read(grid, pair.quiet, symbols, quiet);
    const double reference = referencePower(tables, quiet);
    const double n0 = 4. * static_cast<double>(kBand.fft_size) * sigma * sigma;
    const auto lts = phy::readLts(cells, tables.lts, grid.stride);
    const auto noise = phy::noisePerCarrier(lts);
    CHECK(noise.size() == kBand.carriers);
    if (noise.size() != kBand.carriers) return;
    const phy::ChannelInputs design{
        .lts = &lts, .noise = noise, .prior = phy::kDesignChannel, .stride = grid.stride};
    // A mean of K independent exponential bin powers has relative SD 1/sqrt(K).
    // Verify that the fixture still exercises the high tail.
    CHECK(mean(noise) > n0 * (1. + 3. / std::sqrt(static_cast<double>(kBand.carriers))));
    checkFirstWeights(tables, cells, design, reference, n0);

    // The reader chooses once on the training noise, before the residual passes, and regresses
    // its estimate on the prior that fits best.
    auto replay = design;
    const phy::PriorChoice choice = phy::choosePrior(tables, cells, design);
    replay.prior = choice.chosen;
    replay.fit = choice.fit;
    checkResiduals(tables, cells, replay, n0, decision);
}

struct Readout {
    std::uint32_t air_crc;
    int iterations;
};

std::optional<Readout> checkFrame(std::uint32_t key) {
    const auto data = ofdmDataShape(kBand, kData);
    CHECK(data.has_value());
    if (!data) return std::nullopt;
    fec::Codec codec(data->code);
    const auto tables = phy::ofdmTables(data->shape);
    const auto info = block(codec, key);
    std::vector<std::uint8_t> air(codec.spec().air_bits / 8);
    codec.encode(info, air);
    const double sigma = sim::noiseSigmaForSnr(kSnrDb, kPeak);
    const auto frame = send(tables, air);
    CHECK(frame.has_value());
    if (!frame) return std::nullopt;
    const auto pair = receive(*frame, sigma);
    const auto decision = decode(tables, codec, pair, key);
    CHECK(decision.accepted == 0);
    CHECK(decision.info == info);
    CHECK(decision.read_cfo_hz == kDialHz);
    CHECK(decision.decode == OfdmDecode::Primary);
    CHECK(decision.fec_attempts == 1);
    checkGrid(tables, pair, sigma, decision);
    return Readout{wire::crc32c(air), decision.outcome.iterations};
}

ULTRA_TEST(aHighTrainingNoiseDrawKeepsTheNarrowDataChannel) {
    // Reference DATA key for wire format 1, pair (1, 2), call 11. The CRC influences
    // the coded symbols, clipping and iteration count. Pin the exact air bits too.
    constexpr std::uint32_t kReferenceDataKey = 0xFA6F4AEDU;
    const auto reference = checkFrame(kReferenceDataKey);
    CHECK(reference.has_value());
    if (!reference) return;
    CHECK(reference->air_crc == 0xB10FB09DU);
    CHECK(reference->iterations <= 5);
}

ULTRA_TEST(theCurrentWireDataFrameDecodesOnTheSameHighTrainingDraw) {
    CHECK(checkFrame(wire::dataKey(wire::pairKey({1}, {2}), 11)).has_value());
}

}  // namespace
}  // namespace ultra::rx
