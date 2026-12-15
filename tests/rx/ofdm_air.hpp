#pragma once

// An OFDM frame over the simulated air for the frame reader's tests: random information, fec's
// encode, phy's modulator (tx's OFDM render replaces it when tx.md's OFDM contract lands), a path
// at a dial offset, the receiving radio's noise, then the receiver's analytic filter. The truth
// is the frame's origin in the analytic stream and the information sent.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "fec/codec.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::rx::test {

inline constexpr double kOfdmRms = 0.05;
inline constexpr std::size_t kOfdmLead = 3000;
inline constexpr dsp::AnalyticDesign kOfdmAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

// A rung's production code: 2592 data cells (v1's frame, phy.md's tables), the information the
// rate's share of them in whole bytes.
inline fec::CodeSpec ofdmCode(const Rung& rung, std::size_t cells = 2592) {
    const std::size_t air = cells * phy::constellationOf(rung.modulation).bits;
    const std::size_t info = air * rung.rate.numerator / rung.rate.denominator / 8 * 8;
    return {.info_bits = info, .air_bits = air};
}

struct OfdmAir {
    std::vector<dsp::Complex> analytic;
    double first;  // the first LTS symbol's CP start in `analytic`
    std::vector<std::uint8_t> info;
};

struct OfdmAirSettings {
    double snr_db = 30.0;  // per-carrier Es/N0
    double dial_hz = 7.3;
    std::uint64_t seed = 1;
    std::optional<sim::FadingProfile> fading = std::nullopt;  // none: a constant path
};

inline OfdmAir ofdmAir(const phy::OfdmTables& tables, const fec::Codec& codec,
                       const OfdmAirSettings& settings) {
    const phy::OfdmGeometry& g = tables.shape.geometry;
    sim::Random random(settings.seed);
    OfdmAir out;
    out.info.resize(codec.spec().info_bits / 8);
    for (std::uint8_t& byte : out.info)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    std::vector<std::uint8_t> air(codec.spec().air_bits / 8);
    codec.encode(out.info, air);
    std::vector<float> audio(kOfdmLead, 0.0F);
    phy::ofdmModulate(tables, air, kOfdmRms, audio);
    const double cell = kOfdmRms * static_cast<double>(g.fft_size) *
                        std::sqrt(2.0 / static_cast<double>(g.carriers));
    const double noise_per_bin = cell * cell / powerRatioFromDb(settings.snr_db);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma =
        std::sqrt(noise_per_bin / (4.0 * static_cast<double>(g.fft_size)));
    sim::Receiver receiver(receiver_config, random.child("noise"));
    dsp::AnalyticFilter tx_analytic(kOfdmAnalytic, kSampleRateHz);
    const std::size_t delay = tx_analytic.delaySamples();
    audio.resize(audio.size() + kOfdmLead + 2 * delay + receiver.latencySamples(), 0.0F);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    sim::Path path({.gain = 1.0, .fading = settings.fading, .dial_offset_hz = settings.dial_hz},
                   random.child("path"));
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    dsp::AnalyticFilter rx_analytic(kOfdmAnalytic, kSampleRateHz);
    out.analytic.resize(audio.size());
    rx_analytic.process(heard, out.analytic);
    out.first = static_cast<double>(kOfdmLead + delay + rx_analytic.delaySamples() +
                                    receiver.latencySamples());
    return out;
}

}  // namespace ultra::rx::test
