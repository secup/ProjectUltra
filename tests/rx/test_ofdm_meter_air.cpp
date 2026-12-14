#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_meter.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx {
namespace {

using Geometry = phy::OfdmGeometry;
using Complex = std::complex<double>;

// The paired sweep's non-bin-centred dial and packet. One whole job sets the
// transmitter gain and the filter history on both sides of the training pair.
constexpr double kDialHz = 7.3;
constexpr double kTwoPi = 2. * std::numbers::pi;

std::vector<std::uint8_t> encoded(fec::Codec& codec, sim::Random data) {
    const auto key = wire::dataKey(wire::pairKey({1}, {2}), 1);
    std::vector<std::uint8_t> info(codec.spec().info_bits / 8);
    std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
    for (auto& byte : content)
        byte = static_cast<std::uint8_t>(data.next());
    wire::sealInfoBlock(content, key, info);
    std::vector<std::uint8_t> air(codec.spec().air_bits / 8);
    codec.encode(info, air);
    return air;
}

struct Recording {
    std::vector<float> clean;
    double peak;
};

Recording transmit(const Geometry& g, const tx::OfdmKeyDown& job, const sim::Random& random,
                   bool radio) {
    dsp::AnalyticFilter linear(test::kOfdmAnalytic, kSampleRateHz);
    sim::Transmitter pa({.pep_amplitude = 1.});
    CHECK(linear.delaySamples() == pa.latencySamples());
    sim::Path path({.gain = 1., .fading = std::nullopt, .dial_offset_hz = kDialHz},
                   random.child("path"));
    // Both analytic filters are causal. Keep the chirp, the two symbols and
    // enough following samples to flush both filters up to the second FFT.
    const auto stride = phy::symbolSamples(g);
    const auto end = job.frame_start + 2 * stride + 2 * linear.delaySamples();
    std::vector<float> samples(stride + end);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const float s = i < stride ? 0.F : job.samples.at(i - stride);
        samples[i] = path.step(radio ? pa.step(s) : Complex(linear.step(s)));
    }
    return {std::move(samples), radio ? pa.outputPepAmplitude() : 1.};
}

std::vector<dsp::Complex> receive(const Recording& rec, const sim::Random& random, double sigma,
                                  std::size_t length) {
    // At most 0.1 rms for noise, even at -10 dB PEP. A saturated fixture fails.
    sim::Receiver rx(
        {.noise_sigma = sigma, .rx_gain_db = -20. - dbFromAmplitudeRatio(std::max(1., sigma))},
        random.child("noise"));
    std::vector<float> audio(rec.clean.size());
    for (std::size_t i = 0; i < audio.size(); ++i)
        audio[i] = rx.step(rec.clean[i], false);
    CHECK(std::ranges::all_of(audio, [](float v) { return std::abs(v) < 1.F; }));
    std::vector<dsp::Complex> analytic(audio.size());
    dsp::AnalyticFilter(test::kOfdmAnalytic, kSampleRateHz).process(audio, analytic);
    const auto pair = std::span(analytic).last(length);
    return {pair.begin(), pair.end()};
}

// Independent double-precision DFT. The common per-bin phase from opening
// before the body cancels. Only the dial advances between successive symbols.
template <class Sample>
test::MeterPair spectrum(const Geometry& g, std::span<const Sample> stream, std::size_t advance,
                         double dial_hz) {
    test::MeterPair out;
    const auto stride = phy::symbolSamples(g);
    const auto start = g.cp_samples - advance;
    const auto dial = kTwoPi * dial_hz / kSampleRateHz;
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const double bin = static_cast<double>(phy::carrierBin(g, c));
        const auto step = std::polar(1., -dial - kTwoPi * bin / static_cast<double>(g.fft_size));
        Complex a{}, b{}, phase = 1.;
        for (std::size_t i = 0; i < g.fft_size; ++i) {
            a += Complex(stream[start + i]) * phase;
            b += Complex(stream[start + stride + i]) * phase;
            phase *= step;
        }
        out.a.push_back(a);
        out.b.push_back(b * std::polar(1., -dial * static_cast<double>(stride)));
    }
    return out;
}

// Aggregate like the meter within each job. Report the distribution over
// individual carrier observations as a separate diagnostic. Distortion
// common to both symbols cannot appear in this difference.
struct Profile {
    double sum_db = 0.;
    std::size_t jobs = 0;
    std::vector<double> bins;

    void add(const test::MeterPair& pair) {
        const double db = dbFromPowerRatio(pair.power() / (2. * pair.difference(0.)));
        CHECK(std::isfinite(db));
        sum_db += db;
        ++jobs;
        for (std::size_t c = 0; c < pair.a.size(); ++c) {
            const auto a = pair.a[c], b = pair.b[c];
            bins.push_back(dbFromPowerRatio((std::norm(a) + std::norm(b)) / std::norm(a - b)));
        }
    }

    void report(const Geometry& g, const char* source, std::size_t advance) {
        const auto count = bins.size();
        const bool valid = jobs == 10 && count == jobs * g.carriers &&
                           std::ranges::none_of(bins, [](double x) { return std::isnan(x); });
        CHECK(valid);
        if (!valid) return;
        const auto worst = std::min_element(bins.begin(), bins.end());
        const auto carrier = static_cast<std::size_t>(worst - bins.begin()) % g.carriers;
        std::sort(bins.begin(), bins.end());
        // Ten rungs give a whole number of observations at each decile.
        std::printf(
            "LTS %s a%zu mean P/Q %.4f dB, %zu bins min %.4f at %zu, p10/50/90 %.4f %.4f %.4f\n",
            source, advance, sum_db / static_cast<double>(jobs), count, bins.front(),
            phy::carrierBin(g, carrier), bins[count / 10 - 1], bins[count / 2 - 1],
            bins[9 * count / 10 - 1]);
    }
};

double checkJob(test::MeterFrame& frame, const Recording& rec, const sim::Random& random,
                Profile& profile) {
    const auto& g = frame.tables.shape.geometry;
    const auto observe = [&](double sigma) {
        test::MeterTrial trial;
        trial.stream = receive(rec, random, sigma, 2 * phy::symbolSamples(g));
        trial.pair = spectrum(g, std::span<const dsp::Complex>(trial.stream),
                              phy::defaultOfdmAdvance(g), kDialHz);
        if (sigma == 0.) profile.add(trial.pair);
        return test::verifyMeter(frame, trial, kDialHz).ratio;
    };
    // Compare each realization to its own spectrum. Even without thermal
    // noise, the meter sees a difference between the two training windows.
    const double clean = dbFromPowerRatio(observe(0.));
    CHECK(std::isfinite(clean));
    for (const double pep : {-10., 0., 10., 20., 30., 40.})
        observe(sim::noiseSigmaForSnr(pep, rec.peak));
    return clean;
}

void checkKeyDown(const Geometry& g, bool clip) {
    const auto taps = tx::bandFilterTaps(tx::ofdmBand(g, sync::ofdmChirp(g)));
    CHECK(taps.has_value());
    if (!taps) return;
    // The reference sweep's two settings, independently of the radio's PA.
    const tx::OfdmPeakControl control{clip ? 2.1 : 1., clip ? 4 : 0, true};
    const sim::Random random(2001);
    Profile sent;
    std::array<Profile, 2> received{};
    std::array<double, 2> sums{};
    for (std::uint8_t code = 4; code <= 13; ++code) {
        test::MeterFrame frame(g, *rungOfCode({code}), 2592);
        const auto air = encoded(frame.codec, random.child("data"));
        const auto job =
            tx::ofdmKeyDown(frame.tables, air, sync::ChirpOrder::UpDown, {1., control, *taps});
        sent.add(spectrum(g, std::span(job.samples).subspan(job.frame_start), 0, 0.));
        for (std::size_t i = 0; i < received.size(); ++i) {
            const auto rec = transmit(g, job, random, i != 0);
            sums.at(i) += checkJob(frame, rec, random, received.at(i));
        }
    }
    std::printf("LTS clean %zu carriers clip passes %d, mean meter linear %.4f PA %.4f dB\n",
                g.carriers, control.iterations, sums[0] / static_cast<double>(sent.jobs),
                sums[1] / static_cast<double>(sent.jobs));
    sent.report(g, "TX", 0);
    received[0].report(g, "RX linear", phy::defaultOfdmAdvance(g));
    received[1].report(g, "RX PA", phy::defaultOfdmAdvance(g));
}

}  // namespace

ULTRA_TEST(theMeterReadsTheWideKeyDown) {
    checkKeyDown(phy::kWideOfdm, false);
}
ULTRA_TEST(theMeterReadsTheWidePeakControlledKeyDown) {
    checkKeyDown(phy::kWideOfdm, true);
}
ULTRA_TEST(theMeterReadsTheNarrowKeyDown) {
    checkKeyDown(phy::kNarrowOfdm, false);
}
ULTRA_TEST(theMeterReadsTheNarrowPeakControlledKeyDown) {
    checkKeyDown(phy::kNarrowOfdm, true);
}

}  // namespace ultra::rx
