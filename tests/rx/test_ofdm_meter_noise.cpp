#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "ofdm_meter.hpp"
#include "sim/random.hpp"

namespace ultra::rx {
namespace {

using Complex = std::complex<double>;
using Geometry = phy::OfdmGeometry;

// A valid short code on every rung. An unheard payload keeps these independent meter
// trials cheap without a mock reader or a special path around decoding.
constexpr std::size_t kCells = 48;

// Synthesize a cyclic prefix and body for each independent set of occupied bins.
void render(const Geometry& g, const dsp::Fft& fft, test::MeterTrial& trial) {
    std::vector<dsp::Complex> bins(g.fft_size);
    for (const auto* symbol : {&trial.pair.a, &trial.pair.b}) {
        std::fill(bins.begin(), bins.end(), dsp::Complex{});
        for (std::size_t i = 0; i < g.carriers; ++i)
            bins[phy::carrierBin(g, i)] = dsp::Complex((*symbol)[i]);
        fft.inverse(bins);
        const auto cp = std::span(bins).last(g.cp_samples);
        trial.stream.insert(trial.stream.end(), cp.begin(), cp.end());
        trial.stream.insert(trial.stream.end(), bins.begin(), bins.end());
    }
}

// The same known symbol with independent thermal noise on every occupied
// bin of each repetition. The inverse FFT has gain 1/N.
test::MeterTrial repeated(const phy::OfdmTables& tables, const dsp::Fft& fft, sim::Random& random,
                          double amplitude) {
    test::MeterTrial trial;
    for (auto* symbol : {&trial.pair.a, &trial.pair.b})
        for (const auto& value : tables.lts)
            symbol->push_back(amplitude * Complex(value) + random.complexGaussian());
    render(tables.shape.geometry, fft, trial);
    return trial;
}

// Actual analytic FIR on real white noise. Discard its entire memory each time.
// The same window offset in each FFT only adds a common per-bin phase ramp.
test::MeterTrial filtered(const Geometry& g, const dsp::Fft& fft, sim::Random& random,
                          dsp::AnalyticFilter& filter) {
    const auto stride = phy::symbolSamples(g);
    const auto lead = 2 * filter.delaySamples();
    std::vector<float> audio(lead + 2 * stride);
    for (float& sample : audio)
        sample = static_cast<float>(random.gaussian());
    std::vector<dsp::Complex> analytic(audio.size());
    filter.process(audio, analytic);
    test::MeterTrial trial;
    const auto frame = std::span(analytic).subspan(lead);
    trial.stream.assign(frame.begin(), frame.end());
    auto start = g.cp_samples - phy::defaultOfdmAdvance(g);
    for (auto* symbol : {&trial.pair.a, &trial.pair.b}) {
        const auto window = frame.subspan(start, g.fft_size);
        std::vector<dsp::Complex> bins(window.begin(), window.end());
        fft.forward(bins);
        for (std::size_t i = 0; i < g.carriers; ++i)
            symbol->emplace_back(bins[phy::carrierBin(g, i)]);
        start += stride;
    }
    return trial;
}

// The pre-fit difference of two independent CN(0,1) draws divided by sqrt(2)
// has unit mean energy and unit variance. For known per-bin signal s, the real
// cross product has mean s and variance s + 1/2. These hold even when a weak
// pair gives no positive reading. Check each level across independent draws.
// Eight draws per rung give 1680 independent pairs or more per level,
// i.e. at most 2.45% standard error on the noise. Five standard errors
// each for the two moments across six levels and two geometries.
void checkThermal(const Geometry& g) {
    const dsp::Fft fft(g.fft_size);
    sim::Random random(2001);
    for (const double db : {-10., 0., 10., 20., 30., 40.}) {
        const double s = powerRatioFromDb(db);
        double noise = 0., signal = 0., count = 0.;
        for (std::uint8_t code = 4; code <= 13; ++code) {
            test::MeterFrame frame(g, *rungOfCode({code}), kCells);
            for (int i = 0; i < 8; ++i) {
                const auto trial = repeated(frame.tables, fft, random, std::sqrt(s));
                test::verifyMeter(frame, trial);
                const double diff = trial.pair.difference(0.);
                noise += diff;
                signal += trial.pair.power() / 2. - diff;
                count += static_cast<double>(g.carriers);
            }
        }
        CHECK_NEAR(noise / count, 1., 5. / std::sqrt(count));
        CHECK_NEAR(signal / count, s, 5. * std::sqrt((s + .5) / count));
    }
}

// For iid proper Gaussian noise, x = 2 |b^H a| / P has x^2 ~ Beta(1,K-1/2). The unweighted fit
// aligns the sum, so D/P = (1-x)/2, and white noise reads flat, N = d D / K on every carrier. The
// meter's signal squared over P^2 is then x^2/4 - d(1-x)/(2K) + d^2 (1-x)^2/(4K) (|Z| = x P / 2,
// sum power_c = P / 2) and its ratio 2 (S/P) / (d (1-x)), increasing in x; no reading where the
// signal squared is at or below 0, x at or below the root x0.
double nullRatio(double x, double k) {
    const double d = test::noiseRestoration(k);
    const double squared =
        x * x / 4. - d * (1. - x) / (2. * k) + d * d * (1. - x) * (1. - x) / (4. * k);
    return squared > 0. ? 2. * std::sqrt(squared) / (d * (1. - x)) : 0.;
}

double nullQuantile(double k, double p) {
    return nullRatio(std::sqrt(-std::expm1(std::log1p(-p) / (k - .5))), k);
}

// The chance of no reading: x at or below x0, the root in (0, 1) of (K + d^2) u^2 - 2 (K + d) u
// + K = 0 in u = 1 - x.
double noneChance(double k) {
    const double d = test::noiseRestoration(k);
    const double u = ((k + d) - std::sqrt(d * (2. * k + d - k * d))) / (k + d * d);
    const double x0 = 1. - u;
    return -std::expm1((k - .5) * std::log1p(-x0 * x0));
}

// The readings at no signal against the law: the share with no reading, and below the cuts at a
// quarter, a half and three quarters of the readings' share beyond it.
struct Counts {
    std::array<std::size_t, 3> below{};
    std::size_t none = 0;

    static double cut(double k, std::size_t i) {
        const double none = noneChance(k);
        return none + (1. - none) * static_cast<double>(i + 1) / 4.;
    }

    void add(double ratio, double k) {
        if (ratio == 0.) ++none;
        for (std::size_t i = 0; i < below.size(); ++i)
            if (ratio <= nullQuantile(k, cut(k, i))) ++below[i];
    }
};

void checkQuartiles(const Counts& counts, double n, double k) {
    const auto near = [n](std::size_t count, double p) {
        CHECK_NEAR(static_cast<double>(count), n * p, 5. * std::sqrt(n * p * (1. - p)));
    };
    near(counts.none, noneChance(k));
    for (std::size_t i = 0; i < counts.below.size(); ++i)
        near(counts.below[i], Counts::cut(k, i));
}

void checkWeak(const Geometry& g) {
    const double k = static_cast<double>(g.carriers);
    test::MeterFrame frame(g, *rungOfCode({4}), kCells);
    dsp::AnalyticFilter filter(test::kOfdmAnalytic, kSampleRateHz);
    const dsp::Fft fft(g.fft_size);
    const sim::Random random(2002);
    auto white = random.child("white");
    auto real = random.child("real");
    Counts ideal, weighted, band;
    // 1024 independent pairs give a binomial SE of at most 1/64 at each cut.
    constexpr int kTrials = 1024;
    for (int i = 0; i < kTrials; ++i) {
        const auto trial = repeated(frame.tables, fft, white, 0.);
        const double x = trial.pair.coherence();
        ideal.add(nullRatio(x, k), k);
        weighted.add(test::verifyMeter(frame, trial).ratio, k);
        band.add(test::verifyMeter(frame, filtered(g, fft, real, filter)).ratio, k);
    }
    // The law is exact for the unweighted reference. Test the actual meter's
    // compatibility at the same binomial resolution separately in both paths.
    for (const auto& counts : {ideal, weighted, band}) {
        checkQuartiles(counts, kTrials, k);
        std::printf(
            "LTS noise %zu carriers, none %zu (law %.1f), readings' median %.3f dB, cuts %zu %zu "
            "%zu / %d\n",
            g.carriers, counts.none, noneChance(k) * kTrials,
            dbFromPowerRatio(nullQuantile(k, Counts::cut(k, 1))), counts.below[0], counts.below[1],
            counts.below[2], kTrials);
    }
}

// K-1 carriers with amplitudes 5/4 and 3/4, one edge interferer turning
// through pi/2 with power 2K. Its product outweighs the entire coherent band,
// but the bounded first fit gives it only one carrier's vote. The difference
// power ratio exceeds 300 on both geometries, well above the single-edge cut.
// Each subsequent fit therefore has two weights, one per noise region.
void checkInterference(const Geometry& g) {
    test::MeterFrame frame(g, *rungOfCode({4}), kCells);
    test::MeterTrial trial;
    trial.pair.a.assign(g.carriers, 1.25);
    trial.pair.b.assign(g.carriers, .75);
    const double k = static_cast<double>(g.carriers);
    const double interferer = std::sqrt(2. * k);
    trial.pair.a.front() = interferer;
    trial.pair.b.front() = Complex(0., interferer);
    render(g, dsp::Fft(g.fft_size), trial);
    const auto reading = test::verifyMeter(frame, trial);
    constexpr double kMeanPower = (1.25 * 1.25 + .75 * .75) / 2.;
    constexpr double kProduct = 1.25 * .75;
    const double coherent = (k - 1.) * kProduct;
    double phase = std::atan2(kMeanPower, coherent);
    for (int pass = 1; pass < phy::kLtsFits; ++pass) {
        const double quiet = kMeanPower - kProduct * std::cos(phase);
        phase = std::atan2(quiet, coherent * (1. - std::sin(phase)));
    }
    // The phase of the weighted sum changes to first order by the relative
    // product error, two operands through two float transforms each.
    CHECK_NEAR(reading.phase, phase, 4. * std::sqrt(phy::cellRounding(g)));
}

}  // namespace

ULTRA_TEST(theLtsMeterRejectsTheRotationOfOneDominantInterferer) {
    checkInterference(phy::kWideOfdm);
    checkInterference(phy::kNarrowOfdm);
}

ULTRA_TEST(theLtsMeterBalancesThermalPowerOnEveryRung) {
    checkThermal(phy::kWideOfdm);
    checkThermal(phy::kNarrowOfdm);
}

ULTRA_TEST(theWideLtsMeterInNoiseHasThePredictedWeakEnd) {
    checkWeak(phy::kWideOfdm);
}

ULTRA_TEST(theNarrowLtsMeterInNoiseHasThePredictedWeakEnd) {
    checkWeak(phy::kNarrowOfdm);
}

}  // namespace ultra::rx
