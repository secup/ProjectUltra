#include <bit>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/if_filter.hpp"
#include "sim/receiver.hpp"

namespace ultra::sim {

namespace {

constexpr IfFilterConfig kNarrow{.low_hz = 1250.0, .high_hz = 1750.0, .transition_hz = 100.0};
// The narrow filter, designed (none if it could not be: the gains below then fail).
std::optional<IfFilter> narrowFilter() {
    return IfFilter::design(kNarrow);
}
// The filter's promise (60 dB), plus float rounding.
constexpr double kPromise = 1e-3 + 1e-5;

// A tone of unit amplitude through a receiver: its amplitude at the output, projected over one
// second after the filter has filled.
double toneGain(const ReceiverConfig& config, double frequency_hz) {
    Receiver receiver(config, Random(5));
    const auto settle = receiver.latencySamples() * 2;
    const auto measured = static_cast<std::size_t>(kSampleRateHz);
    std::complex<double> sum = 0.0;
    for (std::size_t n = 0; n < settle + measured; ++n) {
        const double phase =
            2.0 * std::numbers::pi * frequency_hz * static_cast<double>(n) / kSampleRateHz;
        const float out = receiver.step(static_cast<float>(std::cos(phase)), false);
        if (n >= settle) sum += static_cast<double>(out) * std::polar(1.0, -phase);
    }
    return 2.0 * std::abs(sum) / static_cast<double>(measured);
}

}  // namespace

ULTRA_TEST(ifFilterKeepsItsPromise) {
    const std::optional<IfFilter> filter = IfFilter::design(kNarrow);
    CHECK(filter.has_value());
    if (!filter) return;
    const std::span<const dsp::Complex> taps = filter->taps();
    const double limit = std::pow(10.0, -kIfStopbandDb / 20.0);
    CHECK(taps.size() % 2 == 1);
    CHECK(ifFilterWorstError(taps, kNarrow) <= limit);
    // The checker refuses what misses the promise (Codex on 93472723: trimming a design's end taps
    // keeps the longer window's weights, no shorter design, and still keeps 60 dB under the bound
    // checker). A centre tap off by 3 x the limit moves the response by that much at every
    // frequency, so somewhere it is off by more than twice the limit.
    std::vector<dsp::Complex> off(taps.begin(), taps.end());
    off[off.size() / 2] += dsp::Complex(static_cast<float>(3.0 * limit), 0.0F);
    CHECK(ifFilterWorstError(off, kNarrow) > 2.0 * limit);
}

// What the designer refuses, by the validator alone (nothing allocated): edges that are not
// finite, a skirt below 0 Hz or past Nyquist, a passband narrower than its transition, and a
// transition so narrow its length would pass kMaxIfFilterTaps (1e-20 Hz: an estimate of ~1.7e25
// taps). The narrowest transition within the cap is accepted, one a little narrower is not.
// There is no rate to refuse: every filter is designed at the receiver's 48 kHz.
ULTRA_TEST(theDesignerRefusesWhatItCannotBuild) {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(isValid(kNarrow));
    const auto with = [](double low, double high, double transition) {
        return IfFilterConfig{.low_hz = low, .high_hz = high, .transition_hz = transition};
    };
    CHECK(!isValid(with(nan, 1750.0, 100.0)));
    CHECK(!isValid(with(1250.0, kInf, 100.0)));
    CHECK(!isValid(with(1250.0, 1750.0, nan)));
    CHECK(!isValid(with(1250.0, 1750.0, 0.0)));
    CHECK(!isValid(with(50.0, 1750.0, 100.0)));
    CHECK(!isValid(with(1250.0, 1300.0, 100.0)));
    CHECK(!isValid(with(1250.0, 23950.0, 100.0)));
    CHECK(!isValid(with(1250.0, 1750.0, 1e-20)));
    // The cap: 2 (ceil(estimate) + 1) <= kMaxIfFilterTaps, estimate = 52.05 / (14.36 t / fs) + 1.
    const double narrowest = (kIfStopbandDb - 7.95) / 14.36 * kSampleRateHz /
                             (static_cast<double>(kMaxIfFilterTaps) / 2.0 - 3.0);
    CHECK(isValid(with(1250.0, 1750.0, narrowest)));
    CHECK(!isValid(with(1250.0, 1750.0, narrowest * 0.999)));
    CHECK(!IfFilter::design(with(1250.0, 1750.0, 1e-20)).has_value());
}

ULTRA_TEST(ifFilterPassesItsBandAndStopsTheRest) {
    const ReceiverConfig config{.if_filter = narrowFilter()};
    CHECK_NEAR(toneGain(config, 1500.0), 1.0, kPromise);
    CHECK_NEAR(toneGain(config, 1301.0), 1.0, kPromise);
    // The -6 dB edges, as a radio states its filter.
    CHECK_NEAR(toneGain(config, 1250.0), 0.5, kPromise);
    CHECK_NEAR(toneGain(config, 1750.0), 0.5, kPromise);
    CHECK(toneGain(config, 1199.0) <= kPromise);
    CHECK(toneGain(config, 2500.0) <= kPromise);
    // Half the band's frequency, where a design at twice the rate would pass (625-875 Hz).
    CHECK(toneGain(config, 750.0) <= kPromise);
}

ULTRA_TEST(noiseFloorAtTheRxGain) {
    // Variance (sigma g)^2: n samples measure it to a relative standard error sqrt(2 / n).
    constexpr double kSigma = 0.02;
    constexpr std::size_t kSamples = 200000;
    Receiver receiver({.noise_sigma = kSigma, .rx_gain_db = -6.0}, Random(9));
    double power = 0.0;
    for (std::size_t n = 0; n < kSamples; ++n) {
        const double out = receiver.step(0.0f, false);
        power += out * out;
    }
    const double expected = std::pow(kSigma * amplitudeRatioFromDb(-6.0), 2.0);
    CHECK_NEAR(power / kSamples / expected, 1.0, 4.0 * std::sqrt(2.0 / kSamples));
}

ULTRA_TEST(rxGainScalesAndTheCardClips) {
    Receiver quiet({.rx_gain_db = -40.0}, Random(1));
    CHECK_NEAR(quiet.step(0.5f, false), 0.005, 1e-7);
    Receiver loud({.rx_gain_db = 20.0}, Random(1));
    CHECK(loud.step(0.3f, false) == 1.0f);
    CHECK(loud.step(-0.5f, false) == -1.0f);
    CHECK_NEAR(loud.step(0.05f, false), 0.5, 1e-6);
}

ULTRA_TEST(receiverCountsOnlySamplesChangedByClipping) {
    Receiver unity({}, Random(1));
    Receiver loud({.rx_gain_db = 10.0}, Random(1));
    // 1500 Hz at 48 kHz gives 32 samples per cycle. At +10 dB a half-scale
    // sine clips when |sin| > 2/sqrt(10), at indices 4..12 and 20..28.
    for (int n = 0; n < 32; ++n) {
        const float sample = static_cast<float>(0.5 * std::sin(2 * std::numbers::pi * n / 32));
        CHECK(unity.step(sample, false) == sample);
        loud.step(sample, false);
    }
    CHECK(loud.clippedSamples() == 18);
    CHECK(loud.step(1.0F, true) == 0.0F);
    CHECK(loud.clippedSamples() == 18);
    CHECK(unity.step(1.0F, false) == 1.0F);
    CHECK(unity.step(-1.0F, false) == -1.0F);
    CHECK(unity.clippedSamples() == 0);
    const float over = std::nextafter(1.0F, 2.0F);
    CHECK(unity.step(over, false) == 1.0F);
    CHECK(unity.step(-over, false) == -1.0F);
    CHECK(unity.clippedSamples() == 2);
}

ULTRA_TEST(keyedReceiverHearsZeros) {
    for (const bool filtered : {false, true}) {
        ReceiverConfig config{.noise_sigma = 0.1};
        if (filtered) config.if_filter = narrowFilter();
        Receiver receiver(config, Random(3));
        bool heard = false;
        for (int n = 0; n < 5000; ++n)
            heard = heard || receiver.step(0.2f, false) != 0.0f;
        CHECK(heard);
        for (int n = 0; n < 5000; ++n)
            CHECK(receiver.step(0.2f, true) == 0.0f);
    }
}

ULTRA_TEST(observingNoisePreservesEveryReceiverSample) {
    // The same stream the radio draws, including the keyed samples it mutes.
    const Random seed(1071);
    auto reference = seed.child("receiver:noise");
    const ReceiverConfig config{.noise_sigma = 0.01};
    Receiver plain(config, seed);
    Receiver observed(config, seed);
    for (int n = 0; n < static_cast<int>(kSampleRateHz); ++n) {
        const bool keyed = n % 7 == 0;  // touch both halves of a Gaussian pair
        const float signal = n % 2 == 0 ? 0.25f : -0.25f;
        double noise = 0.0;
        const auto audio = observed.step(signal, keyed, noise);
        CHECK(noise == config.noise_sigma * reference.gaussian());
        const auto expected = keyed ? 0.0f : static_cast<float>(signal + noise);
        CHECK(std::bit_cast<std::uint32_t>(audio) == std::bit_cast<std::uint32_t>(expected));
        CHECK(std::bit_cast<std::uint32_t>(audio) ==
              std::bit_cast<std::uint32_t>(plain.step(signal, keyed)));
    }
}

ULTRA_TEST(noiseIgnoresKeying) {
    // The noise realisation depends on the sample index alone: keying for a while does not shift
    // the noise that follows.
    Receiver plain({.noise_sigma = 0.1}, Random(4));
    Receiver keyed({.noise_sigma = 0.1}, Random(4));
    for (int n = 0; n < 1000; ++n) {
        plain.step(0.0f, false);
        keyed.step(0.0f, n % 3 == 0);
    }
    for (int n = 0; n < 100; ++n)
        CHECK(plain.step(0.0f, false) == keyed.step(0.0f, false));
}

}  // namespace ultra::sim
