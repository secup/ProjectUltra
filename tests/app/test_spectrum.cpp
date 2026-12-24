// The waterfall's lines: where a signal lands, what the levels are over, and what is left out.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "app/spectrum.hpp"
#include "check.hpp"
#include "heard_signals.hpp"

namespace ultra::app {

namespace {

const SpectrumLine& lastLine(const Spectrum& spectrum) {
    return spectrum.line(spectrum.count() - 1);
}

double strongestHz(const SpectrumLevels& levels) {
    const auto at = std::ranges::max_element(levels) - levels.begin();
    return static_cast<double>(at) * kSpectrumBinHz;
}

float strongestOutside(const SpectrumLevels& levels, double hz, double around_hz) {
    float level = -100.0F;
    for (std::size_t k = 0; k < levels.size(); ++k)
        if (std::abs(static_cast<double>(k) * kSpectrumBinHz - hz) > around_hz)
            level = std::max(level, levels.at(k));
    return level;
}

// The levels' mean and spread over the wide band.
struct Spread {
    double mean;
    double deviation;
};
Spread spreadOf(const SpectrumLevels& levels) {
    const AudioSpan span = carriedSpan(Band::Wide);
    double sum = 0.0;
    double squares = 0.0;
    double count = 0.0;
    for (std::size_t k = 0; k < levels.size(); ++k) {
        const double hz = static_cast<double>(k) * kSpectrumBinHz;
        if (hz < span.low_hz || hz > span.high_hz) continue;
        sum += levels.at(k);
        squares += static_cast<double>(levels.at(k)) * levels.at(k);
        count += 1.0;
    }
    const double mean = sum / count;
    return {.mean = mean, .deviation = std::sqrt(squares / count - mean * mean)};
}

// When line n was heard, in seconds: it ends with transform 3n + 2 and averages six, the middle one
// 2.5 hops before.
double middleOf(std::uint64_t n) {
    return ((3.0 * static_cast<double>(n) + 2.0 - 2.5) * static_cast<double>(kSpectrumHop) +
            static_cast<double>(kSpectrumWindow) / 2.0) /
           kSampleRateHz;
}

}  // namespace

ULTRA_TEST(spectrumPutsAToneInItsBin) {
    for (const double hz : {150.0, 1000.0, 1501.3, 2890.0}) {
        std::vector<float> audio = noiseOf(1.0, 1e-7);
        addTone(audio, hz, 0.1);
        Spectrum spectrum(Band::Wide);
        hear(spectrum, audio);
        const SpectrumLevels& levels = lastLine(spectrum).levels;
        CHECK_NEAR(strongestHz(levels), hz, kSpectrumBinHz);
        CHECK_NEAR(strongestHz(spectrum.average()), hz, kSpectrumBinHz);
        // Its neighbours are not in its shadow: 60 dB down 35 Hz away.
        CHECK(std::ranges::max(levels) - strongestOutside(levels, hz, 35.0) > 60.0F);
    }
}

// A carrier that stands 10 dB over the noise of its own 23 Hz is not smoothed away.
ULTRA_TEST(spectrumKeepsAWeakCarrierInSight) {
    std::vector<float> audio = noiseOf(5.0, 0.01);
    const double noise_in_line = 0.01 * std::sqrt(23.0 / (kSampleRateHz / 2.0));
    addTone(audio, 1200.0, std::sqrt(2.0 * 10.0) * noise_in_line);
    Spectrum spectrum(Band::Wide);
    hear(spectrum, audio);
    CHECK_NEAR(strongestHz(spectrum.average()), 1200.0, kSpectrumBinHz);
    CHECK(std::ranges::max(spectrum.average()) > 8.0F);
}

// The connect chirps' pace: each line shows the sweep where it was at the line's middle.
ULTRA_TEST(spectrumFollowsAChirp) {
    constexpr double kSeconds = 1.0;
    constexpr double kFrom = 300.0;
    constexpr double kPace = 2400.0;
    std::vector<float> audio = noiseOf(kSeconds, 0.001);
    addSweep(audio, kFrom, kFrom + kPace * kSeconds, 0.3);
    Spectrum spectrum(Band::Wide);
    hear(spectrum, audio);
    for (std::uint64_t n = 1; n < spectrum.count(); ++n) {
        const double hz = kFrom + kPace * middleOf(n);
        const SpectrumLevels& levels = spectrum.line(n).levels;
        // Six transforms cover 83 ms of the sweep, 200 Hz.
        CHECK_NEAR(strongestHz(levels), hz, 110.0);
        CHECK(std::ranges::max(levels) - strongestOutside(levels, hz, 220.0) > 10.0F);
    }
}

ULTRA_TEST(spectrumIsTheSameAtAnyInputLevel) {
    std::vector<float> audio = noiseOf(3.0, 0.02);
    addTone(audio, 1700.0, 0.05);
    Spectrum reference(Band::Wide);
    hear(reference, audio);
    CHECK_NEAR(spreadOf(lastLine(reference).levels).mean, 1.2, 1.0);  // mean over median
    CHECK(spreadOf(lastLine(reference).levels).deviation < 5.0);      // the tone's bins with it
    for (const double gain_db : {-40.0, 10.0}) {
        std::vector<float> scaled = audio;
        for (float& sample : scaled)
            sample *= static_cast<float>(std::pow(10.0, gain_db / 20.0));
        Spectrum spectrum(Band::Wide);
        hear(spectrum, scaled);
        CHECK(spectrum.count() == reference.count());
        for (std::size_t k = 0; k < kSpectrumBins; ++k)
            CHECK_NEAR(lastLine(spectrum).levels.at(k), lastLine(reference).levels.at(k), 0.01);
    }
}

ULTRA_TEST(spectrumNoiseIsCalm) {
    Spectrum spectrum(Band::Wide);
    hear(spectrum, noiseOf(3.0, 0.02));
    CHECK(spreadOf(lastLine(spectrum).levels).deviation < 1.0);  // 2.5 before it is calmed
    CHECK(spreadOf(spectrum.average()).deviation < 0.8);
}

// Calmed, a steady carrier 6 dB over its own bandwidth's noise keeps its level and its width.
ULTRA_TEST(spectrumCalmsAroundACarrierAndNotTheCarrier) {
    std::vector<float> audio = noiseOf(20.0, 0.01);
    addTone(audio, 1200.0, std::sqrt(2.0 * 4.0) * 0.01 * std::sqrt(23.0 / (kSampleRateHz / 2.0)));
    Spectrum spectrum(Band::Wide);
    hear(spectrum, audio);
    std::array<double, kSpectrumBins> mean{};
    for (std::uint64_t n = 20; n < spectrum.count(); ++n)
        for (std::size_t k = 0; k < kSpectrumBins; ++k)
            mean.at(k) += powerRatioFromDb(static_cast<double>(spectrum.line(n).levels.at(k))) /
                          static_cast<double>(spectrum.count() - 20);
    const auto peak = static_cast<std::size_t>(std::lround(1200.0 / kSpectrumBinHz));
    CHECK_NEAR(dbFromPowerRatio(mean.at(peak)), 8.2, 0.7);  // before: 8.2
    std::size_t bins = 0;
    for (const double power : mean)
        bins += power > mean.at(peak) / 2.0 ? 1 : 0;
    CHECK(bins >= 3 && bins <= 5);  // before: 4
}

// A chirp whose line stands 10 dB over the noise still stands out in each line, in its place.
ULTRA_TEST(spectrumKeepsAWeakChirpInSight) {
    std::vector<float> audio = noiseOf(3.0, 0.01);
    addSweep(std::span(audio).subspan(48'000, 48'000), 300.0, 2700.0, 0.004);
    Spectrum spectrum(Band::Wide);
    hear(spectrum, audio);
    double level = 0.0;
    double lines = 0.0;
    for (std::uint64_t n = 21; n < 36; ++n) {
        const double hz = 300.0 + 2400.0 * (middleOf(n) - 1.0);
        const auto at = static_cast<std::size_t>(std::lround(hz / kSpectrumBinHz));
        const auto near = std::span(spectrum.line(n).levels).subspan(at - 15, 31);
        level += static_cast<double>(std::ranges::max(near));
        lines += 1.0;
    }
    CHECK(level / lines > 9.0);
}

// Nineteen seconds of a signal that fills the band do not become the floor.
ULTRA_TEST(spectrumFloorStaysUnderTheLongestBurst) {
    Spectrum spectrum(Band::Wide);
    hear(spectrum, noiseOf(1.0, 0.001));
    hear(spectrum, noiseOf(19.0, 0.01, 2));
    CHECK_NEAR(spreadOf(lastLine(spectrum).levels).mean, 20.0, 1.5);
}

ULTRA_TEST(spectrumMarksItsOwnTransmissionAndStartsAfreshPastAGap) {
    Spectrum spectrum(Band::Wide);
    hear(spectrum, noiseOf(1.0, 0.01));
    CHECK(!lastLine(spectrum).deaf);
    hear(spectrum, noiseOf(1.0, 0.5, 2), true);
    CHECK(lastLine(spectrum).deaf);
    hear(spectrum, noiseOf(1.0, 0.01, 3));
    CHECK(!lastLine(spectrum).deaf);
    for (std::uint64_t n = 0; n < spectrum.count(); ++n)
        if (!spectrum.line(n).deaf) CHECK_NEAR(spreadOf(spectrum.line(n).levels).mean, 0.0, 2.0);

    const std::uint64_t before = spectrum.count();
    hear(spectrum, noiseOf(0.05, 0.01, 4), false, After::Loss);
    CHECK(spectrum.count() == before && spectrum.nextLine() < 1.0);
}

ULTRA_TEST(spectrumOfDigitalSilenceIsDark) {
    Spectrum spectrum(Band::Wide);
    hear(spectrum, std::vector<float>(static_cast<std::size_t>(samplesFromSeconds(1.0)), 0.0F));
    CHECK(spectrum.count() > 10 && std::ranges::max(lastLine(spectrum).levels) <= -30.0F + 1e-3F);
}

ULTRA_TEST(spectrumBandEdgesAreTheCarriers) {
    CHECK_NEAR(carriedSpan(Band::Wide).low_hz, 117.1875, 1e-9);
    CHECK_NEAR(carriedSpan(Band::Wide).high_hz, 2882.8125, 1e-9);
    CHECK_NEAR(carriedSpan(Band::Narrow).low_hz, 1253.90625, 1e-9);
    CHECK_NEAR(carriedSpan(Band::Narrow).high_hz, 1746.09375, 1e-9);
}

}  // namespace ultra::app
