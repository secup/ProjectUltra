#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "sim/random.hpp"
#include "sync/lts_search.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::sync {
namespace {

constexpr double kRms = 0.1;
constexpr std::size_t kReplyWindow = 76000;  // the reply window's starts: L = 1.5 s plus margins

// One descriptor frame of random air on the wideband geometry, as real audio at kRms.
std::vector<float> descriptorAudio(std::uint64_t seed) {
    const phy::OfdmShape shape = tx::ofdmDescriptorShape(phy::kWideOfdm).shape;
    sim::Random random(seed);
    std::vector<std::uint8_t> air((shape.air_bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(random.next());
    std::vector<float> audio;
    phy::ofdmModulate(phy::ofdmTables(shape), air, kRms, audio);
    return audio;
}

struct Scene {
    std::vector<float> audio;  // real audio, the frames placed in it
    double snr_db = 100.0;     // in-band (3 kHz) SNR of kRms against the noise
    std::uint64_t seed = 1;
};

// The analytic stream rx reads: the scene with white noise at its SNR, through rx's analytic
// filter, shifted up by cfo_hz. Returns the stream and the filter's delay.
std::vector<dsp::Complex> analyticOf(const Scene& scene, double cfo_hz, std::size_t& delay) {
    sim::Random noise(scene.seed + 1000);
    // Real white noise of variance v puts v * 3000 / 24000 in a 3 kHz band.
    const double sigma =
        kRms * std::sqrt(kSampleRateHz / 2.0 / 3000.0 / std::pow(10.0, scene.snr_db / 10.0));
    std::vector<float> in(scene.audio);
    for (float& v : in)
        v += static_cast<float>(sigma * noise.gaussian());
    dsp::AnalyticFilter filter(rx::kReceiverAnalytic, kSampleRateHz);
    delay = filter.delaySamples();
    std::vector<dsp::Complex> out(in.size());
    filter.process(in, out);
    const double step = 2.0 * std::numbers::pi * cfo_hz / kSampleRateHz;
    for (std::size_t n = 0; n < out.size(); ++n)
        out[n] *= std::polar(1.0F, static_cast<float>(step * static_cast<double>(n)));
    return out;
}

void place(std::vector<float>& audio, const std::vector<float>& frame, std::size_t at,
           float gain = 1.0F) {
    if (audio.size() < at + frame.size()) audio.resize(at + frame.size(), 0.0F);
    for (std::size_t n = 0; n < frame.size(); ++n)
        audio[at + n] += gain * frame[n];
}

}  // namespace

// The pair's law is the convolution of two Beta(1, N - 1): against draws of it.
ULTRA_TEST(thePairLawMatchesItsDraws) {
    const std::size_t degrees = phy::kWideOfdm.carriers;
    const double m = static_cast<double>(degrees - 1);
    sim::Random random(7);
    const double x = pairThreshold(degrees, 1e-3);
    std::size_t over = 0;
    const std::size_t draws = 1000000;
    for (std::size_t i = 0; i < draws; ++i) {
        const double u = 1.0 - std::pow(random.uniform(), 1.0 / m);
        const double v = 1.0 - std::pow(random.uniform(), 1.0 / m);
        over += u + v > x ? 1 : 0;
    }
    // 1000 expected: 4 sigma is about 126.
    CHECK(over > 874 && over < 1126);
    CHECK_NEAR(pairNullTail(degrees, x), 1e-3, 1e-9);
    CHECK_NEAR(pairNullTail(degrees, 0.0), 1.0, 1e-12);
    CHECK(pairNullTail(degrees, 2.0) == 0.0);
}

// On noise the statistic follows that law: its mean is 2 / N, and starts sampled a band's
// correlation length apart cross a 1 % threshold about 1 % of the time.
ULTRA_TEST(onNoiseTheStatisticFollowsTheLaw) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    const Scene scene{.audio = std::vector<float>(400000, 0.0F), .snr_db = -100.0, .seed = 11};
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = analyticOf(scene, 0.0, delay);
    const std::vector<double> pair = search.statistic(stream, 0, 0.0);
    const double x = pairThreshold(search.degrees(), 0.01);
    double sum = 0.0;
    std::size_t over = 0;
    std::size_t tried = 0;
    for (std::size_t s = 1000; s < pair.size(); s += 64, ++tried) {
        sum += pair[s];
        over += pair[s] > x ? 1 : 0;
    }
    CHECK_NEAR(sum / static_cast<double>(tried), 2.0 / static_cast<double>(search.degrees()),
               0.003);
    const double expected = 0.01 * static_cast<double>(tried);
    CHECK(std::abs(static_cast<double>(over) - expected) < 4.0 * std::sqrt(expected));
}

// One frame gives one candidate at its first LTS sample, its two one-symbol ghosts dropped, and
// nothing else in a reply window of noise.
ULTRA_TEST(oneFrameIsOneCandidateAtItsStart) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    for (const double snr_db : {20.0, 0.0, -6.0}) {
        Scene scene{.audio = std::vector<float>(90000, 0.0F), .snr_db = snr_db, .seed = 21};
        place(scene.audio, descriptorAudio(3), 30000);
        scene.audio.resize(90000, 0.0F);
        std::size_t delay = 0;
        const std::vector<dsp::Complex> stream = analyticOf(scene, 0.0, delay);
        const LtsFind found = search.find(stream, 0, 0.0, 0, 90000);
        CHECK(found.candidates.size() == 1);
        if (found.candidates.empty()) continue;
        const auto expected = SampleTime{30000} + static_cast<SampleTime>(delay);
        CHECK(std::abs(found.candidates[0].origin - expected) <= 2);
    }
}

// The statistic reads no level: the same scene at 60 dB less and 60 dB more reads the same.
ULTRA_TEST(theStatisticReadsNoLevel) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    Scene scene{.audio = std::vector<float>(40000, 0.0F), .snr_db = 6.0, .seed = 31};
    place(scene.audio, descriptorAudio(5), 10000);
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = analyticOf(scene, 0.0, delay);
    const std::vector<double> base = search.statistic(stream, 0, 0.0);
    for (const float gain : {1e-3F, 1e3F}) {
        std::vector<dsp::Complex> scaled(stream);
        for (dsp::Complex& v : scaled)
            v *= gain;
        const std::vector<double> pair = search.statistic(scaled, 0, 0.0);
        double worst = 0.0;
        for (std::size_t s = 0; s < pair.size(); ++s)
            worst = std::max(worst, std::abs(pair[s] - base[s]));
        CHECK(worst < 1e-5);
    }
}

// Digital silence (the station's own key-down) makes no candidate.
ULTRA_TEST(silenceIsNoCandidate) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    const std::vector<dsp::Complex> zeros(60000);
    const std::vector<double> pair = search.statistic(zeros, 0, 0.0);
    CHECK(!pair.empty());
    CHECK(std::all_of(pair.begin(), pair.end(), [](double v) { return v == 0.0; }));
    CHECK(search.find(zeros, 0, 0.0, 0, 60000).candidates.empty());
}

// Two paths the design delay apart, the later 3 dB stronger: the origin is the first arrival, the
// peak the strongest path.
ULTRA_TEST(theOriginIsTheFirstArrival) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    const std::vector<float> frame = descriptorAudio(9);
    Scene scene{.audio = std::vector<float>(60000, 0.0F), .snr_db = 20.0, .seed = 41};
    place(scene.audio, frame, 20000, 0.5F);
    place(scene.audio, frame, 20000 + phy::kDesignDelaySamples, 0.707F);
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = analyticOf(scene, 0.0, delay);
    const LtsFind found = search.find(stream, 0, 0.0, 0, 60000);
    CHECK(found.candidates.size() == 1);
    if (found.candidates.empty()) return;
    const auto first = SampleTime{20000} + static_cast<SampleTime>(delay);
    CHECK(std::abs(found.candidates[0].origin - first) <= 2);
    CHECK(std::abs(found.candidates[0].peak - first -
                   static_cast<SampleTime>(phy::kDesignDelaySamples)) <= 2);
}

// A descriptor and the next frame back to back are two candidates, a frame apart.
ULTRA_TEST(backToBackFramesAreTwoCandidates) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    const std::vector<float> frame = descriptorAudio(13);
    Scene scene{.audio = std::vector<float>(20000, 0.0F), .snr_db = 10.0, .seed = 51};
    place(scene.audio, frame, 10000);
    place(scene.audio, descriptorAudio(17), 10000 + frame.size());
    scene.audio.resize(scene.audio.size() + 20000, 0.0F);
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = analyticOf(scene, 0.0, delay);
    const LtsFind found = search.find(stream, 0, 0.0, 0, static_cast<SampleTime>(stream.size()));
    CHECK(found.candidates.size() == 2);
    if (found.candidates.size() == 2)
        CHECK(std::abs(found.candidates[1].origin - found.candidates[0].origin -
                       static_cast<SampleTime>(frame.size())) <= 2);
}

// A prior 5 Hz off costs the statistic little: the pair needs no phase across its symbols.
ULTRA_TEST(aPriorFiveHertzOffStillFinds) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    Scene scene{.audio = std::vector<float>(50000, 0.0F), .snr_db = 3.0, .seed = 61};
    place(scene.audio, descriptorAudio(19), 15000);
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = analyticOf(scene, 7.0, delay);
    const LtsFind matched = search.find(stream, 0, 7.0, 0, 50000);
    const LtsFind off = search.find(stream, 0, 12.0, 0, 50000);
    CHECK(matched.candidates.size() == 1 && off.candidates.size() == 1);
    if (matched.candidates.size() == 1 && off.candidates.size() == 1)
        CHECK(off.candidates[0].statistic > 0.85 * matched.candidates[0].statistic);
}

// A strong tone a carrier and a half above the band is in no carrier bin's projection but its
// leakage: on noise it makes no candidate (Codex on #357).
ULTRA_TEST(aToneJustOutsideTheBandMakesNoCandidate) {
    const LtsSearch search(phy::kWideOfdm, kReplyWindow);
    Scene scene{
        .audio = std::vector<float>(kReplyWindow + 20000, 0.0F), .snr_db = -100.0, .seed = 71};
    const double bin_hz = kSampleRateHz / static_cast<double>(phy::kWideOfdm.fft_size);
    const double hz =
        (static_cast<double>(phy::carrierBin(phy::kWideOfdm, phy::kWideOfdm.carriers - 1)) + 1.5) *
        bin_hz;
    for (std::size_t n = 0; n < scene.audio.size(); ++n)
        scene.audio[n] = static_cast<float>(
            30.0 * kRms *
            std::cos(2.0 * std::numbers::pi * hz * static_cast<double>(n) / kSampleRateHz));
    std::size_t delay = 0;
    const std::vector<dsp::Complex> stream = analyticOf(scene, 0.0, delay);
    CHECK(
        search.find(stream, 0, 0.0, 0, static_cast<SampleTime>(stream.size())).candidates.empty());
}

}  // namespace ultra::sync
