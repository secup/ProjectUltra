#include <cmath>
#include <complex>
#include <cstddef>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fir.hpp"
#include "phy/ofdm.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

namespace {

constexpr double kAmplitude = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr SampleTime kLead = 12345;

// A dual chirp whose second sweep alone arrives `shift` samples late (a dominant-path switch
// between the sweeps), through a simulated path at 40 dB, then quiet; read by the detector.
std::vector<ChirpDetection> switched(const ChirpGeometry& geometry, ChirpOrder order,
                                     SampleTime shift) {
    const auto spacing = static_cast<std::size_t>(sweepSpacingSamples(geometry));
    std::vector<std::complex<double>> analytic(static_cast<std::size_t>(kLead) + 6 * spacing);
    const bool up_first = order == ChirpOrder::UpDown;
    for (std::size_t n = 0; n < 2; ++n) {
        std::size_t at = static_cast<std::size_t>(kLead + (n == 1 ? shift : 0)) + n * spacing;
        for (const dsp::Complex& sample : chirpSweep(geometry, n == 0 ? up_first : !up_first))
            analytic[at++] = kAmplitude * std::complex<double>(sample);
    }
    const sim::Random random(5);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(40.0, kAmplitude, kNoiseSigma);
    sim::Path path(path_config, random);
    std::vector<float> audio(analytic.size());
    path.process(analytic, audio);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    ChirpDetector detector(geometry, kFalseChirpsPerHour);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    return found;
}

// The CFO the switched chirp reads, when it is found once and in its order.
std::optional<double> switchedCfo(const ChirpGeometry& geometry, ChirpOrder order,
                                  SampleTime shift) {
    const std::vector<ChirpDetection> found = switched(geometry, order, shift);
    if (found.size() != 1 || found[0].order != order) return std::nullopt;
    return found[0].cfo_hz;
}

}  // namespace

// The phantom bound is the CFO a dominant-path switch between the sweeps fakes at the design
// delay, k tau / 2: 4.8 Hz wideband and 0.5 Hz at 500 Hz. Measured through the detector at 40 dB:
// the second sweep alone 2 ms (96 samples) late, or early, in both orders and both geometries,
// reads that far off, within two samples' worth of timing (k / fs each, halved by the pair:
// 0.05 Hz wideband, 0.005 Hz at 500 Hz), signed by the order: a late down sweep (UpDown's second)
// reads +bound, a late up sweep (DownUp's) -bound, and an early one the opposite.
ULTRA_TEST(aPathSwitchAtTheDesignDelayReadsThePhantomBound) {
    CHECK_NEAR(phantomBoundHz(kWideChirp), 4.8, 1e-12);
    CHECK_NEAR(phantomBoundHz(kNarrowChirp), 0.5, 1e-12);
    const auto tau = static_cast<SampleTime>(std::lround(phy::kDesignDelayS * kSampleRateHz));
    CHECK(tau == 96);
    for (const ChirpGeometry& geometry : {kWideChirp, kNarrowChirp}) {
        const double bound = phantomBoundHz(geometry);
        const double sample_hz = geometry.sweepRateHzPerS() / (2.0 * kSampleRateHz);
        for (const ChirpOrder order : {ChirpOrder::UpDown, ChirpOrder::DownUp}) {
            const std::optional<double> late = switchedCfo(geometry, order, tau);
            const std::optional<double> early = switchedCfo(geometry, order, -tau);
            CHECK(late.has_value() && early.has_value());
            if (!late || !early) continue;
            const double sign = order == ChirpOrder::UpDown ? 1.0 : -1.0;
            CHECK_NEAR(*late, sign * bound, 2.0 * sample_hz);
            CHECK_NEAR(*early, -sign * bound, 2.0 * sample_hz);
        }
    }
}

}  // namespace ultra::sync
