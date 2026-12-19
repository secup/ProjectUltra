#pragma once

// LtsSearch's scenes: descriptor frames placed in real audio, white noise at an in-band SNR, and
// the analytic stream rx reads.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "link/turn_timing.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "sim/random.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::sync::test {

inline constexpr double kRms = 0.1;
// The reply window's starts, as production's receiver searches it (link::replyWindowStarts: both
// guards, the answer envelope and the path's round trip); never derived here by hand.
inline constexpr auto kReplyWindow = static_cast<std::size_t>(link::replyWindowStarts());

// One descriptor frame of random air on the wideband geometry, as real audio at kRms.
inline std::vector<float> descriptorAudio(std::uint64_t seed) {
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
inline std::vector<dsp::Complex> analyticOf(const Scene& scene, double cfo_hz, std::size_t& delay) {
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

inline void place(std::vector<float>& audio, const std::vector<float>& frame, std::size_t at,
                  float gain = 1.0F) {
    if (audio.size() < at + frame.size()) audio.resize(at + frame.size(), 0.0F);
    for (std::size_t n = 0; n < frame.size(); ++n)
        audio[at + n] += gain * frame[n];
}

}  // namespace ultra::sync::test
