#pragma once

// The spread modem's trials: a frame between silences through the simulated air (channel.hpp,
// with the receiving card's clock) and its read at the truth, with the spans a station's chirp
// leaves.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "phy/spread.hpp"
#include "phy/spread_frame.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"

namespace ultra::phy::test {

// Inspect the paths found by the same acquisition that feeds the demodulator.
inline spread::Paths acquiredPaths(std::size_t bits, const RobustFrameRead& read,
                                   std::span<const dsp::Complex> analytic) {
    const auto code = spread::makeCode(kWideSpread, bits);
    spread::Baseband frame;
    spread::mixFrame(code, analytic, read, spread::frameReach(code, read), frame);
    spread::Paths paths;
    spread::acquire(code, frame, read, paths);
    return paths;
}

inline constexpr double kSpreadAmplitude = 0.5;
inline constexpr double kSpreadNoiseSigma = 0.01;
inline constexpr std::size_t kSpreadLead = 4800;
// Three of the wide chirp's lock spreads on fading (sync.md, Chirp lock error), as rx gives.
inline constexpr double kLockSpanSamples = 3.0 * sync::kWideChirp.lock_spread_samples;

struct SpreadChannel {
    double snr_db = 0.0;
    double dial_hz = 3.0;
    double clock_ppm = 0.0;  // the receiving card runs this fast
    std::optional<sim::FadingProfile> fading{};
    std::size_t late_ray_samples = 0;  // a second static path of equal power this late (0: none)
};

struct SpreadReception {
    std::vector<dsp::Complex> analytic;
    double first = 0.0;   // the frame's first sample, the first path's
    double cfo_hz = 0.0;  // the frame's carrier offset as the receiver hears it
};

inline SpreadReception receiveSpread(std::vector<float> audio, const SpreadChannel& channel,
                                     std::uint64_t seed) {
    audio.insert(audio.begin(), kSpreadLead, 0.0F);
    audio.resize(audio.size() + 2 * kSpreadLead, 0.0F);
    if (channel.late_ray_samples > 0) {
        for (std::size_t n = audio.size(); n-- > 0;) {
            const float late =
                n >= channel.late_ray_samples ? audio[n - channel.late_ray_samples] : 0.0F;
            audio[n] = static_cast<float>((audio[n] + late) / std::numbers::sqrt2);
        }
    }
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(channel.snr_db, kSpreadAmplitude, kSpreadNoiseSigma);
    path_config.dial_offset_hz = channel.dial_hz;
    path_config.fading = channel.fading;
    Received received =
        throughChannel(audio, path_config, kSpreadNoiseSigma, sim::Random(seed), channel.clock_ppm);
    // The card hears every frequency 1 / ratio as high, the carrier's dial offset with it.
    return {.analytic = std::move(received.analytic),
            .first = static_cast<double>(kSpreadLead) * received.ratio + received.delay,
            .cfo_hz = (kChannelCentreHz + channel.dial_hz) / received.ratio - kChannelCentreHz};
}

// The read a station's chirp leaves: the truth, the chirp's lock spread, its phantom CFO bound, and
// the cards' ratio unknown within `drift_span_ppm`.
inline RobustFrameRead spreadReadOf(const SpreadReception& reception, double drift_span_ppm) {
    return {.first = reception.first,
            .cfo_hz = reception.cfo_hz,
            .stride = static_cast<double>(kRobustSymbolSamples),
            .timing_span_samples = kLockSpanSamples,
            .cfo_span_hz = sync::phantomBoundHz(sync::kWideChirp),
            .drift_span_ppm = drift_span_ppm};
}

}  // namespace ultra::phy::test
