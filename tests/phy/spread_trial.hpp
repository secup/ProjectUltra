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
#include "fec/codec.hpp"
#include "phy/spread.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"

namespace ultra::phy::test {

inline constexpr double kSpreadAmplitude = 0.5;
inline constexpr double kSpreadNoiseSigma = 0.01;
inline constexpr std::size_t kSpreadLead = 4800;
// The chirp's lock spread on fading (sync.md, Chirp lock error: 27 samples wideband), three
// standard deviations of it.
inline constexpr double kLockSpanSamples = 3.0 * 27.0;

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
            .cfo_hz = (kSpreadCentreHz + channel.dial_hz) / received.ratio - kSpreadCentreHz};
}

// The read a station's chirp leaves: the truth, the chirp's lock spread, its phantom CFO bound, and
// the cards' ratio unknown within `drift_span_ppm`.
inline SpreadRead spreadReadOf(const SpreadReception& reception, double drift_span_ppm) {
    return {.first = reception.first,
            .cfo_hz = reception.cfo_hz,
            .stride = static_cast<double>(kRobustSymbolSamples),
            .timing_span_samples = kLockSpanSamples,
            .cfo_span_hz = sync::phantomBoundHz(sync::kWideChirp),
            .drift_span_ppm = drift_span_ppm};
}

// A frame's passes: demodulate, decode, and while the check refuses, read again on the decoder's
// posterior, up to `passes` decodes.
struct SpreadDecode {
    bool accepted = false;
    int passes = 0;
    std::vector<std::uint8_t> info;
};

struct SpreadReceiver {
    SpreadDemodulator& demodulator;
    fec::Codec& codec;
    fec::InfoCheck check;
    int passes = 3;
};

inline SpreadDecode decodeSpread(const SpreadReceiver& receiver, const SpreadRead& read,
                                 std::span<const dsp::Complex> analytic) {
    const fec::CodeSpec& spec = receiver.codec.spec();
    std::vector<float> llrs(spec.air_bits);
    std::vector<float> posterior(spec.air_bits);
    SpreadDecode result{.info = std::vector<std::uint8_t>(spec.info_bits / 8)};
    receiver.demodulator.demodulate(read, analytic, llrs);
    for (result.passes = 1;; ++result.passes) {
        const fec::DecodeOutcome outcome =
            receiver.codec.decode(llrs, receiver.check, result.info, {}, posterior);
        result.accepted = outcome.stop == fec::DecodeStop::Accepted;
        if (result.accepted || result.passes == receiver.passes) break;
        if (!receiver.demodulator.reread(posterior, llrs)) break;
    }
    return result;
}

}  // namespace ultra::phy::test
