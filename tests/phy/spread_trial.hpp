#pragma once

// The spread modem's trials: a frame between silences through the simulated air (a transmitter's
// analytic filter, a path, a receiver's noise, the receiving card's clock and its analytic filter)
// and its read at the truth, with the spans a station's chirp leaves.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "fec/codec.hpp"
#include "phy/spread.hpp"
#include "sim/card.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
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

// The receiving card: card sample m is the air at m / (1 + ppm 1e-6).
inline std::vector<float> throughCard(const std::vector<float>& air, double clock_ppm) {
    if (clock_ppm == 0.0) return air;
    const double step = 1.0 / (1.0 + clock_ppm * 1e-6);
    dsp::Resampler resampler(sim::kCardResampler, kSampleRateHz, step);
    std::vector<float> card;
    resampler.process(air, card);
    resampler.process(std::vector<float>(2 * resampler.halfWidth() + 8, 0.0F), card);
    card.resize(air.size());
    return card;
}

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
    const sim::Random random(seed);
    dsp::AnalyticFilter tx(kAnalytic, kSampleRateHz);
    std::vector<dsp::Complex> sent(audio.size());
    tx.process(audio, sent);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(channel.snr_db, kSpreadAmplitude, kSpreadNoiseSigma);
    path_config.dial_offset_hz = channel.dial_hz;
    path_config.fading = channel.fading;
    sim::Path path(path_config, random.child("path"));
    sim::Receiver receiver({.noise_sigma = kSpreadNoiseSigma}, random.child("receiver"));
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    heard = throughCard(heard, channel.clock_ppm);
    dsp::AnalyticFilter rx(kAnalytic, kSampleRateHz);
    SpreadReception reception{.analytic = std::vector<dsp::Complex>(heard.size())};
    rx.process(heard, reception.analytic);
    const double step = 1.0 / (1.0 + channel.clock_ppm * 1e-6);
    reception.first = (static_cast<double>(kSpreadLead + tx.delaySamples())) / step +
                      static_cast<double>(rx.delaySamples());
    reception.cfo_hz = (kSpreadCentreHz + channel.dial_hz) * step - kSpreadCentreHz;
    return reception;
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
