#pragma once

// The robust waveforms' tests send audio through the simulated air: the transmitter's analytic
// signal, a path, a receiver, and the receiver's analytic filter.

#include <complex>
#include <cstddef>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "sim/card.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::phy::test {

inline constexpr dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

struct Received {
    std::vector<dsp::Complex> analytic;
    double delay;        // samples from a transmitted sample to its place in `analytic`
    double ratio = 1.0;  // receiving card samples per air sample: sample n lands at n ratio + delay
};

// The receiving card may run clock_ppm fast: its sample m is the air at m / ratio, so the heard
// audio is resampled before the receiver's analytic filter.
inline Received throughChannel(const std::vector<float>& audio, const sim::PathConfig& path_config,
                               double noise_sigma, const sim::Random& random,
                               double clock_ppm = 0.0) {
    dsp::AnalyticFilter tx_analytic(kAnalytic, kSampleRateHz);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    sim::Path path(path_config, random);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = noise_sigma;
    sim::Receiver receiver(receiver_config, random);
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    const double ratio = 1.0 + clock_ppm * 1e-6;
    if (clock_ppm != 0.0) {
        std::vector<float> card;
        dsp::Resampler(sim::kCardResampler, kSampleRateHz, 1.0 / ratio).process(heard, card);
        card.resize(heard.size(), 0.0F);
        heard = std::move(card);
    }
    dsp::AnalyticFilter rx_analytic(kAnalytic, kSampleRateHz);
    Received received{.analytic = std::vector<dsp::Complex>(audio.size()),
                      .delay = static_cast<double>(tx_analytic.delaySamples()) * ratio +
                               static_cast<double>(rx_analytic.delaySamples()),
                      .ratio = ratio};
    rx_analytic.process(heard, received.analytic);
    return received;
}

}  // namespace ultra::phy::test
