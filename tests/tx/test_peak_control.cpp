#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "fec/codec.hpp"
#include "phy/dpsk.hpp"
#include "phy/robust.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
constexpr PeakControl kControl{
    .low_hz = 468.75, .high_hz = 2531.25, .clip_ratio = 1.3, .iterations = 4};

std::vector<float> dqpskAudio() {
    sim::Random random(1);
    std::vector<std::uint8_t> bits(2624);
    for (auto& b : bits)
        b = random.uniform() < 0.5 ? 0 : 1;
    std::vector<float> audio;
    phy::dpskModulate(bits, 1.0, audio);
    return audio;
}

// The power of `audio` outside [low_hz, high_hz], over its whole power.
double outOfBandFraction(const std::vector<float>& audio, double low_hz, double high_hz) {
    const dsp::Fft fft(audio.size());
    std::vector<dsp::Complex> spectrum(audio.begin(), audio.end());
    fft.forward(spectrum);
    double inside = 0.0;
    double outside = 0.0;
    for (std::size_t k = 0; k <= spectrum.size() / 2; ++k) {
        const double hz =
            static_cast<double>(k) * kSampleRateHz / static_cast<double>(fft.length());
        const auto power = static_cast<double>(std::norm(spectrum[k]));
        (hz >= low_hz && hz <= high_hz ? inside : outside) += power;
    }
    return outside / (inside + outside);
}

bool acceptsExpected(std::span<const std::uint8_t> info, const void* context) {
    const auto& expected = *static_cast<const std::vector<std::uint8_t>*>(context);
    return std::equal(info.begin(), info.end(), expected.begin(), expected.end());
}

// Whether one short spread control frame survives the simulated transmitter (ALC and PA at drive
// 0 dB), an AWGN path at snr_db on the PEP scale and a receiver that knows where it starts.
bool shortFrameSurvives(double snr_db, sim::Random& random) {
    const fec::CodeSpec spec = controlCode(kControlModulation, wire::kShortContentBytes);
    fec::Codec codec(spec);
    std::vector<std::uint8_t> block(spec.info_bits / 8);
    for (auto& b : block)
        b = static_cast<std::uint8_t>(random.uniform() * 256.0);
    std::vector<std::uint8_t> air(spec.air_bits / 8);
    codec.encode(block, air);
    std::vector<float> audio =
        robustFrame(Band::Wide, kControlModulation, air, spec.air_bits, kPeak);
    audio.resize(audio.size() + 8192, 0.0F);
    sim::TransmitterConfig transmitter_config;
    transmitter_config.pep_amplitude = kPeak;
    sim::Transmitter transmitter(transmitter_config);
    std::vector<std::complex<double>> sent(audio.size());
    transmitter.process(audio, sent);
    // The path brings the sender down to the receiver's noise floor; the floor itself sits far
    // under the sound card's full scale, as on a radio.
    constexpr double kNoiseSigma = 0.01;
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(snr_db, transmitter.outputPepAmplitude(), kNoiseSigma);
    sim::Path path(path_config, random);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(sent[n]), false);
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    std::vector<dsp::Complex> analytic(heard.size());
    filter.process(heard, analytic);
    const std::size_t chirp = sync::dualChirp(sync::kWideChirp, kPeak).size();
    const phy::RobustFrameRead read{
        .first = static_cast<double>(chirp + transmitter.latencySamples() + filter.delaySamples())};
    std::vector<float> llrs(spec.air_bits);
    phy::robustModem(Band::Wide, kControlModulation)
        .make_reader(spec.air_bits)
        ->read(read, analytic, llrs);
    std::vector<std::uint8_t> info(block.size());
    codec.decode(llrs, {acceptsExpected, &block}, info);
    return info == block;
}

// Two tones at bins `high` and `low` of the transform envelopePaprDb pads `samples` to: `length`
// points, the signal behind its guard of 2 x kPeakControlTailSamples.
std::vector<float> twoTones(std::size_t samples, std::size_t length, std::size_t high,
                            std::size_t low) {
    std::vector<float> audio(samples);
    for (std::size_t t = 0; t < samples; ++t) {
        const double phase =
            2.0 * std::numbers::pi * static_cast<double>(t) / static_cast<double>(length);
        audio[t] = static_cast<float>(std::cos(phase * static_cast<double>(high)) +
                                      0.4 * std::cos(phase * static_cast<double>(low)));
    }
    return audio;
}

// The envelope's PAPR from a direct DFT in double over the same padded transform, every
// positive bin kept: the meter's independent reference.
double referencePaprDb(const std::vector<float>& audio, std::size_t length) {
    const std::size_t guard = 2 * kPeakControlTailSamples;
    const double step = -2.0 * std::numbers::pi / static_cast<double>(length);
    const std::size_t positive_end = length / 2 + (length % 2);  // one past the last positive bin
    std::vector<std::complex<double>> spectrum(positive_end);
    for (std::size_t k = 1; k < positive_end; ++k)
        for (std::size_t t = 0; t < audio.size(); ++t)
            spectrum[k] += static_cast<double>(audio[t]) *
                           std::polar(1.0, step * static_cast<double>(k * (t + guard) % length));
    double largest = 0.0;
    double energy = 0.0;
    for (std::size_t t = 0; t < audio.size(); ++t) {
        std::complex<double> z{};
        for (std::size_t k = 1; k < positive_end; ++k)
            z += spectrum[k] *
                 std::polar(1.0, -step * static_cast<double>(k * (t + guard) % length));
        const double magnitude = 2.0 * std::abs(z) / static_cast<double>(length);
        largest = std::max(largest, magnitude);
        energy += magnitude * magnitude;
    }
    return 20.0 * std::log10(largest / std::sqrt(energy / static_cast<double>(audio.size())));
}

}  // namespace

ULTRA_TEST(theMeterKeepsEveryPositiveBinAtAnOddLength) {
    // 1,400 samples pad to 5,625 points (odd): bin 2,812 is its last positive one. Its even
    // control, 1,304 samples to 5,400 points, has bin 2,699 below its Nyquist bin.
    const std::size_t guard = 2 * kPeakControlTailSamples;
    for (const auto& [samples, high] :
         {std::pair<std::size_t, std::size_t>{1400, 2812}, {1304, 2699}}) {
        const std::size_t length = dsp::fastLength(samples + 2 * guard);
        const std::vector<float> audio = twoTones(samples, length, high, 173);
        CHECK(std::abs(envelopePaprDb(audio) - referencePaprDb(audio, length)) < 0.01);
    }
}

ULTRA_TEST(clippingBuysTheAveragePower) {
    // Measured: 9.3 dB plain, 3.7 dB controlled.
    const std::vector<float> audio = dqpskAudio();
    CHECK(envelopePaprDb(audio) > 8.5);
    CHECK(envelopePaprDb(controlPeak(audio, kControl, kPeak).samples) < 4.2);
}

ULTRA_TEST(theDistortionStaysInBandAndBelowTheSignal) {
    const std::vector<float> audio = dqpskAudio();
    const std::vector<float> plain =
        controlPeak(audio, {kControl.low_hz, kControl.high_hz, 1.0, 0}, kPeak).samples;
    const std::vector<float> controlled = controlPeak(audio, kControl, kPeak).samples;
    CHECK(outOfBandFraction(controlled, kControl.low_hz, kControl.high_hz) < 1e-4);
    // Distortion: what is left after the best scaling of the plain signal. Measured 13.5 dB down.
    double cross = 0.0;
    double plain_power = 0.0;
    for (std::size_t n = 0; n < plain.size(); ++n) {
        cross += static_cast<double>(controlled[n]) * static_cast<double>(plain[n]);
        plain_power += static_cast<double>(plain[n]) * static_cast<double>(plain[n]);
    }
    const double scale = cross / plain_power;
    double error = 0.0;
    for (std::size_t n = 0; n < plain.size(); ++n) {
        const double d = static_cast<double>(controlled[n]) - scale * static_cast<double>(plain[n]);
        error += d * d;
    }
    CHECK(dbFromPowerRatio(scale * scale * plain_power / error) > 12.5);
}

ULTRA_TEST(theTailsFadeToSilence) {
    // The lead-in and the tail carry the band-limited signal's spread past its ends, faded, so
    // the frame neither starts nor stops with a step.
    const Controlled controlled = controlPeak(dqpskAudio(), kControl, kPeak);
    CHECK(controlled.lead == kPeakControlTailSamples);
    CHECK(controlled.samples.size() == dqpskAudio().size() + 2 * kPeakControlTailSamples);
    CHECK(controlled.samples.front() == 0.0F);
    CHECK(std::fabs(controlled.samples.back()) < 1e-3F * static_cast<float>(kPeak));
}

ULTRA_TEST(aControlledShortFrameSurvivesTheRadio) {
    // Exercise the complete short control path at -6 dB PEP, with timing known.
    sim::Random random(77);
    int survived = 0;
    for (int f = 0; f < 20; ++f)
        survived += shortFrameSurvives(-6.0, random) ? 1 : 0;
    CHECK(survived >= 13);
}

}  // namespace ultra::tx
