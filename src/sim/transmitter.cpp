#include "sim/transmitter.hpp"

#include <cassert>
#include <cmath>

#include "base/units.hpp"

namespace ultra::sim {

namespace {

// Everything a modem sends sits above 100 Hz, where an SSB radio's audio passband starts. Images
// 60 dB down sit 20 dB under the noise at the highest SNR the truth tests use (40 dB).
constexpr dsp::AnalyticDesign kTransmitAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

// A one-pole loop's per-sample coefficient for a time constant.
double onePoleCoefficient(double time_constant_s) {
    return 1.0 - std::exp(-1.0 / (time_constant_s * kSampleRateHz));
}

}  // namespace

Transmitter::Transmitter(const TransmitterConfig& config)
    : config_(config),
      analytic_(kTransmitAnalytic, kSampleRateHz),
      drive_(amplitudeRatioFromDb(config.drive_db)),
      saturation_amplitude_(config.pep_amplitude * amplitudeRatioFromDb(config.saturation_db)),
      attack_coefficient_(onePoleCoefficient(config.alc_attack_s)),
      release_coefficient_(onePoleCoefficient(config.alc_release_s)) {}

std::complex<double> Transmitter::step(float audio) {
    const std::complex<double> driven = drive_ * std::complex<double>(analytic_.step(audio));
    const double envelope = std::abs(driven);
    const double wanted =
        envelope * alc_gain_ > config_.pep_amplitude ? config_.pep_amplitude / envelope : 1.0;
    alc_gain_ +=
        (wanted < alc_gain_ ? attack_coefficient_ : release_coefficient_) * (wanted - alc_gain_);
    return alc_gain_ * rappGain(alc_gain_ * envelope) * driven;
}

double Transmitter::rappGain(double envelope) const {
    const double two_p = 2.0 * config_.rapp_smoothness;
    return 1.0 / std::pow(1.0 + std::pow(envelope / saturation_amplitude_, two_p), 1.0 / two_p);
}

double Transmitter::outputPepAmplitude() const {
    return config_.pep_amplitude * rappGain(config_.pep_amplitude);
}

void Transmitter::process(std::span<const float> audio, std::span<std::complex<double>> analytic) {
    assert(analytic.size() == audio.size());
    for (std::size_t i = 0; i < audio.size(); ++i)
        analytic[i] = step(audio[i]);
}

}  // namespace ultra::sim
