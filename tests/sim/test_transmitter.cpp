#include <cmath>
#include <complex>
#include <numbers>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/transmitter.hpp"

namespace ultra::sim {

namespace {

// The analytic envelope of a steady tone is constant to the analytic filter's ripple (1e-3).
constexpr double kEnvelopeRipple = 1e-3;

// A 1 kHz tone whose amplitude steps from `before` to `after` at `step_s`.
std::vector<float> steppedTone(double before, double after, double step_s, double length_s) {
    const auto length = static_cast<std::size_t>(length_s * kSampleRateHz);
    const auto step = static_cast<std::size_t>(step_s * kSampleRateHz);
    std::vector<float> samples(length);
    for (std::size_t n = 0; n < length; ++n) {
        const double amplitude = n < step ? before : after;
        samples[n] =
            static_cast<float>(amplitude * std::cos(2.0 * std::numbers::pi * 1000.0 *
                                                    static_cast<double>(n) / kSampleRateHz));
    }
    return samples;
}

std::vector<double> envelope(Transmitter& transmitter, const std::vector<float>& audio) {
    std::vector<std::complex<double>> analytic(audio.size());
    transmitter.process(audio, analytic);
    std::vector<double> magnitude(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        magnitude[n] = std::abs(analytic[n]);
    return magnitude;
}

// The envelope at time t_s of the input, which the output shows latencySamples() later.
double envelopeAt(const std::vector<double>& output, const Transmitter& transmitter, double t_s) {
    return output[static_cast<std::size_t>(t_s * kSampleRateHz) + transmitter.latencySamples()];
}

double rapp(const TransmitterConfig& config, double envelope) {
    const double saturation = config.pep_amplitude * amplitudeRatioFromDb(config.saturation_db);
    const double two_p = 2.0 * config.rapp_smoothness;
    return 1.0 / std::pow(1.0 + std::pow(envelope / saturation, two_p), 1.0 / two_p);
}

}  // namespace

ULTRA_TEST(quietSignalKeepsItsLevel) {
    // 20 dB under PEP: the ALC is idle and the PA all but linear.
    const TransmitterConfig config;
    Transmitter transmitter(config);
    const double level = config.pep_amplitude / 10.0;
    const std::vector<double> output = envelope(transmitter, steppedTone(level, level, 0.0, 0.5));
    const double expected = level * rapp(config, level);
    CHECK_NEAR(envelopeAt(output, transmitter, 0.4), expected, kEnvelopeRipple * expected);
}

ULTRA_TEST(overdriveHoldsTheOutputPep) {
    TransmitterConfig config;
    config.drive_db = 6.0;
    Transmitter transmitter(config);
    const std::vector<double> output =
        envelope(transmitter, steppedTone(config.pep_amplitude, config.pep_amplitude, 0.0, 0.5));
    const double expected = transmitter.outputPepAmplitude();
    CHECK_NEAR(expected, config.pep_amplitude * rapp(config, config.pep_amplitude), 1e-12);
    CHECK_NEAR(envelopeAt(output, transmitter, 0.4), expected, kEnvelopeRipple * expected);
}

ULTRA_TEST(alcAttackFollowsItsTimeConstant) {
    // A linear PA (saturation far above PEP) shows the ALC's gain directly. 30 ms after the step
    // the analytic filter's smear is over and the envelope constant, so the excess over PEP then
    // falls as one pole: e^-1 per attack time constant.
    TransmitterConfig config;
    config.alc_attack_s = 0.05;
    config.saturation_db = 60.0;
    Transmitter transmitter(config);
    const double loud = 4.0 * config.pep_amplitude;
    const std::vector<double> output =
        envelope(transmitter, steppedTone(0.1 * config.pep_amplitude, loud, 0.5, 1.0));
    const double start_s = 0.53;
    const double excess_start = envelopeAt(output, transmitter, start_s) - config.pep_amplitude;
    const double excess_later =
        envelopeAt(output, transmitter, start_s + config.alc_attack_s) - config.pep_amplitude;
    CHECK(excess_start > 0.0);
    CHECK_NEAR(excess_later / excess_start, std::exp(-1.0), 2e-3);
}

ULTRA_TEST(alcReleaseFollowsItsTimeConstant) {
    // After a loud segment the gain sits below 1; once the input is quiet it returns as one pole:
    // the gain's shortfall falls by e^-1 per release time constant.
    TransmitterConfig config;
    config.saturation_db = 60.0;
    Transmitter transmitter(config);
    const double quiet = 0.1 * config.pep_amplitude;
    const std::vector<double> output =
        envelope(transmitter, steppedTone(4.0 * config.pep_amplitude, quiet, 0.5, 1.5));
    const double start_s = 0.55;
    const double gain_start = envelopeAt(output, transmitter, start_s) / quiet;
    const double gain_later =
        envelopeAt(output, transmitter, start_s + config.alc_release_s) / quiet;
    CHECK(gain_start < 0.5);
    CHECK_NEAR((1.0 - gain_later) / (1.0 - gain_start), std::exp(-1.0), 2e-3);
}

}  // namespace ultra::sim
