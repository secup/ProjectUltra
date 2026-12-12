#pragma once

// The sending radio: the modem's audio becomes an SSB signal whose RF envelope is the audio's
// analytic envelope, held at the radio's PEP by its ALC and shaped by its PA. The output is the
// analytic signal every path from this sender takes (docs/design/sim.md).
//
// - Drive: the radio's audio gain, relative to the level at which the modem's peaks just reach
//   PEP. At 0 dB or below, with peaks at or under PEP, the ALC stays idle.
// - ALC: a level loop on the envelope. Its gain falls with the attack time constant whenever the
//   driven envelope exceeds PEP and returns toward 1 with the release time constant, so a burst
//   start overshoots for a few milliseconds and a strong segment holds the next ones down.
// - PA: Rapp AM/AM, u -> u / (1 + (u / A_sat)^(2p))^(1/(2p)), A_sat = PEP * 10^(saturation/20).
//
// Both act as one real gain on the envelope, so the phase passes untouched. The PA compresses
// even below PEP (by 0.49 dB at PEP for p = 2 and 3 dB saturation), so the radio's output PEP is
// pep_amplitude * rapp(pep_amplitude): outputPepAmplitude(), the reference of the SNR scale.

#include <complex>
#include <cstddef>
#include <span>

#include "dsp/analytic.hpp"

namespace ultra::sim {

struct TransmitterConfig {
    double pep_amplitude = 0.5;    // the envelope at full PEP, in audio units
    double drive_db = 0.0;         // audio gain relative to the level that just reaches PEP
    double rapp_smoothness = 2.0;  // Rapp p: 2-3 for solid-state HF PAs
    double saturation_db = 3.0;    // the PA's saturation above PEP
    double alc_attack_s = 0.002;   // radio ALC attack: 1-5 ms
    double alc_release_s = 0.3;    // radio ALC release: 100-500 ms
};

class Transmitter {
   public:
    explicit Transmitter(const TransmitterConfig& config);

    std::complex<double> step(float audio);
    void process(std::span<const float> audio, std::span<std::complex<double>> analytic);

    // Output sample n carries audio sample n - latencySamples().
    std::size_t latencySamples() const { return analytic_.delaySamples(); }

    // The envelope of the radio's output at full PEP: the reference of the channel SNR scale.
    double outputPepAmplitude() const;

    const TransmitterConfig& config() const { return config_; }

   private:
    double rappGain(double envelope) const;

    TransmitterConfig config_;
    dsp::AnalyticFilter analytic_;
    double drive_;
    double saturation_amplitude_;
    double attack_coefficient_;
    double release_coefficient_;
    double alc_gain_ = 1.0;
};

}  // namespace ultra::sim
