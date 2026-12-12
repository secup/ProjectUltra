#pragma once

// The channel SNR scale in the simulator (docs/design/sim.md, The SNR scale): SNR is the sender's
// peak envelope power over the noise power in kSnrNoiseBandwidthHz.

namespace ultra::sim {

// The power of real white noise of standard deviation sigma, at the modem's sample rate, inside
// bandwidth_hz: sigma^2 spreads evenly over 0 Hz to Nyquist.
double noisePowerInBand(double sigma, double bandwidth_hz);

// The standard deviation of real white noise that puts a transmitter of full-PEP envelope
// amplitude pep_amplitude at snr_db: PEP = A^2 / 2 over sigma^2 / 8 in 3 kHz, so
// sigma = 2 A 10^(-snr_db / 20).
double noiseSigmaForSnr(double snr_db, double pep_amplitude);

// The amplitude gain that puts a transmitter of output PEP amplitude pep_amplitude at snr_db over
// a receiver's noise floor of standard deviation noise_sigma: the inverse of noiseSigmaForSnr,
// g = sigma 10^(snr_db / 20) / (2 A). A receiver's floor is set once; every path into it takes
// its own gain.
double pathGainForSnr(double snr_db, double pep_amplitude, double noise_sigma);

}  // namespace ultra::sim
