#pragma once

// THE in-band convention: the one definition of "in-band power" for every estimator, meter,
// threshold and display in the modem, and for the simulator that calibrates against them.
//
// In-band power is power through the reference FIR: 101 taps, 50-2950 Hz, Blackman-windowed sinc
// (FIRFilter::bandpass). White noise of one-sided density N0 (variance v per sample at fs) leaves
// v * sum h^2 = N0 * B of it in band, B = sum h^2 * fs / 2 the filter's noise bandwidth: 2606.1 Hz at
// 48 kHz (the skirts), not the nominal 2900. So
//   - an estimator converting a per-symbol Es/N0 to in-band SNR divides by B (noiseBandwidthHz);
//   - a broadband SNR (signal over all the white noise up to fs/2) reads broadbandToInBandDb()
//     = 10 log10((fs/2) / B) = 9.642 dB higher in band;
//   - the simulator's SNR dial means the same in-band ratio (ota_channel_core sizes its noise with
//     broadbandToInBandDb).
//
// The simulator reads this convention; the convention never reads the simulator. Nothing here
// filters the receive path: the receive chain has no band filter. The operator's TX filter
// (ModemEngine tx_filter_) is a separate setting whose default band is this one.

#include "ultra/dsp.hpp"

#include <cstddef>
#include <span>
#include <vector>

namespace ultra::in_band {

inline constexpr float kLowHz = 50.0f;
inline constexpr float kHighHz = 2950.0f;
inline constexpr size_t kTaps = 101;
// Outputs that still read the filter's zero history: after kFillSamples inputs every output is a
// function of the span's own samples only.
inline constexpr size_t kFillSamples = kTaps - 1;
inline constexpr double kSampleRateHz = 48000.0;

// The reference FIR's coefficients at sample rate fs (computed once per rate; the reference stays
// valid for the life of the program).
const std::vector<float>& coefficients(double fs = kSampleRateHz);

// A fresh streaming runner of the reference FIR (zero history).
FIRFilter filter(double fs = kSampleRateHz);

// B = sum h^2 * fs / 2: the in-band noise bandwidth (2606.1 Hz at 48 kHz).
double noiseBandwidthHz(double fs = kSampleRateHz);

// B / (fs/2): the fraction of white-noise power the filter keeps (0.1086 at 48 kHz).
double noisePowerFraction(double fs = kSampleRateHz);

// 10 log10((fs/2) / B): add to a broadband SNR to get the in-band SNR (9.642 dB at 48 kHz).
double broadbandToInBandDb(double fs = kSampleRateHz);

// Mean in-band power of a span. x runs through a fresh reference FIR from its first sample; the
// first `settle` outputs only warm the filter and are not counted (settle >= kFillSamples makes the
// reading depend on x alone; a site may settle longer to skip a transient at the span's start).
struct Power {
    double mean = 0.0;    // mean of y^2 over the counted outputs (0 when none)
    size_t samples = 0;   // counted outputs: x.size() - settle, or 0
};
Power spanPower(std::span<const float> x, size_t settle, double fs = kSampleRateHz);

// The relative standard deviation of a Power over `outputs` counted outputs of white Gaussian noise:
// the mean of y^2 for a Gaussian y whose autocorrelation is the filter's, rho_k = sum h_i h_(i+k) /
// sum h^2, has relative variance (2 / n) sum_k rho_k^2 (n >> kTaps). ~0.089 for a 2304-output span
// (0.37 dB): the scatter a noise reference read on a 60 ms gap carries.
double meanPowerRelativeSd(size_t outputs, double fs = kSampleRateHz);

// The standard deviation (dB) of a power-ratio SNR reading snr = R - 1, R = P_span / N, whose R
// carries the relative error `ratio_rel_sd` (the span's and the noise reference's sampling errors in
// quadrature, meanPowerRelativeSd each): d snr = R dR/R, so in dB 10/ln10 (1 + 1/snr) ratio_rel_sd.
// The (1 + 1/snr) is why a power ratio is noisy at low SNR (x6 at -7 dB). NaN on a NaN input.
float powerRatioSdDb(float snr_db, double ratio_rel_sd);

// The standard normal's upper-tail quantile: P(Z > z) = p (0 < p < 1). A mean power over many
// independent outputs is close to Gaussian, so a noise-law test on one (a gap against the learned
// floor) puts its threshold z of its meanPowerRelativeSd above the mean for false-alarm probability p.
double normalUpperQuantile(double p);

// The filter's power response |H(f)|^2 at f (1 = passband centre). The in-band SNR's signal is what
// the filter passes - it is not flat across the band (101 taps: -0.44 dB at 500 Hz, -1.49 dB at
// 2500 Hz) - so an estimator converting a per-carrier Es/N0 to in-band SNR weighs the carriers'
// power by it: in-band SNR = (Es/N0) Rs sum_c |H(f_c)|^2 / B for carriers at one SNR. Leaving it out
// read +0.30 dB on the 8 MC-DPSK carriers, +0.25 on the 16 tones, +0.61 on the 59 OFDM carriers
// (BUG-INBAND-CARRIER-RESPONSE, SnrTruth).
double powerResponse(double hz, double fs = kSampleRateHz);

// The mean of powerResponse over the given carrier frequencies (1 when empty).
double meanPowerResponse(const std::vector<float>& hz, double fs = kSampleRateHz);

}  // namespace ultra::in_band
