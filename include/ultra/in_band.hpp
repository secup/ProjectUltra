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

}  // namespace ultra::in_band
