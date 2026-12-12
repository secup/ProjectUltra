#pragma once

// Peak control for a multicarrier signal on a peak-limited SSB transmitter. The radio's RF
// envelope is the audio's analytic envelope, held at PEP; a sum of carriers peaks well above its
// average, so scaled plainly to PEP it leaves the radio's average power unused. Iterated clipping
// and filtering trades a little in-band distortion for that power: clip the analytic envelope at a
// multiple of its RMS, take the result back to the signal's band, repeat (filtering regrows some
// peaks), then scale so the largest envelope equals the peak.

#include <cstddef>
#include <span>
#include <vector>

namespace ultra::tx {

struct PeakControl {
    double low_hz;  // the signal's band: nothing is left outside it
    double high_hz;
    double clip_ratio;  // the clipping level over the envelope's RMS (amplitude)
    int iterations;
};

// Samples of band-limited tail each side of a controlled signal, faded to zero.
inline constexpr std::size_t kPeakControlTailSamples = 1024;

// The analytic envelope's peak-to-average power ratio of real audio, in dB.
double envelopePaprDb(std::span<const float> audio);

struct Controlled {
    // kPeakControlTailSamples of lead-in, the signal, then as many of tail: band-limiting spreads
    // a signal past its ends, and cutting it there would splatter. The lead belongs on the
    // silence before the signal, so the signal keeps its timing.
    std::vector<float> samples;
    std::size_t lead;
};

// `audio` after `control` (iterations 0: band-limited only), its analytic envelope's largest value
// at `peak`.
Controlled controlPeak(std::span<const float> audio, const PeakControl& control, double peak);

}  // namespace ultra::tx
