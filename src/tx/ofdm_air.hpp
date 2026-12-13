#pragma once

// An OFDM frame on the air (docs/design/tx.md, The OFDM frame on the air; a prototype to measure):
// one dual chirp, then phy's frame with its first LTS symbol's CP where the chirp ends, the data
// symbols peak-controlled one by one (ofdm_peak.hpp), the whole key-down through the frame's
// in-band filter once (the LTS too, as a radio's own filter treats it), and one gain G for all of
// it: the assembled analytic envelope's largest value at the PEP.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

struct OfdmKeyDown {
    std::vector<float> samples;  // the filter's precursor, the chirp, the frame, the filter's tail
    std::size_t chirp_start;     // the precursor's length
    std::size_t frame_start;     // the first LTS symbol's first sample
    std::size_t frame_samples;   // phy's frame length, without the filter's tail
    double chirp_amplitude;      // the chirp's plateau after G, over the peak
};

// The chirp of a frame's geometry: the wideband one, or the 500 Hz one.
const sync::ChirpGeometry& ofdmChirp(const phy::OfdmGeometry& geometry);

// The analytic envelope's largest value of real audio, read 4 times oversampled. Of filtered audio
// (bandFilterTaps): unfiltered, a hard-edged frame's first and last samples are steps whose
// analytic signal overshoots, and the edges may set the peak.
double envelopePeak(std::span<const float> audio);

// phy's frame alone as the key-down carries it: peak-controlled, through the in-band filter, its
// analytic envelope's largest value at `peak`. In a key-down the chirp's plateau sits at this
// frame's filtered peak, so this peak is the key-down's PEP (the chirp's own filtering aside): a
// frame-level measurement (ofdm_fer --tx-clip) can reference its noise to it.
struct OfdmFrameOnAir {
    std::vector<float> samples;  // the filter's precursor, the frame, the filter's tail
    std::size_t frame_start;     // the first LTS symbol's first sample: the precursor's length
    std::size_t frame_samples;   // phy's frame length
};

// How a frame goes on the air: the PEP its analytic envelope's largest value is scaled to, its data
// symbols' peak control and the in-band filter's taps (bandFilterTaps; none passes it as it is).
// The peak is finite and positive, and the audio not silent (asserted): G divides by its peak.
struct OfdmAirSettings {
    double peak;
    OfdmPeakControl control;
    std::span<const float> taps;
};

OfdmFrameOnAir ofdmFrameOnAir(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                              const OfdmAirSettings& settings);

OfdmKeyDown ofdmKeyDown(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                        sync::ChirpOrder order, const OfdmAirSettings& settings);

}  // namespace ultra::tx
