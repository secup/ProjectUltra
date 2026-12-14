#pragma once

// ofdm_peak_probe's measurement: random payloads through tx's OFDM key-down (the chirp, phy's
// frame, per-symbol peak control, the in-band filter, one gain to the PEP), read back cell by cell
// before any channel as a receiver's FFT would see them.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "phy/ofdm.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::peakprobe {

struct Setup {
    phy::OfdmGeometry geometry;
    Modulation modulation;
    std::size_t pilot_spacing;
    tx::OfdmPeakControl control;
    std::size_t trials;
    std::uint64_t seed;
    double transition_hz;     // the in-band filter's
    std::vector<float> taps;  // its design (tx::bandFilterTaps of the geometry's band)
};

struct Result {
    // The data symbols' mean power below the PEP, dB (the key-down's largest envelope is the
    // PEP): what reaches the air per carrier. Mean over trials.
    double data_below_pep_db;
    // The frame's analytic envelope peak over its RMS, worst trial: the whole band, and an ideal
    // mask on the frame's band. Read inside the frame from the whole key-down's envelope, never
    // from a cut-out frame's.
    double papr_db;
    double papr_band_db;
    // The worse adjacent channel's power over the whole key-down's, dB, worst trial: each
    // neighbour as wide as the channel (the flat band), a kAdjacentGuardHz guard away (500 Hz:
    // [700, 1200] and [1800, 2300] Hz). Mask: <= -40 dBc.
    double adjacent_db;
    double out_of_band_db;      // the key-down's power outside the frame's band over its whole
    double chirp_below_pep_db;  // the chirp's plateau below the PEP, the worst trial's
    // The LTS pair: the power of their difference over theirs, dB, worst trial; and how far each
    // carrier's LTS gain departs from the filter's response there, dB, after the common gain.
    double lts_pair_db;
    double lts_vs_filter_db;
    // The data cells' gain relative to the LTS's at their carrier (what the receiver's estimate
    // assumes), a_k = sum conj(H X) Y / sum |H X|^2: per carrier min / max, edge / centre, dB.
    double gain_min_db;
    double gain_max_db;
    double gain_edge_db;
    double gain_centre_db;
    double gain_payload_std_db;  // the same, all carriers together, its spread across payloads
    double evm_db;               // sum |Y - H X|^2 / sum |H X|^2 over data cells
    double known_db;             // the same over pilots and spare cells
    std::size_t samples;         // the key-down's length, the filter's precursor and tail in
    std::size_t tail;            // samples after the frame's last
};

Result measure(const Setup& setup);

// A stretch of a key-down: `length` samples from `from`.
struct Interval {
    std::size_t from;
    std::size_t length;
};

// The analytic envelope's peak over its RMS within `frame`, dB, the whole band or (masked) `band`
// only. The envelope is the whole audio's, read 4 times oversampled, the filter's precursor and
// tail included, and only read inside `frame` (Codex on 93472723: a frame cut out and zero-padded
// first has hard edges, whose analytic signal can peak where the air's smooth waveform does not).
double paprDb(std::span<const float> audio, Interval frame, const tx::BandFilter* band);

// paprDb's own check: a smoothly ramped in-band tone has a constant envelope, so any interval of
// it reads 0 dB, cut at a crest or at a zero crossing. 0 when it holds, else 1 (printed).
int selfTest();

}  // namespace ultra::peakprobe
