#pragma once

// The dual-chirp multipath CFO phantom bound, computed from the chirp itself (INV-CFO-PHANTOM-001).
//
// A dual chirp measures CFO from the distance between its up- and down-chirp correlation peaks: a
// CFO shifts them kappa = fs x duration / sweep samples per Hz in opposite directions, so the
// reading is (peak_down - peak_up) / (2 kappa). On a two-path channel the matched filter's output is
// R(l) + g e^{j phi} R(l - tau) (R the chirp's autocorrelation): where its peak lands depends on
// the gain ratio g and phase phi, and the channel may move them between the up and the down chirp
// (a dominant-path switch). The phantom - a CFO reading the channel made - is bounded by the
// spread of the peak position over (g, phi) at the channel's delay (which holds over the dual
// chirp), worst over every delay the waveforms are specified for (tau <= 2 ms, ITU-R F.1487 Poor),
// over 2 kappa. No correlation floor: the tracker judges every reading the detector reports (a
// reading beyond the bound starts a CFO step, INV-CFO-007, at any correlation), and a floor of 0.5
// gives the same bound (a near-cancellation at a small delay moves the peak less than tau does).
//
// Not tau / (2 kappa): when the two paths' main lobes (fs / sweep samples wide) overlap, their sum
// peaks outside the paths' interval - by ~0.6 of a lobe on the 500 Hz chirps, whose lobe (96
// samples) is as wide as the design delay. On the production chirps (10 ms raised-cosine ramps):
// wideband 300-2700 Hz / 500 ms 4.90 Hz (tau / (2 kappa) 4.8), the 500 Hz OFDM chirp (500 ms) 1.40 Hz
// (1.0), the 500 Hz MC-DPSK chirp (1 s) 0.69 Hz (0.5); a sinc-pulse model without the ramps
// over-bounds (5.4 / 1.8 / 0.9).

#include <cstddef>

namespace ultra::sync {

struct ChirpConfig;

// The ITU-R F.1487 Poor design delay: the worst channel any waveform is specified for.
inline constexpr double kDesignMaxDelaySpreadS = 2.0e-3;

// Worst dual-chirp multipath CFO phantom (Hz) of `chirp` over two-path channels with delay
// <= max_delay_s. Computed once per chirp geometry (~10-60 ms) and cached; thread-safe. 0 for a chirp
// with no sweep, no samples, or shorter than the delay.
double chirpPhantomBoundHz(const ChirpConfig& chirp, double max_delay_s);
double chirpPhantomBoundHz(const ChirpConfig& chirp);

// The production wideband chirp's bound (ChirpConfig{}: 300 -> 2700 Hz in 500 ms).
float widebandChirpPhantomBoundHz();

}  // namespace ultra::sync
