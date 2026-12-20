#pragma once

// The received dual chirp's level: the channel SNR's one scale. The chirp leaves at the sender's
// PEP with a constant envelope, so its power over the noise in 3 kHz is the channel SNR whatever
// modulation follows it (docs/design/sync.md).

#include <cstddef>
#include <span>

#include "dsp/fft.hpp"
#include "sync/chirp.hpp"

namespace ultra::sync {

// Where a received chirp lies in an analytic span: its first sweep's first sample, its CFO, and
// its sweep order.
struct ChirpPlace {
    double start;
    double cfo_hz;
    ChirpOrder order;
};

// The squared envelope of the received chirp, |A|^2, at `place`. Each sweep is projected on its
// known waveform in blocks short against the coherence time, so a fading chirp is measured at its
// mean power; the noise's share of each projection (noise_per_sample: the complex noise variance)
// is removed.
double chirpPower(std::span<const dsp::Complex> analytic, const ChirpPlace& place,
                  const ChirpGeometry& geometry, double noise_per_sample);

// The channel's noise in the chirp's band, read in the silence after each sweep: kGapBlockSamples
// FFT blocks from kGapGuardSamples after the sweep ends (its multipath and the analytic filter's
// tails) to kGapGuardSamples before the gap ends (a payload may fade in there), the bins of the
// chirp's band as received. Returns it as the complex noise variance per sample a white noise of
// that density has (an FFT bin of N samples holds N times it), 0 when the span holds no block.
// No transmitted signal reaches these bins, so a frame's own distortion never reads as noise.
double chirpGapNoise(std::span<const dsp::Complex> analytic, const ChirpPlace& place,
                     const ChirpGeometry& geometry);

// The block a chirp's power is projected over: the full wideband chirp's kGapBlockSamples (21 ms,
// short against a 1 Hz Doppler's coherence time), shortened in proportion to a faster sweep. A
// path the design delay late (2 ms) shows as a tone the sweep's rate times that delay off, so it
// then turns no further over a block than on the full wideband chirp (9.6 Hz over 21 ms, 88 % of
// its power kept): 256 samples for the short chirp, 1024 for the full and 500 Hz chirps.
std::size_t chirpProjectionSamples(const ChirpGeometry& geometry);

inline constexpr std::size_t kGapGuardSamples = 1024;
inline constexpr std::size_t kGapBlockSamples = 1024;
// Every chirp's gap holds at least one block between its guards, or it has no SNR reading.
inline constexpr std::size_t kMinGapSamples = 2 * kGapGuardSamples + kGapBlockSamples;

// The channel SNR the received chirp at `place` reads, in dB on the one scale (PEP over the noise
// in 3 kHz): chirpPower over chirpGapNoise. NaN when the span holds no gap block (no noise
// reading); -inf when the chirp shows no power above its noise; +inf over a gap of exact digital
// silence. Every receiver's channel_snr_db.
double chirpChannelSnrDb(std::span<const dsp::Complex> analytic, const ChirpPlace& place,
                         const ChirpGeometry& geometry);

// The channel SNR reading's standard deviation relative to the truth, at a true channel SNR `snr`
// (a power ratio) on AWGN, the whole chirp heard: chirpPower over chirpGapNoise, from their own
// laws (docs/design/sync.md, The chirp's level). Each block's projection carries the noise's cross
// term and the noise's own power; the gap reading has 1 / D relative variance on its D bins, and
// enters twice, as the divisor and as the noise share removed from each projection.
double chirpSnrReadingSigma(const ChirpGeometry& geometry, double snr);

}  // namespace ultra::sync
