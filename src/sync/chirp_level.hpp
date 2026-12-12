#pragma once

// The received dual chirp's level: the channel SNR's one scale. The chirp leaves at the sender's
// PEP with a constant envelope, so its power over the noise in 3 kHz is the channel SNR whatever
// modulation follows it (docs/design/sync.md).

#include <span>

#include "dsp/fft.hpp"
#include "sync/chirp.hpp"

namespace ultra::sync {

// The squared envelope of the received chirp, |A|^2, whose up sweep starts at `up_start` in the
// analytic span and arrives `cfo_hz` up. Each sweep is projected on its known waveform in blocks
// short against the coherence time, so a fading chirp is measured at its mean power; the noise's
// share of each projection (noise_per_sample: the complex noise variance) is removed.
double chirpPower(std::span<const dsp::Complex> analytic, double up_start, double cfo_hz,
                  const ChirpGeometry& geometry, double noise_per_sample);

}  // namespace ultra::sync
