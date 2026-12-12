# phy

## Purpose

The waveforms: geometry, modulator, demodulator, channel estimate, equaliser, soft bits and
frame measurements. `fsk16` and `dpsk` (the robust waveform, M2), `ofdm` (M4). It holds no
session state and never decides what to send.

## Robust waveform (M2)

A robust frame is [dual chirp][data symbols]: the chirp (`sync`) gives timing and CFO, so there
are no training symbols. DPSK's first data symbol is its phase reference.

### Geometry

Symbols are 1024 samples (46.875 baud). Every tone and carrier sits on a bin of the symbol's
1024-point FFT, so one FFT per symbol reads them all, and the bins between them read the noise:

- **16-FSK:** tone i on bin 10 + 3i (468.75 + 140.625 i Hz, i = 0..15; 469-2578 Hz). Spacing 3
  bins: orthogonal for any phase, and two noise bins between neighbours. (v1 spaced them 2.84
  bins, so neighbours leaked into each other.)
- **DPSK:** carrier c on bin 11 + 6c (515.6 + 281.25 c Hz, c = 0..7; centred on 1500 Hz).
  Spacing 6 bins: orthogonal, five noise bins between neighbours. (v1 spaced them 6.1 bins.)

### Modulators

- 16-FSK sends 4 coded bits per symbol (MSB first, Gray-mapped onto the tone index), one tone at
  a time, continuous phase, constant envelope at the transmitter's peak: the full PEP carries
  data.
- DPSK sends 1 (DBPSK) or 2 (DQPSK, Gray) coded bits per carrier per symbol as phase increments
  over the previous symbol; the reference symbol's phases are a fixed low-crest set. The carriers
  sum, so the peak is set by `tx`'s peak control, not here.

### Demodulators

Input: the frame's analytic signal (`dsp::AnalyticFilter`), the symbol grid (first sample and
stride: the stride carries the sound-card drift from `ClockTracker`) and the CFO. Each symbol is
mixed by -CFO and read by one FFT.

- **Noise.** sigma^2 per bin is the mean energy of the noise bins (between tones or carriers, in
  the waveform's band): orthogonal, so no signal leaks into them.
- **16-FSK soft bits.** Per symbol the tone energies e_i. The metric is square-law: with mean
  signal energy W per symbol, ln p(e | tone i) = e_i W / (sigma^2 (sigma^2 + W)) + const. It is
  optimal on Rayleigh fading, and on AWGN at the SNRs 16-FSK runs at (ln I0(x) ~ x^2 / 4) it is
  the exact metric too. W is the mean over the frame of (sum of e_i - 16 sigma^2), which is
  unbiased at any SNR. Bit LLRs marginalise the 16 hypotheses exactly (log-sum-exp).
- **DPSK soft bits.** Per carrier z = y_n conj(y_{n-1}). With per-carrier signal energy E_c
  (mean |y|^2 - sigma^2 over the frame) and Var(z) ~ 2 sigma^2 E_c + sigma^4, Re and Im of z
  (rotated by pi/4 for DQPSK) are Gaussian about +-E_c (+-E_c / sqrt 2): LLR = 2 m x / s^2 per
  axis. Per carrier, so a carrier in a fade weighs less.
- **Residual CFO (DPSK).** The chirp's phantom leaves up to ~5 Hz, which turns a symbol by up to
  0.67 rad: too much for DQPSK. The demodulator estimates it decision-free from z^M (M = 2 or 4,
  every carrier and symbol of the frame) and removes it before the soft bits.

### Frame measurements

Every demodulated frame reports its SNR on the channel scale (PEP over noise in 3 kHz) from the
symbols the decoder confirmed (data-aided, rx passes them back), and an EVM-type quality from the
soft bits. The SNR of each waveform has a truth test on the sim (SPEC, Truth).

### Tests (M2)

Bit error rate against theory on AWGN for 16-FSK (noncoherent orthogonal) and DBPSK/DQPSK
(differential); LLR calibration (the mean of tanh(L/2) against the observed bit agreement); SNR
truth from -12 to 30 dB; residual CFO within its bound; chunk-free (frame-level) determinism.
