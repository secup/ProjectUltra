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

- 16-FSK (`fsk16Modulate`) sends 4 coded bits per symbol (MSB first, Gray-mapped onto the tone
  index), one tone at a time at a constant envelope at the transmitter's peak: the full PEP
  carries data. Every tone completes whole cycles in a symbol, so the phase is continuous with no
  state.
- DPSK sends 1 (DBPSK) or 2 (DQPSK, Gray) coded bits per carrier per symbol as phase increments
  over the previous symbol; the reference symbol's phases are a fixed low-crest set. The carriers
  sum, so the peak is set by `tx`'s peak control, not here.

### Demodulators

Input: the frame's analytic signal (`dsp::AnalyticFilter`), the symbol grid (first sample and
stride: the stride carries the sound-card drift from `ClockTracker`) and the CFO. Each symbol is
mixed by -CFO and read by one FFT.

- **Noise.** sigma^2 per bin is the mean energy of the noise bins (between tones or carriers, in
  the waveform's band): orthogonal, so no signal leaks into them.
- **16-FSK soft bits.** Per symbol the tone energies e_i. The signal-bearing bin is Y = h + n
  with h a Rician path (a line of power a2 and scatter), so |Y|^2 has mean a2 + v with
  v = scatter + sigma^2. Each tone's log-likelihood ratio against noise alone is
  e (1/sigma^2 - 1/v) + ln I0(2 sqrt(a2 e) / v): the AWGN metric (ln I0, scatter 0) and the
  Rayleigh metric (square-law, a2 = 0) are its two ends. The frame gives a2 and v without
  decisions: each symbol's total energy holds its signal bin and 15 bins of noise alone, so the
  signal bin's mean is mean(total) - 15 sigma^2 and its variance var(total) - 15 sigma^4, and
  mean = a2 + v, variance = 2 a2 v + v^2. Bit LLRs marginalise the 16 tones exactly
  (log-sum-exp). (The square-law metric alone, as first proposed here, overstates AWGN's soft
  bits: at -12 dB Es/N0 is 6 dB and ln I0(x) is nearly x, not x^2 / 4.) The FFT's float rounding
  floors sigma^2, so a noiseless frame still gives finite soft bits; digital silence gives none.
- **DPSK soft bits.** Per carrier z = y_n conj(y_{n-1}). With per-carrier signal energy E_c
  (mean |y|^2 - sigma^2 over the frame) and Var(z) ~ 2 sigma^2 E_c + sigma^4, Re and Im of z
  (rotated by pi/4 for DQPSK) are Gaussian about +-E_c (+-E_c / sqrt 2): LLR = 2 m x / s^2 per
  axis. Per carrier, so a carrier in a fade weighs less.
- **Residual CFO (DPSK).** The chirp's phantom leaves up to ~5 Hz, which turns a symbol by up to
  0.67 rad: too much for DQPSK. The demodulator estimates it decision-free from z^M (M = 2 or 4,
  every carrier and symbol of the frame) and removes it before the soft bits.

### Measured (16-FSK)

Through the simulator's path and receiver, with analytic filters at both ends (`tests/phy`):

| SNR (3 kHz) | Es/N0 | Bit errors | Noncoherent 16-FSK theory |
| --- | --- | --- | --- |
| -14 dB | 4.1 dB | 0.273 | 0.276 |
| -12 dB | 6.1 dB | 0.169 | 0.173 |
| -10 dB | 8.1 dB | 0.070 | 0.073 |

The soft bits predict their own error rate within 10 % on AWGN. On ITU Good they are calibrated
at small |L| but up to a few times overconfident between |L| = 2 and 7: one law for the frame
cannot see which tones the two-path channel has faded. Per-tone laws (each tone carries about a
sixteenth of the symbols) are the next step if the coded floor on Good needs them; the M2 gate
decides.

### Frame measurements

Every demodulated frame reports its SNR on the channel scale (PEP over noise in 3 kHz) from the
symbols the decoder confirmed (data-aided, rx passes them back), and an EVM-type quality from the
soft bits. The SNR of each waveform has a truth test on the sim (SPEC, Truth).

### Tests (M2)

Bit error rate against theory on AWGN for 16-FSK (noncoherent orthogonal) and DBPSK/DQPSK
(differential); LLR calibration (the mean of tanh(L/2) against the observed bit agreement); SNR
truth from -12 to 30 dB; residual CFO within its bound; chunk-free (frame-level) determinism.
