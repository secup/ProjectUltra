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
- DPSK (`dpskModulate`) sends 1 (DBPSK) or 2 (DQPSK) coded bits per carrier per symbol as
  phase steps over the previous symbol: DBPSK steps 0 or pi; DQPSK steps at odd multiples of
  pi/4, Gray-labelled (first bit: the sign of the step's sine; second: of its cosine). The
  reference symbol carries Newman's phases pi c^2 / 8, a low crest. The carriers sum, so the peak
  is set by `tx`'s peak control, not here. There is no guard interval: ITU Poor's 2 ms is 9 % of a
  symbol, measured below.
- `robustModulate(modulation, air, air_bits, amplitude, audio)` (`phy/robust.hpp`) is either, on
  fec's codeword bytes: `tx`'s frame before its peak control, and `rx`'s copy of a decoded frame,
  which times it for the drift model (docs/design/rx.md, Drift).

### Demodulators

Input: the frame's analytic signal (`dsp::AnalyticFilter`), the symbol grid (first sample and
stride: the stride carries the sound-card drift, `RobustRead::stride`, 1024 at the session's clock
ratio) and the CFO. Each symbol is
mixed by -CFO and read by one FFT.

- **Noise.** sigma^2 per bin is the mean energy of the noise bins (between tones or carriers, in
  the waveform's band): orthogonal, so no signal leaks into them.
- **One Rician law per frame, one power per bin** (`phy/soft_bits.hpp`). A signal-bearing bin is
  Y = h + n with h a Rician path, a line of power a2 and scatter: |Y|^2 has mean a2 + v and
  variance 2 a2 v + v^2, v = scatter + sigma^2. AWGN is scatter 0; Rayleigh fading is a2 = 0. Each
  bin keeps its own power P = mean - sigma^2 (two paths fade each frequency differently) and all
  share one line fraction rho, the channel's character (its Doppler is the same at every
  frequency): a2 = rho P, v = (1 - rho) P + sigma^2. Summed over the bins, variance =
  (1 - rho^2) P^2 + 2 P sigma^2 + sigma^4 gives rho in closed form, without decisions. (A law per
  DPSK carrier from its own 82 symbols read the variance too noisily: soft bits 25 % too
  cautious.) The FFT's float rounding floors sigma^2, so a noiseless frame still gives finite soft
  bits; digital silence gives none.
- **Unheard symbols** (`heardSymbol`). A symbol whose samples are all exactly zero was not heard:
  digital silence, such as a receiver fed zeros while its own station is keyed. It gives no soft
  bits and enters none of the frame's statistics (noise, signal, law), so a frame cut by silence
  reads as its heard part alone. Counted in, the zeros diluted the noise: the heard half of a DBPSK
  frame cut in two gave soft bits 55 % too confident and a carrier ratio 3.3 dB high (16-FSK 19 %).
- **16-FSK soft bits.** Per symbol the tone energies e_i. Each tone's log-likelihood ratio against
  noise alone is e (1/sigma^2 - 1/v) + ln I0(2 sqrt(a2 e) / v): AWGN's ln I0 metric and
  Rayleigh's square law are its two ends. The law comes from the symbols' total energies, each
  its signal bin and 15 bins of noise alone: the signal bin's mean is mean(total) - 15 sigma^2 and
  its variance var(total) - 15 sigma^4. Bit LLRs marginalise the 16 tones exactly (log-sum-exp).
  (The square-law metric alone, first proposed here, overstates AWGN's soft bits: at -12 dB Es/N0
  is 6 dB and ln I0(x) is nearly x, not x^2 / 4.)
- **DPSK soft bits.** Per carrier, the two-symbol likelihood of each step with h held over both
  symbols: q = y_prev + e^(-j step) y_now carries the signal coherently when the step is right, and
  ln p = |q|^2 s2 / (sigma^2 (sigma^2 + 2 s2)) + ln I0(2 sqrt(a2) |q| / (sigma^2 + 2 s2)), s2 the
  scatter. On AWGN this is the exact noncoherent DBPSK metric; on Rayleigh it is Re(z), the
  classic differential detector; for DQPSK it handles the four non-orthogonal steps exactly. Bit
  LLRs marginalise the steps. Per carrier, so a carrier in a fade weighs less.
- **Soft symbols** (`phy::SoftSymbols`). Each demodulator keeps its last frame's hypothesis
  metrics before they are marginalised (`symbols()`): per 16-FSK symbol the 16 tones', per DPSK
  carrier step the 2 or 4 steps'; `softBits` turns them into the bit LLRs. Two receptions of one
  frame, each with its own noise, combine by adding them: their likelihoods multiply (rx's joined
  receptions, docs/design/rx.md).
- **Residual CFO (DPSK).** The chirp's phantom leaves up to 5.8 Hz (ITU Poor), which turns a
  symbol by 0.78 rad: DBPSK would lose 3 dB and DQPSK fail. Every step is a multiple of 2 pi / M
  from the first, so z^M (z = y_now conj(y_prev)) turns by M times the residual rotation whatever
  was sent (Viterbi and Viterbi, |z| weighting). The frame is measured again at the corrected CFO.
  Unambiguous within pi / M per symbol: 11.7 Hz DBPSK, 5.9 Hz DQPSK.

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

### Measured (DPSK)

Per-carrier Es/N0 through the simulator (81-symbol frames, 7 Hz dial offset):

| | Eb/N0 | Bit errors | Theory | Soft bits predict |
| --- | --- | --- | --- | --- |
| DBPSK | 2 dB | 0.1021 | 0.1025 | 0.1087 |
| DBPSK | 4 dB | 0.0409 | 0.0406 | 0.0431 |
| DBPSK | 6 dB | 0.0094 | 0.0093 | 0.0102 |
| DQPSK | 6 dB | 0.0180 | 0.0172 | 0.0178 |
| DQPSK | 8 dB | 0.0042 | 0.0036 | 0.0039 |

The frame's own SNR reading equals the Es/N0 within 0.05 dB. A CFO 5.5 Hz off is read back
within 0.03 Hz at Es/N0 11 dB, and DQPSK still meets its error rate. DBPSK at Es/N0 10 dB: bit
errors 0.040 on ITU Good, 0.048 Moderate, 0.068 Poor (Rayleigh's 1 / (2 (1 + Es/N0)) is 0.045;
Poor adds its 9 % of inter-symbol interference), soft bits predicting 10-14 % fewer.

### Frame measurements

A demodulator reports its frame's noise per FFT bin, its signal per used bin (the carrier SNR)
and the residual CFO it removed (`FrameQuality`). The channel SNR on the one scale is not read
from the frame: the chirp before it leaves at the sender's PEP with a constant envelope, so rx
reads the chirp's power (`sync::chirpPower`) over this noise, whatever modulation follows
(docs/design/rx.md).

### When to remove the residual CFO

DPSK removes its z^M reading always. Bit errors at a per-carrier Es/N0, 200 frames of 81
symbols, the chirp's CFO given exactly or 2-4 Hz off; "gated" uses the reading only when it
stands out of the eight carriers' own readings by a Student t at 3 sigma:

| | Es/N0 | CFO off | Always | Gated |
| --- | --- | --- | --- | --- |
| DQPSK | 1 dB | 0 | 0.2568 | 0.2421 |
| DQPSK | 3 dB | 0 | 0.1769 | 0.1703 |
| DQPSK | 5 dB | 2 Hz | 0.1028 | 0.1182 |
| DQPSK | 3 dB | 4 Hz | 0.1989 | 0.2160 |
| DBPSK | 0 dB | 2 Hz | 0.1870 | 0.1963 |

Gating helps when the chirp is exact (AWGN) and costs when the chirp carries the multipath
phantom (up to 2.4 Hz on Moderate, 4.8 Hz on Poor), so neither is right alone. The decision is
the CRC's: `demodulate(..., ResidualCfo::Keep)` reads a frame at the given CFO, and rx retries a
refused DPSK frame that way (docs/design/rx.md, Recovery: about 1 dB on DQPSK's AWGN floor,
nothing lost on fading). The evidence's CFO reading at a low SNR is still noise anywhere in the
unambiguous range: a settle rule must weigh it.

### Tests (M2)

Bit error rate against theory on AWGN for 16-FSK (noncoherent orthogonal) and DBPSK/DQPSK
(differential); LLR calibration (the mean of tanh(L/2) against the observed bit agreement); SNR
truth from -12 to 30 dB; residual CFO within its bound; chunk-free (frame-level) determinism; a
frame cut halfway by digital silence gives the whole frame's soft bits and carrier ratio on its
heard half (within 10 %) and none after.
