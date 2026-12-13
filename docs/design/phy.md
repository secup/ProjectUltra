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

`ResidualCfo` says what DPSK does with its z^M reading: `Significant` (the default) removes it
only when it stands out of its noise, `Remove` whenever there are symbols to read, `Keep` never.
`FrameQuality` reports the reading (`residual_estimate_hz`) and what was removed
(`residual_cfo_hz`). Significant is two tests at 0.27 % each (the convention
`sync::ClockTracker` uses for its drift):

- **Rayleigh:** |sum w e^(ja)|^2 > -ln(0.0027) sum w^2. On random angles |sum|^2 / sum w^2 is
  Exp(1); below the bound the phasor is no stronger than noise's and the normal law of its angle
  does not hold.
- **3 standard errors:** the angle's (delta method) is sqrt(sum w^2 sin^2(a - angle)) / |sum|,
  with sum w^2 sin^2(a - angle) = (sum w^2 - Re(e^(-2j angle) sum w^2 e^(2ja))) / 2.

On a frame the chirp read exactly, the reading is applied on none of 120 frames at Es/N0 -2 to
2 dB (40 of 40 before). Bit errors, 200 frames of 81 symbols, the chirp's CFO given exactly or 2-4
Hz off (the multipath phantom):

| | Es/N0 | CFO off | Remove | Significant | Keep |
| --- | --- | --- | --- | --- | --- |
| DQPSK | -1 dB | 2 Hz | 0.3269 | 0.3119 | |
| DQPSK | 0 dB | 4 Hz | 0.3162 | 0.3091 | |
| DQPSK | 1 dB | 0 | 0.2596 | 0.2365 | 0.2365 |
| DQPSK | 1 dB | 2 Hz | 0.2646 | 0.2491 | |
| DQPSK | 3 dB | 0 | 0.1785 | 0.1658 | 0.1658 |
| DQPSK | 3 dB | 4 Hz | 0.2016 | 0.2271 | 0.2277 |
| DQPSK | 5 dB | 2 Hz | 0.1022 | 0.1130 | 0.1225 |
| DBPSK | 0 dB | 2 Hz | 0.1871 | 0.1911 | 0.1956 |

Significant wins wherever the reading is weak, the phantom's frames at Es/N0 -1 to 1 dB
included; it loses at 3-5 dB with a 2-4 Hz phantom, where a weak reading is right more often
than not. Neither is right alone, so the CRC decides: rx reads a refused DPSK frame once more at
the other CFO (docs/design/rx.md, Recovery), and single frames decode exactly as when the
residual was always removed, on AWGN, ITU Good, Moderate and Poor at their floors. What the
significant reading buys is the copy rx holds: held at a residual that was noise, two copies of
a DQPSK burst at -5 dB joined 34 of 48 members, 48 held at the chirp's CFO (rx.md).

**Open: a frame faded or interfered in part.** Each carrier's Rician law is fitted over the whole
frame, so symbols in a stretch of noise (an impulse, a sub-frame fade) get soft bits as confident
as the rest. A DQPSK burst sent twice at 10 dB, complementary 70 % of every member silenced
(1152 air bits left together for 480), did not decode joined. A per-symbol reliability (the
symbol's energy against the law) would mark them; on the ITU channels the frames decode as
measured above.

### Tests (M2)

Bit error rate against theory on AWGN for 16-FSK (noncoherent orthogonal) and DBPSK/DQPSK
(differential); LLR calibration (the mean of tanh(L/2) against the observed bit agreement, DBPSK
over 40 frames: over 10 it read 1.19 against its 1.2 bound before this change, sampling); SNR
truth from -12 to 30 dB; residual CFO within its bound; on a frame the chirp read exactly no
residual applied at -2 to 2 dB (at most 1 of 40 per point); a weak 4 Hz residual at 3 dB read and,
removed when asked, beating the significant reading's BER; chunk-free (frame-level) determinism; a
frame cut halfway by digital silence gives the whole frame's soft bits and carrier ratio on its
heard half (within 10 %) and none after. The tone ACK (`tests/phy/test_ack_tone.cpp`): its sync is a
Costas array (distinct tones, every displacement between two of its symbols distinct); an ACK is
its sync's tones, then its bits exactly as `fsk16Modulate` sends them, `ackSamples` long.

## Tone ACK (M3)

The receiver's answer to a burst, `phy/ack_tone.hpp`. wire seals the ACK word into a 56-bit block
(32 content bits and a CRC-24 under the call's ACK key, `wire::ackKey(pairKey(the ACK's sender, the
burst's sender), the call's seq)`: under the bare pair key every ACK fails), fec turbo-codes it to
240 bits (rate 7/30), and
the ACK goes on the air as a 12-symbol sync, then 60 data symbols, all 16-FSK at the transmitter's
peak: 72 symbols, 1.54 s. (v1's tone ACK took 6.8 s at -10 dB.) 16-FSK because an ACK must
arrive whenever the data did: it is the robust waveform's bottom rung, at a constant envelope at
the full PEP.

- **No chirp.** The sender knows when the ACK may start (link: within 1.5 s after the burst's
  end, the receiver's announced deaf-after and the guard) and the session's CFO, so the ACK needs
  timing only. The sync is 12 tones on a Costas array: Welch's for the prime 17 and root 3 (tone
  k = 3^(k+1) mod 17, less one), cut to 12 columns. Shifted by any number of symbols and tones, it
  meets its own tones on at most one symbol, so neither a mistimed search nor the ACK's own data
  can pass for it. The data symbols are `fsk16Modulate`'s; `fsk16AppendTone` writes one tone, so
  the sync and the data share one modulator.
- **Measured** with `tools/ack_probe` (docs/design/tools.md): phy's tones through sim's
  peak-limited transmitter, path and receiver into `rx::AckReceiver`, each ACK at a uniform start
  in its 1.5 s window, a 3 Hz dial, the window told the CFO 0.15 Hz off on AWGN and 0.8 Hz on ITU
  Good; 400 ACKs per cell, seeds 1-400, Release, the revision this section was committed with
  (#109). FER (95 % Wilson interval):

| SNR dB (AWGN) | -14 | -13 | -12 | -11 | -10 |
| --- | ---: | ---: | ---: | ---: | ---: |
| FER | 84 % (80-88) | 37 % (32-42) | 5.0 % (3.3-7.6) | 0 (0-1.0) | 0 (0-1.0) |

| SNR dB (Good) | -10 | -8 | -6 | -4 | -2 | +2 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| FER | 30 % (25-34) | 15 % (12-19) | 7.0 % (4.9-9.9) | 2.8 % (1.5-4.9) | 1.0 % (0.4-2.5) | 0.5 % (0.1-1.8) |

  `ack_probe fer --snr-db -14,-13,-12,-11,-10 --dial-hz 3 --cfo-error-hz 0.15 --trials 400
  --seed 1 --jobs 8`, and `--snr-db -10,-8,-6,-4,-2,2 --fading good --cfo-error-hz 0.8`. The
  waterfall is steep: seeds 1001-1400 read 3.0 % (1.7-5.2) at -12 dB, and the CFO error does not
  matter (none: 4.8 % at -12). On Good the remainder is fading outage: a Doppler of 0.1 Hz holds
  the whole ACK inside one fade, sync and data alike, and only ARQ covers that.
- **Why this size.** A scratch design study (not kept) compared shorter words: 12 + 56/192
  (1.28 s) and 8 + 48/176 (1.11 s) lost about 10 % at -12 dB AWGN where 56/240 lost 2 %, and
  four Hamming (15,11) copies of 60 bits, with the timing given, lost 15 % at -12 dB AWGN and kept
  a floor on Good (2.7 % at +2 dB) where turbo has none.
- **False ACKs: the CRC alone guards.** The search always decodes its best timing (rx), so every
  turn decodes something, and a strong 16-FSK station on the frequency passes any threshold
  (its sync statistic 600-1800, noise's at most 42 in 20,000 windows). The false ACK per turn is
  measured directly, averaged over the keys (`ack_probe noise --trials 20000 --seed 1 --jobs 4`;
  tools.md): a window whose candidate blocks have D distinct accepting seeds is accepted under
  exactly D of the 2^24 keys. On noise the decoder offers 9.7 blocks per window (7.83 distinct
  seeds, at most 16, its iteration limit). 37 % of windows offer none: the frame's fitted signal
  power is 0, its soft bits are all 0, and the decoder has nothing to try. So the false ACK per
  turn is 4.67e-7 (standard error 0.6 %), under the iteration bound 16 x 2^-24 = 9.5e-7. The same
  windows under narrower checks give D / 2^b at b = 6, 8, 10 of 7.08, 7.60 and 7.76 seeds: seeds
  collide in a narrow check as random words do. A CRC-16 would give about 1.2e-4, against link's
  target of 1e-5.
