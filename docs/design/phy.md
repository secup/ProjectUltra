# phy

## Purpose

The waveforms: geometry, modulator, demodulator, channel estimate, equaliser, soft bits and
frame measurements. `fsk16` and `dpsk` (the robust waveform, M2), `ofdm` (M4), and `spread`
(MSK-DSSS, rung 1's DATA modem). It holds no session state and never decides what to send.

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
- Each modem's entry's `modulate` (The robust-modem table, below; `robustModulate` is its
  shorthand) takes fec's codeword bytes: `tx`'s frame before its peak control, and `rx`'s copy of
  a decoded frame, which times it for the drift model (docs/design/rx.md, Drift).

### Demodulators

Input: the frame's analytic signal (`dsp::AnalyticFilter`), the symbol grid (first sample and
stride: the stride carries the sound-card drift, `RobustFrameRead::stride`, 1024 at the session's
clock ratio) and the CFO. Each symbol is mixed by -CFO and read by one FFT.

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
- **Soft bits given a prior** (`softBits` and `marginalise` with a prior; an empty prior is none,
  the same code): rx's iterative demapping (docs/design/rx.md, Decode). Each bit's extrinsic LLR:
  its group's hypotheses weighed by the a priori log-probabilities of their labels' other bits,
  never by the bit's own. Each other bit enters as its log-probability less the larger of its two,
  min(L, 0) for a 0 and min(-L, 0) for a 1 (L = ln P(0) - ln P(1)). That weight is exact, not an
  approximation: the subtracted constant is the same for every hypothesis and cancels in the ratio,
  and it costs no exp or log (a hypothesis's weight is a sum of these minima). The marginalisation
  over the hypotheses is unchanged: the same exact log-sum-exp as without a prior (the larger term
  plus log1p(exp(-|a - b|)), one exp and one log1p per hypothesis and bit), log-MAP, not max-log or
  min-sum. So the bit's own prior plus its extrinsic LLR is its exact posterior; a certain bit (L
  infinite) weighs 0 or -inf, ruling out the hypotheses it contradicts with no inf - inf and no
  clip; and a group of one bit reads the same under any prior (it has no other bits to learn
  from). Shared by every robust modulation through `SoftSymbols`.
- **Residual CFO (DPSK).** The chirp's phantom leaves up to 5.8 Hz (ITU Poor), which turns a
  symbol by 0.78 rad: DBPSK would lose 3 dB and DQPSK fail. Every step is a multiple of 2 pi / M
  from the first, so z^M (z = y_now conj(y_prev)) turns by M times the residual rotation whatever
  was sent (Viterbi and Viterbi, |z| weighting). The frame is measured again at the corrected CFO.
  Unambiguous within pi / M per symbol: 11.7 Hz DBPSK, 5.9 Hz DQPSK.

### The robust-modem table

One table holds the robust modems (`phy/robust.hpp`): `robustModems()`, one `RobustModem` entry
per robust modulation (16-FSK, DBPSK, DQPSK, and the spread modem: rung 1's DATA modem, Spread
robust modem below), in `phy::kRobustModulations`' order (`phy/robust_family.hpp`: what a station
keeps per modem, its read costs, is indexed by that row), and `robustModem(modulation)`. rx and tx pick a modem by the frame's
modulation and never branch on which one it is; a modulation's own branches stay inside its entry
(`fsk16_modem.cpp`, `dpsk_modem.cpp`, `spread_modem.cpp`). An entry gives:

- `air_bits(min_air_bits)`: the fewest whole symbols' air bits; `frame_samples(air_bits)`: the
  frame's samples, whole robust symbols (DPSK's reference symbol included);
- `modulate`: the frame's audio (Modulators, above);
- `low_hz`, `high_hz`: its tones' or carriers' centres, or for a single carrier its 99 % power
  band (the spread modem's MSK chips: 1.18 x 2000 chips/s about 1500 Hz, 320-2680 Hz);
- `shaped`: tx's clip rule's inputs (`ShapedEnvelope`), only for an envelope that is not
  constant. 16-FSK has none. DBPSK and DQPSK give the matched read (`dpskMatchedRead`: each
  symbol's carrier bins of the real frame, the reference first, linear: a carrier of amplitude A
  reads A N / 2), each cell's carrier frequency, and the one-pass demapper's information per coded
  bit against a cell's SINR on the matched read's scale (below);
- `decode` (`RobustDecodeShape`): `rereads`, whether a later pass can move its soft bits, and
  `residual_rule`, whether its read takes `ResidualCfo` (DPSK: rx reads a refused frame once more
  at the other CFO, rx.md, Recovery: the chirp's CFO; 16-FSK and the spread modem have no such
  choice, the spread read searches its residual itself);
- `make_reader(air_bits)`: a `RobustReader` for frames of that size, built once and reused:
  `read` (the frame's soft bits and `FrameQuality` at a `RobustFrameRead`: first sample, CFO,
  residual rule, stride, and the spans a read that searches may search: the chirp's timing lock
  error, its phantom CFO, the cards' drift), `reread` (a later pass's soft bits from the decoder's
  a-posteriori LLRs and the soft bits it decoded; false, the soft bits untouched, when the frame
  has no use for them; a function of those inputs and the frame's read alone, whatever pass came
  between), `symbols` (the last read's hypothesis metrics, for copy combining) and `tailSamples`
  (how far past the frame's last sample a read at those spans reaches: 0 for 16-FSK and DPSK, the
  spread search's reach for it; rx reads only once the tail has arrived, so a read never depends
  on how the audio came).

16-FSK and DPSK reread their own symbols the same way (`SymbolReread`, a `Rereader`): each air
bit's extrinsic LLR (its a-posteriori LLR less the soft bit the decoder read), times
kExtrinsicScale (0.5, rx.md, Decode), is the prior of `softBits` (Soft bits given a prior, above).
A group of one bit reads the same under any prior, so DBPSK's entry does not reread. rx rereads
joined receptions (rx.md, Recovery) through a `SymbolReread` bound to their summed metrics. Each
reread is reserved for its frame's air bits when it is built: no pass allocates.

DPSK's information curve is measured, not derived: DATA frames (1920 air bits) of random bits on
AWGN at each cell SINR from -10 to 15 dB by 1 dB, read by `DpskDemodulator` at the exact CFO (its
noise and law estimated from the frame, as rx reads it), 40 frames a point (standard error under
0.003), information 1 - E[log2(1 + e^(-sL))] per bit; `dpsk_modem.cpp` holds the table. Linear in
dB between points, proportional to the SINR below them, the last point above: information is full
by 11 dB (DBPSK) and 15 dB (DQPSK), measured on to 25 dB. At 0 dB, 0.42 and 0.22 bit.

DPSK's decode thresholds are on the same scale (`tests/robust_awgn_thresholds.hpp`, beside OFDM's):
the cell SINR where one pass's frame error rate crosses 50 %, for each frame tx keys on DPSK.
DBPSK's are the control frames (`tx::controlCode`: 160 information bits in 648 air bits, 320 in
1296); no session keys DBPSK yet (a caller opens on 16-FSK, an answer takes the call's modulation).
DQPSK's is the rung-3 DATA frame (480 in 1920). Unclipped frames (no peak control, the clip rule's
reference), read by `DpskDemodulator` at the exact CFO and timing as the curve's frames are
(`tests/phy/dpsk_trial.hpp`, one helper for both), decoded once against the block sent. Seeds
62601-63000 at every level, 0.05 dB steps over +-0.5 dB around a locator's point (100 seeds, 0.5 dB
grid), linear interpolation between the two levels that straddle 50 % (logit agrees within 0.0001
dB), 95 % intervals the central 95 % of 20,000 whole-seed bootstrap draws, build a36c1cfb:

| frame | 50 % (dB) | 95 % interval | 10 % (dB) | information at 50 % | rate | gap |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| DBPSK control, 648 air bits | -1.1800 | -1.2412 to -1.1208 | above -0.75 | 0.312 | 0.247 | 0.81 dB |
| DBPSK control, 1296 air bits | -1.2063 | -1.2475 to -1.1667 | -0.76 | 0.310 | 0.247 | 0.79 dB |
| DQPSK DATA, 1920 air bits | 1.1244 | 1.0980 to 1.1488 | 1.52 | 0.307 | 0.250 | 0.77 dB |

- The information is the curve's at the 50 % point, the gap the distance from the SINR where the
  curve gives the code's rate: no frame decodes where the information is under the rate
  (`eachDpskThresholdClearsItsRatesInformation`), and the same code family keeps the same gap on
  both modulations.
- The waterfalls are shallower than OFDM's: 50 % to 10 % in about 0.45 dB (DBPSK 1296, DQPSK), more
  for the short frame.
- The measuring build re-measures them (`theDpskThresholdsHoldOnTheirSeeds`, 24 s): on the same
  seeds at least half the frames fail at an interval's low end (216-218 of 400) and at most half at
  its high end (180-186), so a point that leaves its interval fails it (DQPSK's moved up 0.06 dB:
  181 at its low end).
- The raw outcomes (per level, one digit per seed) are kept off the repository with their SHA-256
  (648: f10609a5..., 1296: aafcf02a..., DQPSK: 6fc4a82f...).

The entry is the descriptor agreed for the spread modem (#241). `RobustFrameRead`'s spans,
`tailSamples` and `residual_rule` came with the spread entry; `read_scales_with_drift` did not: no
consumer reads it (the read's cost at each span is measured, Spread robust modem: Decode cost).
tx's peak control does not read `low_hz`, `high_hz` or `shaped` yet (its clip ratios are
unchanged). `robustAirBits`, `robustBitsPerSymbol`, `robustSymbols` and `robustModulate` are
shorthands for an entry's sizes and modulator (tx's frames).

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

Open, measured, not yet explained or fixed: DQPSK's soft bits are overconfident through the whole
chain (tx's peak control at the 1.2 clip, then rx's reading). Over a burst of four DQPSK R1/4
members at -8 to -4 dB AWGN (37 Hz dial), S / M against each decoded codeword (S = sum t,
M = sum t^2, t = tanh(L / 2) signed by the codeword's bit) reads 0.89-0.98 across the members,
one member 0.89-0.91 at every level, where calibrated soft bits give 1. Their information
(`bitInformation`) over-reads with them: that member reads 0.389 bits a coded bit at -4 dB and is
refused where another decodes at 0.361. It costs rx's copy proof its margin (S must clear
f M + kMatchZ sqrt(M), docs/design/rx.md) and rate's decode odds, which read the information.
The table above (no peak control) predicts within 10 %; the clip's distortion, which follows the
symbol, is one candidate.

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
The table (`tests/phy/test_robust.cpp`): each robust modulation once; each frame the length its
entry says, in its band; a reread that moves the soft bits exactly when the entry says it can
(DBPSK refused, its soft bits untouched); a reread on its reserved size never allocates.
`tests/phy/test_dpsk_shaped.cpp`: only DPSK declares `shaped`; a clean DBPSK frame's matched read
gives every cell A N / 2 at its carrier's frequency and each carrier's step the bit it carries;
the information curve is 0 without signal, rising, at most one bit; measured again on other
frames at every fifth point it agrees within four standard errors and 0.008.
`tests/phy/test_dpsk_thresholds.cpp`: each held threshold is one shaped frame, inside its interval,
its information over its rate, and re-measured in the measuring build (above). Golden
frames (`tests/phy/test_robust_golden.cpp`, written before the table): each robust rung's DATA
frame (rung 1's on the spread modem, 16-FSK R1/2, DQPSK R1/4) and a DBPSK control frame, its audio
by its length and three sums (total, energy, and a
fixed pseudorandom-signed total that a changed tone, phase or time shift moves) within 2^-23 of
their magnitudes, and its soft bits on a fixed noisy frame by sums within 1e-5 of their
magnitudes (float FFTs and the platform's exp and log; the spread read's sums moved by under 4e-6
over 16 hearings with every sample moved by 1e-5, so no choice in its search flips on a
platform's rounding). Not bit for bit: where DPSK's carriers
cancel exactly (Newman's phases, every 64th sample) a float sample keeps the double sum's
rounding residue, 1e-16 to 1e-15, the last bits of the platform's cos, which MSVC's differ in.
Soft bits given a prior (`tests/phy/test_soft_bits_prior.cpp`, 16-FSK's labels, random metrics
and priors): extrinsic plus own prior equals the brute-force posterior; a bit's own prior never
moves its LLR while the others' do; no prior (zeros) reads as `marginalise` and a one-bit group
exactly so under any prior; three certain bits leave the fourth the log ratio of the two tones they
allow, finite; `softBits` gives each group its own priors. Ignoring the prior in `marginalise`
fails the posterior, own-prior and certain-bit tests (Mac); giving every group the first group's
priors fails the per-group one.

## Spread robust modem (rungs 1 and 2's DATA modem)

`phy/spread.hpp`. MSK-DSSS: a coherent, constant-envelope robust modem. Each coded bit is BPSK
spread over 8 MSK chips, and one slot in 8 is a known pilot. The receiver finds the paths, the
residual CFO and the cards' drift on the pilots. It combines up to three paths on a smoothed
channel estimate, then reads the frame again with the decoder's soft output as evidence.

**Status.** Rung 1's DATA modem: `kRungs[0]` is `{1, Waveform::Spread, Modulation::Spread, R3/14}`
(base/rung.hpp), the 480-bit block in 2240 air bits, 160 blocks in 10.24 s, 16-FSK R1/4's airtime.
The owner switched rung 1 to it on the R1 comparison's verdict (R1 verdict, below). rx reads it
through the table alone, tx keys it as any robust frame (the dual chirp, then the frame), a
Connect's waveform mask carries its bit (`robustWaveformMask`), and a station's read costs have
its row (rx.md, Decode costs per modem). Rung 2's too: `kRungs[1]` is
`{2, Waveform::Spread, Modulation::Spread, R3/7}`, the block in 1120 air bits, 80 blocks in 5.12 s,
16-FSK R1/2's airtime (Rung 2 on the spread modem, below; it merges on the R2 comparison's
verdict). 16-FSK's DATA shapes are gone. 16-FSK stays where it is used: every control frame a call
sends (a caller opens on 16-FSK and an answer takes the call's modulation, session) and the tone
ACK's tones (`phy/ack_tone`, rx's ACK receiver). DQPSK stays rung 3.

**SPEC.** SPEC, What v2 leaves behind, retires v1's single-carrier PSK modem. MSK-DSSS is a
single-carrier offset-QPSK chip train with a constant envelope; the owner's switch allows it, and
SPEC says so (the same change).

It is also not the retired decision-directed tracker. Its later passes take the turbo decoder's
soft posterior (after the code, with CRC-checked acceptance only), the same evidence as the OFDM
data-aided estimate (Channel estimate, Data-aided estimate), not hard symbol decisions.

### R1 verdict: why rung 1 is the spread modem's

The R1 comparison put 16-FSK R1/4 (rung 1 then) and the spread modem's 2240-bit frame through the
same station on the same frames: `robust_fer` at ddcbb5d7 (the measurement; sha256 a4ee77b4...e6a9),
`tools/ofdm_fer/paired_outcomes.py --arms fsk16 spread --by tx --fer F --exact` at 6ec79d2f (the
analysis; fading also `--joint good,moderate,poor`). Seeds 67801-68300, 500 frames a point, the
same seeds in both arms; the bootstrap 10,000 whole-seed draws from SplitMix64 state 68801, ranks
250 and 9,750: each interval is nominal 95 %, selection-dependent and not simultaneous. S10 / S50
are the channel SNRs (dB, PEP over noise in 3 kHz) where FER crosses 10 % / 50 % (logit crossing);
Delta = 16-FSK - spread, positive where spread needs less SNR.

Grids: AWGN, the IF tilts, the clocks and the dial -17 to -13 dB by 0.5 (the tilts and the clocks
rescued upward to -12.5 to -11 dB, both arms); ITU Good -15 to -7 by 1; Moderate and Poor -14 to -2 by 1. A
tilt is `--if-filter 300,2700,150,-6` or `...,6`. Stage 1 and those four upward rescues (the same
seeds); no stage 2, since no stage-1 interval held a rule boundary.

| Condition | 16-FSK S10 | spread S10 | Delta10 [95 %] | 16-FSK S50 | spread S50 | Delta50 [95 %] |
| --- | ---: | ---: | --- | ---: | ---: | --- |
| AWGN | -13.38 | -15.85 | +2.48 [2.41, 2.55] | -13.64 | -16.38 | +2.74 [2.69, 2.79] |
| IF tilt -6 dB | -12.18 | -15.87 | +3.69 [3.61, 3.77] | -12.53 | -16.37 | +3.83 [3.79, 3.88] |
| IF tilt +6 dB | -12.28 | -15.79 | +3.51 [3.42, 3.59] | -12.58 | -16.31 | +3.73 [3.68, 3.78] |
| clock +250 ppm | -12.87 | -15.78 | +2.92 [2.84, 2.99] | -13.11 | -16.33 | +3.22 [3.17, 3.27] |
| clock -250 ppm | -12.85 | -15.91 | +3.07 [2.99, 3.14] | -13.12 | -16.41 | +3.29 [3.24, 3.34] |
| dial +60 Hz | -13.36 | -15.86 | +2.51 [2.43, 2.58] | -13.65 | -16.39 | +2.73 [2.69, 2.78] |
| ITU Good | -9.42 | -10.46 | +1.04 [0.77, 1.32] | -12.34 | -13.92 | +1.58 [1.39, 1.77] |
| ITU Moderate | -10.43 | -10.80 | +0.38 [0.17, 0.62] | -12.39 | -13.55 | +1.15 [1.00, 1.30] |
| ITU Poor | -10.85 | -11.50 | +0.64 [0.43, 0.88] | -12.20 | -13.61 | +1.41 [1.30, 1.53] |
| **Fading mean (Good, Moderate, Poor)** | | | **+0.69 [0.55, 0.82]** | | | **+1.38 [1.29, 1.47]** |

(16-FSK's S50 behind the +6 dB tilt is spread's S50 plus Delta50.)

**The rule, registered before the run:** switch when the fading mean's Delta10 interval lies above
0, every condition's Delta10 lower bound is above -0.5 dB, and the spread arm accepts no wrong
block. All three held: the fading mean's lower bound is +0.55, the lowest condition bound +0.17
(Moderate), and no run had a wrong acceptance (18 stage-1, 8 rescue and 32 budget cross-check
invocations). The owner switched rung 1 to the spread modem.

What the rows show:
- Either IF tilt costs 16-FSK about 1.2 dB at S10 (-13.38 to -12.18 / -12.28 dB); spread moves
  0.06 dB at most. Cards 250 ppm apart cost 16-FSK about 0.5 dB, spread about 0.05; a 60 Hz dial
  moves neither more than 0.03 dB.
- On Moderate and Poor, from about -10 dB up, both arms decode exactly the frames whose chirp was
  found: at S10 the chirp's fading floor, the same in both arms, sets the point, and spread's
  payload gain shows below it (Delta50).
- The read budget's cross-check at the slowest station's rows (rx.md, Decode costs per modem).

The outcomes CSVs are kept off the repository; their sha256 digests: AWGN
782cd3ca2df4684b0305cf4fc2b3843691824a9d4813ffac93d42ebcc75fc668 (rebuilt and checked against the
original rows), tilt -6 eb1e38bb6722c81ff11da4a9f9de24f9891ed28f062a4c598503f206a84a0d7c,
tilt +6 9c752c269eac7cc12d08c5f7c503de87c686e0135b5e07921f54fd1b3b47861d, +250 ppm
2594aa6d9db834c25a200c7a64f4e971db1b4c50c752243925cbfd9736279ef8, -250 ppm
15f379474be16f79d4b507c9fce29cce5a1b09061a127c6f069a808b33c91069, dial 60
03b173aa505c602c8a1c5f33c0ebd936f8565b73110c0c8e4140280175ec0760, Good
e6026a7993724b6f831b52934eb873a055bf471b2b819f2b72a18ef71d6fc992, Moderate
a2307b661acd96a978dce87636d720c483706011a6fa0864fff03342c24b69fe, Poor
c0576893058520eecd2e19dd6713612ef3d0a80d1ff0cef7710a8dff293408ee; the run inventories: stage 1
7ca93a14...9bfb, rescue 32d85426b83bc411cd0990550e15444a3ee687ee1754b872221d6411a1333161, cross-checks
ea6d1da4...a936. Three parties computed every figure from them independently, to the last digit.

### Rung 2 on the spread modem

Rung 2 carries the block in 16-FSK R1/2's 5.12 s. With the same chips, band and pilot share (one
slot in 8), the slot holds two frames:

| | 4 chips a coded bit, rate 3/14 | 8 chips a coded bit, rate 3/7 (`kRungs[1]`) |
| --- | --- | --- |
| Air bits, slots | 2240 in 2560 slots of 2 ms | 1120 in 1280 slots of 4 ms |
| The code | rung 1's: the rate-1/3 mother code's 1452 bits once, 788 twice | another rate-matching of the same mother code: 480 systematic, 314 + 314 parity and the 12 tails sent, 332 parity omitted |
| Pilots a frame | 320 of 2 ms | 160 of 4 ms (rung 1: 320 of 4 ms) |
| BI-AWGN limit (channel SNR, pilots included) [C] | -14.29 dB | -14.01 dB |
| AWGN S50 / S10 [M] | -13.36 / -12.91 dB | -13.15 / -12.70 dB |
| ITU Poor S50 / S10 [M] | -11.79 / -9.77 dB | -11.37 / -9.77 dB |
| A coded bit's energy on a given channel | half a rung-1 bit's | a rung-1 bit's |
| Modem code | a second spreading factor | none |

[M]: robust_fer, 100 frames a point on the same frames (seeds 74001-74100), a design probe, not the
comparison; the 4-chip frame was a scratch build (`kSpreadSlotChips` 4, blocks of 32 slots).
16-FSK R1/2 on the same seeds: AWGN -11.41 / -10.98 dB, Poor -8.79 / -7.28 dB. [C]: BPSK capacity
over the frame's bits at their energies.

Why 8 chips:
- The 4-chip frame's edge is the rate-matching the 8-chip frame needs (332 parity bits of the
  1452 omitted): 0.28 dB at the limit, 0.21 dB measured on AWGN, 0.42 dB at Poor's S50 and none at
  its S10. The rate-matching and the channel permutation follow the air length
  (`fec::buildTurboTables(K, N)`), so a rung-2 air position carries no fixed rung-1 decoder slot:
  rung 2 is not a shortened rung-1 frame.
- Tracking, path search, the reference and the clip do not choose. Both keep the chips (band, path
  resolution, constant envelope) and the pilots' energy per second, so the channel estimate over
  ITU Poor's coherence time is the same. A 4-chip slot despreads the other paths' energy at a
  processing gain of 4 (6 dB) against 8 (9 dB), both far under the noise at these SNRs (a chip's
  SNR is about -11 dB there).
- One modem at one spreading factor: a rung-2 coded bit carries a rung-1 coded bit's energy, so
  rate reads both rungs on its same-modulation path, by bit information (rate.md). A 4-chip bit
  carries half the energy: rate would read it through a second modulation and a carrier-SNR shift,
  the cross-modulation prediction the M3 preview's rung-1-to-2 losses came from. The 4-chip frame
  would also need the spreading factor per table row (geometry, blocks, pilot blocks, search,
  tracker) and a cost row of its own.
- The same energy a bit is not the same statistics. The frame is half rung 1's length, 160 pilots
  against 320, and the noise estimate, the drift search (`spread_search.cpp`: `stepsOf`, the
  `noise_readings`), the smoothing and the fading a frame samples all depend on length: a risk the
  R2 comparison measures, not a property assumed. On the probe (seeds 74001-74100 on both rungs,
  paired by seed: each seed's noise and fading draw, over frames of different lengths), the mean
  bit information of the frames with a reading, rung 2 minus rung 1, was -0.009 and -0.008 at AWGN
  -13 and -12.5 dB (100 of 100 frames read on each), -0.016 and +0.001 at ITU Poor -11 and -10 dB
  (94 and 98 read); the mean carrier SNRs were within 0.015 dB on AWGN and 0.21 / 0.14 dB apart on
  Poor. Whether rung 1's curve carries to rung 2, and whether M3 recovers, are empirical: if R2
  says switch, rate re-fits rung 2's curves and M3 is re-run before either is claimed.
- The 8-chip frame reads half rung 1's samples and runs its passes over half the slots.

The R2 comparison against 16-FSK R1/2, registered before it runs (R1's form and rule, rung 2's
grids, seeds 74101-75100, bootstrap state 75101), decides whether this merges.

### Geometry

| Quantity | Value | Why |
|---|---|---|
| Centre | 1500 Hz | the chirp's band, 300-2700 Hz |
| Chip | 24 samples (2000 chips/s) | MSK's 99 % band is 1.18 x the chip rate. 24 is the fewest whole samples per chip whose 99 % band fits 2400 Hz (its density gives 99.1 % inside 1500 +- 1200 Hz). |
| Pulse | half-sine over 2 chips; chip n on axis j^n | MSK as offset-QPSK. The I and Q halves overlap as sin and cos, so the complex envelope is constant. |
| Slot | 8 chips = 192 samples = 4 ms (one coded bit) | 2560 slots in 10.24 s. The rate-1/3 turbo mother code sends each bit once and repeats 788, so longer slots would trade repeats for nothing on AWGN. Shorter ones would pass the code's 6x limit. 4 ms is 1/80 of ITU Poor's coherence time, so the gain is constant within a slot. |
| Pilots | slot k with k mod 8 = 0, sent +1 | 0.58 dB of the energy. At the AWGN floor the acquisition statistic stands ~10 standard deviations over noise; 1 in 16 halves its per-block SNR. After the first pass the data slots join as evidence, so pilots only need to start the estimate. |
| Block | 16 slots = 3072 samples = 3 robust symbols, 14 air bits | A frame is always whole robust symbols, so rx's frame spans stay in its unit. |
| Data frame | rung 1: 2240 air bits, 2560 slots, 491 520 samples = 10.24 s = 480 robust symbols; rung 2: 1120, 1280, 245 760 = 5.12 s = 240 | the airtimes of 16-FSK's 480- and 240-symbol frames (1920 and 960 air bits). 480 info bits gives rates 3/14 and 3/7 here, against 1/4 and 1/2 there. |
| Spreading code | m-sequence x^15 + x + 1, from all ones | period 32 767 chips, longer than a frame's 20 480, so no two slots share a pattern. |
| Wrap | cyclic chip train | The last chip's falling half lies under the first chip's rising half, so the envelope holds from the first sample to the last. It also makes the frame exactly periodic (a whole number of carrier cycles), which lets a test read its exact spectrum from one transform. |

### Energy, peak and spectrum

Measured from tx's own peak control, which is what tx would apply under the clip rule for a
constant envelope (clip 1.0, band 300-2700 Hz, 4 iterations, peak at the PEP). The figures are
per frame, against the analytic envelope's PEP.

| | 16-FSK (480 symbols) | spread (2240 air bits) |
|---|---|---|
| raw analytic PAPR | 2.60 dB | 1.25 dB |
| after peak control (PAPR) | 0.82 dB | 0.81 dB |
| body mean power / PEP | -0.80 dB | -0.79 dB |
| full keyed mean power / PEP (with the 1024-sample control tails) | -0.82 dB | -0.81 dB |
| 99 % band | 469-2578 Hz tones | 320-2680 Hz |

The complex envelope is exactly constant (`spreadEnvelopeIsConstant`). The radio sends the audio's
analytic envelope, and part of MSK's spectrum lies more than 1500 Hz below the carrier: 0.25 % of
its power, from the density [cos(2 pi f T) / (1 - 16 f^2 T^2)]^2. That part folds back past 0 Hz
as a ripple of sqrt(2 x 0.0025) = 7 % RMS. Its largest value over a frame is ~20 %, so the
envelope peaks 1.25 dB over the mean (bound in the test: 1.6 dB). A plain BPSK chip train on one
axis would read 3 dB. Peak control at clip 1.0 removes the ripple at a distortion well under the
noise at the floor. At equal PEP the two modems put the same mean power on the air (-0.8 dB),
so their difference is the receiver's.

### Demodulator

Input: the frame's analytic signal and a `SpreadRead`. Its fields:

- `first`, `cfo_hz`, `stride`: as `RobustRead`.
- `timing_span_samples`: the chirp's lock error (3 x 27 samples on fading, sync.md).
- `cfo_span_hz`: the phantom bound, `sync::phantomBoundHz(kWideChirp)` = 4.8 Hz.
- `drift_span_ppm`: +-250 while the session's drift model is not yet significant, its own
  uncertainty after.

The frame is mixed by -(1500 + CFO), and each slot is flagged heard or not (digital silence is no
evidence). A slot is read by correlating its reference against the frame. The reference is its 8
chips' pulses, 216 samples (the slot's 192 plus the last chip's falling half). The correlation is
taken at the slot's position origin + delay + k x 192 x (1 + drift), rounded to the sample, which
costs at most 0.0003 of the power.

### Acquisition (`spread_search.cpp`)

All of it reads the pilots only, on two delay grids at step 4 samples. Half a step off costs
0.073 dB (the pulse correlation at 2 samples).

- **Spans.** The path span is the timing span plus the design delay (ITU Poor's 2 ms, 96
  samples). The wide grid adds the drift's reach over the frame (span x frame samples) plus one
  step. The pilot outputs are read once at drift 0 on the wide grid. Each drift hypothesis then
  reads every narrow delay from the wide grid, so the drift search drops no terms at any drift
  inside its span (study flaw d).
- **Blocks.** Blocks of 4 pilots (128 ms), at most half of Poor's coherence time
  1/(2 pi x 0.5 Hz) = 0.32 s. The sum is coherent within a block and in energy across blocks.
- **Coarse CFO x drift.** The CFO step is 1 / (4 T_block) = 1.95 Hz, at most 0.22 dB at half a
  step. The drift step is 4 samples over the frame (8.1 ppm). Both sets of steps end exactly on
  their span's edges. Each hypothesis is scored by the best delay's energy summed over the
  blocks, and the drift is refined on a parabola at the best CFO.
- **Paths** (`spread_paths.cpp`). The delays are chosen by the pilots' likelihood with each
  block's gains unknown. Its criterion is the energy of the received pilots' projection on the
  delays' references, J(S) = sum over blocks of y^H R^-1 y. Here y holds the block's coherent sums
  at the delays, R their pulse correlations, and the noise is sigma_y^2 kBlockPilots R.
  - **Join.** Paths join strongest first while J's increment passes the noise law. A delay that
    holds no path adds a Gamma(B) of known scale, one block's innovation |.|^2 over its share.
    The threshold is that law's quantile (`dsp::gammaTailQuantile`) at p = 0.0027 (3 sigma),
    spread over the grid's points.
  - **Limit.** A set may not raise any path's noise more than twice, (R^-1)_ii <= 2. For two
    paths that is 14 samples apart, where the pulse correlation squared is 1/2; for three, the
    middle one counts too. At most 3 paths (1 + 96 / 48: one per pulse length across the design
    delay). Measured: a bound of 4 decodes the same frames at Good -11 and -10 dB (200 frames
    each, paired seeds).
  - **Climb.** Each path is then moved, the others held, to the grid delay that most raises J
    (at most one sweep per path, the work's bound), and then to the sample (+-2). Any path whose
    own increment no longer passes the law leaves.
  - **Why.** A matching pursuit on block energies, with each path's lobe subtracted in energy,
    is wrong when two paths overlap: on ITU Good (paths 24 samples apart, a pulse is 48) their
    cross term does not average out over a 10 s frame of 0.1 Hz fading. The energy peak then
    falls between them, spurious paths join, and their joint solution can be so ill-conditioned
    that every path's power reads 0. At Good -8 dB, seeds 57001-57060, the energy pursuit lost
    4 frames, three of them so; the joint likelihood loses 1, a frame 6 dB into a fade.
  - **No path.** With no significant path, the strongest delay is read, and
    `acquisition().significant` says so.
- **Drift and CFO.** The drift is read again on the paths: J at +-half a drift step, on a
  parabola. A last coherent periodogram over the whole frame's pilots, at step
  1 / (8 T_frame) = 0.012 Hz across one coarse step, plus a parabola, gives the fine CFO.
- **Noise reading.** M, the mean |correlation|^2 at 4 delays a pulse apart past the wide grid,
  where no path lies (4 x 320 pilots read it to 2.8 % on a full frame). It holds the receiver's
  noise and every path's other chips: at lag D from a path, a slot's reference reads
  s(D) = (1/8) sum over k != 0 of rho(D + 24 k)^2 of the path's slot energy E^2 P, rho the
  half-sine's correlation (the chips' signs random; k = 0, the same chip, is the coherent part,
  R's). s is 0.143-0.150 a pulse or more away, by D's place within a chip. M is the null for the
  path search, which must count those chips. The tracker separates them (below).

### Channel estimate (`spread_track.cpp`)

- **Raw gains.** Per slot, the paths' outputs y (one per path). The joint least-squares gains are
  z = R^-1 y / E, where R holds the pulse correlations between the path delays and E = 192 is
  the reference energy.
- **Noise model.** With m_j the mean |z_j|^2 over the heard pilots and s_j path j's share of M
  (averaged over the 4 noise delays), the receiver's noise sigma_y^2 solves
  M = sigma_y^2 + E^2 sum_j s_j P_j with P_j = m_j - sigma_y^2 (R^-1)_jj / E^2:
  sigma_y^2 = (M - E^2 sum s_j m_j) / (1 - sum s_j (R^-1)_jj), floored at its own standard error
  (M's and the m_j's, each an average of exponential readings). Path i's output adds the other
  paths' chips, D_i = E^2 sum_{j != i} s(d_i - d_j) P_j. At one chip apart (ITU Good's rays) s
  reads 0.138, against 0.136 from the exact pairwise sum, which pairs a slot's chips both ways;
  the chips' effect on the powers is second order (s^2 ~ 2 %) and left out. A raw gain's noise
  is s2_i = [R^-1 (sigma_y^2 R + D) R^-1]_ii / E^2, and a path's power
  P_i = m_i - s2_i, floored at 0. Under a drift, D's place within a chip moves along the frame,
  and s with it by at most 2.5 % of the chips' part.
  - **Measured.** With M taken as the noise, the soft bits were under-confident by the chips'
    share: the errors they predicted over the errors made were 1.08 at -14 dB, 1.25 at -10 and
    1.77 at -6 (AWGN, 30 half frames each; their measured scale 0.93 / 0.84 / 0.67 against
    1 / (1 + 0.147 Es/N0) = 0.93 / 0.85 / 0.69). The frame's carrier SNR stopped near -3 dB
    in-band. With the model: 1.02 / 1.04 / 1.01, and the carrier SNR follows the channel to
    about +5 dB in-band, where its standard-error floor takes over (reading low, never high).
- **Smoother.** A leave-one-out Gaussian kernel over the slots. Observation k is weighted by
  m_k^2, where m_k is 1 on a pilot, and tanh(L_k / 2) of the decoder's LLR on a data slot after
  the first pass. The estimate is
  g_k = sum_{j != k} w(k - j) m_j z_j / sum_{j != k} w(k - j) m_j^2, by FFT convolution: O(N log N)
  per path and width.
- **Width from physics.** A Gaussian Doppler spectrum of spread sigma_f, smoothed by a Gaussian
  kernel of width w, leaves a bias of P (1 - 2 / sqrt(1 + a) + 1 / sqrt(1 + 2a)), with
  a = 4 pi^2 w^2 sigma_f^2. Its noise is s2 / (rate x 2 sqrt(pi) w), where rate is the observations'
  sum m^2 a second. The width used is the one minimising bias plus noise.
  sigma_f is fitted once per frame: the leave-one-out width on the pilots (widths from the pilot
  spacing to the frame, by 2^(1/4)), inverted through the optimal-width relation at the pilots'
  rate for the strongest path. Each pass then takes the optimal width at its own observation rate,
  so more evidence gives a narrower kernel.
- **Error.** The estimate's error variance is s2 sum w^2 m^2 / (sum w m^2)^2 plus the bias. A slot
  that no observation reaches has error P.

### Soft bits

These are estimate-aware MRC. Each path's gain is shrunk to its posterior mean beta g
(beta = P / (P + e)), and the remaining variance v = beta e joins the noise:
y ~ CN(E R mu x, C) with C = sigma_y^2 R + D + E^2 R V R. The bit's log odds are then
L = 4 E Re{(C^-1 R mu)^H y}, exact for a Gaussian gain given its estimate. D is taken diagonal:
the other paths' chips in two paths' outputs are treated as uncorrelated (an approximation for
rays within a pulse of each other). An unheard slot gives 0. `symbols()` gives a group of 2 per
bit (+-L/2) for joining receptions. The test `spreadSoftBitsMeetCoherentTheory` checks
calibration over 16 half frames at -14 and -10 dB: the bit error rate is coherent BPSK's within
0.1 dB, and the errors the soft bits predict meet the count within three standard errors (a
frame's ratio spreads 0.14 / 0.17: the pilots-only gain's amplitude and the count's binomial).

### Passes and the interface to rx

rx owns the loop (phy does not see fec):

1. read (`demodulate`)
2. decode against wire's InfoCheck
3. if refused, `reread(air_posterior)`, then decode again

These are rx's passes, the one loop every table modem shares (rx.md, Decode: iterative
demapping): up to kDemapPasses (8) on a refused DATA frame, since the entry's `decode.rereads` is
set. Acceptance is the expectation's check (wire's CRC under the call's key) and nothing else.
Joined receptions (rx.md, Recovery: joined receptions) add their metrics, single bits of plus and
minus half an LLR, and decode once: a group of one bit reads the same under any prior, and the
reread on the channel's evidence needs one reception's channel, which a sum does not hold.

A reread weighs each data slot as channel evidence by m = tanh(L_e / 2), L_e the decoder's
extrinsic LLR: its a-posteriori LLR less the slot's own reading, so a slot's own observation
never counts twice. The width stays the pilots' fit, at each pass's observation rate. There is
one path and no switch. The alternatives are the caller's parameters, measured with paired
seeds (200 frames a point; `ablation` in Measured below):

- one pass only: rx stops after the first decode;
- the posterior instead of the extrinsic: the caller adds the channel LLRs back before `reread`;
- a width cross-validated again each pass on the soft observations (removed: equal FER, +9 ms a
  reread at AWGN -16).

### Decode cost and its budget

A frame's decode is one primary read plus passes:

- **Read.** Mix, acquisition, the pilots' estimate and soft bits, then the first decode. Its cost
  grows with the drift span: the coarse search's (2 c + 1)(2 d + 1) hypotheses and the wide
  grid's extra points.
- **Pass.** A reread plus a decode.

The cost fits the read-budget rule of the OFDM re-read (#230): the primary read always runs, and
each pass runs only while the costs already spent plus its modem's `pass` fit the frame's budget. The
drift search has its own cap, the span rx gives it. Once the session's drift model is
significant, rx passes the model's uncertainty, and the search shrinks to a few drifts. Its worst
case, +-250 ppm, is what its modem's `read` must cover.

Measured on this Mac (MacBook Pro M4, Release, one thread, three such processes at once, so the
figures carry that load; 200 frames per point, seeds 57001-57200), per frame, in ms as mean /
p99 / worst. "Rereads" and "decodes" are all of a frame's passes together.

| Point | passes (mean) | read | rereads | decodes | frame |
|---|---|---|---|---|---|
| AWGN -16.5 dB | 3.19 | 26 / 42 / 47 | 1 / 6 / 14 | 3 / 10 / 14 | 30 / 46 / 52 |
| AWGN -16 dB | 1.67 | 25 / 43 / 45 | 0 / 2 / 4 | 1 / 7 / 8 | 27 / 43 / 46 |
| AWGN -16 dB, +250 ppm | 1.79 | 47 / 99 / 105 | 0 / 3 / 13 | 2 / 28 / 33 | 49 / 101 / 108 |
| AWGN -16 dB, -250 ppm | 1.75 | 45 / 84 / 85 | 0 / 3 / 25 | 1 / 24 / 26 | 47 / 85 / 86 |
| Good -13 dB | 1.88 | 27 / 46 / 53 | 0 / 3 / 5 | 1 / 11 / 12 | 29 / 46 / 53 |
| Good -11 dB | 1.24 | 29 / 43 / 46 | 0 / 1 / 2 | 0 / 8 / 10 | 30 / 45 / 46 |
| Good -11 dB, +250 ppm | 1.27 | 51 / 98 / 106 | 0 / 2 / 18 | 1 / 21 / 31 | 52 / 98 / 106 |

The read dominates. A reread is under a millisecond on average (the smoother's FFTs and the soft
bits); a pass's cost is mostly its turbo decode. The +-250 ppm drift search roughly doubles the
read (its (2 c + 1)(2 d + 1) hypotheses: d = 31 drift steps a side against 0). The 16-FSK
control reads and decodes a frame in 5-10 ms.

**Pi 5, measured.** `robust_fer --rung 1 --modem spread` on a Raspberry Pi 5 (Release, one
thread a process; the receiver holds a station's shapes, the spread shape in rung 1's DATA slot),
40 frames a point (seeds 57001-57040): AWGN -16.5 and -16 dB, -16 dB with the cards 250 ppm apart,
ITU Good -13 and -11 dB. Cold is one process on the idle Pi, loaded four at once (one a core).
Three builds: the entry; the entry with `decode.rereads` false, whose longest push is the read
alone; the entry timing each later pass. The Pi never throttled (`get_throttled` 0, at most
75 C), so the figures are at its full clock, and the budget takes them times 1.6, its throttled
clock (1.5 GHz against 2.4, #230's factor), in samples at 48 kHz:

| ms (x 1.6, samples) | cold | loaded: worst of four processes |
|---|---|---|
| read, the frame's deciding push without passes: mean / worst | 90 / 104 (7,960) | 108 / 180 (13,838) |
| a pass, a reread and its decode (every shape's): mean / p99 / worst | 2.5 / 3.3 / 3.3 (256) | 2.5 / 4.0 / 10.2 (785) |
| frame, the deciding push with its passes: worst | 115 (8,797) | 223 (17,124) |
| bound: the worst read and 7 passes at the worst, in whole samples | 9,752 | 19,333 |

The integers (each figure x 1.6 rounded to whole samples at 48 kHz, then summed) are the ones the
campaign's budgeted cross-check runs (`robust_fer --read-budget BOUND:READ:PASS`, tools.md):
decode_bound 18,144 (`kSlowestStationDecodeCosts`' read); 16-FSK read 3,541, pass 339 (the
station's robust costs, rx.md, Read budget); spread read 13,838, pass 785 (the loaded worsts
above). The spread bound is 13,838 + 7 x 785 = 19,333 against 18,144; under the cap a spread frame
runs five later passes (13,838 + 5 x 785 = 17,763), a 16-FSK frame all seven (3,541 + 7 x 339 =
5,914).

The deciding push holds the spread read, about 90 ms at every SNR (a fresh receiver searches the
whole 500 ppm drift span), and its passes; the shorter DATA shapes (DQPSK R1/4, 16-FSK R1/2) are
tried and refused in earlier pushes, as their frames end: 13-17 later passes a frame in all, at
2.5 ms. A frame's decoding, all its pushes, takes 0.4-0.5 s against its 11.4 s of air.

Against `kSlowestStationDecodeCosts`' read (18,144 samples, 378 ms): the worst read fits, with 4,306
samples to spare, and so did every frame measured (17,124, 5 % inside). The bound does not fit: the
worst read with seven passes at the worst is 19,333 samples, and a join chain in the same push (one
decode and seven passes more, at the pass's cost) makes it 25,613. **The spread rung needs the pass
cap by work** (rx.md, Decode costs: a further pass runs only while the read, the passes already run
and one more fit the station's decode bound). With it the read always runs and leaves room for five
passes at their worst; the passes the cap would stop are the frame's last, worth about 0.1 dB in all
(Passes, Measured through rx). The first Pi run, with the spread shape added beside 16-FSK's rung 1
shape, read the same (90.7 ms cold, 195.7 ms the loaded worst): the refused 16-FSK read cost about
three passes a frame and little time.

### Robust-modem descriptor (the agreed draft; built as the robust-modem table)

Built: the table (The robust-modem table, above) is this descriptor, and the spread modem is one
more entry in it (`spread_modem.cpp`). What the build changed from the draft below: the spans
and the reader's tail came with the spread entry, `residual_rule` joined `RobustDecodeShape`, and
`read_scales_with_drift` was not built (no consumer reads it). The draft stays as agreed.

There is one robust-modem table in phy. rx and tx pick a modem from it by the frame's modulation
and never branch on which one. Each modem describes itself:

- what tx's clip rule needs (win dev's (a)-(e)), only where its envelope is not constant;
- one soft-output contract that the decoder-aided passes (16-FSK's iterative demapping, the
  spread estimate's evidence) share;
- the shape of its decode cost.

The DPSK clip ratios (1.1, 1.3) stay bit-identical through the refactor. The refactor moves
them, with a golden-output test over 16-FSK, DBPSK and DQPSK frames written before it.

```cpp
// phy/robust_modem.hpp (draft)
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "dsp/fft.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

// Where a frame lies, and how far each reading may be off: the chirp's lock error, its phantom CFO
// bound and the cards' ratio uncertainty. A modem that does not search reads at the values given.
struct RobustFrameRead {
    double first = 0.0;
    double cfo_hz = 0.0;
    ResidualCfo residual = ResidualCfo::Significant;
    double stride = static_cast<double>(kRobustSymbolSamples);
    double timing_span_samples = 0.0;
    double cfo_span_hz = 0.0;
    double drift_span_ppm = 0.0;
};

// One frame size's receiver, built once and reused. One soft-output contract for every modem:
// LLRs positive for 0 on fec's scale in, and the decoder's air_posterior back on the same scale.
class RobustReader {
   public:
    virtual ~RobustReader() = default;
    virtual FrameQuality read(const RobustFrameRead& read, std::span<const dsp::Complex> analytic,
                              std::span<float> llrs) = 0;
    // Another pass on the decoder's a-posteriori LLRs (iterative demapping, decoder-aided channel
    // evidence). False, llrs untouched, when the modem has no use for them: the loop stops.
    virtual bool reread(std::span<const float> air_posterior, std::span<float> llrs) = 0;
    // The last pass's hypothesis metrics (copy combining, the monitor).
    virtual const SoftSymbols& symbols() const = 0;
};

// Every input of tx's clip rule, SINR_k = 1 / (1 / (g_k P x) + D / P), only for a modem whose
// envelope is not constant. The clip grid (1.0-1.3) is tx's, not phy's.
struct ShapedEnvelope {
    // (b) The matched read, LINEAR: the statistics the one-pass demodulator decides on, at the
    // frame's nominal timing and no CFO, matched_cells(air_bits) of them (DPSK: each symbol's
    // carrier bins). tx reads the clean frame and its controlled copy through it: P from the
    // clean cells, D from the controlled cells less their least-squares projection on the clean
    // ones, and each cell's noise gain from unit white noise read through it.
    std::size_t (*matched_cells)(std::size_t air_bits);
    void (*matched_read)(std::span<const float> audio, std::size_t air_bits,
                         std::span<dsp::Complex> cells);
    // (e) Each cell's frequency: tx takes g = |H(f_cell)|^2 on a design-channel snapshot, OFDM's
    // form.
    void (*cell_hz)(std::size_t air_bits, std::span<double> hz);
    // (c) Information per coded bit of the ONE-PASS demapper against a cell's SINR (linear),
    // tabulated like InformationCurve.
    double (*bit_information)(double cell_sinr);
};

// What the decode's cost depends on. The costs themselves are each platform's measurement (the
// station's row for this modem in its RobustCostTable: read, the primary read with its first
// decode at the widest drift span; pass, one further pass), never declared here. How many
// passes run is the budget's: rx runs another while spent + pass fits.
struct RobustDecodeShape {
    bool rereads;                 // reread can take the decoder's evidence (else always false)
    bool read_scales_with_drift;  // the read searches drift_span_ppm (its bound: the widest span)
};

struct RobustModem {
    Modulation modulation;
    std::size_t (*air_bits)(std::size_t min_air_bits);     // whole frames' air bits
    std::size_t (*frame_samples)(std::size_t air_bits);    // always whole robust symbols
    // (a) The frame's audio; `amplitude` is the complex envelope's level (a carrier's, for DPSK).
    void (*modulate)(std::span<const std::uint8_t> air, std::size_t air_bits, double amplitude,
                     std::vector<float>& audio);
    // The band every modem keeps, 99 % of its power: tx's peak control holds the signal inside.
    double low_hz;
    double high_hz;
    // (d) The clip rule's inputs. nullopt: a constant envelope, clip ratio 1, the rule does not
    // run (a tested fact, not a declaration: see below).
    std::optional<ShapedEnvelope> shaped;
    RobustDecodeShape decode;
    std::unique_ptr<RobustReader> (*make_reader)(std::size_t air_bits);
};

// The family, one entry per robust modulation. The ACK's peak control reads its modem's entry the
// same way.
std::span<const RobustModem> robustModems();
const RobustModem& robustModem(Modulation modulation);

}  // namespace ultra::phy
```

**Entries.**

| | 16-FSK | DBPSK / DQPSK | spread |
|---|---|---|---|
| band | 469-2578 Hz | 516-2484 Hz | 320-2680 Hz |
| shaped | none (constant) | 8 cells a symbol, their carriers' frequencies, the differential demapper's one-pass curve | none (constant) |
| rereads | yes (iterative demapping) | DBPSK no, DQPSK yes | yes (the channel's evidence) |
| residual_rule | no | yes | no (its read searches the residual) |
| tail | 0 | 0 | the search's reach past the frame |
| read_scales_with_drift | not built: no consumer | | |

- **Why spread declares no cells.** Its reader's per-path noise holds the other paths' chips
  (Channel estimate, Noise model), a term proportional to the signal that no single per-cell gain
  can carry. With a constant envelope the rule never runs on it anyway.
- **"Constant" is a tested fact, not a declaration.** A modem without `shaped` gets a test (win
  dev writes it with tx's `robustPeakControl` change) that runs its frames through tx at clip
  ratio 1 and asserts that their distortion D/P sits below the smallest D/P the rule prices on
  the shaped modems. A skipped rule then costs less than any choice it would make.
- **Rereads.** `bit_information` is the one-pass demapper's curve. A check on DBPSK and DQPSK,
  written with the refactor, asserts that the clip choice is the same at one pass as at the full
  pass budget.

**What tx and engine change (win dev).**

- tx's `robustPeakControl(modulation)` reads the band and `shaped`: with `shaped`, the clip rule
  on its grid; without, clip ratio 1. It stops branching on the modulation.
- tx composes a spread burst exactly as a 16-FSK one: the dual chirp, then the frame. The frame is
  whole robust symbols, so the chirp-to-frame distance and the burst's timing rules do not change.
- engine's `DecodeCosts` gains a robust entry per modem: `rx::RobustCostTable`, a {read, pass}
  row per robust modem, measured on each platform as OFDM's are. rx runs a frame's later passes only while they fit its budget.
- wire carries the spread rung as rung code 1 (the catalog's), its data frame 2240 air bits for
  the 480-bit block (rate 3/14), and a Connect's waveform mask a Spread bit (`robustWaveformMask`,
  `kMaxWaveformMask` from `kWaveformCount`).

### Measured (phy level: truth-timed read, chirp-sized spans)

This is a sanity check of the core, not the confirmation test, which goes through rx's production
chirp sync and association.

Setup:

- Both modems: tx's peak control at equal PEP, the same seeds (57001...), the same 480-bit wire
  block, turbo code, and CRC acceptance only.
- 16-FSK: today's v2 demodulator on the true grid, one pass.
- Spread: read at the true first sample and CFO, but searching the chirp's spans (+-81 samples,
  +-4.8 Hz) and drift 0 (or +-250 ppm where marked), up to 4 passes on the extrinsic evidence.

Results. FER with its 95 % Wilson interval; false deliveries were 0 at every point (5900 spread
frames, 3500 16-FSK). Missed chirps are not measured here: the read is truth-timed, and the
confirmation test measures them through rx's chirp sync. The 10 % and 50 % points are
interpolated on log FER.

AWGN, 200 frames a point:

| SNR (dB) | spread | spread +250 ppm | spread -250 ppm | 16-FSK |
|---|---|---|---|---|
| -17 | 97.5 % [94.3, 98.9] | | | |
| -16.5 | 66.5 % [59.7, 72.7] | 70.5 % [63.8, 76.4] | 71.0 % [64.4, 76.8] | |
| -16 | 19.0 % [14.2, 25.0] | 23.5 % [18.2, 29.8] | 22.5 % [17.3, 28.8] | |
| -15.5 | 3.5 % [1.7, 7.0] | 4.5 % [2.4, 8.3] | 3.5 % [1.7, 7.0] | |
| -15 | 0 [0, 1.9] | | | |
| -13.5 | | | | 100 % [98.1, 100] |
| -13 | | | | 97.5 % [94.3, 98.9] |
| -12.5 | | | | 49.5 % [42.6, 56.4] |
| -12 | | | | 3.5 % [1.7, 7.0] |
| -11.5 | | | | 0 [0, 1.9] |
| **10 % / 50 % point** | **-15.81 / -16.39** | -15.74 / -16.34 | -15.78 / -16.35 | **-12.20 / -12.51** |

ITU Good, 200 frames a point:

| SNR (dB) | spread | spread +250 ppm | 16-FSK |
|---|---|---|---|
| -15 | 54.5 % [47.6, 61.3] | | |
| -14 | 42.5 % [35.9, 49.4] | | |
| -13 | 28.5 % [22.7, 35.1] | | |
| -12 | 14.5 % [10.3, 20.0] | 17.0 % [12.4, 22.8] | 59.0 % [52.1, 65.6] |
| -11 | 7.0 % [4.2, 11.4] | 8.5 % [5.4, 13.2] | 41.0 % [34.4, 47.9] |
| -10 | 4.0 % [2.0, 7.7] | 4.0 % [2.0, 7.7] | 27.5 % [21.8, 34.1] |
| -9 | 3.0 % [1.4, 6.4] | | 15.5 % [11.1, 21.2] |
| -8 | 0.5 % [0.1, 2.8] | | 9.5 % [6.2, 14.4] |
| -7 | 0 [0, 1.9] | | 3.0 % [1.4, 6.4] |
| -6 | | | 2.0 % [0.8, 5.0] |
| -5 | | | 0.5 % [0.1, 2.8] |
| -4 | | | 0 [0, 1.9] |
| **10 % / 50 % point** | **-11.49 / -14.65** | -11.23 / - | **-8.10 / -11.55** |

Smoke, 50 frames a point (2 dB steps: the points are coarse):

| SNR (dB) | Moderate spread | Moderate 16-FSK | Poor spread -250 ppm | Poor 16-FSK (0 ppm) |
|---|---|---|---|---|
| -16 | 96 % [86.5, 98.9] | | 98 % [89.5, 99.6] | 100 % [92.9, 100] |
| -14 | 50 % [36.6, 63.4] | 100 % [92.9, 100] | 36 % [24.1, 49.9] | |
| -12 | 0 [0, 7.1] | | 4 % [1.1, 13.5] | 72 % [58.3, 82.5] |
| -10 | 0 [0, 7.1] | 12 % [5.6, 23.8] | 0 [0, 7.1] | |
| -8 | 0 [0, 7.1] | | 0 [0, 7.1] | 0 [0, 7.1] |
| -6 | | 0 [0, 7.1] | | |

Against 16-FSK at equal PEP: **AWGN +3.6 dB at 10 % FER (+3.9 at 50 %), Good +3.4 (+3.1)**;
Moderate and Poor about +3 to +4 dB on the smoke points. +-250 ppm costs the spread modem
0.03-0.3 dB.

Ablation, paired seeds (the same 200 frames):

| | one pass (pilots only) | posterior evidence | extrinsic evidence (kept) |
|---|---|---|---|
| AWGN -16 dB | 28.0 % | 20.0 % | 19.0 % |
| Good -11 dB | 9.0 % | 7.0 % | 7.0 % |

The passes earn ~0.3 dB on AWGN; the extrinsic evidence equals the posterior and stays as the
principled one. A width cross-validated again each pass (measured on 522fcdd4, before the noise
model) decoded the same frames as the fixed fit at AWGN -16 (22 %) and Good -11 (12.5 %), for
9 ms more a reread, and is gone.

The noise model (Channel estimate) moved the curves from 522fcdd4's: AWGN unchanged
(-15.85 / -16.37 then), Good's 10 % point from -10.66 to -11.49 dB, Poor -14 dB from 46 % to 36 %.

### Measured through rx (R1 arm 2: `robust_fer --modem spread` at 3eb99138)

The frames a station would send and receive: `robust_fer --rung 1 --modem spread` (the arm swap
that put the spread shape in rung 1's DATA slot, removed when rung 1 became the spread modem's), rung
1's 480-bit block packed and sealed as a sender does, coded in 2240 air bits (rate 3/14, rung 1's
10.24 s), tx's burst (the dual chirp, then the frame, at the station's peak; a constant envelope,
so no clip), the sweeps' two radios on `sim::Air`, and `rx::RobustReceiver` with a station's
shapes, this one in rung 1's DATA slot: rx's chirp sync and CFO, the table's reader at the spans rx gives (a fresh
receiver: the whole 500 ppm drift span, 81 samples, 4.8 Hz), rx's passes (up to 8), wire's CRC
under the call's key. The study's seeds (57001-57200), 200 frames a point, dial 7.3 Hz, PEP over
noise in 3 kHz; FER with its 95 % Wilson interval, and the frames whose chirp rx found. No row had
a wrong acceptance. The rows first ran with this shape added beside 16-FSK's rung 1 shape, rx
reading each frame as that one first; with the slot swapped every row is the same in every
column but the CPU's (decoded, iterations, chirps found, SNR read), so the failed read changed no
decision, only the cost.

AWGN:

| SNR (dB) | FER, 0 ppm | chirps found | FER, +250 ppm | FER, -250 ppm | phy level (above) |
|---|---|---|---|---|---|
| -17 | 97.0 % [93.6, 98.6] | 193 | | | 97.5 % |
| -16.5 | 65.0 % [58.2, 71.3] | 199 | 58.5 % [51.6, 65.1] | 62.5 % [55.6, 68.9] | 66.5 % |
| -16 | 15.0 % [10.7, 20.6] | 199 | 13.0 % [9.0, 18.4] | 23.5 % [18.2, 29.8] | 19.0 % |
| -15.5 | 2.5 % [1.1, 5.7] | 200 | 4.5 % [2.4, 8.3] | 2.0 % [0.8, 5.0] | 3.5 % |
| -15 | 0 [0, 1.9] | 200 | | | 0 |
| **50 % / 10 % point** | **-16.37 / -15.88** | | -16.42 / -15.87 | -16.35 / -15.81 | -16.39 / -15.81 |

ITU Good:

| SNR (dB) | FER, 0 ppm | chirps found | FER of the found | FER, +250 ppm | phy level (above) |
|---|---|---|---|---|---|
| -15 | 70.0 % [63.3, 75.9] | 143 | 58.0 % | | 54.5 % |
| -14 | 50.0 % [43.1, 56.9] | 157 | 36.3 % | | 42.5 % |
| -13 | 34.5 % [28.3, 41.3] | 171 | 23.4 % | | 28.5 % |
| -12 | 21.5 % [16.4, 27.7] | 179 | 12.3 % | 23.5 % [18.2, 29.8] | 14.5 % |
| -11 | 12.5 % [8.6, 17.8] | 186 | 5.9 % | 14.0 % [9.9, 19.5] | 7.0 % |
| -10 | 9.5 % [6.2, 14.4] | 190 | 4.7 % | 10.0 % [6.6, 14.9] | 4.0 % |
| -9 | 6.0 % [3.5, 10.2] | 195 | 3.6 % | | 3.0 % |
| -8 | 1.5 % [0.5, 4.3] | 198 | 0.5 % | | 0.5 % |
| -7 | 1.0 % [0.3, 3.6] | 198 | 0 | | 0 |
| **50 % / 10 % point** | **-14.00 / -10.18** | | | - / -10.0 | -14.65 / -11.49 |

On AWGN the production path matches the truth-timed read: rx's chirp timing and CFO, and the
500 ppm drift span against the phy level's 0, cost nothing measurable, nor do cards 250 ppm apart
either way (their rows are other noise: the card's resampling moves every sample). On ITU Good it loses
0.65 dB at 50 % and 1.3 dB at 10 %, and the loss is sync's: the frames whose chirp was found fail
at the phy level's rates (within its intervals at every point), and a chirp is missed on up to 57
frames of 200 at -15 dB, 14 at -11 dB (a fade over the chirp; 16-FSK's rung 1 rows lose chirps
the same way, rx.md, Measured).

**Passes.** The same frames with the entry's `decode.rereads` false (one decode, a scratch build;
the first decode is the same, so a pass can only add frames): AWGN -16.5 / -16 / -15.5 dB 53 /
154 / 192 decoded, against 70 / 170 / 195 with the passes; ITU Good -12 / -11 / -10 dB 150 / 172 /
180 against 157 / 175 / 181. 47 frames gained, none lost; the AWGN 50 % and 10 % points move from
-16.27 / -15.75 to -16.37 / -15.88 dB, about 0.1 dB, the phy level's ablation's size. The entry
rereads.

**CPU.** On this Mac (three processes at once), with the shape beside 16-FSK's: robust_fer's
`push ms` (the receiver's longest push, the frame's decision; mean / p99 / max) at AWGN -16.5 dB
31.2 / 38.8 / 42.0 with the passes, 26.1 / 29.8 / 30.4 without; ITU Good 22-29 mean, at most
51.5 (-7 dB). The swapped arm's Mac run shared the machine with an eight-thread test, so its times
are no cost; the Pi's are (Decode cost and its budget, above).

### Differences from the study (origin/v2-study-bottom-rung, 0b5cedf9)

The waveform is the study's (2000 chips/s, SF 8, pilots 1/8, up to 3 paths, the Gaussian
smoother and its MSE-optimal width). The receiver is not.

| | Study | Here | Why |
|---|---|---|---|
| Acceptance | a genie check: the decoder stopped when its decisions equalled the block sent (`sameInfo`) | wire's `infoBlockAccepts` under the call's key, only; false deliveries counted (zero allowed) | reviewer (a) |
| Sync | genie, or the chirp detector plus a +-8 Hz CFO search at 0.25 Hz, then 5 mHz | `SpreadRead` from the chirp: its lock error as the timing span, its phantom bound (4.8 Hz) as the CFO span. The CFO step is derived from a pilot block's coherence (1.95 Hz), then a whole-frame periodogram (0.012 Hz) and a parabola. | reviewer (b); every step derived |
| Drift | +-250 ppm at 2 ppm on one delay grid; a block whose shifted delay fell off the grid was dropped (`continue`); then the whole frame resampled | a wide grid that holds every narrow delay at every drift searched, so no term is dropped; drift steps of 4 samples over the frame, then two parabolas; the drift applied in the slot positions, never by resampling | reviewer (d); cost |
| Paths | matching pursuit on block energies, each lobe subtracted in energy | the pilots' joint likelihood (projection energy) with gains unknown per block: join, climb, sample, prune; no set more than doubling a path's noise | the energy pursuit failed on Good's overlapping rays (measured above) |
| Soft bits | MRC on the estimate as if it were exact, clamped at +-60 | estimate-aware MRC: posterior-mean gains, their error and the paths' coupling in the noise, no clamp | calibrated soft bits (the test) |
| Smoother | direct convolution truncated at 4 widths | FFT convolution over the frame, leave-one-out by subtraction | O(N log N), exact |
| Evidence | the decoder's posterior, 3 passes | the decoder's extrinsic part, one path; one pass and the posterior measured as the caller's parameters, a refitted width before its removal (Passes) | reviewer (c): the ablation, without a switch in src |
| Noise | the reading past the paths as the noise | that reading less the code's own chips (derived share), the other paths' chips added per path | the soft bits' calibration (Noise model) |
| Energy | PAPR after control only | body, keyed, peak and band separately (above) | reviewer (e) |
| Frame | linear chip train, zero-padded ends | cyclic chip train: constant envelope to the last sample, exactly periodic | envelope, exact spectrum test |
| Silence | none | unheard slots give no evidence; a silent frame reads nothing | the receiver reads no absolute level, and silence is not evidence |

### Tests (`tests/phy/test_spread.cpp`, `test_spread_decode.cpp`)

Each feature's test was proven once: the feature disabled in the source, the test run and seen to
fail, the file restored from the commit (`git show`) and touched, and the test seen to pass.

| Test | Checks | Disabled to prove it |
|---|---|---|
| `spreadFrameIsWholeRobustSymbols` | 2240 air bits = 480 robust symbols | - |
| `spreadEnvelopeIsConstant` | the audio's analytic envelope within 1.6 dB of its mean power (exact, by one transform of the periodic frame) | every chip on one axis: peak / mean over 1.6 dB, fails |
| `spreadSpectrumLiesInTheBand` | >= 99 % of the power in 300-2700 Hz | rectangular chips (no half-sine): under 99 %, fails |
| `spreadRoundTripsThroughTwoPathsAndAnOffsetChirp` | two equal paths 2 ms apart, the chirp 30 samples and 4 Hz off: no bit wrong, both paths found, the CFO read | one path at delay 0 only: bits wrong, one path, the CFO 0.13 Hz off, fails |
| `spreadSoftBitsMeetCoherentTheory` | BER = coherent BPSK within 0.1 dB at -14 and -10 dB; the errors the soft bits predict meet the count within 3 standard errors over 16 frames | the whole noise reading as the receiver's noise: ratio 1.25 at -10 dB, fails |
| `spreadReadsNoAbsoluteLevel` | a -80 dB copy reads the same soft bits | - |
| `spreadGivesNoEvidenceFromSilence` | a half-silenced frame reads its heard half, a silent one gives 0 | - |
| `spreadDriftSearchHoldsAtBothExtremes` | +-250 ppm with Poor's 2 ms late ray decodes in one pass, and the drift reads within a search step | no drift hypotheses: the drift reads 0, fails |

The passes and their acceptance are rx's, tested there over every table modem
(`tests/rx/test_receiver_table.cpp`, rx.md, Tests): the CRC-only acceptance the spread core
tested with its own copy of the loop (`spreadAcceptsOnTheWireCrcAlone`) is rx's one rule for every
frame. The table's own contracts (`tests/phy/test_robust.cpp`): a read takes nothing past its
tail (the stream cut there reads exactly as the whole), and a reread is a function of its inputs
(the same posterior on the same soft bits gives the same soft bits whatever pass came between),
for every entry.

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
  meets its own tones on at most one symbol, so a search mistimed against the sync itself reads
  noise. That bounds the sync against itself only: the ACK's data are not a shifted Costas array,
  and a start whole symbols into them meets the sync's tones on Binomial(12, 1/16) symbols, each at
  the data's energy. On a fading channel that leaves the sync weaker than the data, those chance
  matches outweigh the sync, so the receiver times the ACK on its whole word wherever the word
  holds more than noise alone makes (docs/design/rx.md, The tone ACK receiver). The data symbols are `fsk16Modulate`'s;
  `fsk16AppendTone` writes one tone, so the sync and the data share one modulator.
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
  matter (none: 4.8 % at -12). These tables predate the whole-word timing (rx.md): the Good curve's
  tail (+2 dB) included ACKs timed whole symbols late on their own data, not only fading outage;
  rx.md measures before and after, paired by seed, on AWGN, Good, Moderate and Poor.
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

## Tabulated BICM information

`phy::InformationCurve` tabulates `bicmInformation` divided by the bits
per point of one OFDM constellation. Construct it once per modulation.
Both lookups use the same cubic and need no allocation.

* `at` takes linear Es/N0. The transmit clip model uses knots from −20
  through 45 dB at 1 dB intervals. A monotone cubic joins adjacent knots
  with the harmonic mean of neighbouring slopes, zero at a flat join.
  Below the first knot, information falls linearly to zero in linear
  Es/N0. Beyond the last knot it stays at the final value.
* `inverse` returns equivalent Es/N0 in dB. It searches the rising knots
  and bisects one cubic, at most one step per double significand bit.
  Only a result marked `None` is an interior estimate. At or below the
  first information knot it reports `Low` and −20 dB. At full information
  or the first plateau it reports `High` and the end of the rising
  interval. The quadrature can round to either side of one. An extra
  fraction of a bit from rounding cannot imply a higher SNR. A nonfinite
  input returns `Invalid` and NaN.

The tests check information round trips within each rising interval
and the limits separately. The transmitter also checks every constellation
against the clip calculation bit for bit across and beyond the grid.

## OFDM DATA evidence

`OfdmDataEvidence` describes one attempt at one DATA member before combining
copies. Each carrier bin gives coded and erased cell counts and the mean
linear SINR of heard cells. The hard EVM uses the nearest constellation
point, so it is available even on decode failure. Zero carriers means no
measurement. A complete fade retains the carrier count and all erasures.

The optional [receiver reduction](rx.md#data-measurements-and-cost-m5-s5a)
adds `MemberInformation`. Its ten entries hold information per coded bit
in `kOfdmDataRungs` order, one for each target in this geometry. NaN means
unavailable and zero means a measured zero. One count records heard cells
at or above the source pilot ceiling, independent of the target. The
[translation](rate.md#ofdm-member-estimates) uses individual cells while
the reader still owns them. No cell storage crosses the queue.

## OFDM (M4, proposed: to agree before it is built)

The fast waveform: coherent OFDM, QPSK to 64QAM, one turbo codeword per frame. One code runs
both geometries; every constant below is physical or derived where it is stated. v1 is the
oracle for what it measured (its rung catalog's turbo anchors), not for its structure. Bursts,
the descriptor, the group marker and structure acquisition are M5's.

### Geometry

| | Wideband | 500 Hz |
| --- | --- | --- |
| FFT / CP / symbol | 1024 / 128 / 1152 samples (24 ms) | 2048 / 192 / 2240 (46.7 ms) |
| Carriers, spacing | 59 at 46.875 Hz | 21 at 23.4375 Hz |
| Passband bins | 3..61 (140.6-2859.4 Hz) | 54..74 (1265.6-1734.4 Hz) |

Both geometries use contiguous carriers centred on 1500 Hz. In audio passband that
frequency carries data. Skipping it would put the top narrow carrier at 1757.8 Hz,
outside a 1250-1750 Hz filter.

### Guard interval

Let C be the prefix length, D the span from first to last path, a the advance before
the predicted body and E its timing error in samples, positive late. For the latest
path the window must start after the prefix begins, and for the first path it must end
by the end of the body. The ideal cyclic model therefore requires

    a - (C - D) <= E <= a.

The equal-margin advance is (C - D) / 2. ITU Poor has D = 96 (2 ms). C = 96 leaves
no margin, C = 128 gives 16 samples at each end when centred, and C = 192 gives 48.
At 500 Hz use 48. Wideband uses **24** with nominal stride, leaving -8 to +24 samples
for Poor. Both CFOs use that same placement for the LTS pair and data. A 53-symbol
wide frame takes 61,056 samples (1.272 s). Changing the prefix breaks compatibility
with 1,120-sample wide symbols. The 500 Hz timing is unchanged.

**Filter transients.** With the dial centred and no IF, the cascade is the TX band
filter, the real part of the first analytic filter (a centred impulse), then the
receiver analytic filter. Removing the delays gives h[-n] = conj(h[n]). Reversing
each independent CP-bearing block conjugates and phase-rotates its carriers and
mirrors a to C - a, preserving the mean error power of independent QPSK cells.
The filters alone give no preference to either edge.

`theWideGuardBoundsLeakageAtBothEndsOfTheDesignDelay` excites both quadratures on each
carrier through the real taps and FFT. Translation accounts for every overlapping
neighbour. Independence cancels cross terms, so summing the squared errors against
the static per-bin response and dividing by the summed reference power gives the
ensemble ratio without sampling noise. At a = 16 and a + D = 112 it is -35.30 dB.
These are separate paths. Their phases and fades determine the combined error.
This misses a target 20 dB below the 15.91 dB AWGN threshold by 0.61 dB. Treating
the leakage as uncorrelated noise predicts 10 log10(1 + 10^((15.91 - 35.30)/10))
= 0.05 dB of loss. FER needs a separate measurement.

**Choice of prefix and advance.** A 162-point comparison on the [measurement build](https://github.com/secup/ProjectUltra/commit/99d05c41fe9d16a1cf46ec91cf2f9739a22f44dd)
scored decoded information per burst time, including a successful ACK round of R seconds.
For each point the regret is the best goodput there minus the candidate's. The lowest
sum selected 128/24 at R = 1, 2 and 3 s.

| Prefix / advance | 96/0 | 96/8 | 120/12 | 128/16 | 128/24 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Frames per burst | 14 | 14 | 13 | 13 | 13 |
| Rendered samples | 900492 | 900492 | 857884 | 863468 | 863468 |

The rendered length includes the band filter's 1,772 samples once per burst (link.md).
Even before that correction the ranking was the same. With nominal lengths at R = 3 s,
the mean lead over 96/8 was 27 bit/s (paired 95% interval -17 to +72). In 13 to 18
of 54 cells depending on R, the one-sided upper bound on the half-rate sensitivity
loss still exceeded 0.2 dB after repeats. The evidence cannot exclude that loss.

A second, symmetric clock sweep fixed the following PEP over 3 kHz SNRs in dB from
an independent pilot. Use `ofdm_fer --cp 128 --advance A --clock-ppm P --noise residual
--tx-clip 2.1 --frames 320 --seed 41101` with each row's fading and rung. Take the
clipped arm, default design prior, 7.3 Hz dial and no IF. Cross A = 16, 24 with
P = -100, -50, 0, 50, 100 ppm and all three SNRs. Only the chirp midpoint timing
is handed to the nominal grid, 31,200 samples before the LTS. Acquisition is excluded.

| Channel | Rung 9 | Rung 13 |
| --- | --- | --- |
| AWGN | 16.20, 16.80, 17.40 | 23.04, 23.64, 24.24 |
| Good | 18, 21, 24 | 25, 28, 31 |
| Moderate | 16.50, 19.50, 22.50 | 25.33, 28.33, 31.33 |
| Poor | 17.50, 20.50, 23.50 | 25.33, 28.33, 31.33 |

At each of the 120 points multiply the decoded fraction by 6,912 or 11,664 information
bits and by 13 × 48,000 / (863,468 + 2 × 48,000). The earlier window (24) gained
148 frames and lost 126. The equally weighted means were 3,622.48 bit/s at 16 and
3,627.07 at 24. The gain was 0.13% (95% interval -0.06 to +0.31%, 20,000 paired
bootstrap draws of whole seeds across all points). This is a statistical tie.
On Poor at rung 13 and +100 ppm, 24 cost 79 bit/s on average across the three SNRs.

A shorter delay moves the clean interval's centre toward a larger advance. A slow
recording card makes the nominal grid progressively late. A fast card spends the
opposite margin, about 9.23 samples by the frame end at +100 ppm, more than the
8 available on Poor. The fixed 24 is empirical. Re-measure with M5 stride correction
or a first-arrival delay estimate. With corrected timing and a measured delay span
tau, the per-burst centre becomes (C - tau) / 2.

### Frame

[LTS][LTS][data symbols], each symbol CP + FFT, at the same per-carrier power throughout.
The per-carrier power is the nominal one; what peak control does to the data's gain and the
joins is tx's contract (tx.md), and the LTS measures the reference, not the data.

- **LTS:** unit modulus on every carrier, phases for the lowest envelope crest: Newman's phases
  and 31 drawn starts, each refined by alternating projections (clip the envelope at its mean
  power + 0.5 dB, restore unit modulus on the carriers). Both ends must hold identical cells on
  every platform, and an iterative float search need not converge alike everywhere. So the
  result is frozen as a table of 1/65536 turns, and a test reruns the search's best start to pin
  the table to it. The crest is 0.83 dB wideband and 1.10 dB at 500 Hz; v1's hand-designed set
  reached 1.3. Sent twice, identical. The pair's mean is the channel, their difference the
  noise, their rotation the residual CFO. tx never clips it (SPEC: the reference is low-crest,
  unclipped and identical on every rung).
- **Pilots:** BPSK +-1 at unit power from a fixed hash of (symbol, carrier). Carrier i of data
  symbol s is a pilot when (i - s) mod d = 0, so every carrier carries one every d symbols. Its
  regular revisit is the time interpolator's grid, without v1's wrap that gave five carriers two
  pilots a cycle.
- **Valid shapes:** a pilot spacing of at least 2 (0 has no grid, 1 leaves no data cell) and at
  least one air bit (`isValid`, asserted where the tables are built).
- **Data cells:** the rest, in symbol-then-carrier order; the codeword's air bits fill them
  MSB-first. When a cell's bits do not divide the air bits (32QAM, or 64QAM at 640 bits), the
  last data cell's spare bits are 0, and the receiver pins their LLRs. The last symbol's spare
  cells carry known points from the pilot hash, so they are pilots too. v1 sent them at zero
  power: the last symbol read low and its zeros entered the EVM.
- **Golden vectors:** both ends must build identical frames on every platform. Tests pin the
  LTS table, the pilot and spare-cell draws, the frame lengths of every rung and geometry and the
  32QAM label table exactly, and a modulated frame's samples within a float tolerance.
- **Constellations:** QPSK, 8PSK, 16QAM, 32QAM and 64QAM, unit mean power, Gray-labelled. One
  table of points and labels each; no code knows which constellation it handles. 32QAM: cross
  (mean power 20, against the 4 x 8 rectangle's 26, 1.1 dB) or the rectangle (exactly Gray). The
  one with the higher BICM mutual information at R2/3 is kept, computed in a test.

### Pilot spacing d: one per geometry, measured, provisional

d = 8 wideband and 6 at 500 Hz, on every rung: `pilotSpacing(geometry, rung)`, constexpr, and
`ofdmShape(geometry, rung, air_bits)`, the one place link and phy build a frame's shape. The
receiver must know d from the frame, so d is wire-visible; a test pins both values, and the
measurement below is their derivation.

- **The analytic derivation is optimistic.** The design asked d to maximise
  (1 - 1/d) I(eta / (1 + eta eps(d))), with I the constellation's BICM information per cell, eta
  the SNR at which I equals the rung's coded bits per cell and eps(d) the Wiener error on the
  design channel (2 ms, 1 Hz) at that noise and ICI. With the model's own eps it picks d = 11-15
  wideband and 8-14 at 500 Hz. But the model under-reports its error on the two-path channel
  (Channel estimate: 0.42 of the truth on Poor at 25 dB), and eta is the AWGN point, below a
  fading channel's. Larger d also leaves less margin for a channel faster than the design's.
- **Measured instead** (`ofdm_fer --pilot-spacing d`, 200 frames a point, ITU Poor, the design
  prior). 50 % FER Es/N0 in dB, then goodput (1 - 1/d)(1 - FER) near it:

  | geometry | rung | d = 4 | 5 | 6 | 8 | 10 | 11 | 15 |
  | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
  | wide | QPSK R1/4 | -0.69 | -0.55 | -0.55 | -0.42 | | | |
  | wide | QPSK R1/2 | | 3.52 | | 3.65 | | 3.81 | 3.97 |
  | wide | 16QAM R2/3 | | 11.98 | | 12.15 | | 12.33 | 12.69 |
  | wide | 64QAM R3/4 | | 19.36 | | 19.48 | | 19.91 | 21.56 |
  | 500 Hz | QPSK R1/2 | 3.65 | 3.62 | 3.67 | 3.81 | 4.01 | | |
  | 500 Hz | 16QAM R2/3 | 12.12 | 12.15 | 12.14 | 12.54 | 13.29 | | |
  | 500 Hz | 64QAM R3/4 | 19.54 | 19.63 | 19.70 | 20.46 | — | | |

  - Wideband, 5 against 8 costs 0.1-0.15 dB, and 8 sends the 2592 cells in 53 symbols with the
    LTS against 57 (7.55 % more error-free rate, not the pilot share's 9.375 %): 8 had the higher
    goodput at the SNRs measured, R1/4 included (v1's d = 5 there does not carry to this
    estimator, though R1/4 moves 0.27 dB from 4 to 8). 11 and 15 lose on the dense rungs (64QAM
    R3/4: 0.43 and 2.1 dB). On ITU Good every d from 5 to 15 lies within 0.3 dB.
  - At 500 Hz a symbol lasts twice as long, so the same d revisits a carrier half as often:
    wideband d = 8 every 192 ms, 500 Hz 4 every 187 ms, 6 every 280 ms, 8 every 373 ms. 8 costs
    0.4-0.8 dB on the dense rungs; 4, 5 and 6 measure alike. 6 sends the cells in 151 symbols
    against 8's 144: where 6 runs at 10 % FER, 8 breaks even at 14.2 %. The goodput at 16QAM
    R2/3, 12 dB (0.375 against 0.280) is a local win on the steep part of the curve, not
    evidence about the reliable side. The dash: 64QAM R3/4 at d = 10 never fell to 50 % up to
    24 dB, the top of that sweep.
  - One d per geometry: no rung gains more than ~0.2 dB from a d of its own; 500 Hz R1/4 is not
    measured.
- **Provisional**: the displayed shifts are 2.08 dB on wide 64QAM R3/4 for d = 15 against 8,
  and 0.40 and 0.76 dB on 500 Hz 16QAM R2/3 and 64QAM R3/4 for d = 8 against 6; the 0.1-0.2 dB ones
  are not resolved. Their uncertainty depends on each curve's local slope and on the paired
  outcomes. Illustratively, for independent arms of 200 frames and a curve falling 0.20 of FER a
  dB at its crossing (one-point linearisation), a 50 % crossing's 95 % half-width is ~0.35 dB,
  ~0.5 dB between two curves; at 0.10 a dB, twice that. Pairing (the same seeds) can improve on
  that when the arms' outcomes are positively correlated: seeds that decode alike in both add
  nothing to the difference at that common SNR, though the crossings can still move where the
  curves' local slopes differ.
  Before d is frozen for the wire:
  - score each d at common SNRs where the rung runs (its ~10 % FER region), as information
    bits x P(decode) / the frame's exact duration: frame lengths are quantised (2592 cells
    wideband: d = 5 57 symbols with the LTS, 8 53, 9 52, 10 and 11 51, 12 and 15 50), so 9,
    10 and 12 are the candidates beside 8; where d = 8 runs at 10 % FER, 11 breaks even at
    ~13.4 %;
  - per-frame outcomes on paired seeds across d (discordant frames each way, resampled), held-out
    seeds to confirm;
  - Moderate and every rung, and the rule: Good and Moderate held, a floor on Poor, then the
    throughput over a stated channel/SNR mix (and whether the winner changes with the mix).

### Demodulation

The input is the frame's analytic signal (`dsp::AnalyticFilter`, as for the robust waveform),
its `SymbolGrid` (the first LTS window's fractional start; the stride (N + CP) times the session's
clock ratio) and the CFO.

- **Each symbol.** The samples are mixed by -CFO with the phase counted from the frame's first
  sample, never from an absolute sample count, then read by one FFT. The window's fractional
  start and the advance are removed as a phase ramp over the passband bins, so a drifting card's
  symbols stay aligned to a fraction of a sample (100 ppm moves a 1.272 s frame by 6.1 samples).
- **Read as the stream arrives** (`OfdmGridReader`). A frame's grid is read symbol by symbol as
  each window arrives whole in the samples the caller keeps: each symbol's FFT runs once, at the
  grid's one phase reference, by the same routine the one-shot `OfdmFrontEnd::read` uses
  (`readSymbol`), so a stream pushed in any pieces reads the same cells bit for bit. A candidate
  reads its own prefix; a second CFO is a second grid (rx's budget: two grids, each symbol's FFT
  at most once per grid, docs/design/rx.md, OFDM step 6). A window that opened before the samples
  kept is unheard, never read from samples that are gone. Tested: a sample at a time and in
  pieces up to 6000, both geometries, at 7.3 Hz and 150 ppm, the cells the one-shot read's and
  the FFT count the heard symbols' (`theGridReaderReadsTheStreamInAnyPiecesWithEachFftOnce`; a
  reader recomputing from symbol 0 on each push fails it).
- **Drift within a window** is not removed: a carrier at bin b slides by b (ratio - 1) bins over
  the window, which leaks (pi b (ratio - 1))^2 / 3 of its power to its neighbours (-39 dB on the
  top wideband carrier at 100 ppm) and turns it by a fixed pi b (ratio - 1), which the channel
  estimate takes as part of H. Resampling by the tracked ratio would remove both, if a rung ever
  needs it (measured in the front end's test at +-200 ppm).
- **The window's place.** Use the [guard interval](#guard-interval) placement for
  the LTS pair and every data symbol at both CFOs. With nominal stride the advance
  is 24 samples wideband and 48 at 500 Hz. For a declared error interval [L, U] that
  fits, the equal-margin advance would be `(C - D + L + U) / 2` (rx.md, step 2).
  - At 500 Hz, 64QAM R3/4 on AWGN at 17 dB decoded from 96 early to 64 late with a = 48
    (`13e4c325`, `ofdm_fer --noise residual --advance A --lock-error E`, 200 frames from
    seed 1001). At +64 the window already overruns by 16 samples. Those decodes measure
    tolerance to lost orthogonality. At a = 4 and E = +32, the same seeds at `849be4a1`
    gave 6/200 with residual noise and 3/200 with the default truth noise (rx.md, step 2).
  - The Hann profile proposal was withdrawn. Coherent paths can move its minimum outside
    the clean interval. Step 2 of rx.md records the counterexample and the separate test
    required before considering an LTS difference-energy search. Neither moves the grid.
  - Boundary effects also matter. The analytic signal of a real CP-OFDM stream carries the
    Hilbert transform's 1/t tails from every symbol boundary, because the low carriers'
    sidelobes cross DC. An SSB link's offset and phase act on that analytic signal. The tails
    fall off with distance from the boundary. With a 96-sample wide CP, a clean channel
    and the ideal analytic signal, the wideband read's error is -33 dB mean, -25 dB on the
    lowest carrier at a = 4, and -40 / -30 dB at a = 48. At 500 Hz, far from DC, it is -50 dB
    at a = 4 and -66 dB at the centre.
- **Unheard symbols** (`heardSymbol`) give erasures and enter no statistic.
- **The image** is the analytic filter's stopband, tested at CFO +-100 Hz. v1 mixed the real
  signal with no filter and leaked a mirror image at any CFO.
  - **The filter alone** (`theReceiversImageOfASteadyToneIsItsTaps`): a 2 s steady tone, its
    transients dropped, fitted jointly at +f and -f. Every image equals the one the filter's taps
    give, and from 100 Hz up (the design's promise) it is under -60 dB:

    | tone (Hz) | 40.625 | 90.625 | 140.625 | 240.625 | 1165.625 | 1834.375 | 3006.25 |
    | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
    | image (dB) | -14.0 | -44.2 | -64.4 | -66.9 | -80.9 | -88.1 | -100.3 |

    These are the band edges at a dial of -100 to +100 Hz. A frame test cannot replace this
    one: at 0 Hz CFO a periodic OFDM window can put the image exactly on the orthogonal bins
    below 0 Hz, which no frame reads.
  - **A frame at a dial** (`aDialsErrorIsBounded`): noiseless 16QAM frames through the
    receiver's two-filter path, each carrier's error over its own fixed factor, 8 frames:

    | dial | wideband mean | lowest carrier | upper half (k = +1..+30) |
    | --- | ---: | ---: | ---: |
    | 0 Hz | -39.8 dB | -28.7 dB | -45.5 dB |
    | +7.3 to +100 Hz | within 1 dB of 0 Hz, every carrier | | |
    | -50 Hz | -37.3 dB | -24.2 dB | |
    | -100 Hz | -28.9 dB | -14.8 dB | -39.5 dB |

    At 500 Hz, at the geometry's pilot spacing of 6, the worst carrier is -69.3 dB at 0 Hz and
    -63.4 dB at -100 Hz. The test's limits are regression margins over these levels, not
    acceptance thresholds. The test now has an absolute ceiling at 0 Hz as well: a front end
    whose window reads 4 samples into the next symbol passed the old test, which compared each
    dial only to the same build's 0 Hz.
  - **At 0 Hz the error is the transmitted audio's own.** The modulator's symbols spread below
    0 Hz, and a real signal carries that part mirrored onto the lowest carriers (the Hilbert
    tails above). The complex path, which never makes real audio, reads the same.
  - **At -100 Hz** the lowest wide carrier remains at 40.625 Hz. Some of the shifted signal's
    spectral energy can cross DC and fold when the path takes the real part. The lowest carrier
    is also in the RX analytic filter's transition. The regression bounds their combined effect
    with the rest of the path.
  - **Which part is which** (`aNegativeDialsErrorIsTheRealAudiosFold`). The test builds four
    arms from the same shifted complex frames:
    - A: the frames as they are;
    - B: their real part through the ideal analytic signal (an FFT over the padded block);
    - C: their real part through the receiver's filter;
    - D: their real part through a filter of a 20 Hz transition.

    Rise of the lowest carrier's error at -100 Hz, 4 frames:

    | transmitter | A (complex) | B - A (the fold) | C - B (receiver's filter) | D - B |
    | --- | ---: | ---: | ---: | ---: |
    | its analytic filter | 0.0 dB | +13.5 dB | +0.4 dB | +0.3 dB |
    | ideal | 0.0 dB | +14.8 dB | +1.5 dB | +0.3 dB |

    So the fold is most of the error. The receiver's filter adds 0.4 to 1.5 dB, and a filter
    five times sharper takes that part away and leaves the fold. With an ideal transmitter the
    filter's part is larger: it keeps more of the spectrum near 0 Hz.
  - The test checks:
    - A reads every carrier within 0.2 dB of 0 Hz;
    - B raises the lowest carrier at least 10 dB;
    - C adds under 2 dB on any carrier;
    - D is within 0.5 dB of B.

    It also checks that arm C is the chain the other tests use, sample for sample. A front end
    that restarted its CFO phase every symbol fails A's check.
  - **As SNR loss.** An added error e is noise, so at an operating SNR S it costs
    10 log10(1 + e S). At 19 dB (the top wideband rung's 50 % point on ITU Good) that is:

    | dial | mean | lowest carrier |
    | --- | ---: | ---: |
    | 0 Hz | 0.04 dB | 0.4 dB |
    | -50 Hz | 0.06 dB | 1.2 dB |
    | -100 Hz | 0.4 dB | 5.6 dB |

    That covers additive, uncorrelated error only. The receiver cannot remove the fold, but its
    measured-noise reading counts it on the carriers it hurts. A TX symbol-edge window, which
    shrinks the sidelobes at their source, would remove it. On a radio, carriers pushed below
    the passband's edge are lost at any dial anyway, so this is a ceiling only for the lowest
    few carriers at a large negative dial.
  - The test fails (every dial) on v1's mistake: the real audio read with no analytic filter.
- **Residual CFO.** Two readings: the LTS pair's rotation over one symbol, and the slope of the
  pilots' common phase over the whole frame (least squares, weighted |H|^2 / sigma^2), each with
  its standard error. The pair's rotation is unambiguous within fs / (2 stride): +-20.8 Hz
  wideband, +-10.7 Hz at 500 Hz, unwrapped against the coarse CFO; the pilots' slope refines it. They are removed by the `ResidualCfo` rule DPSK uses; the frame is then
  demodulated again at the corrected CFO, so the inter-carrier interference goes too. Measured
  per frame and reported; the tracker's certification rules are sync's.
  - **The rotation's validity is apart from its error** (`LtsReading::rotation_valid`). The pair
    has an angle when both symbols were heard and its weighted resultant is nonzero; a
    cancelling sum has none, and its residual and error are NaN and nothing is significant (the
    channel and the difference are still read, unrotated: the noise floor needs no rotation). A
    perfectly coherent pair has an angle and an error of 0 (roundoff below 0 clamped to 0): a
    measured value, valid, never mistaken for a missing one. Until M4 both read error 0.
  - **The pair's fit is weighted by each carrier's noise** (`readLts`). The plain sum of
    y1 conj(y0) is the maximum-ratio fit only where the noise is flat: a carrier of QRM 40 dB
    over the noise, redrawn independently in each symbol, has a product of the QRM's size and
    random phase, which outweighs the whole band's coherent sum, and the de-rotation then
    cancels every carrier's channel reading (with the old chain the other carriers' estimate
    error, over the QRM test's 20 frames on ITU Good at 15 dB, rose 131 times wideband and 288
    at 500 Hz: aggregate figures, not per-carrier or rotation-only ones). The fit weights each
    carrier by 1 / its noise (the products' maximum-ratio weight at high SNR: the product
    already carries |h|^2, so |h|^2 / N would count it twice), read from the previous fit's
    difference (`noisePerCarrier`). The iteration is bounded, not proven to converge: at most
    `kLtsFits` (4) fits, ending early when the weights repeat; the reading is the last fit's,
    consistent with that fit, and after the last fit no weights are computed (applying them
    would take a fifth fit, with no convergence promised either). The first fit cannot use a noise
    reading: one wrong fit inflates every carrier's difference until the QRM carrier no longer
    stands out. It bounds each carrier's say instead, its product over its pair's power,
    |y1 conj(y0)| <= (|y0|^2 + |y1|^2) / 2: no carrier counts for more than one. A flat reading
    then gives equal weights and the plain fit, as before. Each noise and power is floored at
    the cells' rounding (eps^2 of the mean power), a numerical guard against a zero divisor, not
    a cap on one carrier's leverage.
    - What it covers: a single carrier of independently redrawn interference. A steady tone
      (or QRM whose two LTS draws happen to agree) is coherent across the pair: it cancels in
      the difference, reads as a carrier with no noise, and pulls the fit with the plain
      weights a flat reading gives (21 carriers, 20 at y0 = 0.875, y1 = 1.125 and one at 18 and
      18 e^(0.04 j): the second fit turns 0.0377 rad, nearly the tone's 0.04, and the small
      residual left on the tone's carrier can pool into the background noise: the interferer is
      missed, and gets no extra noise allowance). Two cells cannot tell it from an unusual channel. A
      bounded-influence fallback (one product dominating and disagreeing with the leave-one-out
      phase) is an experiment to weigh against genuine selective fading, not built.
    - Measured with the frame's own LTS reading as the estimate's noise, not the QRM's known
      power (ITU Good, 15 dB, QRM 40 dB over the noise; every frame's estimates checked full,
      scored on the same cells, finite; `theLtsReadingMissesOnlyQrmItsPairCannotSee`). The
      others' error against the same frames without QRM:

      | QRM's two LTS draws | wideband | 500 Hz |
      | --- | ---: | ---: |
      | opposite (the difference doubles it) | x1.01, worst frame x1.06 | x1.16, worst x2.34 |
      | independent, 100 frames | x1.60; one frame over 3x (x76.7) | x2.50; one (x199.7) |
      | equal (it cancels in the difference) | x139, 19 of 20 frames over 3x | x386, 20 of 20 |

      The weighting path works when the pair can see the QRM. With independent draws, every
      frame but one of the 100 reads within 1.64. In that one frame the two draws nearly agreed:
      the pair reads the carrier as clean (the blind spot above). The 4.1 and 8.8 reported
      before were that frame inside a 20-frame aggregate, not maxima. The test holds the
      independent case to at most 3 frames over 3x and an aggregate under 2.5 wideband, 4 at
      500 Hz: regression budgets on these seeds, not rates. QRM that starts after the pair (which
      then reads exactly as without it, `qrmAfterTheLtsLeavesTheLtsReadingAlone`) gives x36.9 and
      x216, every frame over 3x. Noise that moves within the frame is the pilots' residuals' to
      read (Behind an IF filter, below).
    - Those frames are 1296 cells at d = 8 on both geometries. On the production frame (2592 QPSK
      cells, d = 8 wideband and 51 data symbols, d = 6 at 500 Hz and 149;
      `theProductionFrameKeepsTheQrmFromTheSoftBits`), scored by what the soft bits see, the
      worst frame's rise of noise plus error on the other carriers:

      | the estimate's noise | wideband | 500 Hz |
      | --- | ---: | ---: |
      | the model's (the QRM's power known) | +0.01 dB | +0.55 dB (seed 520; x1.19 aggregate) |
      | the LTS reading, opposite draws | +0.01 dB | +0.47 dB |
      | the LTS reading, independent draws | +5.3 dB (one frame) | +9.0 dB (two frames) |
      | the LTS reading, QRM after the pair | +7.5 dB (every frame) | +11.8 dB |

      At 500 Hz a carrier of QRM costs its neighbours' interpolation even when its power is
      known: 21 carriers lose more to one carrier's missing observations than 59 do. The test
      holds the first two rows to 0.1 dB wideband and 1 dB at 500 Hz, regression budgets over
      these seeds. The ratio of errors alone (x3.3 on seed 520) says less: it does not weigh the
      error against the noise.

### Channel estimate

Two-sided Wiener interpolation over the whole frame (SPEC, fading), time and frequency
together (`phy/ofdm_estimate.cpp`). Not separable: a frequency stage after a time stage takes
the time stage's errors as independent across carriers, which they are not on a fading channel
(each carrier's interpolation misses the same motion). Built that way first, it reported 1/9 of
its true error on ITU Good at 25 dB.

- **Observations:** the LTS mean, at the pair's centre with noise sigma^2 / 2; every heard
  pilot and spare cell, with sigma^2 + delta |H|^2. Each cell's estimate uses the 32 the model
  correlates most with it (ties to the earlier, summed in index order, so every platform picks
  and adds the same): a CPU budget, one 32 x 32 Cholesky per cell. 16 and 24 left 20-60 % more
  error at 25 dB on Moderate and Poor.
- **Noise sigma_k^2, per carrier** (`noisePerCarrier`; the estimate tests and `ofdm_fer` by
  default still give the estimate the true noise plus the ICI, `ofdm_fer --noise read` this
  reading): from the LTS pair, de-rotated by its own reading (the fit's one lost degree of freedom of 2 N_c
  restored): E|y1 - y0|^2 / 2 = sigma^2 + (1 - Re R_t(T)) |H_k|^2. The motion term is to be
  subtracted only once measured, at the Doppler reading's lower bound; that reading is not built
  (M5), and until it is the reading keeps the term (a frame with no motion resolved keeps exactly
  this reading). The prior is never subtracted as if measured: on a still 500 Hz channel at
  20 dB the 1 Hz prior's term is 2.1 sigma^2, more than the noise itself. The noise is the noise;
  the fading is not noise (v1's in-frame noise counted multipath and Doppler and read up to 20 dB
  low).
  - Per carrier, because behind a radio's IF filter the noise follows the filter's shape. One
    value per frame would average the band edges into the mid-band and make its soft bits
    overconfident.
  - One frame gives each carrier one exponential reading (two real degrees of freedom), so the
    band is cut where its readings are significantly not flat and each carrier reads its
    piece's mean: circular binary segmentation. In each piece, the run of carriers whose readings
    best fit one noise inside and another outside (the likelihood ratio of two exponential means
    against one) is cut out when flat noise would give its share of the piece's sum with
    probability under 0.135 % each side: the share's law is exactly Beta(n_in, n - n_in), and
    the allowance is split by a weighted Bonferroni between the n - 1 single splits (a noisy
    stretch, one filter skirt) and the inner runs (a carrier of QRM, both of a filter's skirts),
    so a step keeps a single split's power and a spike is cut out whole. Both tails are summed
    in logs where they are small: a tail taken as 1 - CDF rounds to 0 under 1e-16, and a deep
    step's two candidates were then told apart by rounding (a run one carrier short of a 40 dB
    step's edge won, and read the edge on its own, 30 dB low).
    For integer counts, let `p_j` be the binomial mass at j hits in `n = total - 1`
    trials with probability x equal to the share. The Beta CDF is the mass at or above
    `k = inside`. Divide that mass by its first term. The resulting ratio obeys
    `R_n = 1`, `R_(j-1) = 1 + R_j (total-j)/j x/(1-x)` by adjacent binomial coefficients.
    Counting misses gives the same ratio S for the other side, relative to `p_(k-1)`.
    The CDF is `1 / (1 + (S/R_k) (k/(total-k)) ((1-x)/x))`. Each worker computes the
    ratios in logs with `log(1+exp(t)) = max(t,0) + log1p(exp(-abs(t)))`. This keeps
    deep tails finite without subtracting large log factorials or sharing the sign flag
    that `lgamma` writes on some platforms. Both recurrences together take `total - 2`
    steps per nondegenerate CDF, with constant storage. Plain binary
    segmentation lumped a QRM carrier's neighbour with it; fixed windows smeared a 10 dB step
    over four carriers. On synthetic readings (`tests/phy/test_ofdm_meter.cpp`, 4000 frames):
    flat noise reads as the whole band's mean (dB error within 10 % of it; false cuts 0.075 %
    of wideband frames), a 10 dB step, a 30 dB step to the band's edge and a 40 dB stopband are
    followed, a 30 dB QRM carrier is
    read on its own, and no carrier's mean reading falls below 0.75 of its truth. Through the
    decode chain without an IF filter, the largest displayed shift of the 50 % point against the
    true noise, across the 12 comparisons listed, was 0.05 dB (Measured, below: a displayed
    shift, not a resolution). The pilots' residuals read it where the data is (below); rx may
    pool it across a session's frames (M5).
  - What the cuts are not: the Beta law holds for independent exponential readings of one mean.
    The pair's fitted rotation couples the carriers, a filter and fading correlate them, and
    the runs are chosen from the same readings, so the tail is a cutting rule, not a per-carrier
    confidence interval. Its resolution, at 59 carriers on exact readings (pinned by
    `oneCarriersResolution`, each cutoff bracketed at both edges): one carrier inside the band
    is cut out above 58 (a^(-1/58) - 1) = 16.745 times the rest (12.24 dB; its allowance a is
    0.00135 / (58 x 57) = 4.08e-7), one at either edge above 12.550 (10.99 dB; a split's
    1.16e-5). Below that it is pooled, and the signs differ. In the inverse noise alone (the soft
    bits' real denominator also holds distortion, the estimate's error and the floor): a carrier
    at 10 dB is read as 1.15, its confidence overstated by 9.38 dB, the rest's understated by
    0.62 dB. A notch is cut when its one reading falls under the allowance times the rest's
    mean: a 40 dB notch's exponential draw under 4.08e-3 of its mean inside the band (0.408 % of
    frames), under 0.116 at an edge (10.99 %), one candidate with fixed neighbours; pooled, the
    notch's own confidence is understated and the rest's overstated by 0.074 dB (read 1.7 %
    low). The pilots' residuals,
    several readings a carrier, resolve far less (M5). A channel null is not a noise notch: there
    the motion term vanishes and the reading is the noise.
  - The fitted rotation's bias: the fit takes the pair's sum's own phase, which on noise alone
    removes more than the one degree of freedom restored. At zero signal the reading's mean is
    2 N_c / (2 N_c - 1) (1 - sqrt(pi) Gamma(N_c + 1/2) / (2 N_c Gamma(N_c))): 0.8924 wideband
    (-0.49 dB), 0.8275 at 500 Hz (-0.82 dB). With signal the sum's phase is the signal's. A Monte
    Carlo through `readLts` (a flat channel of per-carrier SNR s, a random phase per carrier,
    CN(0, 1) noise, 2,000,000 frames a point, 95 % intervals within +-0.0003): 0.8925 and 0.8275
    at zero signal; at s = -3 dB 0.9914 (-0.037 dB) wideband and 0.9740 (-0.114 dB) at 500 Hz;
    at 0 dB 0.9958 (-0.018 dB) and 0.9878 (-0.053 dB); at 3 dB 0.9980 and 0.9941. An independent
    numerical integration gives 0.9913 / 0.9738 at -3 dB and 0.9957 / 0.9877 at 0 dB. The
    weighted fit (Residual CFO, above) reads the same on that flat channel, within the intervals
    (0.8925 / 0.8278 at zero signal, 0.9914 / 0.9740 at -3 dB), in independent runs. That is not
    a paired interval on the difference (the weights depend on the data, so equal mean weights
    do not make the errors equal); false significance at zero residual and the bias under
    coloured noise are not measured.
  - It scales with the input (every rule is a ratio): the tests read the same at noise 1e-12 and
    1e6. Whole-chain gain invariance (the same samples at -40, 0 and +10 dB through rx) is rx's
    test (M5).
  - It reads the noise, not what an IF filter's skirt does to the data symbols (Behind an IF
    filter narrower than the band, below).
- **Time correlation:** ITU-R F.1487's Gaussian Doppler spectrum, R_t(dt) =
  exp(-(pi s dt)^2 / 2), with s the two-sigma spread (Good 0.1, Moderate 0.5, Poor 1 Hz). v1
  used Jakes's J0, which is not the HF channel's spectrum. s comes per frame from the pilots'
  correlation at lag d on each carrier (a cross term, so free of noise), inverted in closed
  form. A frame too short for a pilot pair d apart (480 info bits on a dense rung: 4 data
  symbols) has no reading, and the prior stands.
- **Frequency correlation:** a uniform delay profile with the channel's RMS delay spread,
  width W = sqrt(12) sigma_tau, R_f(df) = sinc(df W), centred on the frame's mean delay. The
  LTS's phase slope across carriers is removed before interpolating and restored after. The
  slope's sum of H_c conj(H_(c-1)) weights each step by the channel's power there (the
  power-weighted mean delay) and each product read through noise by its LMMSE share of signal
  under the frame's prior, P^2 / ((P + N_c / 2)(P + N_(c-1) / 2)). Where the noise is flat that
  is one factor (P / (P + N / 2))^2 below 1 at every step, which leaves the phase (the delay)
  as it was; at P = 0 no step counts and the delay reads 0. With P fixed, a stated noisy
  carrier's edge-noise times neighbour-signal term is at most half a signal step's,
  sqrt(x) / (1 + x) P with x = N_c / (2 P). That is not a bound on the delay's total RMS (its
  phase is a weighted random sum's, P is estimated and the other noise terms add); an unstated
  noisy carrier can move it any amount. Measured (`test_ofdm_power_delay.cpp`, a known 300 us
  path, 40 frames):
  - flat noise at 20 and 30 dB: the frames' RMS 3.8 and 1.1 us against a per-frame deviation
    of 4.1 and 1.3 derived to first order (high SNR), their mean consistent with no bias;
  - a 40 dB edge stated: 6.9 and 12.6 us RMS against a linearised 7.4 and 15.7 (the higher
    SNR's edge weighs more), held to a 29 us regression budget (half a step, 0.5 / 58 rad);
  - the same edge not stated: 233 and 73 us; the power from pairs 1.30 and 1.03 (unbiased,
    within 3 of its standard errors, spread by the edge weighted as clean; as each
    observation's power less its noise it was biased 2.7 and 1.17 times).
- **The prior's power P:** the frame's mean channel power per cell, from pairs of observations
  (`prior::crossPower`). Noise is independent from cell to cell, so a pair's product
  Re(o_i o_j*) has mean R_ij P whatever the noise reading says. Each observation is paired once
  with the one the model correlates most with it (its nearest neighbour; under any channel up
  to the design's the pair's true correlation is within a few percent of R_ij), and the products
  are fitted by weighted least squares (variance ((P + n_i)(P + n_j) + R_ij^2 P^2) / 2, iterated).
  The prior's P is the fit's mean given P >= 0 (a normal truncated at 0: m + s phi(z) / Phi(z)),
  never 0 where the pairs have spread: an estimate whose P is too low shrinks every cell toward
  0, one whose P is too high only averages less.
  - Why not each observation's power less its noise (the first form, kept as the pairs' start
    and the first delay's power, `prior::meanPower`): it reads P low by as much as the noise
    reading is high. An LTS pair reads the noise with 2 N_c degrees of freedom (42 at 500 Hz);
    Codex's 500 Hz QPSK R1/4 frame at -5.3 dB (seed 1308) read 1.94 times the noise, P - 0.94 N
    at P = N / 2, clamped to 0: the estimate was 0 and every cell's g 20 dB low on a frame
    whose bits still decoded. 7 of 2000 development frames at 500 Hz read P = 0 (seeds 1086,
    1119, 1308), every one failed. Test (`test_ofdm_power_delay.cpp`,
    aNoiseReadTwiceTooHighLeavesThePowerRead): that frame's mechanism at -3 dB a cell, 40 frames,
    the power never 0 and its mean P's.
  - The pairs across carriers need the mean delay out first: a first delay at the first form's
    power, then the delay again at the pairs' power.
  - Test (`tests/phy/test_ofdm_estimate.cpp`, aCarrierOfQrmLeavesTheOthersEstimated): a carrier
    of QRM 40 dB over the noise, its known power given to the estimate (the estimate's part
    alone; the frame's own reading, above, is the residuals'), on ITU Good at 15 dB, 20 frames,
    both geometries, no frame's error more than 3 times its clean frame's; the other
    carriers' estimate error (the QRM carrier and its neighbours not scored) is 1.01 times
    wideband and 1.14 times at 500 Hz the same frames' without it, and is what it says (-0.01,
    -0.06 dB on the soft bits' scale). Each part is needed (wideband, 500 Hz, aggregate over the
    20 frames): with none of them 131 and 288 times; the weighted power and slope alone 8.6 and 44; with the noise-weighted fit
    but no bounded first fit 4.7 and 5.9; the whole fit with the plain power and slope 168 and
    160. The RMS
  spread comes per frame from the LTS's correlation across carriers at lags of one or more
  (noise-free: 1 - R_f(df) = 2 pi^2 sigma_tau^2 df^2 for small df). W is a correlation width, not
  a delay limit, and is not capped at the CP. Two equal paths tau apart (ITU's channels) have
  sigma_tau = tau / 2, so W = sqrt(3) tau (3.46 ms on Poor).
  - Measured, not argued: the support-covering width W = tau (the robust Wiener argument)
    against the RMS-matched sqrt(3) tau, in the estimator's true-error test (40 frames, 32
    observations, wideband). At 25 dB W = tau left 1.7 (Good), 2.2 (Moderate) and 6.7 (Poor)
    times its reported error and more true error (Poor 1.38 of the noise against 0.41);
    sqrt(3) tau reported within 1.0-1.4 of the truth on every channel. 2 tau was within 10 % of
    sqrt(3) tau. At six carriers W = 2 ms gives R_f = +0.555 where the two-ray truth is -0.195
    (Codex): a uniform prior cannot follow a two-ray channel's negative correlation, and the
    RMS match is what keeps its error figure honest.
  - Each carrier's reading is weighted by its SNR, so a filtered-out band edge weighs nothing.
    An SSB filter's group delay near its edges would otherwise read as delay spread.
- **Each frame chooses its prior by its own prediction error** (`phy::choosePrior`): every pilot
  and spare cell of the data symbols is predicted from every other observation (leave one out)
  under a ladder of priors, the design channel's terms (1 Hz, 1 ms RMS: ITU Poor) doubled and
  halved three times, the delay spread's at the design Doppler, then the Doppler's at the chosen
  spread. A term narrows to the widest step whose residuals' power over the noise sums within
  one standard error of the least (Breiman's rule, on the paired cell-by-cell difference so the
  noise both priors see cancels), and widens past the design's only where it sums a standard error
  below it. Narrow only on evidence: a prior narrower than the channel underprices the estimate's
  error and loses the fade (v1: it cost ITU Poor half its frames).
  - Why: until 2026-12-14 every frame took the design channel's prior. On a still, flat channel
    it averaged far fewer pilots than the channel allows and overstated the estimate's error
    (Codex, 2000 development frames a row, the channel's own prior given: AWGN decodes +9 % at
    wideband and 500 Hz QPSK R1/4, +19 % at wideband 32QAM R2/3, same level); the residual noise
    subtracts that overstated error and read 3 % low, and the power from pairs read 1 / R high.
  - Why not a moment bound on the readings (each term its reading's upper 3-sigma bound, the
    first design): the LTS's 59 or 21 carriers rarely resolve a bound below the design channel at
    the low rungs, exactly where the averaging is worth most. The prediction error measures what
    the choice is for at every SNR.
  - Measured (`test_ofdm_prior.cpp`, 10 frames a point, true error over the noise, design /
    chosen / the channel's own): wideband AWGN 5 dB 0.122 / 0.040 / 0.030 and 20 dB 0.227 /
    0.078 / 0.056; Good 0.116 / 0.061 / 0.035 and 0.225 / 0.086 / 0.059; Moderate 0.113 / 0.078 /
    0.067 and 0.227 / 0.150 / 0.140; Poor (the design channel) 0.138 / 0.137 and 0.282 / 0.284;
    500 Hz alike. No fading frame chose a term narrower than its channel's. Nine leave-one-out
    passes, 11 ms a wideband frame and 7 ms at 500 Hz on an M-series Mac.
  - Decodes (Codex, 2000 paired development frames a row, 400 seeds x 5 levels, design / chosen /
    the channel's own): white wideband QPSK R1/4 1509 / 1674 / 1716, 32QAM R2/3 1381 / 1755 /
    1763, 500 Hz QPSK R1/4 1365 / 1549 / 1554; ITU Poor 607 / 619, 274 / 274, 283 / 306 (the
    design is Poor's own). On Poor a term came out narrower than the channel's in 1-3 % of frames.
  - The estimate is regressed on the best-fitting prior (`ChannelInputs::fit`, the step whose
    errors summed least, each term no wider than the chosen one's). A prior wider than the channel
    averages too few pilots, and its estimate carries noise the soft cells take as signal: the
    regression of the channel on it, beta, was 0.948 on white wideband QPSK R1/4 and the meter
    read +0.26 dB (500 Hz +0.23). Each cell is scaled by beta = P w^T r / w^T (P R + N) w under
    the fit's correlations with the chosen prior's weights, shrink only, and its error never
    below the claim. The residual noise prices each left-out cell's predicted error the same way,
    P - 2 w^T r + w^T (P R + N) w under the fit: the chosen prior's claim prices a channel as rough
    as the prior, which a channel nearer the fit is not, and the residual less it read the noise
    1.9 % low (the first pass 0.981 of the noise). Both are the plain estimate where the fit is
    the chosen prior.
    - Why not beta from the frame's moments, or from the noise each cell's weights pass: both rest
      on the power P's frame-to-frame sampling. A P read 1 % low at 20 dB claimed a 13-25-fold
      error, and a P read low on ITU Poor shrank its estimates (20 dB error 0.28 -> 0.49).
    - Measured (Codex, 800 seeds x 5 levels at 500 Hz QPSK R1/4 white, regression against none):
      decodes 3101 -> 3093 (-0.20 pp, [-0.45, +0.03]); the meter +0.26 -> +0.10 dB [0.07, 0.13],
      of which the projection is +0.12. The 1683 of 4000 frames whose fitted Doppler stayed
      above an eighth of the design's carry +0.09 of it (+0.21 dB each), the 2317 at an eighth
      +0.02: a frame alone cannot resolve a slow channel's Doppler at that SNR.
  - The call's frames pool their evidence (`phy::PriorEvidence`, `rx::PriorPool`): each term's
    error sums, their cell-by-cell products and the same per frame, all additive. A frame
    chooses on its own evidence summed with the call's earlier frames on the same path, so a slow
    channel's Doppler resolves over a few frames where one cannot. The pool decides only what the
    frame cannot: a frame whose own errors sum more than one standard error above its own choice
    at the pooled one keeps its own, wider or narrower. Narrower: a fade that starts mid-call
    widens on its first frame. Wider: a slow fade's single realisation (ITU Good's 0.1 Hz holds
    one draw over a frame) can be smoother than its ensemble, which the frame measures and the
    pool does not (pooled without this override, Good's estimates erred 9-11 % more than each
    frame's own at 500 Hz -2 dB and at 20 dB). The pool keeps a refuted frame's evidence; cleared
    instead, AWGN lost a third of its gain to chance refutations.
    - The paired difference's standard error is the larger of the cells' and, over two frames or
      more, the frames' (cluster-robust): a frame's leave-one-out predictors overlap, so its
      cells' errors correlate, and the cells' variance alone can understate the spread. Frames
      at different rungs pool as one: the test asks only the sign of the mean difference, which
      is the channel's on any pilot grid, and a mix only widens the spread.
    - The Doppler's evidence is read at the delay step chosen first, and pools only with frames
      read at the same step (`PriorEvidence::doppler`, one per delay step).
    - The pool sets the choice, never the fit: each term's least, which prices this frame's
      estimate and its residual (`PriorChoice::fit`), is the frame's own. A pooled fit is stale
      after a change, and the two directions differ: one learned on a still channel prices a
      fading frame's estimate too smooth and reads its noise high (the meter low: Codex, 200
      sessions a shape at 96a934e1, white then Poor, f7 0.09 dB (500 Hz) and 0.12 dB (wideband)
      below each frame alone's, f8 0.05, the fit carrying 0.085 of 0.086 dB); one learned on a
      fading channel would price a still frame's too rough and read its noise low, the meter's
      dangerous direction. The frame's own cannot do either. Its cost is the fit's share of a
      still channel's gain (wideband AWGN -2 dB 0.88 -> 0.94 of each frame alone).
    - Why pooled and not a finer ladder: the frames whose Doppler stays above an eighth are not
      at the ladder's end; their own evidence could not narrow them.
    - Measured (`test_ofdm_prior_pool.cpp`, ten-frame calls, frames 2-10, true error over the
      noise, each frame alone / pooled): wideband AWGN -2, 5, 20 dB 0.048 / 0.042, 0.050 / 0.039,
      0.065 / 0.057; Good 0.049 / 0.047, 0.048 / 0.042, 0.086 / 0.082; Moderate 0.062 / 0.062,
      0.080 / 0.074, 0.161 / 0.134; Poor within 2 %. 500 Hz AWGN 0.055 / 0.044, 0.046 / 0.037,
      0.066 / 0.058; Good 0.054 / 0.053, 0.062 / 0.054, 0.089 / 0.082; Moderate 0.136 / 0.130,
      0.120 / 0.111, 0.205 / 0.200; Poor within 3 %. Five AWGN frames then five ITU Poor:
      frames 2-10 within 1 % wideband and 5 % better at 500 Hz -2 dB.
    - Rate's calibration waits for the meter (its 95 % upper bound of optimism at most 0.1 dB, a
      tenth of the smallest rung step).
- **Estimate error** eps per cell is the Wiener formula's P - w^T r. The LLRs use it, and a
  test checks it against the path's own response (`tests/phy/test_ofdm_estimate.cpp`): AWGN,
  Good, Moderate and Poor at 10 and 25 dB, both geometries, the noise reading standing in for
  sigma^2 + delta with the Doppler's ICI, (pi sigma_f T)^2 / 3 of the cell power, until delta is
  built.
  - The target is absolute: the path's response times the read's own factor per carrier (the
    cell scale, the filters, the dial's and the window's phase), taken from a noiseless frame's
    LTS on a flat path. Nothing is fitted from the estimate. The first test fitted one complex
    gain per frame, which hid the estimate's own common gain and phase error (Codex); a test now
    turns the estimate 10 % and 0.05 rad and sees the error rise as predicted (7.00 against 7.19
    of the noise), where the fitted target saw 0.015.
  - On AWGN, Good and Moderate the noise plus eps it reports is within 0.25 dB of the truth at
    both SNRs and on both geometries. eps at 10 dB is small against the noise: 0.04 AWGN,
    0.05 Good, 0.09-0.15 Moderate, 0.21 wideband and 0.26 at 500 Hz on Poor (every one under
    1 dB).
  - On Poor at 25 dB it reports 0.42 of its true error wideband (-3.8 dB on the error alone,
    -1.15 dB on the soft bits' noise reading plus error, the ICI in it) and 0.69 at 500 Hz
    (-0.67 dB). The RMS-matched uniform prior cannot follow the two paths' own frequency
    correlation: two equal rays give cos(pi df tau), the prior sinc(df sqrt(3) tau), -0.195
    against +0.026 six carriers apart (the width comparison above, measured with the fitted
    target, read 1.0-1.4 there for that reason). With eps scaled 2.4 times, 16QAM R2/3 and
    64QAM R2/3 and R3/4 on Poor lost counts that differed by at most 2/200 per point (200 a
    point, 12 to 26 dB, both directions); the effect on individual frames and the correction
    from pilot residuals remain unmeasured. The test holds Poor at 25 dB to 1.5 dB, a temporary
    bound, and every other case to 1 dB. Open: an oracle two-ray covariance on paired seeds, to
    price the prior; delta's leave-one-out residuals (below) would measure the interpolation's
    real error at the pilots (not built).
- **No noise of 0.** Every noise the estimate and the soft bits use is at least the cells'
  rounding, (FLT_EPSILON log2 N)^2 of a power (`cellRounding`): a digital loopback's identical
  LTS pair reads a noise of exactly 0, and the Wiener solve and v would divide by it. Two scales:
  the estimate floors each observation's noise at the rounding of the frame's mean power (the
  solve's conditioning), the soft bits floor v at the rounding of the cell's own |H^|^2. A cell
  with neither channel nor noise is an erasure (z = g = 0). Tests: a noiseless 64QAM frame on
  both geometries at RX gains of -40, 0 and +10 dB gives finite LLRs, every one right; a heard
  frame whose estimate is no channel, no error and no noise gives LLRs of exactly 0, as does a
  silent one.
- **Distortion delta,** from leave-one-out residuals at the pilots: E|r|^2 = sigma^2 + delta P +
  eps_-p. It covers what the LTS cannot see, because the data is clipped and the LTS is not:
  tx's peak control, and a Doppler's inter-carrier leakage. It is kept when it stands out of its
  noise (0.27 %, sync's convention), and the interpolation then runs once more with it. v1
  thermal-only noise made its LLRs overconfident at high SNR, so its FER rose with SNR.

#### Data-aided estimate (approved 2026-12-14; in rx as the soft re-read)

The owner approved bringing data-aided estimation back (SPEC, What v2 leaves behind: the
decision-directed channel tracker) to build whichever data-aided candidate the measurements
favour. v1's tracker failed because hard decisions fed back as truth confirmed themselves and
were tuned to one constellation (BUG-8PSK-001). Its v2 form is general by construction:

- **The inputs.** `ChannelInputs::data`: each data cell's symbol as a decode knows it, its mean m
  and its variance about the mean (0: known, as an accepted block's re-encoded cells are; a soft
  decode's E[x] and E|x|^2 - |E[x]|^2 otherwise). Each is observed as a pilot is: y / m = h +
  (h e + n) / m, its noise (N + P var) / |m|^2, with P the channel's mean power from the pilots,
  spares and LTS pair. A mean under 10^-3 of the constellation's unit power is left out. The
  formula holds for every constellation; no rung, modulation or channel enters it.
- **Ranked by information.** Each cell's estimate takes a budget of observations (32). With data
  cells, whose noise spans orders of magnitude, the budget is filled by r^2 / (P + noise), the
  share of the cell one observation alone would explain, not by correlation alone: an uncertain
  symbol next to the cell must not displace a pilot further away (ranked by correlation, symbols
  stated with a variance of 100 crowded the pilots out and the error rose 4x). Pilots, spares
  and the LTS pair alone keep the correlation ranking every measurement so far was taken with;
  whether the information ranking also helps them (a QRM carrier's pilots would rank lower) is
  open, an A/B before any change.
- **No self-confirmation.** Each data cell's estimate leaves its own observation out (the
  estimator's leave-one-out), so a decode's symbol never reaches the channel that cell is then
  equalised with. Test: one data cell in 20 given a wrong QPSK point stated as known, the rest
  unknown, on ITU Poor at 25 dB: each wrong cell's equalised value moves 2.8 % of the way toward
  its wrong symbol (bound 6 %); with its own observation in it moved 15.5 %.
- **Honest error.** Known cells drop the estimate's error below the pilots' alone on ITU
  Good and Moderate at 10 dB (0.75 x and 0.53 x the pilots' error), and its predicted error
  stays within 1 dB of the true one; a symbol stated with a variance of 100 changes the error by
  under 20 %
  (tests/phy/test_ofdm_data_aided.cpp).
- **Measured, then built.** `ofdm_fer --estimate truth|oracle|redecode|resoft` (tools.md) gives
  the ceiling (the true channel), the bound of any data aid (every data cell known) and the
  candidates. rx reads no data cells until a candidate is measured and agreed.
- **The ceiling (2026-12-15, 32 cases: wide and 500 Hz, AWGN/Good/Moderate/Poor, QPSK R1/4 and
  R2/3, 16QAM, 64QAM; 200 frames a point, seeds 52101-52300).** Gain over the receiver at 50 %
  FER: the true channel +0.0-0.4 dB on AWGN and Good, +0.35-0.84 on Moderate, +0.7-1.4 on Poor
  (part of it the Doppler's ICI, which the noiseless copy also cancels and no estimator can);
  every data cell known recovers about half of that (Poor +0.34-0.71, Moderate +0.15-0.38).
  Buildable: a failed frame re-read with its bits' extrinsic information as soft symbols
  (resoft) +0.37-0.45 dB on Poor QPSK R1/4, +0.19-0.22 at R2/3, +0.11-0.21 on Moderate QPSK,
  about 0 on AWGN, Good and 64QAM; the failed decode's hard decisions (redecode) less. Ruled out
  by measurement: the next member's LTS pair observed too (+0-0.12), a budget of 64 or 128
  observations (<= 0.09), the profile's own prior in place of the frame's chosen one (none;
  worse at 500 Hz).
- **The choice (agreed by the owners and Codex, 2026-12-15): resoft, on failed members only.**
  One retry a member, after every ordinary attempt has failed, on the named candidate's primary
  decode (its input LLRs, posterior, grid, tables and known bits kept together); NoEnergy is
  skipped; a rescued block passes the same acceptance; nothing read from unverified data
  becomes state for the next member. Its extrinsic's scale is calibrated first (ofdm_fer
  --extrinsic-scale, one global scale picked on seeds 53401-53600, confirmed on 53601-53800,
  scored on every frame); then the Pi 5's worst case and a whole-call A/B decide whether it ships.

### Soft bits

Per data cell: y, H^ and v = sigma^2 + delta |H^|^2 + eps, at unit mean cell power.

- **One statistic.** Each cell becomes a matched-filter output z = conj(H^) y / v and a gain
  g = |H^|^2 / v. For each point s, log p = 2 Re(conj(s) z) - g |s|^2. Bit LLRs marginalise
  every point (log-sum-exp), from the constellation's table.
- **No special cases.** There are no per-modulation margins (v1 had five), no erasure gate (a
  cell whose |H^|^2 is small next to v gives soft bits near zero by itself), and no clip beyond
  fec's.
- **Combining.** Receptions of one frame add their z and g (maximum-ratio combining): exact
  for a known channel, so a lone reception is the one-copy sum. These are phy's `SoftSymbols`
  for OFDM.
  - It requires a resend to carry bit-identical cells: the same air bits, pilots and pad. This
    is a requirement on link and tx: a resend may never change the interleave, the puncturing or
    the pad.
- **Built** (`ofdmSoftCells`, `ofdmLlrs`, `OfdmSoftCells::add`): a cell of an unheard symbol
  holds z = g = 0, and the last data cell leaves out the points its 0 spare bits rule out. Through
  the whole receiver (front end, LTS, channel estimate, soft bits), 16QAM at 12 dB, 10 frames a
  channel: the bit errors are 0.97-1.03 of what the soft bits expect on AWGN, Good, Moderate and
  Poor, wideband and 500 Hz (`tests/phy/test_ofdm_soft.cpp`). The estimate costs little against
  the true channel: bit error rate 0.0302 against 0.0296 on AWGN, 0.102 against 0.090 on Poor
  (wideband).

### Measured (FER, the decode chain)

`tools/ofdm_fer` (docs/design/tools.md): v1's production frame (2592 data cells), fec's turbo
code, the whole OFDM receiver; 100 frames a point, 2 dB steps, seed 1; pilot spacing by v1's rule
(5 at R1/4 and the dense R3/4, else 8), measured before d was frozen. Per-carrier Es/N0 at 50 %
FER (logit-interpolated, about +-0.3 dB), with the design channel's prior (as before a reading
resolves):

| rung | Good | Moderate | Poor | 500 Hz Good | 500 Hz Moderate | v1, wideband Good |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| QPSK R1/4 | < 0 | < 0 | < 0 | 0.0 | < 0 | 5.3 |
| QPSK R1/2 | 2.4 | 2.7 | 3.6 | 3.4 | 3.4 | 7.7 |
| QPSK R2/3 | 5.3 | 5.9 | 6.3 | 6.1 | 6.5 | 10.7 |
| QPSK R3/4 | 6.9 | 7.9 | 8.2 | 7.8 | 8.4 | 12.7 |
| 8PSK R2/3 | 9.1 | 9.8 | 10.1 | 9.8 | 10.3 | 15.1 |
| 16QAM R2/3 | 11.0 | 11.6 | 12.0 | 11.7 | 12.2 | 12.5 / 14.7 |
| 16QAM R3/4 | 12.7 | 13.4 | 14.0 | 13.7 | 14.1 | 16.4 |
| 32QAM R2/3 | 14.3 | 15.0 | 15.7 | 15.3 | 15.5 | 19.2 |
| 64QAM R2/3 | 16.1 | 16.5 | 17.3 | 16.9 | 17.1 | 19.2 |
| 64QAM R3/4 | 17.9 | 18.6 | 19.3 | 18.7 | 19.1 | 20.4 |

- **v1's column** is its measured 50 % points plus 0.35 dB: QPSK and 8PSK on its LDPC frames
  (latent_rate_controller, 2026-11-08), 16QAM and up on its turbo frames, from two sweeps that
  disagree by 2.2 dB on 16QAM R2/3 (12.1 with 64QAM, 14.3 with 16QAM R3/4 and 32QAM). Its runs
  carried its sync at a 7.3 Hz dial; these carry none (the grid and the dial are known exactly, the
  noise is the true noise plus the ICI, and a frame decodes when its information is the sent
  information, where rx will check a CRC). So the gap (1.4-6.0 dB) bounds the gain
  from above. Against v1's lowest reading every rung is lower, as the M4 gate asks; the like-for-like
  number waits for rx's sync and tx's peak control (M5).
- **Without a scale:** against QPSK R1/2, v1's dense rungs sat further out on Moderate (8PSK R2/3
  +9.5 dB, 16QAM R2/3 +14.0) with 17-31 % error floors; here +7.1 and +8.9, and no floor
  observed: 0 of 100 frames lost at 28 dB on every rung (each a 95 % upper bound of 3.7 %). At 500 Hz on Good, v1's spacing was +7.2 (8PSK R2/3), +10.8 (16QAM
  R2/3), +21.8 (64QAM R3/4); here +6.4, +8.3, +15.3.
- **Poor** decodes every rung, 64QAM R3/4 at 19.3 dB; v1 ran QPSK R1/2 at 15 dB there. The CP
  holds Poor's 2 ms. This sweep omitted 500 Hz on Poor; the pilot-spacing measurement (Pilot
  spacing d, 200 frames a point) has it at d = 6: QPSK R1/2 3.7, 16QAM R2/3 12.1, 64QAM R3/4
  19.7 dB.
- **Tails:** a flat 500 Hz channel on Good is an outage (64QAM R3/4 still loses 5 % at 26 dB),
  and wideband Good, two paths 0.5 ms apart, fades nearly flat across the band too (a frame lost
  at 12 dB on QPSK R1/4 decodes at 16 dB: a fade, not a floor). Moderate's 1 ms paths give the
  band two fades' worth of diversity, and its tails end sooner.
- **The design prior's cost** against the channel's own (`--prior channel`): 0.1-0.6 dB on Good,
  0.0-0.4 dB on Moderate. Each frame now chooses its own (`--prior chosen`, the default since
  2026-12-14); these tables were read with `--prior design`.

### Measured (AWGN: each rung's decode threshold)

The threshold `eta_r` the transmitter's shaping is chosen against (tx.md: a setting is priced by the
channel SNR a rung then needs, `eta_r / (g (1 - eta_r d))`, from its power gain g and distortion d)
and rate's link model reads. `ofdm_fer --fading awgn --noise residual` (the receiver's own noise
reading, with the CFO residual removed), the design prior, dial +7.3 Hz, d 8 wideband and 6 at
500 Hz, 200 frames a point on a 0.25 dB grid, first seed 1001, on the build 0a04e5ea. Per-carrier
Es/N0 in dB, linearly interpolated between the two grid points that straddle the FER:

| rung | wide 50 % | wide 10 % | 500 Hz 50 % | 500 Hz 10 % |
| --- | ---: | ---: | ---: | ---: |
| QPSK R1/4 | -2.28 | -1.87 | -2.13 | -1.68 |
| QPSK R1/2 | 1.11 | 1.38 | 1.13 | 1.43 |
| QPSK R2/3 | 3.21 | 3.46 | 3.21 | 3.46 |
| QPSK R3/4 | 4.30 | 4.56 | 4.28 | 4.57 |
| 8PSK R2/3 | 7.00 | 7.23 | 7.03 | 7.23 |
| 16QAM R2/3 | 9.17 | 9.43 | 9.15 | 9.40 |
| 16QAM R3/4 | 10.48 | 10.72 | 10.51 | 10.72 |
| 32QAM R2/3 | 12.71 | 12.96 | 12.67 | 12.92 |
| 64QAM R2/3 | 14.25 | 14.47 | 14.17 | 14.42 |
| 64QAM R3/4 | 15.91 | 16.18 | 15.83 | 15.98 |

- The two geometries agree within 0.17 dB at 50 %, as they should on AWGN: the per-carrier power
  is the same and the frame is the same code.
- The waterfalls are steep: 50 % to 10 % in 0.2-0.45 dB, steepest on the long dense codes. An
  independent 100-frame locator (1 dB grid, first seed 1) put every 50 % point within 0.3 dB of
  these.
- Below QPSK R1/2 the step to R1/4 is 3.4 dB; above it the rungs are 1.1-2.8 dB apart.
- Not yet behind tx's peak control or rx's sync: these are the decode chain's thresholds with the
  frame's grid known, the number a shaping's distortion is added to.

**The held basis (CP 128, 2026-12-14).** The table above was read at wideband CP 96. The thresholds
the tests hold (`tests/ofdm_awgn_thresholds.hpp`) were re-measured on the geometry phy builds:
wideband CP 128 / advance 24 / d 8, 500 Hz CP 192 / advance 48 / d 6, one binary for both
(`ofdm_fer` d13742b9, executable SHA-256 0ea367a2...), seeds 1001-1400 at every level, 0.1 dB steps
over +-0.4 dB around each point, linear interpolation (linear and logit agree within 0.0015 dB at
50 %, 0.009 at 10 %), 95 % intervals from 20,000 whole-seed bootstrap draws (Codex):

| rung | wide 50 % | 95 % interval | 500 Hz 50 % | 95 % interval |
| --- | ---: | --- | ---: | --- |
| QPSK R1/4 | -2.2765 | -2.3024 to -2.2482 | -2.1375 | -2.1643 to -2.1059 |
| QPSK R1/2 | 1.0971 | 1.0801 to 1.1138 | 1.1353 | 1.1133 to 1.1592 |
| QPSK R2/3 | 3.2055 | 3.1879 to 3.2250 | 3.2111 | 3.1884 to 3.2316 |
| QPSK R3/4 | 4.2848 | 4.2633 to 4.3059 | 4.2811 | 4.2598 to 4.3015 |
| 8PSK R2/3 | 7.0009 | 6.9855 to 7.0189 | 7.0149 | 6.9963 to 7.0359 |
| 16QAM R2/3 | 9.1424 | 9.1279 to 9.1564 | 9.1518 | 9.1358 to 9.1680 |
| 16QAM R3/4 | 10.4698 | 10.4514 to 10.4870 | 10.4916 | 10.4751 to 10.5108 |
| 32QAM R2/3 | 12.6562 | 12.6424 to 12.6687 | 12.6762 | 12.6589 to 12.6914 |
| 64QAM R2/3 | 14.1856 | 14.1727 to 14.1986 | 14.1903 | 14.1746 to 14.2038 |
| 64QAM R3/4 | 15.8087 | 15.7919 to 15.8242 | 15.7992 | 15.7852 to 15.8142 |

- 64QAM R3/4 at 10 %, the highest SNR a receiver meter serves: 16.0003 dB wideband (15.9672 to
  16.0281; 16.13 at CP 96 / advance 0, the advance driving the move), 15.9692 at 500 Hz (15.9567
  to 15.9867).
- The wideband grid reproduces the M4 repeat's 800 common frame decisions exactly; no bootstrap
  crossing fell outside a grid.
- The raw outcomes, manifests, per-level counts, bootstrap code and a second scorer in exact
  fractions are kept off the repository with the measurement's SHA256SUMS (wide c427d9be...,
  500 Hz a0590b6b...).
- `theBasisIsTheGeometry` holds the table to this geometry: a CP or advance change re-measures it
  and re-derives tx's clip tables.

### Measured (the noise reading's cost)

`ofdm_fer --noise read` against `--noise truth`, no IF filter, 200 frames a point, seed 1, the
geometry's own d, the 50 % point interpolated. Both arms decode the same frames (frame f of a
point is seed + f: the same bits, channel and noise), so the comparison is paired, but the tool
keeps only totals. The largest displayed absolute shift across the 12 comparisons is 0.05 dB
(wide Good 16QAM R2/3, 11.77 -> 11.82 dB), a displayed shift, not a resolution. Even 0 disagreeing frames in 200 paired trials leaves a one-sided 95 % upper
bound of 1.49 % on the disagreement rate, and that is not an interval on the crossing. A
per-frame record (seed, SNR, outcome) for each arm, resampled jointly, would give one:

| geometry, channel | QPSK R1/2 | 16QAM R2/3 | 64QAM R3/4 |
| --- | ---: | ---: | ---: |
| wide, Good | 3.00 -> 3.03 | 11.77 -> 11.82 | 18.68 -> 18.68 |
| wide, Poor | 3.65 -> 3.62 | 12.15 -> 12.15 | 19.48 -> 19.48 |
| 500 Hz, Good | 3.30 -> 3.33 | 11.55 -> 11.58 | 18.53 -> 18.52 |
| 500 Hz, Poor | 3.67 -> 3.68 | 12.14 -> 12.16 | 19.70 -> 19.70 |

The reading holds the motion term (1 - R_t(T)) |H_k|^2 too, unsubtracted until a Doppler reading
exists: on Poor at 64QAM's SNRs it is several times the noise on the strong carriers, and it
costs nothing measurable (it over-reads the noise where the cells are strongest).

These are controlled decoder comparisons, not link results: the tool gives the receiver the
frame's start, the IF filter's latency, the stride, the dial offset and the design prior, judges
a decode by the true bits, and sends no peak control. M4's acceptance runs through rx.

### Measured (fading thresholds, the receiver's own noise reading)

The M4 PHY arm on fading, the AWGN section's method: `ofdm_fer --noise residual`, the design prior,
dial +7.3 Hz, d 8 wideband and 6 at 500 Hz, 400 frames a point on a 0.5 dB grid, first seed 1001,
on the tools build e088d065, extended 6 dB down where a grid started under 50 % FER. The window's
advance in this measurement was 0 wideband (96-sample CP) and 48 at 500 Hz.
What the receiver is handed from truth: the symbol grid (timing and stride, no clock offset) and
the dial. The channel is estimated from the pilots (phy::estimateChannel) and the noise from the
pilots' leave-one-out residuals; no true H or N0 enters. Per-carrier Es/N0 in dB at 50 % / 10 %
FER, linearly interpolated:

| rung | wide Good | wide Moderate | 500 Hz Good | 500 Hz Moderate |
| --- | ---: | ---: | ---: | ---: |
| QPSK R1/4 | -1.00 / 4.20 | -1.02 / 2.69 | -0.25 / 3.94 | -0.82 / 1.64 |
| QPSK R1/2 | 2.96 / 8.21 | 2.93 / 6.83 | 3.28 / 8.05 | 3.27 / 5.40 |
| QPSK R2/3 | 5.81 / 11.42 | 5.88 / 9.85 | 6.02 / 11.25 | 6.31 / 8.57 |
| QPSK R3/4 | 7.33 / 13.19 | 7.58 / 11.79 | 7.50 / 13.00 | 8.11 / 10.46 |
| 8PSK R2/3 | 9.67 / 15.06 | 9.72 / 13.62 | 9.72 / 14.79 | 9.96 / 12.20 |
| 16QAM R2/3 | 11.63 / 17.00 | 11.66 / 15.50 | 11.72 / 16.81 | 11.97 / 14.19 |
| 16QAM R3/4 | 13.41 / 18.94 | 13.44 / 17.50 | 13.42 / 18.79 | 13.87 / 16.16 |
| 32QAM R2/3 | 15.15 / 20.55 | 15.16 / 19.00 | 15.19 / 20.22 | 15.49 / 17.66 |
| 64QAM R2/3 | 16.67 / 22.17 | 16.64 / 20.47 | 16.67 / 21.69 | 16.92 / 19.16 |
| 64QAM R3/4 | 18.57 / 24.06 | 18.66 / 22.67 | 18.62 / 23.75 | 18.98 / 21.32 |

- **No error floor observed at the sampled points:** every grid ends at 0 of 400 frames lost, on
  every rung, both geometries, both channels (each, as independent trials, an exact one-sided 95 %
  upper bound of 0.75 %; this neither excludes a lower floor nor bounds all rows at once). The AWGN rows of this sweep agree with the
  AWGN section's within 0.07 dB at 50 %, on both geometries.
- **Against v1** (wideband, v1's points + 0.35 dB, main's LATENT_ANCHOR_MEASUREMENT_2026_11_08):
  v2's 50 % points sit 3.0-5.6 dB under v1's on AWGN, 4.7-9.0 dB on Good and 6.4-11.7 dB on
  Moderate, where v1's dense rungs had 17-31 % floors. Three mechanisms, none of them a genie:
  v1 counted a frame good only when all of its 8-16 LDPC codewords passed, where v2 sends one
  turbo codeword; v1's tool ran its real sync, where this arm is handed timing (sync.md prices
  that apart: 0.1 dB or less except wideband 64QAM R3/4 on Good, +0.76); and v1's Moderate floors
  were its coherent tracking. On AWGN v1's QPSK R1/2 sat about 5 dB from capacity (unconstrained
  capacity at R1/2 is 0 dB Es/N0 per carrier); v2's sits 1.2: v1's implementation loss, not
  optimism here. QPSK R1/4 sits 1.6 dB and 64QAM R3/4 2.5 dB from unconstrained capacity (about
  1.5 of it the square constellation's shaping loss).
- **500 Hz against wideband**, the largest absolute difference over the rungs: AWGN 0.10 dB at
  50 % and 0.36 at 10 % (64QAM R3/4); Good 0.75 at 50 % (QPSK R1/4, -1.00 against -0.25) and 0.48
  at 10 % (64QAM R2/3); Moderate 0.53 at 50 % and 1.43 at 10 % (QPSK R1/2). On Moderate the 7 s
  frame spans several fades and wins at 10 %: QPSK R1/2 5.40 against 6.83, 64QAM R3/4 21.32
  against 22.67.

### Measured (the wide rows at CP 128, advance 24)

The wideband rows above (AWGN and fading) re-run at the decided geometry, CP 128 and the FFT
window opened 24 samples early (Guard interval), with nothing else changed: the same grids, 400
frames a point, seeds 1001-1400, extensions by the same rule, `ofdm_fer --cp 128 --advance 24` on
the study tool d13742b9 (codex-cli; 454,400 decisions, a SHA-256 manifest per CSV). Rescored
here independently from the raw outcomes, every grid paired by level and seed with the CP 96 run
but Moderate QPSK R2/3, whose CP 96 grid alone needed the 6 dB extension. The CP 96 baseline is
the previous section's sweep (400 frames a point on a 0.5 dB grid, tools build e088d065,
advance 0), AWGN included; its AWGN rows are not the AWGN section's (200 frames a point on 0.25
dB, a separate run: 64QAM R3/4 15.91 / 16.18 there, 15.86 / 16.34 here), so the AWGN shifts are
read against the column below, not that table. The rescoring script reproduces the previous
section's fading rows and returns zero shift against itself. Per-carrier Es/N0 in dB, CP 96 ->
CP 128 (shift, from the unrounded crossings):

| rung | AWGN 50 % | AWGN 10 % | Good 50 % | Good 10 % | Moderate 50 % | Moderate 10 % |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| QPSK R1/4 | -2.26 -> -2.25 (+0.00) | -1.82 -> -1.84 (-0.02) | -1.00 -> -0.95 (+0.05) | 4.20 -> 4.21 (+0.01) | -1.02 -> -1.12 (-0.10) | 2.69 -> 2.65 (-0.03) |
| QPSK R1/2 | 1.17 -> 1.15 (-0.02) | 1.44 -> 1.43 (-0.01) | 2.96 -> 2.98 (+0.01) | 8.21 -> 8.14 (-0.07) | 2.93 -> 2.96 (+0.03) | 6.83 -> 6.82 (-0.02) |
| QPSK R2/3 | 3.23 -> 3.23 (-0.00) | 3.46 -> 3.46 (-0.01) | 5.81 -> 5.88 (+0.07) | 11.42 -> 11.28 (-0.14) | 5.88 -> 6.00 (+0.12) | 9.85 -> 9.82 (-0.03) |
| QPSK R3/4 | 4.28 -> 4.28 (-0.00) | 4.63 -> 4.65 (+0.02) | 7.33 -> 7.40 (+0.07) | 13.19 -> 13.14 (-0.05) | 7.58 -> 7.58 (-0.00) | 11.79 -> 11.68 (-0.12) |
| 8PSK R2/3 | 7.00 -> 7.02 (+0.01) | 7.40 -> 7.41 (+0.00) | 9.67 -> 9.65 (-0.02) | 15.06 -> 15.14 (+0.08) | 9.72 -> 9.66 (-0.06) | 13.62 -> 13.50 (-0.12) |
| 16QAM R2/3 | 9.23 -> 9.20 (-0.02) | 9.45 -> 9.44 (-0.01) | 11.63 -> 11.67 (+0.04) | 17.00 -> 17.10 (+0.10) | 11.66 -> 11.70 (+0.03) | 15.50 -> 15.46 (-0.04) |
| 16QAM R3/4 | 10.50 -> 10.43 (-0.07) | 10.90 -> 10.89 (-0.01) | 13.41 -> 13.38 (-0.03) | 18.94 -> 19.04 (+0.10) | 13.44 -> 13.48 (+0.04) | 17.50 -> 17.38 (-0.12) |
| 32QAM R2/3 | 12.74 -> 12.73 (-0.01) | 12.96 -> 12.95 (-0.01) | 15.15 -> 15.17 (+0.02) | 20.55 -> 20.43 (-0.12) | 15.16 -> 15.14 (-0.02) | 19.00 -> 18.92 (-0.08) |
| 64QAM R2/3 | 14.26 -> 14.23 (-0.02) | 14.47 -> 14.45 (-0.02) | 16.67 -> 16.66 (-0.01) | 22.17 -> 22.00 (-0.17) | 16.64 -> 16.64 (+0.00) | 20.47 -> 20.45 (-0.02) |
| 64QAM R3/4 | 15.86 -> 15.77 (-0.08) | 16.34 -> 15.99 (-0.35) | 18.57 -> 18.58 (+0.01) | 24.06 -> 24.08 (+0.02) | 18.66 -> 18.52 (-0.14) | 22.67 -> 22.46 (-0.20) |

- **Sensitivity unchanged where this arm can see it:** 50 of the 60 shifts lie within 0.1 dB;
  of the other ten, nine are gains (eight at the 10 % point, up to -0.35 on AWGN 64QAM R3/4) and
  one a loss, +0.12 (Moderate QPSK R2/3 at 50 %, the grid without a paired extension). Each is
  interpolated on a 0.5 dB grid, a measured estimate: the -0.35 sits next to a CP 128 point of
  365/400 decoded, five frames from the 10 % count. That it comes from the filter chain's
  boundary leak (-28.6 dB at advance 0, -36.6 at 24, codex-cli's exact second moments) is a
  plausible cause, not one this arm isolates. The arm is handed timing at nominal stride with no
  clock offset, on channels whose spread is under the design delay: the CP 128 study's gains
  (ITU Poor, a card's clock walk, an IF) are outside it, and are that study's to state.
- **The airtime is the cost:** a symbol of 1,152 samples against 1,120 lasts 2.86 % longer, so
  every rung's zero-FER payload rate falls 2.78 % a frame (64QAM R3/4 9,367 -> 9,107 bit/s).
  Counted per burst (link.md: 13 frames in 863,468 samples against 14 in 900,492, anchor,
  descriptor and the filter's support included, the ACK excluded) it is 3.16 % (8,645 -> 8,371).
  The best rung's payload goodput averaged over each channel's common grid falls 2.53 % / 2.56 % /
  2.60 % a frame and 2.91 % / 2.94 % / 2.98 % a burst on AWGN / Good / Moderate: the airtime
  cost less what the sensitivity shifts return.
- **No error floor at the sampled points**, as above: every grid ends at 0 of 400 lost.

### Measured (the 500 Hz frame's length)

2592 cells (149 data symbols, 338,240 samples, 7.05 s) against 648 (38 symbols, 89,600, 1.87 s),
`ofdm_fer --frame-cells 648`, rungs 4-13, Good and Moderate, 400 frames a point, 0.5 dB grids from
each rung's 50 % point - 3 to its 10 % point + 4, first seed 3001, the method above. Scored by
goodput, (1 - FER) x payload bits over each frame's share of its burst: the payload is the
information bits the rate's share in whole bytes leaves (tools/ofdm_fer) less the data header (6
bytes) and CRC (4), so 1216 of 1296 bits at QPSK R1/4 on 2592 cells and 240 of 320 on 648; the
share is the anchor (105,600 samples), the descriptor (47,040) and W frames under the 19 s
key-down bound, W = 2 long (8.64 s a frame) and 8 short (2.26 s); the ACK round, one per burst in
both, left out. At zero FER, framing and byte rounding alone give 64QAM R3/4 1341 against 1251
payload bps (+7.2 %; information bits 1351 against 1286, +5.0 %). The same 400 seeds run at every
SNR of a rung, so uncertainty across SNRs resamples each seed's whole history (2000 draws).

- **Each rung, summed over the points where either frame decodes at least half:** 2592 is higher
  on every rung of both channels, by 558-1988 payload bps summed on Good and 555-2858 on
  Moderate, every seed-block 95 % interval above zero (the narrowest, Good QPSK R1/4, +514 to
  +603).
- **Each rung, point by point:** the short frame is higher on part of every rung's rising edge,
  Good and Moderate alike, at the points where the long frame decodes under half or just over it
  (64QAM R3/4: 15.5-19 dB on Good, 15.5-18.5 on Moderate). Good fades slowly (0.1 Hz), so a 1.9 s
  frame sees a still channel, clean or faded, while a 7 s frame averages across a fade and its
  waterfall is steeper. At the top of each grid the long frame also loses fewer frames on Good
  (64QAM R3/4 at 28 dB: 6 of 400 against 21), the rest of its lead there beyond the 7.2 %.
- **The envelope the rate controller rides** (the best rung at each SNR, payload basis): 2592 is
  higher from 3.5 dB up on Good (+2.0 to +17 %) and from -2 dB up on Moderate (+11 to +67 %).
  648 is higher at the floor, on rung 4 in both arms: at -3 dB 26.5 against 22.9 payload bps on
  Good (100 and 65 of 400 decoded, +16 %) and 14.3 against 9.9 on Moderate (54 and 28, +45 %);
  -3.5 to -2.5 dB on Good and -4 to -2.5 on Moderate; and at 2-3 dB on Good (101.0 against 99.3 at
  2 dB, rung 5 against rung 4; 115.4 against 107.6 and 124.2 against 122.9 on rung 5).
- The scorer (a scratch script, not in the repo) checks the zero-FER rates above (1350.52 /
  1286.12 information, 1341.26 / 1250.79 payload) and the rung 4 payloads before it scores.
- **Kept: 2592** (Mac, 2026-12-13).
- **Open: a 500 Hz rung 4 short frame** (payload goodput at -3 dB: +16 % on Good, +45 % on
  Moderate). Revisit when the
  500 Hz robust/OFDM crossover is measured: only if OFDM rung 4 is the best waveform there. A
  second frame shape for one rung adds a W and a timing case to link.

### Behind an IF filter narrower than the band (open)

A radio's 2.4 kHz SSB filter (300-2700 Hz at -6 dB, 100 Hz skirts: `ofdm_fer --if-filter
300,2700`) cuts the wideband frame's outer three or four carriers each side (140-2859 Hz). The
decode chain fails there, measured on ITU Good, 100 frames a point, the 50 % point or the FER
where it never reaches it:

| rung | no filter | model noise per carrier | the LTS reading, dial +7.3 / 0 / -7.3 Hz | one noise for the band |
| --- | ---: | --- | --- | --- |
| QPSK R1/2 | 3.0 dB | FER 1.00 at 0-12 dB | 5.6 / 5.9 / 6.2 dB | 3.8 dB |
| 16QAM R2/3 | 11.8 dB | FER 1.00 at 10-20 dB | 14.7 / 14.8 / 15.3 dB | 13.7 dB |
| 64QAM R3/4 | 18.7 dB | FER 1.00 at 18-30 dB | 27.7 / 27.7 / 28.2 dB | FER 0.56 at 30 dB |

The model noise is the noise times the filter's power response at the carrier as received
(frequency plus dial): a model reference, not the noise in the FFT bin (a bin integrates the
filtered spectrum, so the passband's noise leaks into the cut bins, and the model may
understate it); it fails at every dial measured (+7.3, 0, -7.3 Hz). The band's one noise was
measured at +7.3 Hz only. A dial of -7.3 Hz moves the band 7 Hz further into the lower skirt
and costs the reading 0.5 dB more than +7.3. The 500 Hz frame behind a 500 Hz filter
(1250-1750 Hz), against no filter (this meter, ITU Good, 100 frames a point, dial +7.3 Hz):
the reading loses 0.0 dB on QPSK R1/2, 0.2 on 16QAM R2/3 and 0.5 on 64QAM R3/4 (the band's one
noise decodes the same frames), the model noise -0.05 to 0.7 dB.

- **The filter's distortion is a mechanism.** A noiseless frame read through
  the filter against the same frame read without it, one complex gain fitted per carrier
  (scratch probe): the cut carriers' signal-to-distortion is -30 to -10 dB (their own signal is
  12-53 dB down, and the skirt's long impulse response, far beyond the CP, spreads the edge
  carriers' energy into them), the three or four carriers inside each skirt 16-25 dB, ten
  carriers in 30 dB, mid-band 38 dB. The skirt's response (some 1,700 taps against a CP of 96
  or 192 samples) is far longer than the CP, and no delay compensation restores circular
  convolution. The distortion moves with the data, and the LTS pair sees little of it: the
  second symbol's window follows an identical symbol, so most of the response it holds is its
  own; the first follows the lead-in and the second neighbours the first data symbol, so their
  difference sees some, never the data symbols' share.
- **Why the model noise is worst:** the cut carriers' model noise is 40 dB down with their
  signal, so their pilots enter the estimate as near-perfect observations and their soft bits
  as confident, while their cells hold the distortion (and whatever noise the model
  understates). One noise for the band treats them as erasures, which is right, but leaves the
  skirts' 16-25 dB distortion unpriced, which limits the dense rungs. How the loss divides
  between distortion and noise the model misses is open: the noise-only, noise-plus-distortion
  and erased-carrier arms will separate them.
- **The fix: the noise where the data is** (`phy::residualNoise`). Each pilot and spare cell of
  the data symbols is predicted by the estimate from every other observation (leave one out:
  the cell itself is never chosen), among random neighbours, so its residual holds the noise,
  whatever moves with the data (the skirt's distortion) and the prediction's error. The
  prediction's error variance (the Wiener formula's, at the band's power) is taken out, so the
  soft bits do not add the estimate's error twice; each carrier's residuals (6-8 a frame
  wideband) are pooled by the meter's segmentation over their counts (`segmentedNoise`: a 5 dB
  step a quarter of the band wide is followed from three carriers off it); and the result is
  combined with the LTS pair's own reading, each weighed by the readings behind it: pooled where
  they agree (the residuals' share of the two sums is Beta(k_r, k_l) under one noise, kNoiseTail
  a side), the LTS pair's where the residuals read significantly lower (a cut carrier, whose
  prediction error is priced at the band's power) and the residuals' where they read
  significantly higher (what moves with the data). A frame is then estimated again with it.
  - Not the larger of the two (the first form): over 2000 development frames a rung (Codex,
    151633/151759/152003) the LTS reading's mean was 0.998-1.018 of the noise (no scale error) at
    SD 0.14 wideband and 0.22 at 500 Hz, the larger bound on 50-59 % of the carriers and read the
    noise 5-8 % high on average, its spread the pair's, not the noise's.
  - The LTS reading bounds the noise reading only where the residuals read significantly low,
    not the soft bits: the second estimate refits the frame's power, delay and weights, so its
    |H^|^2 / (N + error) may still be higher than the first's. A caller that adds a distortion
    term of its own counts the distortion twice: the residuals already hold it.
  - Passes (`kResidualPasses`, 3): the predictions weigh each carrier by the noise read before,
    the LTS reading first. A carrier the pair read clean but whose data symbols are not (QRM
    keyed after the pair, which then reads exactly as without it) is weighted as clean, and its
    neighbours' predictions lean on it, so they read high too; the next pass, told its noise, no
    longer leans on it. QRM 40 dB after the pair, ITU Good 15 dB, the other carriers' estimate
    error over 20 frames: one pass 1.31 times wideband and 7.6 at 500 Hz (7 frames of 20 over
    3 times), two 1.01 and 1.35, three 1.01 and 1.14 (none over 3), six as three; the LTS
    reading alone, 37 and 216 times (`theResidualsReadACarrierOfQrm`). Bounded, not convergent:
    it ends early only when a pass repeats the last exactly, and it can alternate between two
    readings for good. Codex's constructed frame (wideband QPSK, one data symbol, the LTS reading
    a channel of 2 on the pilot carriers and the pilots received as 0, observations 1) reads the
    pilot carriers 3.96 and 0.01 on alternate passes: weighted as clean every pilot contradicts
    its neighbours; weighted as noisy the prediction's own error variance absorbs the residual.
    On real frames it is the segmentation: the carrier beside a noisy piece is lumped with it in
    one pass and not in the next, and the piece's reading moves with it (`residualTrace`, every
    pass kept: wideband 2592-cell frames, 20 a point, ITU Poor at 5 and 15 dB, 1-2 frames of 20
    alternate, by up to 2.4 in ln; AWGN and Good, and 500 Hz, none by more than 0.06). The
    reading is the last pass, whichever side of a cycle it falls on
    (`aConstructedFrameAlternatesForGood`, `anOrdinaryFrameAlternatesOnTheSkirtsStep`: Poor 5 dB,
    10 times the noise on the skirt, read 7.3 times on the last pass, 8.2 on the one before,
    where it holds 11). Taking each carrier's larger of the last two was measured and rejected:
    against the last pass, the residual arm, one seed set (wide and 500 Hz Poor, three rungs at
    three SNRs, 200 frames; wide Good and Poor behind 300-2700 Hz, 100 frames; 4500 frames an
    arm), 5 frames differed, 4 decoded by the larger and 1 by the last; but a carrier of QRM
    keyed after the LTS pair at 500 Hz then cost the others 1.36 times their error (worst frame
    4.88) where the last pass leaves 1.14 (2.26): where the passes are still settling, the
    earlier pass's high reading is the artifact the passes exist to remove.
    Damping the weights between passes was not tried.
  - The statistics: one complex residual is one exponential draw of its cell's noise plus its
    prediction's error. The Beta law of the share is exact only for independent readings of
    one scale; here the predictions overlap and each carrier's prediction error differs, so the
    tails are a segmentation rule, not a calibrated test. On flat noise with 5-9 readings a
    carrier and a known part of 0-1 times the noise per carrier (`test_ofdm_segment.cpp`): the
    band reads 1.0017 on average and false cuts take 6 bands of 1000. False cuts, the flooring
    rate and the bias after the floor per geometry on real frames are not measured.
  - Coverage: a carrier with no heard pilot or spare cell keeps the LTS reading (counted:
    `ResidualNoise::uncovered`, the tool's "partial"), and the rest are segmented as neighbours
    across it. Known cells a carrier: 6-8 a 2592-cell wideband frame at d = 8, 25-26 at 500 Hz
    and d = 6; 1-3 wideband and 4-5 at 500 Hz at d = 32. Inputs that do not fit
    (`channelInputsFit`: an LTS reading not heard or short, an LTS channel or a heard symbol's
    cell not finite, a noise not finite or negative, cells or roles of another size, a prior
    beyond 50 Hz or 50 ms, a stride more than 1 % off the symbol) give no estimate and no
    reading in every build; the soft bits of no estimate are erasures. The bounds are the
    physical domain: ITU-R F.1487's worst conditions are 7 ms and 30 Hz, a sound card's clock is
    within 200 ppm, and a delay of 1e308 s no longer overflows the prior's correlation. The LTS
    pair is not read from cells of another shape, and the meter's segmentation reads at most 256
    carriers (its search is quadratic in them; 21 and 59 here). Not tested: segmentation across a gap
    of uncovered carriers (a step across the gap, interference inside it alone, floors that
    differ on its two sides) against splitting at the gap. Production frames (2592 cells, d = 8
    wideband and 6 at 500 Hz) are fully covered; a partial frame comes only from shorter frames
    or sparser pilots.
  - The floor's price: two noisy readings' maximum reads 4-8 % high on AWGN and Good (0.2-0.3 dB
    under-confident) and inherits the pair's motion term on 500 Hz Poor (1.31). Without it, a
    carrier the filter cuts 40 dB down read 0: its prediction error, priced at the band's
    power, exceeded its whole residual. Pricing each prediction at each carrier's own power
    (the estimator's exact error under a gain profile, the powers read from each carrier's
    observations) was measured and rejected: it read the plain band 7 % low on AWGN and
    26-32 % low on wideband Poor (over-confident), since a carrier's few noisy observations, or
    a fading carrier's instantaneous power, are not a gain profile.
  - In `test_ofdm_residual.cpp`: 10 times the noise in the data symbols alone on the band's four
    outer carriers each side (what the LTS pair cannot see) is read within 10 % (Poor 35 %;
    measured 10.4-11.7 of 11), where the pair reads under 1.5; the plain band within 0.95-1.1
    (Poor 1.35). It fails when the residual reading is replaced by the pair's, when the
    prediction's error is not taken out (the plain band then reads over 1.1), and with one
    pass instead of three.
  - Measured (`ofdm_fer --noise residual` against `read`, one build, dial +7.3 Hz, first seed 1,
    every frame's outcome recorded with `--outcomes`; ITU Good, the 50 % point):

    | rung | no filter | 300-2700 Hz, LTS reading | residuals | model noise (`truth`) |
    | --- | ---: | ---: | ---: | --- |
    | QPSK R1/2 | 3.3 dB | 6.3 dB | 4.0 dB | FER 1.00 at 0-8 dB |
    | 16QAM R2/3 | 11.8 dB | 14.8 dB | 13.7 dB | FER 1.00 at 10-18 dB |
    | 64QAM R3/4 | 18.8 dB | 27.7 dB | 25.3 dB | FER 1.00 at 18-28 dB |

    Paired frame by frame (`tools/ofdm_fer/paired_outcomes.py` over the `--outcomes` files: a
    frame is its setting and its seed; a frame given twice or held by one arm only is refused).
    A seed's frames share their bits, channel and noise across a run's SNRs and rungs, so the
    intervals resample whole seeds, across a pool's settings together; the independent-pairs
    interval is shown beside it. Wideband behind 300-2700 Hz: the residuals decode 171 frames
    the LTS reading loses and lose none (QPSK R1/2 73 to 0, 16QAM R2/3 37 to 0, 64QAM R3/4 61 to
    0; +10.7 points of 1600 frames, 100 seeds, 95 % +8.6 to +12.9 by seeds, +9.2 to +12.2 as
    independent pairs). 500 Hz behind 1250-1750 Hz: 0 against 1 of 600 (an earlier version of
    this section pooled the two as 171 against 1 of 2200). Without a filter, 1800 frames and
    200 seeds a pool: wide AWGN 6 against 1, wide Good 2 against 0, 500 Hz Good 2 against 4;
    wide Poor 0 against 5 (-0.28 points, by seeds -0.56 to -0.06) and 500 Hz Poor 2 against 9
    (-0.39, -0.78 to -0.06), the floor's motion term. Behind a 2.8 kHz filter (100-2900 Hz,
    wideband Good, the 300-2700 Hz rows' points and seeds, an earlier build, totals and not
    paired counts): 1148 and 1149 of 1600 decoded, residuals and LTS reading; the same frames
    behind 300-2700 Hz in that build, 712 and 531. At 2.8 kHz the residuals find nothing to
    price; the paired counts above are this build's. An earlier build's
    oracle (model noise plus measured distortion, the model at the nominal carrier frequency)
    read 4.3, 13.9 and 25.2 dB; another build and dial, so not an equivalence: the same-build
    oracle arms (the bin's measured noise, noise plus independently measured distortion, the
    edge carriers erased) are still to be run. Three passes against one: the same within the
    pairs' noise (1042 against 1051 of 2200 behind the filter, 4733 against 4735 of 9000
    without, from two builds' totals).
  - What remains behind the SSB filter (0.7 dB on QPSK R1/2 to 6.5 dB on 64QAM R3/4) is, as far
    as the earlier oracle shows, the lost edge carriers themselves rather than their pricing.
    That is rate's (a per-carrier selection and a carrier mask the receiver sends, from the same
    reading, M5), as is wiring the reading into rx's OFDM receive path.

### Measurements

The frame's `FrameQuality` extends to OFDM:

- the noise and signal per bin (LTS);
- the per-carrier effective DATA SINR and counts for rate, defined below,
- hard-decision EVM SNR on every readable member, with a separate CRC-referenced reading
  offline to measure decision bias,
- the residual CFO readings, the mean delay, and the Doppler and delay readings with their
  standard errors.

The channel SNR on the one scale is rx's: the LTS's power times the burst's peak-to-LTS ratio,
which tx returns with the rendered job (M5).
- That ratio is the digital one. A real transmitter's ALC and PA compress the data's peaks more
  than the low-crest LTS, so on the air the ratio is lower, and the reading is high by the
  compression.
- The data's extra distortion shows in delta, but this offset does not. The reading is therefore
  labelled "per tx's ratio", and the drive advice owns the gap.
- Rate decisions do not read the channel SNR; they read the effective SNR and the EVM, which do
  see the compression. A receiver estimate of the on-air ratio (the data's received peak over the
  LTS) is noisy at low SNR and changed by fading: a candidate for M5, measured before it is used.

### OFDM DATA evidence

For [S5](rate.md#what-the-receiver-can-know) reduce one member's existing
`OfdmSoftCells` before combining copies. Walk the nonnegative roles in
`OfdmTables` in symbol order. Each role indexes one code-carrying cell.
Training, pilots and known spares contribute nothing. The 2,592 cells need
not divide evenly over the carriers.

* For each carrier in increasing bin order return the total coded count,
  erased count and mean **linear** SINR of the usable cells. Each cell's
  SINR is its matched filter statistic g = |Ĥ|² / v, including the same
  noise, distortion, channel error and rounding floor as `ofdmSoftCells`.
  A zero g counts as erased. An entirely erased bin reads zero. Weight
  information by usable count and divide by total coded count, so each
  erasure contributes zero once. Invalid shapes or nonfinite statistics
  invalidate the reading. Check the loss from averaging within each carrier
  against per-cell information offline on time-varying paths.
* At each usable cell take u = z / g and the nearest constellation point d
  (first in table order on a tie). Use the same decision rule on failures
  and successes. Report hard EVM SNR in dB as
  `10 log10(sum |d|² / sum |u − d|²)`. Accumulate both sums in double.
  Zero error with positive reference energy gives +∞. No usable reference
  gives an unavailable reading. Handle these cases before taking a logarithm.
  For the offline bias check use the same u and mask with d from the accepted
  block re-encoded and mapped in air order. Keep that reading out of rate.

One pass per attempt, 2,592 accumulations and at most 2,592 × 64 point
comparisons if the demapper's maximum metric is unavailable. Reusing that
metric must preserve tie order. No additional FFT, channel solve, FEC decode
or heap allocation. Check the counts, flat gain, selective erasures and
EVM against a direct calculation, including a CRC failure and zero energy.

### Receiver cost

A frame costs one FFT per symbol, twice when the residual CFO is removed, plus the
interpolation's 32 x 32 Cholesky per cell (6 ms a 653 ms wideband QPSK frame, 5 ms a 3.4 s 500 Hz
one, on an M-series Mac) and the log-sum-exp over the constellation's points per cell. rx's cost model and its CPU budget (SPEC, recovery hypotheses) count all of these,
and so do the sanitizer gates' test times.

### Modulator

`ofdmModulate(tables, air, rms, audio)` places the cells on their passband bins, runs one
IFFT per symbol, prepends the CP and writes the real part. Every geometry leaves at the same mean
power (v1's 500 Hz level once sat 9 dB off). tx sets the peak.

### Weighted overlap-add at symbol joins

A rectangular cut joins two unrelated periodic waveforms. Their step spreads energy across
the band edge, so the transmit filter carries one symbol into the next. `taperOfdmEdges`
trades part of the guard for a smooth join. Its input is the train of whole symbols after
peak control has restored the prefixes, before filtering. Include both LTS symbols. Use
silence outside a train. A burst can be rendered together or assembled from cached members.

Let the new CP start at sample 0, with body length N and prefix length C. For
`OfdmTaper{L, R}` the overlap has length β = L + R. At each integer t in [−L, R) blend
the old and new periodic continuations with new weight
`sin²(π (t + L + ½) / (2 β))` and old weight one minus that. The half sample centres the
symmetric raised cosine on the sample grid. Complementary weights preserve a common
waveform. The interpolating window has zero slope at both ends. At β = 0 do nothing.

For t < 0 read the new continuation at t + N, otherwise read the old one at t − N.
The other source is the sample in place. With β ≤ C ≤ N these reads never reach another
write. In symbol coordinates the writes are [0, R) and [N + C − L, N + C), and the
extension sources [N − L, N) and [C, C + R) both lie between them. The prefix may be as
long as N in offline comparisons. The symbol stride and nominal frame length stay fixed.

The default `OfdmEnds::Padded` writes L extra samples ahead of the first CP and R after
the last body. The margins are scratch space whose initial values are ignored. Taper each
cached piece in a separate padded buffer with the same L and R. Align its sample L to
its nominal CP start and sum the overlapping contributions before the common filter
and peak scaling. `OfdmEnds::Trimmed` takes only the nominal train and discards both
exterior contributions. Use the padded form for every piece with a neighbour.

In a burst the descriptor begins the OFDM train (tx.md, The OFDM burst). Its join to
member 1 is internal, with no gap. At 500 Hz member 1 starts 47,040 samples after the
descriptor starts, with or without an anchor. Only the descriptor's lead can occupy
the anchor's closing gap. Reserve that lead explicitly for a chirpless burst. Count
any retained trailing samples once in the rendered key-down duration.

Each side's product rounds to a float before the two are summed. Overlap-adding cached
members therefore gives the same sample bits as a continuous render before filtering.
Linear filtering distributes over the sum in exact arithmetic if all tails are retained.
A nonlinear limiter or separate member gains require a check on the assembled waveform.

For an FFT advanced by a samples, timing error E (positive late) and paths at delays
0 through D, the first required sample in symbol coordinates is C − a + E − D and the
last is C + N − a + E − 1. Both avoid the overlap exactly when
`a + D + R − C ≤ E ≤ a − L`. At E = 0 this leaves L ≤ a and R ≤ C − D − a. A CP that
just spans D leaves no room at all. This bound covers an ideal finite channel only.
Band filtering, the analytic receiver, sample clock drift and acquisition error call for
paired frame measurements before choosing a nonzero taper.

The receiver must advance by at least L. Allow both the default advance A and a future
midpoint (C − τ)/2 for any correctly estimated delay span τ ≤ D. Both margins at the
midpoint are at least (C − D)/2. Candidates must satisfy
`L ≤ min(A, (C − D)/2)` and `R ≤ min(C − D − A, (C − D)/2)`. At D = 96 this permits
only zero with C = 96, A = 0. For C = 128, A = 24 the maxima are 16 and 8, and at
500 Hz (C = 192, A = 48) they are 48 and 48. A 24-sample left overlap would intrude
on the 16-sample midpoint at C = 128.

### Tests (the M4 gate)

- **Unit.**
  - Each constellation: unit power and Gray labels.
  - Bit errors against theory on AWGN with the true channel, within standard errors.
  - Soft bits that predict their own error rate.
  - The LTS crest. Image rejection at +-100 Hz.
  - Every reading the same at RX gains of -40, 0 and +10 dB.
- **Truth**, both geometries; AWGN, Good, Moderate and Poor; Es/N0 from -5 to 40 dB; CFO 0, 7.3
  and 50 Hz; clocks +-200 ppm; with and without a 300-2700 Hz SSB filter on the TX and on the RX
  path (mid-band W and eps stay true, and the per-carrier SNR and noise find the edges):
  - sigma^2;
  - residual CFO, and its standard error against its scatter;
  - s and W against the simulator's profile;
  - eps against the true estimate error;
  - delta against tx's clipping.
- **FER per rung**, at least 200 frames a point, through tx's peak control and sim's Watterson
  paths, on Good, Moderate and Poor (so far without peak control or sync: Measured (FER) above). Compared with v1's turbo anchors (rung catalog, theta)
  converted to per-carrier Es/N0: v1's in-band average SNR + 10 log(3000 / (Nc df)), which is
  +0.35 dB wideband and +7.85 dB at 500 Hz. Where an anchor is in doubt, v1 runs the same
  channel.
