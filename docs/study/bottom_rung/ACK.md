# ACK study: a stronger ACK at equal peak and airtime?

2026-12-15. Study only: nothing on main or v2, no wire change. Code on the study branch
`v2-study-bottom-rung`, `tools/ack_study/` (§8). Raw outputs:
`/private/tmp/claude-501/s/488266936879/scratchpad/{batch2,batch3,batch4,hi_snr,fade_smoke,diag5}/`
(`*.txt` one row per point, `*.log` one row per ACK; batch2/ also holds unrelated older files).

Labels: **[M]** measured by simulation in this study, **[C]** computed (closed form or Monte Carlo
of a formula), **[A]** assumed, **[D]** quoted from v2's design docs (measured there, not re-run
here). Every [M] here is a **Mac smoke**: 40-200 ACKs a point; the 200-a-point curves run on the
desktop (§8).

## Answer

- **Not 3.5 dB at equal peak and airtime on fading.** A coherent MSK-DSSS ACK (the same 56-bit
  block, the same 1.536 s and peak, constant envelope, 1/8 pilots, one decode a turn) gains
  **+3.3 dB on AWGN** at 20 % loss (+3.1 at 10 %; the ideal-receiver ceiling is 4.1 dB [C]), but
  against today's tone ACK with its timing fixed only **+1.7 dB on Good, +0.7 on Moderate and
  -0.5 on Poor** [M, smoke, 60 ACKs a point]. At k = 56 coherent detection is worth 4.0 dB on
  AWGN with the same code [C, M]; on fading the coherent ACK pays it back estimating a channel
  the noncoherent one never needs. 3.5 dB from energy alone is 2.24 x the airtime [C]; the 2.09 s
  tone ACK (+36 %) measured +0.7-0.9 dB.
- **Today's tone ACK has a loss floor on fading: 1 % on Good, 6.5 % on Moderate, 13 % on Poor,
  the same at +5 and +15 dB** [M, 200 ACKs a point]. `rx::AckReceiver` times the ACK by the
  absolute energy on its 12 Costas tones and decodes one start; when the sync is weaker than the
  data after it, two or three chance matches of the ACK's own data symbols outweigh it, and the
  receiver decodes 10-51 symbols late. With the timing given every one of those points is 0/200.
  A receiver-only fix, no wire change, and the largest ACK gain on offer: to first order 1 /
  6.5 / 13 % of goodput (§5).
- **Fast mode** (AWGN +3, Good +5, Moderate and Poor +5 / +15 dB): every DSSS ACK down to
  **0.512 s** is 0-2 of 200 lost on every channel, so it meets today's reliability with **1.02 s
  less airtime a round** (the 0.768 s one: 0/200 everywhere, -0.77 s); that is 5-15 % of a round
  with a 19-5 s burst [C, A]. Against a fixed tone receiver (0/200) they are equal within what 200
  ACKs resolve. With the timing fixed, the 56/120 tone ACK (0.896 s) is 0-1/200 too: -0.64 s with
  no new waveform. The saving comes from spending fast mode's 10-20 dB of margin (an ACK whose
  length follows the commanded rung), not from the coherent gain; the coherent design makes the
  short ACK robust (no preamble a fade can hide).
- **False acceptance** [M, 60 windows]: the DSSS ACK 8.2e-7 a turn on noise (1.8 x the tone's
  4.5e-7; four timings x three passes: 8.4e-6), a mismatched ACK 6e-8 for every ACK; no wrong
  acceptance in 19,240 ACKs. Acceptance everywhere is the wire's own check (`wire::ackAccepts`),
  compared with what was sent only after the receiver decided.
- **Recommendation** (§7): fix the tone ACK's timing first; for fast mode, an ACK length that
  follows the link (an owner decision: a wire change); the coherent ACK only together with an
  MSK-DSSS bottom data rung; no longer tone ACK, no multi-tone, no hopping.

## 1. Setup: what the receiver knows, and how an ACK is judged

- **Content [D]**: today's 56-bit block (`wire::sealAck`: 32 content bits, whitened, and a CRC-24
  seeded with the call's ACK key `wire::ackKey(pairKey, call_seq)`), turbo-coded by `fec::Codec`.
  Every candidate carries exactly that block. Each ACK draws its own pair key, call seq and word
  (group, mask, drive, epoch) from its seed.
- **Air [M]**: the candidate's body after tx's robust peak control (the 16-FSK rule, peak 0.5),
  through `sim::Air`: the sender's `VirtualCard` at +-100 ppm (sign drawn per ACK), PTT keying,
  the transmitter (PEP 0.5, ALC/PA as configured), the ITU two-ray path (Good 0.5 ms / 0.1 Hz,
  Moderate 1 ms / 0.5 Hz, Poor 2 ms / 1 Hz) with a 7.3 Hz dial offset, the receiver's noise.
  Scale: PEP over the noise in 3 kHz, so every candidate is compared at equal peak.
- **What the receiver is told [M]**: nothing the link would not know.
  - *When*: the reply window of link (`replyWindow`: `[e + d, e + d + 2 G + kMaxAnswerLateness]`,
    72,960 samples = 1.52 s), with the ACK's start drawn uniformly inside it per ACK, so the
    receiver searches the whole window.
  - *CFO*: the session's, read by `sync::ChirpDetector` from a dual chirp sent through the same
    path and card (seed of its own, strongest detection, retried until one lands within 2400
    samples of the sent chirp: a missed chirp is the session's problem, not the ACK's). The ACK
    lands at the true offset (dial plus the clock's scaling of 1500 Hz), so the receiver meets
    the chirp's real error: rms 0.16 Hz on AWGN, 0.4 Hz on Good, 1.5 Hz on Moderate, 2.9 Hz on
    Poor (max 5.6 Hz: the two-ray phantom of `phantomBoundHz` plus Doppler) [M, 60 ACKs each].
  - *Clock*: nothing. A 1.5 s ACK at 100 ppm slips 7.4 samples; DSSS searches its timing and CFO
    (6 Hz either way of the session's) from the air alone.
- **Acceptance is the wire's own check [M]**: the receiver offers each decoded block to
  `wire::ackAccepts(block, &key)` with the call's key (the decoder's `InfoCheck`, every
  iteration, every decode), exactly as link does. Only after the receiver has decided is its
  decision compared with what was sent: *delivered* (accepted, the sent block), *missed*
  (nothing accepted), *wrong* (accepted, another block: counted, never forgiven). The log
  (`--log`) holds one row per scheduled ACK, misses included: SNR, seed, result, timing error
  (also for a miss: the timing it tried), the session CFO's error, the decision's CFO error,
  chirp tries, clock ppm, timings decoded, decodes, blocks offered, their distinct accepting
  seeds, receiver time.
- **False acceptance [M]**: a block passes `ackAccepts` under exactly the keys whose low 24 bits
  equal crc24(content) XOR its stored CRC (its *accepting seed*). A window whose offered blocks
  hold D distinct accepting seeds is accepted under D of the 2^24 keys, so its false acceptance
  averaged over keys is D / 2^24 with no assumption of independence (tools.md's method). Measured
  on noise alone (the window without an ACK) and on a mismatched ACK (an ACK of another call, its
  block decoded and checked under a key that refuses everything, so the decoders run as against
  any other key).
- **Statistics**: ACK t of a point on seed 56801 + t (its key, word, place in the window, clock
  sign, the chirp, the path, the noise), the same seeds at every SNR and for every candidate, so
  candidates pair by seed. Loss with a 95 % Wilson interval.

## 2. Candidates, from first principles

**Energy is fixed by the envelope.** At equal peak and airtime an ACK's energy is PEP x T over
its body PAPR. Today's tone ACK (constant envelope, 0.60 dB under its peak after peak control)
and a constant-envelope MSK-DSSS ACK (0.74 dB) carry the same energy within 0.14 dB [M]:

| ACK | Body s | Keyed s | Body PAPR dB | Body energy (peak-s) | E/N0 = SNR + | Occupied 99 % (Hz) | Outside 300-2700 Hz |
| --- | ---: | ---: | ---: | ---: | ---: | --- | ---: |
| tone 12 + 60 (56/240), today | 1.536 | 1.579 | 0.60 | 1.340 | 36.04 dB | 445-2602 | -43.1 dB |
| tone 12 + 86 (56/344) | 2.091 | 2.133 | 0.58 | 1.828 | 37.39 dB | 445-2602 | -44.6 dB |
| tone 12 + 30 (56/120) | 0.896 | 0.939 | 0.56 | 0.789 | 33.74 dB | 457-2602 | -44.0 dB |
| MSK-DSSS 384 slots x SF8, 1/8 pilots (56/336) | 1.537 | 1.579 | 0.74 | 1.296 | 35.90 dB | 410-2566 | -41.1 dB |
| MSK-DSSS 192 slots (56/168) | 0.769 | 0.811 | 0.75 | 0.647 | 32.88 dB | 398-2555 | -40.6 dB |
| MSK-DSSS 128 slots (56/112) | 0.513 | 0.555 | 0.75 | 0.431 | 31.12 dB | 398-2566 | -37.6 dB |

(`ack_study energy`; keyed = peak control's lead, the body, its tail.) So any gain at equal
airtime must come from how the energy is used, and any gain beyond that costs airtime: 3.5 dB
of energy alone is 2.24 x the airtime (1.54 -> 3.44 s) [C].

**What 56 bits need [C, M].** At 5 % block error, k = 56:

| | Eb/N0 at 5 % (on the data's energy) |
| --- | ---: |
| finite-length limit, BPSK on AWGN (normal approximation), n = 336 / 240 / 168 / 112 [C] | 0.19 / 0.41 / 0.75 / 1.39 dB |
| the same, n = 4096 (rate 0.014) [C] | -0.35 dB |
| v2's turbo code, ideal coherent BPSK metrics, 56/336 [M, 200 a point] | 1.8 dB |
| v2's turbo code, ideal noncoherent 16-FSK metrics, 56/240 [M, 200 a point] | 5.80 dB |

(`ack_study floor --mode bpsk --air 336 --ebn0 1,1.5,2,2.5,3` and `--mode fsk16 --air 240 --ebn0
5,5.5,6,6.5,7`, 200 a point, seeds 56801-57000: exact AWGN, known SNR, no sync, the wire's check;
lost: BPSK 16 / 8.5 / 3.5 / 1.0 / 0.5 %, 16-FSK 33 / 14.5 / 2.5 / 0.5 / 0 %, the 5 % points
log-interpolated.) **Coherent detection is worth 4.0 dB at this length** with the same
code family. Placed on the SNR scale by each ACK's energy and data share (tone: 60 of 72 symbols,
-0.79 dB; DSSS: 7/8 of the slots, -0.58 dB), an ideal receiver reaches 5 % at **-12.0 dB**
(tone) and **-16.0 dB** (DSSS): a ceiling of **4.1 dB** at equal airtime [C]. ack_probe's
production tone receiver loses 5 % at -12 dB [D]: it sits at its code's floor, so all of any
gain must come from coherence.

**The phase reference a short burst must carry.** A coherent ACK estimates its own carrier from
its own air: no shared timebase, the session CFO off by up to 5.6 Hz on Poor (§1), and the
channel's phase moving at its Doppler. Pilots interleaved through the ACK (1/8 of its slots)
give the phase everywhere and the frequency over 1.5 s; a preamble cannot, because a two-ray
channel decorrelates within the ACK: its time correlation exp(-2 pi^2 sigma^2 t^2) (Doppler
spread 2 sigma) across 1.536 s is 0.89 on Good, 0.054 on Moderate, 0.000 on Poor (rho = 0.5 at
3.75 / 0.75 / 0.37 s) [C]. The estimate's cost: with every pilot averaged (Good), the pilots
carry E/N0 = SNR + 26.9 dB, so at -15 dB the estimate is 12 dB above its noise (~0.3 dB loss);
on Poor only ~0.37 s of pilots average, ~6 dB less, and the loss grows to ~1 dB [C, first
order]. Frequency: +-6 Hz in 1/(2T) bins and a 1.52 s window in quarter chips are ~450,000
hypotheses; a 1 % false lock needs ~13 nats of evidence. The pilots alone reach that at
-14.4 dB (1.536 s), -11.6 dB (0.768 s), -9.9 dB (0.512 s) [C]; DSSS acquisition adds the data
slots' energy (a Gamma tail of its own, below).

**Diversity.** Two equal rays tau apart null the band every 1/tau: 2000 / 1000 / 500 Hz on Good /
Moderate / Poor. Both ACKs span ~2.1 kHz, so both see the two rays as frequency diversity of
order ~2 (DSSS through its RAKE: chips are 0.5 ms, so Good's rays are one chip apart, Moderate's
two, Poor's four). Time adds looks on Moderate and Poor only. A noncoherent ACK takes both kinds
for free; a coherent one must estimate every look, so its gain shrinks where the channel moves.

**What was considered and why it stays or goes.**

- *Coherent spread ACK (MSK-DSSS) [kept, measured]*: the bottom-rung study's waveform (NOTE.md):
  2000 chip/s half-sine chips, 8 a coded bit, 1/8 pilots, constant envelope (0.74 dB), 56/336.
  The receiver (`dsss_ack.cpp`): matched filter once, acquisition over the window on the data
  slots' energy plus the pilots' coherent sum (FFT across the pilots, +-6 Hz) and 0.128 s pilot
  blocks over 1 Hz bins, whichever is less likely noise; per timing a joint delay / CFO search,
  up to three RAKE fingers (matching pursuit), LS gains, a Gaussian smoother whose width comes
  from the pilots' leave-one-out cross-validation (the widest width within one standard error of
  the least error), MRC LLRs, the turbo decoder under the wire's check. `--candidates K --passes
  P`: K timings, P passes (decision-directed re-estimation between passes).
- *Longer tone ACK [kept, measured: the energy route]*: 12 + 86 symbols (56/344, the code's
  longest for 56 bits), 2.09 s: +1.34 dB of energy and a lower rate.
- *Shorter ACKs [kept, measured: the airtime trade]*: MSK-DSSS at 192 and 128 slots (0.77 and
  0.51 s) and a 12 + 30 tone ACK (56/120, 0.90 s).
- *Coded multi-tone [rejected, C]*: two simultaneous tones at the same peak carry a quarter of
  one tone's power each, half in all: -3 dB, which no M-ary gain at this length returns (64-ary
  gains 0.25-0.5 dB at the floor, NOTE.md).
- *Frequency-hopped tones [rejected, C]*: 16-FSK already places each symbol at one of 16 tones
  over 2.1 kHz and the code spreads the block across them, so the two-ray channel's frequency
  diversity is already collected; hopping adds no energy and no diversity the band does not have.
- *Higher-order noncoherent (64-FSK) [not pursued, D]*: +0.25-0.5 dB at the floor (NOTE.md), an
  order short of 3.5 dB.

## 3. Results: loss against SNR [M, smoke: 60 ACKs a point, seeds 56801-56860]

SNR (dB) at which the ACK loss crosses 20 % / 10 % (log-loss interpolation; "> x": not reached
by the grid's last point x). One 60-ACK point at 10 % has a Wilson interval of 4.7-20 %: read a
crossing to about +-0.4 dB on AWGN and +-1 dB on fading.

| ACK | AWGN 20 % / 10 % | Good 20 % / 10 % | Moderate 20 % / 10 % | Poor 20 % / 10 % |
| --- | ---: | ---: | ---: | ---: |
| tone 1.536 s (today) | -12.35 / -11.92 | -8.53 / -6.88 | -7.67 / -4.00 | -9.56 / > -2 |
| tone, timing given | -12.22 / -11.90 | -8.29 / -7.07 | -9.70 / -8.35 | -10.90 / -10.00 |
| DSSS 1.536 s K1 | -15.67 / -15.00 | -10.00 / -9.00 | -10.40 / -9.15 | -10.37 / -9.37 |
| tone 2.09 s (56/344) | -13.00 / -12.72 | -9.41 / -7.64 | - | - |
| DSSS 0.768 s | -12.88 / -12.32 | -7.30 / -5.26 | - | - |
| DSSS 0.512 s | -10.27 / -9.90 | -5.13 / -3.26 | - | - |
| tone 0.896 s (56/120) | -10.73 / -10.45 | -6.00 / -3.45 | - | - |

("tone, timing given": today's tone ACK and receiver with the window cut to +-256 samples around
the true start, diagnosis only: the bound on a fix of its timing, §5. It also spares the
receiver the window's noise, so it bounds a real fix from above, and the DSSS ACK's gains over
it are, if anything, understated. On AWGN it reads as the production receiver does: the
window's search costs nothing measurable there.)

Points (lost / sent):

- tone 1.536 s (today), awgn: -14: 53/60, -13: 32/60, -12: 7/60, -11: 1/60, -10: 0/60
- tone 1.536 s (today), good: -14: 46/60, -12: 31/60, -10: 20/60, -8: 10/60, -6: 4/60, -4: 2/60, -2: 0/60
- tone 1.536 s (today), moderate: -14: 53/60, -12: 36/60, -10: 21/60, -8: 13/60, -6: 8/60, -4: 6/60, -2: 6/60
- tone 1.536 s (today), poor: -14: 54/60, -12: 34/60, -10: 13/60, -8: 9/60, -6: 8/60, -4: 8/60, -2: 7/60
- tone, timing given, awgn: -14: 56/60, -13: 33/60, -12: 9/60, -11: 0/60, -10: 0/60
- tone, timing given, good: -14: 44/60, -12: 30/60, -10: 20/60, -8: 11/60, -6: 3/60, -4: 1/60, -2: 0/60
- tone, timing given, moderate: -14: 47/60, -12: 29/60, -10: 14/60, -8: 5/60, -6: 0/60, -4: 0/60, -2: 0/60
- tone, timing given, poor: -14: 51/60, -12: 28/60, -10: 6/60, -8: 0/60, -6: 0/60, -4: 0/60, -2: 0/60
- DSSS 1.536 s K1, awgn: -17: 42/60, -16: 17/60, -15: 6/60, -14: 0/60, -13: 0/60
- DSSS 1.536 s K1, good: -16: 40/60, -14: 30/60, -12: 19/60, -10: 12/60, -8: 3/60, -6: 1/60
- DSSS 1.536 s K1, moderate: -16: 45/60, -14: 36/60, -12: 25/60, -10: 10/60, -8: 3/60, -6: 0/60
- DSSS 1.536 s K1, poor: -16: 55/60, -14: 45/60, -12: 27/60, -10: 10/60, -8: 2/60, -6: 0/60
- tone 2.09 s (56/344), awgn: -15: 58/60, -14: 39/60, -13: 12/60, -12: 1/60
- tone 2.09 s (56/344), good: -14: 43/60, -12: 26/60, -10: 15/60, -8: 7/60, -6: 3/60
- DSSS 0.768 s, awgn: -14: 35/60, -13: 14/60, -12: 4/60, -11: 1/60, -10: 1/60
- DSSS 0.768 s, good: -14: 46/60, -12: 37/60, -10: 21/60, -8: 14/60, -6: 9/60, -4: 3/60
- DSSS 0.512 s, awgn: -12: 40/60, -11: 26/60, -10: 9/60, -9: 0/60, -8: 0/60
- DSSS 0.512 s, good: -12: 47/60, -10: 39/60, -8: 22/60, -6: 15/60, -4: 9/60, -2: 3/60
- tone 0.896 s (56/120), awgn: -11: 23/60, -10: 2/60, -9: 0/60, -8: 0/60, -7: 0/60
- tone 0.896 s (56/120), good: -10: 35/60, -8: 21/60, -6: 12/60, -4: 7/60, -2: 4/60, 0: 1/60

What they say:

- **Equal airtime and peak, AWGN: the coherent ACK gains +3.3 dB at 20 % and +3.1 dB at 10 %**
  (-15.67 / -15.00 against -12.35 / -11.92). The ceiling is 4.1 dB (§2); the DSSS receiver
  leaves ~1.2 dB at 5 % (-14.8 against an ideal -16.0), not to the CFO (the exact session CFO
  changed nothing: 22.5 % both ways at -15.5 dB, 40 ACKs) but to acquisition near -16 dB (wrong
  timings among the misses) and channel-estimate noise. Four timings and three decoder passes
  (`--candidates 4 --passes 3`) recover ~0.3-0.5 dB (-16 dB: 20 % against 32 %, 60 ACKs, the
  CV-minimum build) at 10 x the false acceptance (§4). The smoother's one-standard-error rule
  against its plain minimum:
  17 against 19 lost at -16 dB, 6 against 7 at -15 (the same seeds): +0.1 dB, kept.
- **Fading: the gain shrinks where the channel moves.** Against today's receiver at 20 %: Good
  +1.5 dB, Moderate +2.7, Poor +0.8; at 10 % the tone ACK's timing floor (§5) dominates on
  Moderate and Poor (it never goes below ~10-12 % there), so "+5.2 dB" and "> +7 dB" are the
  floor, not the waveform. **Against the tone ACK with its timing fixed** (the fair comparison
  for a new design) **the coherent ACK gains +1.7 / +1.9 dB on Good, +0.7 / +0.8 on Moderate and
  -0.5 / -0.6 on Poor** (20 % / 10 %). The coherent receiver pays for its estimate where the
  noncoherent one takes the channel's time diversity for free (§2). Not acquisition, not the
  CFO: with the timing and the CFO given, the DSSS ACK loses the same (Good -12 / -10 dB: 19 / 9
  of 60 against 19 / 12; Poor: 25 / 10 against 27 / 10), and four timings with three passes
  change nothing on fading (Good 19 / 11, Poor 22 / 10) [M, `diag5`].
- **The energy route is weak**: the 2.09 s tone ACK (+36 % airtime, +1.34 dB energy, rate 0.16)
  gains +0.65 / +0.8 dB on AWGN and +0.9 / +0.8 on Good. **3.5 dB by energy alone is 2.24 x the
  airtime** (§2) and this measured slope says more (the longer word's sync stays 12 symbols).
- **The airtime trade**: the 0.768 s DSSS ACK (half the airtime) is +0.5 dB *better* than today's
  on AWGN at 20 % (+0.4 at 10 %) and 1.2 / 1.6 dB worse on Good. The 0.512 s DSSS ACK (a third)
  is 2.1 / 2.0 dB worse on AWGN and 3.4 / 3.6 dB worse on Good. The 0.896 s tone ACK (56/120,
  58 %) is 1.6 / 1.5 dB worse on AWGN and 2.5 / 3.4 dB worse on Good.
- **No wrong acceptance** in any ACK of this study: 19,240 logged (batch 2 5,760, batch 3 6,800,
  batch 4 1,560, the high-SNR runs 2,600, the first fading smoke 1,800, the diagnosis 720). The
  runs are deterministic: the diagnosis' plain DSSS rows repeat batch
  2's on the same seeds exactly.

## 4. False acceptance [M, 60 windows each]

Per turn, averaged over the call keys (D distinct accepting seeds among the blocks a window
offered, D / 2^24; §1). Noise: the window with no ACK in it. Mismatch: an ACK of another call at
the SNR shown, decoded in full and checked under a key that refuses everything.

| ACK | Noise: blocks offered / distinct seeds | Noise: false accept per turn | Mismatched ACK (SNR): per turn |
| --- | ---: | ---: | ---: |
| tone 1.536 s (today) | 9.0 / 7.48 | 4.5e-7 (tools.md: 4.67e-7 [D]) | 7.6e-8 (-11 dB), 6.0e-8 (0 dB) |
| tone 0.896 s (56/120) | 8.9 / 5.95 | 3.5e-7 | |
| DSSS 1.536 s, 1 timing x 1 pass | 15.8 / 13.82 | 8.2e-7 | 6.3e-8 (-14 dB), 6.0e-8 (0 dB) |
| DSSS 1.536 s, 4 timings x 3 passes | 186.5 / 140.6 | 8.4e-6 | |
| DSSS 0.768 s, 1 x 1 | 16.0 / 13.63 | 8.1e-7 | |
| DSSS 0.512 s, 1 x 1 | 15.0 / 10.07 | 6.0e-7 | |

- Today's tone ACK offers ~9 blocks a turn on noise (one decode; the turbo decoder offers a block
  every iteration until it settles): 4.5e-7 a turn here, tools.md's 4.67e-7 [D] over 20,000
  windows. One DSSS decode offers ~16 (it rarely settles on noise): 8.2e-7, 1.8 x the tone's.
  Four timings and three passes (K4 x 3) offer ~186 and reach 8.4e-6, 19 x: the price of its
  ~0.3-0.5 dB (§3).
- A mismatched ACK converges to its own block, which the wrong key refuses: one distinct seed a
  turn, 6e-8, for every ACK and SNR measured.
- No ACK in any miss run was accepted with the wrong content (`wrong` 0 in every row). The
  expected wrong acceptance with the right ACK present (the offered blocks other than the sent
  one, over 2^24, column `wrong_est`) is 1e-7 to 1e-6 per ACK near the floors.

## 5. Today's tone ACK has a loss floor on fading: its timing is captured by its own data

At fast-mode SNRs today's tone ACK does not approach zero loss on fading; it holds a floor, the
same at +5 and +15 dB, on the same seeds [M, 200 ACKs a point, seeds 56801-57000]:

| Channel | +5 dB | +15 dB |
| --- | ---: | ---: |
| AWGN (+3 dB) | 0/200 (0-1.9 %) | |
| Good | 2/200, 1.0 % (0.3-3.6) | 2/200, 1.0 % (0.3-3.6) |
| Moderate | 13/200, 6.5 % (3.8-10.8) | 13/200, 6.5 % (3.8-10.8) |
| Poor | 26/200, 13 % (9.0-18.4) | 26/200, 13 % (9.0-18.4) |

Every one of these misses is timed whole symbols late, inside the ACK's own data (timing errors
+10,254 to +52,299 samples, i.e. 10 to 51 symbols, in the log). The mechanism, read from
`rx::AckReceiver` (rx.md, The tone ACK receiver) and its debug output [M]:

- The search takes the window's start with the most energy on the 12 Costas tones, and decodes
  that start only (the early decision pends the best start so far; a later, higher maximum
  replaces it before the true word has ended; once refused, the window's best is the same start,
  which is not decoded again). The statistic is absolute energy, not a ratio.
- A start aligned with the ACK's data symbols meets a Costas tone wherever a data symbol happens
  to use it (1 in 16 per symbol: P(>= 2 of 12) = 17 %, P(>= 3) = 3.5 % per alignment [C], ~60
  alignments per ACK), each at the data's full energy.
- When the 12 sync symbols are weaker than the data that follows, two or three chance matches
  outweigh them. On Poor and Moderate the channel decorrelates within the ACK (correlation from
  the sync's middle to the data's: 0.05 on Poor, 0.48 on Moderate, 0.97 on Good [C]), so a sync
  in a fade under strong data is common; on Good the sync's tones can sit in the two-ray null
  while the matches land on strong tones. Seed 56808 on Poor at +15 dB: true sync 2,882 (timing
  given), the data alignment 20,572 samples later 4,801; seed 56814: 3,777 against 8,477; seed
  56950 on Good: 846 against 1,118.
- The Costas property phy.md cites ("shifted by any number of symbols and tones, it meets its own
  tones on at most one symbol, so neither a mistimed search nor the ACK's own data can pass for
  it") holds for the sync against itself. Random data is not a shifted Costas array: it meets the
  pattern on Binomial(12, 1/16) symbols, and on a channel whose gain differs between the sync and
  the data, energy decides.

With the timing given (`ACK_GENIE_WINDOW`: the window cut to +-256 samples around the true start,
diagnosis only) the same seeds decode (both Poor seeds above, both Good seeds) [M], every fast-mode
point is 0/200 (§6), and below the floor the curve moves from 10 % at -4.0 dB to -8.35 dB on
Moderate and from never (> -2 dB) to -10.0 dB on Poor (§3). This is the production receiver, not
the study's harness: ack_probe's 0.5 % (0.1-1.8) at +2 dB on Good (phy.md) is consistent with the
same floor, read there as fading outage. **This is a receiver bug on today's wire, worth more than
any new ACK at fast-mode SNRs** (§6). Directions, none built here: judge timing by a gain-invariant
statistic (each sync symbol's Costas-tone energy as a share of its 16 tones' energy: 1 at the true
start, m/12 on a data alignment with m chance matches), or time the word by its whole energy across
the window (the receiver's word timing already does this, but only +-256 samples around the sync's
choice), or decode the best two starts that do not lie inside each other's word (doubles the false
acceptance per turn on noise).

## 6. Fast mode: how much ACK airtime could go at today's reliability?

Fast mode (wideband OFDM) starts at ~3 dB AWGN and ~5 dB Good (the GUI gate's entry points in v1,
CLAUDE.md) [D, v1]; Moderate enters at 14 dB [D] and Poor reads as Good and runs at 15 dB [D]. Loss
at those SNRs, 200 ACKs a point, seeds 56801-57000 [M] (lost / 200; 0/200 has a 95 % upper bound
of 1.9 %, 2/200 is 0.3-3.6 %, 13/200 3.8-10.8 %, 26/200 9.0-18.4 %):

| ACK | AWGN +3 | Good +5 | Good +15 | Moderate +5 | Moderate +15 | Poor +5 | Poor +15 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| tone 1.536 s (today) | 0/200 | 2/200 | 2/200 | 13/200 | 13/200 | 26/200 | 26/200 |
| tone 1.536 s, timing given | - | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 |
| DSSS 1.536 s | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 |
| DSSS 0.768 s | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 |
| DSSS 0.512 s | 0/200 | 0/200 | 0/200 | 2/200 | 0/200 | 0/200 | 0/200 |
| tone 0.896 s (56/120) | 0/200 | 2/200 | 0/200 | 6/200 | 5/200 | 13/200 | 14/200 |
| tone 0.896 s, timing given | - | 1/200 | 0/200 | 0/200 | 0/200 | 0/200 | 0/200 |

("timing given": the window cut to +-256 samples around the true start, everything else as in
production: the bound on what a fix of the tone receiver's timing can recover. Diagnosis only.)

- **Today's reliability at fast-mode SNRs is the timing floor of §5**, not the SNR: 0 on AWGN,
  1 % on Good, 6.5 % on Moderate, 13 % on Poor, the same at +5 and +15 dB.
- **Every DSSS ACK down to 0.512 s meets or beats it on every channel**: 0/200 everywhere but
  Moderate at +5 dB for the 0.512 s one (2/200, both timed right: two fades). On AWGN at 3 dB the
  0.512 s ACK has ~13 dB of margin over its 10 % point (-9.9 dB, §3).
- So at today's reliability **the ACK could lose two thirds of its airtime: 1.024 s a round**
  (1.536 -> 0.512 s; the 0.768 s ACK saves 0.768 s). Against a *fixed* tone receiver (0/200
  everywhere with its timing given) the short ACKs are equal within what 200 ACKs resolve (0-2 of
  200, an upper bound of 1.9-3.6 %); telling 0.2 % from 1 % takes ~2,000 a point. The round
  shrinks by the same amount: the sender's next burst is due at the ACK's end plus the deaf-after and guard (link.md), and a
  strong ACK is decided at its own end (rx.md's early decision). [C, from the link rules]
- What that is worth [C, A: a round = burst + ACK + ~0.5 s of deaf-afters and guards]:

  | Burst | Round today | -1.024 s (0.512 s ACK) | -0.768 s (0.768 s ACK) |
  | ---: | ---: | ---: | ---: |
  | 5 s | 7.0 s | 14.6 % | 11.0 % |
  | 10 s | 12.0 s | 8.5 % | 6.4 % |
  | 19 s | 21.0 s | 4.9 % | 3.7 % |

- **The floor costs more than the airtime.** A lost ACK repeats its burst's frames (link.md: the
  next burst carries every frame whose ACK was missed), so to first order goodput scales with
  1 - P(ACK lost): today's floor costs ~1 % on Good, ~6.5 % on Moderate, ~13 % on Poor at any
  SNR [C]. A tone receiver whose timing cannot be captured recovers that with no wire change
  (§5; with the timing given the floor goes: 0/200 on every fading point above).
- **It is not the coherent design that buys the airtime.** At fast-mode SNRs every candidate has
  10-20 dB of margin; what saves airtime is spending that margin, i.e. an ACK whose length
  follows the link (both ends know the rung the receiver commanded, so both know which ACK
  comes). The coherent design makes the short ACK *robust*: 0.512 s DSSS keeps a fading curve
  within ~3.5 dB of today's 1.536 s tone ACK (§3) and needs no preamble a fade can hide. A
  short tone ACK (56/120, 0.896 s, -0.64 s) carries today's timing flaw (2.5-3 % on Moderate,
  6.5-7 % on Poor here) until the receiver is fixed; with the timing given it is 0-1/200 at every
  fast-mode point, so **a fixed tone receiver plus the 56/120 tone ACK saves 0.64 s a round with
  no new waveform** (a second ACK length is still a wire change).

## 7. Recommendation

1. **Fix the tone ACK receiver's timing first (receiver only, no wire change).** At fast-mode
   SNRs it is the whole of today's ACK loss: 1 % Good, 6.5 % Moderate, 13 % Poor, at any SNR (§5),
   ~1-13 % of goodput (§6). With the timing given the floor goes (§6). Route to the v2 owner as a
   receiver bug: a gain-invariant timing statistic, or word-energy timing across the window, then
   re-measure with ack_probe on Moderate and Poor (it was never run there).
2. **Then a link-length ACK, not a stronger one, for fast mode**: an ACK whose length follows the
   commanded rung. At fast-mode SNRs a 0.512 s coherent ACK matches or beats today's reliability
   on every channel and saves 1.02 s a round (5-15 % of a round, §6). That is a wire and SPEC
   change (a new ACK waveform, a second length): owner decision.
3. **For the bottom rung, the coherent ACK is the better ACK at equal airtime on AWGN and Good
   only, and not by 3.5 dB.** +3.3 dB on AWGN (ceiling 4.1); against the tone ACK with its timing
   fixed +1.7 / +0.7 / -0.5 dB on Good / Moderate / Poor at 20 % loss; at 1.8 x today's false
   acceptance (8e-7 a turn). If the bottom data rung becomes
   MSK-DSSS (NOTE.md §10), the ACK should share its modulator and receiver; the gain then is
   ~3 dB on AWGN and -0.5 to +1.9 dB on fading, and the 3.5 dB goal is within reach only on AWGN
   (four timings and decoder passes, at 10 x the false acceptance, add ~0.3-0.5 dB there and
   nothing on fading). 3.5 dB everywhere at equal peak is ~2.2 x
   the airtime or more (§2, §3).
4. **Don't** lengthen the tone ACK (56/344, +36 % airtime: +0.7-0.9 dB), add simultaneous tones
   (-3 dB at equal peak), or hop.

### Caveats

- **Smoke numbers.** 60 ACKs a point below the floors, 200 at the fast-mode points; crossings to
  +-0.4 dB (AWGN) / +-1 dB (fading). The 200-a-point curves (§8) settle them.
- **The DSSS receiver is a study receiver**: not tuned beyond the one-standard-error smoother and
  the acquisition statistic; ~1.2 dB from its ideal on AWGN. A better one closes part of that,
  not the fading shortfall's cause (estimation where the channel moves).
- **Honest but simplified session CFO**: the receiver is told the dual chirp's own reading at
  the ACK's SNR; v2 refines the session CFO on its 16-FSK frames (a smaller error on fading than
  the chirp's phantom). The tone ACK does not care (0.15-3 Hz against 46.9 Hz bins); the DSSS
  ACK searches +-6 Hz either way, which costs it acquisition hypotheses (§2).
- **The window is link's (1.52 s) and the ACK lands uniformly in it**; a station whose answer
  comes early in its window would search less. Clock +-100 ppm only (not 0 or 500 ppm).
- **Fast-mode SNR points are v1's [D]** (v2 has no OFDM yet); the round arithmetic assumes a
  round = burst + ACK + ~0.5 s [A].
- **Peak control is the robust 16-FSK rule for every candidate** (as tx renders the tone ACK);
  no candidate was measured for in-band distortion, only its body PAPR, occupied band and power
  outside 300-2700 Hz (§2).
- **Two ITU two-ray presets only, equal paths**: no QSB beyond them, no interference, no impulse
  noise; a strong in-band signal passes any acquisition and the CRC alone guards (§4).

## 8. Reproduction, and the curves routed to the desktop

Code (`tools/ack_study/`, target `ack_study` in `tools/CMakeLists.txt`):

- `ack_study.hpp`, `channel.cpp`: the scenario (§1): `sim::Air` with the sender's card, keying,
  transmitter and the ITU path, the session chirp and its CFO reading, the reply window, the
  wire's check (`Check`: records every offered block, `wire::ackAccepts`).
- `tone_ack.cpp`: today's tone ACK (`phy::ackModulate`, peak-controlled as tx renders it) and the
  production `rx::AckReceiver`, at any valid 56/n.
- `dsss_ack.cpp`: the MSK-DSSS ACK and its receiver (§2).
- `main.cpp`: `miss` (per point: delivered / missed / wrong, Wilson interval, decodes, offers,
  timing error p95, session-CFO rms, receiver ms, the expected wrong acceptance from offered seeds),
  `noise`, `mismatch`, `energy`, `floor` (the code on ideal metrics); `--log FILE` one row per
  ACK, misses included. Diagnosis only (never in a reported row unless the row says so):
  `ACK_DEBUG=1` (per-decision detail), `ACK_GENIE_CFO=1` (the session CFO exact),
  `ACK_GENIE_WINDOW=1` (the window cut to +-256 samples around the true start).
- `theory.py` (`python3 -I`): §2's computed numbers. `summarize.py DIR [targets]`: crossings
  (log-loss interpolation; a point at the target is the crossing; beyond the grid a bound).
- `full_curves.sh BINARY OUT [JOBS]`: every curve at 200 ACKs a point, seeds 56801-57000, 42
  runs; resumable (complete runs are skipped), and at the end every expected file is checked
  (exists, every point, 200 ACKs each), anything missing listed, exit 1.

**On the Windows desktop** (Git Bash, from the worktree of `v2-study-bottom-rung`):

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --target ack_study
bash tools/ack_study/full_curves.sh build/tools/Release/ack_study.exe /c/ack_curves 16
python -I tools/ack_study/summarize.py /c/ack_curves 0.2 0.1 0.05 0.01
```

(With a single-config generator the binary is `build/tools/ack_study.exe`.) Cost on this Mac
(M4, 3 jobs): ~0.35 s of CPU per ACK, tone or DSSS, the air and the session chirp included
[M: 300 ACKs in 33-35 s]; the 42 runs hold 278 points, 55,600 ACKs, about 5.4 CPU-hours: ~20 minutes at 16
jobs. A rerun after an
interruption resumes. If a run fails, its `.err` and `.txt.part` stay for inspection.

Smoke runs of this note (Mac, `nice -n 10`, 3 jobs): `batch2.sh`, `batch3.sh`, `batch4.sh`,
`hi_snr.sh`, `fade_smoke.sh`, `diag5.sh` in `/private/tmp/claude-501/s/488266936879/scratchpad/`.
