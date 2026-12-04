# 500 Hz: measured state, the single-carrier question, and the plan (2026-12-02)

A clean 3 kHz channel is hard to get, so the question was how much speed 500 Hz can give, and whether
the 500 Hz mode should be redesigned from scratch — a single-carrier PHY was the candidate. This note
holds the measurements that answer it. Short version: **a single carrier does not beat OFDM at equal
transmitter peak power; today's narrowband OFDM was losing ~4 dB and most of its rate choice to
defects that are now fixed or switchable, and its rounds spend a quarter of their airtime on overhead.**

## 1. How the two PHYs were compared

- Same channel models (`ota_channel_core`: AWGN, ITU Good, ITU Moderate), same noise for a given dial
  SNR (in-band, 3 kHz), and the same **peak-limited transmitter**: every burst normalized to peak 0.5
  before the channel (`normalizeTxBurstForHardware`, the gate's `--tx-model hardware`). Equal peak is
  the fair comparison on a real radio, where the PA's peak is the limit.
- Same payload per frame: one turbo codeword over 2592 air bits (212 B at R2/3, 239 B at R3/4).
  Goodput = (1 - FER) x payload / frame airtime, the airtime including the frame's own training
  (OFDM: light LTS + 2 training symbols + pilots; single carrier: unique words, the preamble shared
  by a 4-frame burst). 30 frames per point; dial CFO 7.3 Hz for the single carrier (prior error
  0.5 Hz), 0 Hz for OFDM (which favours OFDM slightly).
- Tools: `tools/sc_narrow_bench` (new), `measure_ack_fer --waveform narrow --geometry production
  --tx-peak 0.5 [--peak-control]`.
- Light frames (`data4_light`) were measured WITHOUT a pre-roll, so on fading they had digital silence
  ahead of them; with real noise ahead, a standalone light frame's blind LTS search mislocks when the
  LTS is in a fade (wideband Good 20 dB 16QAM R2/3: 3 % -> 50 % FER; full-preamble frames unaffected).
  Production never searches a narrowband light frame blind: every narrowband burst opens with a chirp
  anchor and its members are sliced at the descriptor's stride. Where it mattered (QPSK on fading, the
  high-rung ceiling) decode was measured on full-preamble frames after a 200 ms noise pre-roll.

**A measurement bug found on the way:** `SimulatedChannel` (the FER tool's channel) re-leveled every
burst to the reference AVERAGE level, silently undoing `--tx-peak`; every waveform was scored at the
same average power whatever its crest. It is off under `--tx-peak` now. Every narrowband threshold in
the code (`kNarrowCoherentLadder`) was measured on that average-level channel, so none of them ever saw
the narrowband crest.

## 2. Today's narrowband keys down at a 12 dB crest

`ModemEngine::applyPeakControl` clipped only wideband bursts ("narrowband keeps its linear TX"). A
narrowband OFDM data frame leaves at an 11.8-12.7 dB crest; the production clip on the narrowband
band brings it to 7.1-7.7 dB in the tool, and 8.7-9.2 -> 2.9-4.0 dB on a whole GUI burst. On a radio,
the clip is ~4-5 dB more average power at the same peak.

Measured at equal peak (best rung's goodput, bps):

| Dial SNR | AWGN linear | AWGN clipped | Good linear | Good clipped | Moderate linear | Moderate clipped |
|---|---|---|---|---|---|---|
| 10 dB | 0 | 929 | 50 | 551 | 74 | 301 |
| 12 dB | 112 | 1078 | 260 | 595 | 112 | 401 |
| 14 dB | 1041 | 1078 | 376 | 706 | 251 | 501 |
| 18 dB | 1078 | 1078 | 818 | 1004 | 451 | 595 |

Linear, at AWGN 10 dB every 8PSK R2/3 and 16QAM R3/4 frame failed even to sync; clipped, 29/30 and
25/30 decoded. `ULTRA_NARROW_PEAK_CONTROL=1` applies the clip (BUG-NARROW-NO-PEAK-CONTROL); the GUI
A/B is in §6.

## 3. Single carrier vs OFDM (both clipped or low-crest, equal peak)

The single-carrier prototype: 400 baud RRC (alpha 0.2, 480 Hz), 8-symbol unique word every 40 data
symbols, T/2 decision-feedback equalizer, 8PSK / 16APSK / 32APSK, the same turbo code. Getting it to
work on fading needed four fixes, all in the bench:
- a Kalman tap tracker (the exponentially-weighted RLS winds up on the T/2 null band: P's trace grew
  to 1e53);
- a least-squares re-anchor of the equalizer on every unique word (rotation slips);
- a chi-square innovation reset of the tracker;
- an iterative receiver fed by the turbo decoder's posterior. `DecodeOptions::want_air_posterior` is
  new, tested, and off in production.

Decision errors were the limit throughout: with genie decisions Moderate 8PSK R2/3 is at 6 % FER at
14 dB, with its own decisions 19 %.

Best goodput over rungs (bps):

| Dial SNR | AWGN OFDM | AWGN SC | Good OFDM | Good SC | Moderate OFDM | Moderate SC |
|---|---|---|---|---|---|---|
| 8 dB | 727 (8PSK) | 628 | 461 | 255 | 328 | 287 |
| 10 dB | 929 | 628 | 551 | 398 | 406 | 414 |
| 12 dB | 1078 | 835 | 595 | 430 | 474 | 446 |
| 14 dB | 1078 | 928 | 706 | 565 | 515 | 482 |
| 18 dB | 1078 | 1114 | 1004 | 607 | 595 | 586 |
| 22 dB | 1172 | 1152 | 1004 | 805 | 632 | 565 |
| 26 dB | 1172 | 1152 | 1041 | 921 | 744 | 613 |

OFDM wins or ties at every point from 8 dB (Moderate 10 dB is a tie). Below 8 dB only the single
carrier was measured. The OFDM QPSK rows on fading are full-preamble frames after a noise pre-roll
(the standalone light-frame path mislocks there, §1), priced at the light frame's airtime. Why the
single carrier lost:
- **Spectral efficiency.** Narrowband OFDM carries 386 data symbols/s in 492 Hz (4 ms CP 8.6 %, 3 of
  21 carriers pilots, 2 training symbols per frame); the single carrier 333 in 480 Hz (20 % roll-off,
  17 % unique words).
- **Crest.** Clipped OFDM is at 7.1-7.7 dB, the unclipped single carrier at 8.1 dB. Its own clip
  would buy ~2 dB, not enough to overturn Good.
- **Fading.** The decision-feedback equalizer depends on its own decisions in a flat fade; OFDM's
  pilot-aided estimate does not.

The bench stays as a tool; the posterior output stays in the turbo decoder (inert).

## 4. A 500 Hz round today (GUI, 8PSK R2/3, AWGN 20 dB)

| Part | Airtime |
|---|---|
| 4 data frames | 9.33 s |
| Chirp anchor (every burst: no structure detector on narrowband) | ~1.2 s |
| Burst descriptor (its own control frame) | ~1.07 s |
| Tone ACK incl. lead-in | 0.61 s |
| Turnarounds | ~0.4 s |
| **Round** | **12.6 s: 74 % data** |

Without the anchor 82 %; with the descriptor folded into the first frame as well ~90 %.

## 5. Rate adaptation

A narrowband session kept its connect-time rung for the whole QSO (BUG-NARROW-NO-ADAPT), chosen from
ONE noisy 4-carrier CONNECT reading (BUG-NARROW-CONNECT-PICK-SCATTER: dial 15 read 4.1 dB on one
station and 9.8 on the other; that session ran QPSK R1/4 at 110 bps). `ULTRA_NARROW_RATE_ADAPT=1`
runs the wideband receiver authority on narrowband, capped at 8PSK R2/3 (the wideband thresholds
commanded 64QAM R3/4 at AWGN 20 and lost the groups).

GUI A/B (same binary both arms, 6 KB, `--rx-filter 1250-1750`, off -> on, bps): AWGN 20 380 -> 460
and 260 -> 440; AWGN 15 110 -> 450; AWGN 10 110 -> 400; Moderate 20 240 -> 330; Good 20 340 -> 320 and
360 -> 360; **Good 15 370 -> 230**. Total +38 %. The Good 15 loss: one faded first group (2 of 4 frames)
moved the latent controller 8PSK R2/3 -> QPSK R1/2 on one observation. Its anchors are wideband
measurements, where a fade takes part of 59 carriers; 500 Hz fades flat. Narrowband anchors must be
measured before the default flips.

**Multi-seed A/B, peak control on in both arms (2026-12-03, off -> on, cap 8PSK R2/3, bps):**

| Case | Off | On |
|---|---|---|
| Good 15 dB, seeds 43-46 | 320 / 380 / 440 / 340 | 290 / 380 / 440 / 300 |
| Good 20 dB, seeds 44-45 | 470 / 460 | 470 / 470 |
| Good 10 dB | 240 | 240 |
| Moderate 15 / 20 dB | 290 / 320 | 300 / 270 |
| AWGN 15 dB | 110 (connect pick QPSK R1/4) | 440 |

With peak control the connect pick already lands on 8PSK R2/3 on fading, which is also the cap, so the
controller can only step down: fading is level to -16 %, and the whole gain is the AWGN rescue of a bad
connect pick.

**Cap A/B (adaptation on in both arms, cap 8PSK R2/3 -> 64QAM R3/4, bps):** AWGN 20 390 -> 550 and
470 -> 570, AWGN 15 440 -> 450, Good 20 410 -> 410 and 360 -> 360, Good 15 310 -> 290, Moderate 20 300 ->
280, Moderate 15 300 -> 290; total +7 %. The AWGN sessions stopped at 16QAM R3/4 although 64QAM decodes
there from 18 dB: the wideband thresholds stop them.

**Narrowband link model (2026-12-03).** Measured like the wideband set: every rung, ITU Good, the
production TX (peak control, peak-limited), 7.3 Hz dial offset, `data4_full` after a 200 ms pre-roll,
6 seeds x 16 frames per point, 0-28 dB in 2 dB (frame 0 of each run dropped: alone in the tool, the
500 Hz LTS measures a dial offset only within +-5.4 Hz, and a session starts from the handshake's).
Maximum-likelihood fits with the controller's own success clamps:

| Rung | theta (shared slope 0.29) | free fit theta / slope | FER at 0 / 8 / 16 / 24 dB |
|---|---|---|---|
| QPSK R1/4 | -2.0 | -1.6 / 0.32 | 40 / 4 / 0 / 0 % |
| QPSK R1/2 | 0.2 | 0.2 / 0.28 | 52 / 10 / 1 / 0 % |
| QPSK R2/3 | 2.8 | 2.6 / 0.28 | 68 / 19 / 1 / 0 % |
| QPSK R3/4 | 4.4 | 4.2 / 0.25 | 77 / 27 / 5 / 0 % |
| 8PSK R2/3 | 7.4 | 7.4 / 0.33 | 98 / 39 / 9 / 0 % |
| 16QAM R2/3 | 11.0 | 10.8 / 0.33 | 100 / 67 / 17 / 5 % |
| 16QAM R3/4 | 13.0 | 12.8 / 0.31 | 100 / 83 / 24 / 10 % |
| 32QAM R2/3 | 17.8 | 17.8 / 0.29 | 100 / 100 / 53 / 16 % |
| 64QAM R2/3 | 19.6 | 19.6 / 0.29 | 100 / 100 / 66 / 24 % |
| 64QAM R3/4 | 22.0 | 22.0 / 0.29 | 100 / 100 / 84 / 36 % |

The spacing is close to the wideband set's up to 16QAM R2/3; the slope is not (0.29 against 0.41). A
flat fade is an outage: FER falls a decade per 10 dB (ln(10)/10 = 0.23 /dB in the tail), and QPSK R1/4
loses 40 % at 0 dB where the Rayleigh outage of its threshold predicts ~36 %. So one lost frame in four
says less about the channel than on wideband. Replayed through the controller (CTest
`LatentRateController`), the GUI's Good 15 trace — connect pick 8PSK R2/3, first group 3/4 — gives
the wideband model's logged demotion exactly (8PSK R2/3 -> QPSK R3/4, x_p25 17.5) and keeps 8PSK R2/3
on the narrowband model.

Measured goodput-best rung on Good (these FERs, 500 Hz round timing): QPSK R1/2 to 2 dB, R2/3 4,
R3/4 6-8, 8PSK R2/3 10, 16QAM R2/3 12, 16QAM R3/4 from 14 dB (488 bps frame-level at 20 dB against
8PSK R2/3's 414). The model's argmax (at its 25th percentile) switches to 8PSK R2/3 at 11.5, 16QAM R2/3 at
15.5 and 16QAM R3/4 at 17.5 dB: about 3 dB conservative, which the EVM climb covers.

**GUI A/B with the 500 Hz link model (2026-12-03, adaptation off -> on, cap removed, 6 KB, bps):**

| Case | Off | On |
|---|---|---|
| Good 15, seeds 43 / 44 / 46 | 330 / 380 / 340 | 340 / 390 / **FAIL** |
| Good 20, seeds 44 / 45 | 470 / 470 | 430 / 440 |
| Good 10 | 190 | 170 |
| Moderate 15 / 20 | 320 / 340 | 270 / 230 |
| AWGN 15 | 350 (connect pick QPSK R2/3) | 450 |
| AWGN 20, seeds 43 / 42 | 260 (pick QPSK R1/2) / 380 (QPSK R3/4) | 530 / 550 |

(Good 15 seed 45: the gate script exited silently mid-run, BUG-GATE-SCRIPT-SILENT-EXIT; not counted.)
Three findings:
1. **The FAIL is a protocol deadlock, not a rate problem** (BUG-SWITCH-SINGLETON-NO-DESCRIPTOR): a rung
   switch committed on a burst that the selective-repeat window cut to one frame, and a one-frame
   burst carries no descriptor - the receiver never learned the rung. Fixed: an unconfirmed switch's
   singleton is padded so the descriptor rides it.
2. **One 500 Hz group is one fade.** With the 500 Hz model the latent controller held 8PSK R2/3 after
   a lossy first group, but the EVM window's hold-must-pay rule demoted on that group alone. Fixed:
   on a flat-fading link the window demotes against the posterior only with two groups in it.
3. **On 500 Hz fading, lower rungs buy no robustness.** Moderate 20: both arms sent 42 frames for the
   same file (~28 % lost either way); the adaptive arm's were QPSK R3/4 (3.45 s) instead of 8PSK R2/3
   (2.33 s): 230 against 340 bps. A flat fade or a Doppler-limited channel estimate takes a frame on
   any rung; the Good-measured table's spacing (and the EVM window's cross-constellation prediction,
   8PSK R2/3 at P 0.40-0.55 on frames that decoded ~72 %) says otherwise. The climb to 16QAM at Good 20
   also lost (-7 % on two seeds). Rate adaptation pays where the connect pick is wrong (AWGN: +29 %,
   +104 %, +45 %) and costs on fading. **It stays off by default**; the connect pick
   (BUG-NARROW-CONNECT-PICK-SCATTER) is the thing to fix for clean channels.

## 6. Peak control in the GUI (A/B)

Same binary both arms, adaptation on in both, 6 KB, 500 Hz IF filter (off -> on, bps):

| Case | Linear | Clipped |
|---|---|---|
| AWGN 6 dB | 250 | 390 |
| Good 10 dB | 150 | 240 |
| Moderate 15 dB | 190 | 270 |
| Moderate 20 dB | 270 | 340 |
| Good 20 dB | 350 | 410 |
| Good 15 dB (2 seeds) | 230 / 290 | 260 / 290 |
| AWGN 10 dB (2 seeds) | 360 / 400 | 390 / 390 |
| AWGN 15 / 20 dB | 450 / 400 | 440 / 390 |

+14 % in total; the AWGN 10-20 cases sit at the 8PSK R2/3 cap in both arms. **Now on by default.**

## 7. Ceilings — how fast can 500 Hz go?

Clipped narrowband OFDM at equal peak, decode on full-preamble frames after a noise pre-roll, 30
frames (FER):

| Dial SNR | AWGN 16QAM R3/4 | AWGN 32QAM R2/3 | AWGN 64QAM R2/3 | AWGN 64QAM R3/4 | Good 16QAM R3/4 | Good 64QAM R2/3 | Good 64QAM R3/4 |
|---|---|---|---|---|---|---|---|
| 16 dB | 0 % | 3 % | 23 % | 93 % | | | |
| 18 dB | 0 % | 3 % | 3 % | 7 % | 27 % | 47 % | 80 % |
| 22 dB | 0 % | 3 % | 3 % | 3 % | 13 % | 27 % | 40 % |
| 26 dB | 0 % | 3 % | 3 % | 3 % | 3 % | 17 % | 23 % |
| 30 dB | 0 % | 0 % | 0 % | 3 % | 0 % | 13 % | 17 % |

Frame-level raw rates (2592 air bits per frame): 8PSK R2/3 727 bps, 16QAM R3/4 1078, 32QAM R2/3 1172,
64QAM R2/3 1398, 64QAM R3/4 1413 (its denser pilots make its frame longer). On AWGN 64QAM is solid from
18 dB; on Good the 64QAM rungs keep a 13-17 % floor even at 30 dB (64QAM R2/3 still nets ~1160 bps
there from 26 dB, about 16QAM R3/4's 1041).

A session delivers the frame rate x the round's data fraction:

| Clean channel (AWGN >= 18 dB) | Session goodput |
|---|---|
| Today (linear, fixed rung from one reading) | 260-460 bps measured |
| Clip + adaptation, capped at 8PSK R2/3 (now) | 390-440 bps measured |
| Cap raised to 64QAM R3/4 (same rounds: 4 x 1.35 s + 3.3 s) | ~880 bps |
| + lean rounds (short in-session anchor, descriptor folded: ~1.4 s per round) | ~1120 bps |

1500 bps of delivered data in 500 Hz would need ~1.7 kbps at the frame level: a rung above 64QAM R3/4
(R5/6) at ~25+ dB on a channel that holds still — not an HF operating point. Shannon is not the limit
(500 Hz at 20 dB in-band is ~4 kbps); the rung set and HF fading are. **~1.1 kbps is the realistic
clean-channel target for 500 Hz, ~2.5x today.**

Lean rounds, in detail:
- **In-session anchor.** The 1.2 s narrowband chirp (two 500 ms sweeps, two 100 ms gaps) is sized for
  cold acquisition. In a session the CFO is known; two 100-150 ms sweeps (500 Hz x 0.1 s ~ 17 dB of
  processing gain) find a burst whose 500 Hz-band SNR is above ~10 dB. About -0.8 s per round.
- **Descriptor folded.** The ~1.07 s descriptor carries the group size and the rung. The compact data
  header already carries each frame's index and the count; the rung is the one the receiver commanded
  (decoded at the previous rung as a fallback). About -1.07 s per round.

## 7b. Frame structure: two 8-codeword frames per burst (2026-12-03)

A 500 Hz data frame is ONE turbo codeword; the burst was 4 frames of 4 codewords (2592 coded bits
each, 2 LTS symbols each), a cap from an LDPC-era run. Measured (`measure_ack_fer --waveform narrow
--frame-cw N --cp medium`, production TX, 7.3 Hz, frame 0 dropped; AWGN 2 x 12, fading 4 x 12 frames):

| FER | 4 cw | 8 cw | 16 cw |
|---|---|---|---|
| AWGN 64QAM R2/3, 15 dB | 83 % | 12 % | 0 % |
| AWGN 32QAM R2/3, 12 dB | 100 % | 62 % | 4 % |
| AWGN 16QAM R3/4, 9 dB | 96 % | 62 % | 33 % |
| Good 8PSK R2/3, 14 / 18 dB | 23 / 12 % | 10 / 4 % | 8 / 4 % |
| Good 16QAM R3/4, 18 / 22 dB | 31 / 12 % | 23 / 10 % | 21 / 10 % |
| Good 32QAM R2/3, 22 / 26 dB | 27 / 19 % | 19 / 15 % | 10 / 2 % |
| Good 64QAM R2/3, 22 / 26 dB | 29 / 19 % | 33 / 23 % | 29 / 12 % |
| Moderate QPSK R3/4, 14 / 18 dB | 21 / 15 % | 12 / 8 % | 15 / 8 % |
| Moderate 8PSK R2/3, 18 / 22 dB | 19 / 15 % | 12 / 6 % | 15 / 10 % |
| Moderate 16QAM R3/4, 22 / 26 dB | 40 / 29 % | 50 / 46 % | 46 / 40 % |

A longer codeword decodes lower and averages over more of a fade; only 16QAM on Moderate (Doppler-
limited estimation over a longer frame) gets worse, and no fixed-ladder rung is 16QAM. The change keeps
the burst's 16 codewords (2 x 8): the same airtime and fixed cost per round, half the LTS symbols.

GUI A/B, fixed rung (adaptation off), 6 KB, 500 Hz IF filter, 4 x 4 -> 2 x 8, bps, pairs that started on
the same rung: Good 15 360 -> 400, 380 -> 470, 350 -> 300; Good 20 450 -> 470, 470 -> 470; Good 10 220 ->
290; Moderate 20 350 -> 400, 330 -> 370; Moderate 15 270 -> 210 (the new arm's first two bursts
delivered nothing); AWGN 10 110 -> 120 (both on the QPSK R1/4 the filter-capped connect pick chose);
AWGN 15 350 -> 300. Total 3640 -> 3800, +4.4 %. The AWGN 15 loss is the file size: 6 KB fills exactly
8 bursts of 4 x 4 and needs a 9th of 2 x 8 (17 s for its last frames; rounds took the same 17.2-17.4 s,
no frame lost in either arm) - every 6 KB pair carries this quantization in one direction or the other.
(Good 15 seed 45 and AWGN 20 seed 43 started on different rungs, the connect pick's scatter: not
counted.)

## 7c. The 500 Hz ladder on 8-codeword frames (measured 2026-12-03, for the next ladder)

`measure_ack_fer --waveform narrow --frame-cw 8 --cp medium`, production TX, 7.3 Hz, frame 0 dropped;
AWGN 2 x 12, Good / Moderate 4 x 12 frames per point. FER %, rungs QPSK R1/4 / R1/2 / R2/3 / R3/4 / 8PSK
R2/3 / 16QAM R2/3, and the rung with the most delivered bits per round (two frames + 3.3 s fixed):

| dB | AWGN | Good | Moderate |
|---|---|---|---|
| 0 | 0/0/4/100/100/100 Q R2/3 | 27/50/73/90/100/100 Q R1/2 | 29/83/96/100/100/100 Q R1/4 |
| 4 | 0/0/0/0/100/100 Q R3/4 | 8/25/40/56/83/98 Q R2/3 | 8/29/79/92/100/100 Q R1/2 |
| 8 | 0/0/0/0/0/46 8PSK | 0/6/15/25/44/77 Q R2/3 | 4/6/31/56/85/96 Q R1/2 |
| 10 | all 0 16QAM R2/3 | 0/2/2/12/33/48 Q R3/4 | 2/6/12/29/65/94 Q R2/3 |
| 12 | all 0 16QAM R2/3 | 0/2/2/2/21/31 16QAM R2/3 | 0/4/6/19/42/69 Q R2/3 |
| 14 | all 0 16QAM R2/3 | 0/0/2/2/12/29 8PSK | 0/2/8/12/29/48 Q R3/4 |
| 16 | all 0 16QAM R2/3 | 0/0/0/2/4/23 8PSK | 0/0/6/6/21/31 16QAM R2/3 |
| 18 | all 0 16QAM R2/3 | 0/0/0/0/0/10 16QAM R2/3 | 0/0/6/6/21/23 16QAM R2/3 |

A one-column ladder set by the worst class (Moderate) would read QPSK R1/2 from ~2, R2/3 ~10, R3/4 ~14,
16QAM R2/3 ~16 dB (8PSK R2/3 is never Moderate's best on 8-codeword frames: 16QAM R2/3 loses about as
many frames and carries 4/3 the bits); today's is R1/2 8, R2/3 12, R3/4 15, 8PSK R2/3 17. It only helps
once the connect reading is right behind a receive filter (BUG-NARROW-CONNECT-PICK-SCATTER), so the two
land together.

## 7d. The new 500 Hz defaults against the old shape (GUI, 2026-12-03)

One binary in both trees, 8 KB, 500 Hz IF filter. OLD = 4 x 4-codeword frames, fixed rung
(`ULTRA_FRAME_CW=4 ULTRA_NARROW_RATE_ADAPT=0`); NEW = the defaults: 2 x 8-codeword frames, climb-only
adaptation, lone frames padded. bps:

| Case | OLD (window = burst) | NEW (window = burst) | OLD (window = 2 bursts) | NEW (window = 2 bursts) |
|---|---|---|---|---|
| AWGN 10 | 110 | 420 | | |
| AWGN 15 | 350 | 430 | 350 | 430 |
| AWGN 20 | 470 | 460 | | |
| Good 10 | 250 | 220 | 300 | 310 |
| Good 15 s43 / s44 / s46 | 320 / 380 / 330 | 410 / 420 / 370 | 370 / 380 / 380 | 410 / 450 / 370 |
| Good 20 | 470 | 460 | | |
| Moderate 15 | 240 | 250 | 310 | 320 |
| Moderate 20 s43 / s44 | 310 / 310 | 250 / 380 | 390 / 380 | 380 / 330 |

With the selective-repeat window equal to the burst, a lost base frame left the next round a lone
frame (padded so its descriptor rides it: 7 such rounds on Moderate 20 s43, 310 -> 250). The window of
two bursts (`narrowOFDMArqWindowFrames`) lets the hole ride the next burst with new data, and lifted both
frame sizes. On the 8 cases run both ways, the old shape (first column, today's main but with the lone-
frame pad) against the shipped defaults (last column): 2490 -> 3000 bps, +20 %; the frame size alone,
both with the two-burst window: 2510 -> 2570 on fading (+2 %, run-to-run noise is +-20 % per case), and
`measure_ack_fer` shows the 8-codeword frames' lower FER at every rung but Moderate 16QAM (§7b).

## 7e. Climbing above 8PSK R2/3 (GUI, 2026-12-03, on main a5ee1796)

Same binary both arms, 8 KB, 500 Hz IF filter, climb-only adaptation; cap 8PSK R2/3 (default) against
`ULTRA_NARROW_RUNG_CAP=12`, bps: AWGN 20 430 / 540 and 430 / 590, AWGN 15 430 / 540 (each climbed to
16QAM R3/4, none higher); Good 20 460 / 270 and 460 / 420, Good 15 410 / 410 and 460 / 390. On AWGN the
open ceiling is worth +26-37 %; on fading one group's EVM certified 16QAM R3/4 (8PSK R2/3 -> 16QAM R3/4
in one move), the next fades failed it, and climb-only cannot come back unless the rung is dead. The
ceiling stays at 8PSK R2/3. Open design: let the climb pass 8PSK only on a channel that HOLDS STILL -
the narrowband fading index separates AWGN (median 0.11-0.13) from Good (0.21-0.25) only on medians,
and the window's per-frame EVM spread mixes constellations; a per-constellation spread or a temporal
fade statistic over two groups is the candidate.

## 7f. Lean rounds and the steady-channel ceiling (GUI, 2026-12-03 evening/night)

**Chirp-less bursts** (`ULTRA_NARROW_CHIRPLESS`, on main 799ef62e): the round loses its 1.2 s chirp
anchor (12.9 -> ~11.4 s for ~9.1 s of data); 11 cases 4020 -> 4570 bps summed, all up.

**Steadiness.** A frame's EVM estimate scatters 4.34/sqrt(N) dB from its N data cells alone (0.10 dB at
1728); a channel that holds still adds nothing (AWGN 0.09-0.17 dB measured), a fading 500 Hz channel
moves frames 1.0-2.8 dB group to group. `EvmRateSelector::steadyChannel` takes the window's frames, each
constellation about its own mean, pooled, against 5 sigmas (~0.5 dB) over three groups (the last two
clean). The 500 Hz ceiling is 8PSK R2/3 without that verdict and the whole ladder with it; dense frames
keep the 8PSK frame's airtime (16QAM 11, 32QAM 13, 64QAM 16 codewords), two per burst.

**Descriptor-less bursts.** The steady receiver reports it on its ACK (reserved drive advisory 3), and
the sender drops the 1.07 s descriptor of a burst at the declared geometry (-> ~10.1 s rounds for 9.1 s
of data, 90 %). Gated on the receiver because the sender's own clean streak lost on every fading case
(Good 15 440 -> 320, Moderate 20 490 -> 250, 4-10 ACK timeouts per run): a descriptor-less group start
is missed or found late on fading (BUG-NARROW-DESCLESS-ACQ-FADING), and the anchored backstop that would
recover it is priced for the wideband and always withheld at 500 Hz.

**GUI A/B** (8 KB, OFF = main + chirp-less, ON = steady ceiling + receiver-gated skip):

| Case | OFF | ON | ON path |
|------|-----|----|---------|
| AWGN 20 s42 | 500 | 700 | 8PSK -> 16QAM R3/4 -> 32QAM R2/3 |
| AWGN 15 s43 / s44 | 500 / 500 | 700 / 700 | 16QAM R3/4 |
| AWGN 10 s44 | 460 | 570 | QPSK R3/4 -> 8PSK -> 16QAM R2/3 |
| Good 15 s44 / s46 | 480 / 410 | 480 / 410 | never steady |
| Good 20 s44 | 490 | 490 | never steady |
| Moderate 20 s43 / s44 | 390 / 450 | 400 / 490 | never steady |
| Good 10 s43 | 250 | 270 | never steady |

0 ACK timeouts in every ON run. On the way, BUG-NARROW-CLIMB-TAIL-HOLD-WIDE-GROUP: every 500 Hz climb was
refused once fewer than 10 frames remained (the wideband group budget). Steady state at 32QAM R2/3:
2 x ~690 B per 10.1 s round, ~1090 bps. The gate's goodput runs from CONNECTED to the transfer's
end (the ~25 s 500 Hz handshake is outside it): an 8 KB transfer spends three groups at 8PSK R2/3 before the
receiver calls the channel steady, then climbs; a 24 KB transfer read 570 -> 950 (64QAM R2/3).

## 7g. Above 8PSK on a fading 500 Hz link, after two-sided smoothing (GUI, 2026-12-03 night)

Same binary both arms, 8 KB, 500 Hz IF filter.
- **Open ceiling, climb-only kept** (`ULTRA_NARROW_RUNG_CAP=12`): Good 20 500 -> 530 / 480 -> 590, Good 15
  480 -> 390 / 350 -> 330, Moderate 20 480 -> 310 / 490 -> 480, Moderate 15 420 -> 210 (14 ACK timeouts),
  Good 10 270 -> 280. A dense rung that loses more than 8PSK R2/3 never comes back down.
- **Open ceiling, descent allowed above 8PSK R2/3** (an A/B knob, removed): the EVM window's success
  probability brings a dense rung back (Good 20: 16QAM -> 64QAM -> 16QAM). Good 20 500 -> 530 / 480 ->
  490 (five 16QAM <-> 8PSK switches), Good 15 480 -> 510 / 440 -> 360, Moderate 20 490 -> 440 (one
  probe, two groups lost) and 490 -> 420 / Moderate 15 350 -> 410 with no switch in either arm (the same
  binary on the same seed spreads +-15 % on fading). Net about even: each probe and each switch (a full
  anchor) costs about what the dense rung wins. Not kept; the ceiling stays at 8PSK R2/3 on fading.
- **AWGN control, same knob:** 700 -> 810 (+16 %): it climbed before the three-group steadiness proof.
  That proof is the price of not climbing into a slow fade (ITU Good fades over ~10 s, so one 9 s group
  cannot tell it from AWGN); the handshake gives the data receiver one physical reading, not a spread.

## 7h. The estimator's correlation priors (2026-12-04, both bandwidths)

The Wiener interpolator assumed a 1 ms uniform delay profile and 0.5 Hz Jakes Doppler (0.5 ms / 0.1 Hz on
a confident Good verdict). ITU channels are two equal paths tau apart; a uniform profile must be ~sqrt(3)
tau wide to match their frequency correlation, so the priors were too narrow for Good, Moderate and Poor
alike (BUG-WIENER-PRIOR-TOO-NARROW). Now: robust 2 ms / 1 Hz (ITU Poor), 1 ms on a frame whose LTS reads
flat (wideband only), 0.1 Hz / 1 ms on a confident Good verdict. 500 Hz has no per-frame selectivity
reading and runs the robust prior: Moderate 22 dB 16QAM R3/4 FER 22 -> 8 % (measure_ack_fer, with
smoothing). It also smoothed Moderate's frame-average EVMs into the steadiness bound - Moderate fades
several times inside one 4.6 s frame - so the steadiness test now also requires each frame's pilot
magnitudes to hold within a 1 dB dip (noise-corrected temporal CV <= 0.109; AWGN max 0.062, Good median
0.22, Moderate min 0.32).

## 8. Plan, in order of measured gain per risk

1. ~~Narrowband peak control~~ — DONE, on by default (§6).
2. ~~Narrowband rate adaptation~~ — DONE 2026-12-03 as climb-only, default on (§5, §7d), with the
   500 Hz latent model, 2 x 8-codeword frames (§7b) and a window of two bursts.
3. ~~Leaner rounds~~ — DONE 2026-12-03 (§7f): chirp-less starts on every warm burst, the descriptor
   dropped on a steady channel. Left: descriptor-less groups on fading (BUG-NARROW-DESCLESS-ACQ-FADING)
   and the round's ACK cycle, measured on the 24 KB AWGN 20 run (14 rounds): 0.38-0.40 s from the burst's
   last sample to the receiver's verdict (incl. the burst's 150 ms lead-in + 50 ms tail) and 0.66-0.78 s
   from the verdict to the sender's detection (the ACK's 408 ms of tones plus its own 200 ms of guards,
   then ~0.13 s to detect): ~1.13 s, of which 0.40 s is T/R guard (sized for CAT/relay keying: PTT over
   CAT alone is 100-500 ms on real rigs), 0.41 s ACK tones (a 225 Hz ACK band leaves no room for shorter
   symbols) and ~0.3 s receive latency and detection. At most ~3 % is left in processing latency; not
   pursued.
4. The Moderate 16QAM floor: 30-55 % FER at every SNR from 18 to 26 dB, where a genie-decision single
   carrier gets 6.7 % at 26 dB — an estimation defect, not the channel. Denser pilots are not it
   (spacing 5: still 27-33 %, and the longer frames cost more than they save, BUG-NARROW-PILOT-REVISIT),
   and neither is the decision-directed tracker (the narrowband fading index reads 0.00-0.15 on Good
   and often 0.000 on Moderate, under its 0.15 gate; turning DD off changed 0 of 480 frames' outcomes
   but one).
   Worth up to ~+35 % on Moderate at high SNR once found. **Leading hypothesis: the channel estimate
   is causal.** The 2D Wiener estimator (`estimateWienerChannel`, physical-unit priors: 1 ms delay,
   0.5 Hz Doppler) interpolates each carrier in time from up to 4 PAST pilot observations
   (`kWienerMaxTimeObs`, the history fills as symbols are processed). At spacing 8 a narrowband cell's
   last pilot is up to 7 x 46.7 = 327 ms old: on 0.5 Hz Doppler that is a prediction a third of a
   second ahead, which 16QAM's decision regions do not absorb (halving the revisit, 8 -> 5, took
   Moderate 20 dB 16QAM R3/4 from 57 % to 33 % FER). A frame is decoded only once it is whole, so the
   estimate can SMOOTH instead: a two-pass frame equalizer (all of the frame's pilots into the
   history first, then each cell from pilots on both sides). Experiment first: the same measure_ack_fer
   points with a two-pass estimator; wideband on fast fading would gain too.
   **DONE 2026-12-03** (`ULTRA_WIENER_SMOOTHING`, default on): the frame's pilots pre-filled into the
   history before equalizing. Moderate 22 dB 16QAM R3/4 FER 42 -> 22 % (still above the genie single
   carrier's 6.7 %), Moderate 18 8PSK R2/3 12 -> 7 %; GUI 500 Hz Moderate 20 +9 % on both seeds,
   wideband fading +17 %.
5. The narrowband connect pick from more than one reading (matters less once 2 is on).
