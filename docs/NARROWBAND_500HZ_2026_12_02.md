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

Frame-level raw rates of the narrowband rungs (2592 air bits per frame): 8PSK R2/3 727 bps,
16QAM R3/4 1078, 32QAM R2/3 1172, 64QAM R2/3 ~1400 bps (64QAM measurements in progress). A session
delivers the frame rate x the round's data fraction (74 % today):

| Clean channel (AWGN ~20 dB) | Session goodput |
|---|---|
| Today (linear, fixed rung from one reading) | 260-460 bps measured |
| + clip + adaptation, capped at 8PSK R2/3 | ~540 bps |
| + cap raised to 16QAM R3/4 | ~735 bps |
| + lean rounds (short in-session anchor, descriptor folded: 87 %) | ~900 bps |
| + 32QAM R2/3 at >= 22 dB | ~950 bps |

1500 bps of delivered data in 500 Hz would need ~2 kbps at the frame level, i.e. 64QAM R3/4 or
denser at ~30 dB in 500 Hz on a channel that holds still — not an HF operating point. Shannon is not
the limit (500 Hz at 20 dB in-band is ~4 kbps); the 21-carrier rung set and HF fading are.

Lean rounds, in detail:
- **In-session anchor.** The 1.2 s narrowband chirp (two 500 ms sweeps, two 100 ms gaps) is sized for
  cold acquisition. In a session the CFO is known; two 100-150 ms sweeps (500 Hz x 0.1 s ~ 17 dB of
  processing gain) find a burst whose 500 Hz-band SNR is above ~10 dB. About -0.8 s per round.
- **Descriptor folded.** The ~1.07 s descriptor carries the group size and the rung. The compact data
  header already carries each frame's index and the count; the rung is the one the receiver commanded
  (decoded at the previous rung as a fallback). About -1.07 s per round.

## 8. Plan, in order of measured gain per risk

1. ~~Narrowband peak control~~ — DONE, on by default (§6).
2. Narrowband rate adaptation on, with narrowband-measured latent anchors (the Good 15 regression).
3. Leaner rounds: chirp-less burst starts (the warm position gate already exists; -1.2 s per round) and
   the descriptor folded into the first frame (-1 s per round): 74 % -> ~90 % data.
4. The Moderate 16QAM floor: 30-55 % FER at every SNR from 18 to 26 dB, where a genie-decision single
   carrier gets 6.7 % at 26 dB — an estimation defect, not the channel. Denser pilots are not it
   (spacing 5: still 27-33 %, and the longer frames cost more than they save, BUG-NARROW-PILOT-REVISIT),
   and neither is the decision-directed tracker (the narrowband fading index reads 0.00-0.15 on Good
   and often 0.000 on Moderate, under its 0.15 gate; turning DD off changed 0 of 480 frames' outcomes
   but one).
   Worth up to ~+35 % on Moderate at high SNR once found.
5. The narrowband connect pick from more than one reading (matters less once 2 is on).
