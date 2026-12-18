# S6 results: the crossing's shifts, the OFDM carrier curves, the connect pick's chirp

The runs as registered (README): OFDM and DQPSK frames, and robust Moderate and Poor fit frames and
Good, Moderate and Poor held-out frames, at 9eaf9bb3; robust AWGN and Good fit frames and AWGN
held-out frames kept from the first run at 8435842d (robust_fer unchanged between them); the
amendment's spread sets, with the chirp reading, at ffc1a98f. Seeds 78001-78090 (fit) and
78101-78190 (held out), 90 frames a point, -10 to 30 dB by 2 (DQPSK to 14). Raw outcome files stay
off GitHub. Values below are `rate_curves.py` output on the first measurement, the old LTS meter's;
`src/rate/decode_odds.hpp` holds amendment 3's (below), every set measured again at one commit.

## The OFDM carrier curves (fit set, four channels pooled)

| Rung | x50 dB | width dB | x50 95 % | AWGN | Good | Moderate | Poor |
| ---: | ---: | ---: | --- | ---: | ---: | ---: | ---: |
| 4 | -0.97 | 1.25 | -1.29 to -0.63 | -1.20 | -1.23 | -1.08 | -0.36 |
| 5 | 3.14 | 1.31 | 2.84 to 3.45 | 2.16 | 3.09 | 3.29 | 4.00 |
| 6 | 6.21 | 1.37 | 5.90 to 6.54 | 4.91 | 6.19 | 6.46 | 7.24 |
| 7 | 6.62 | 1.55 | 6.30 to 6.96 | 4.38 | 6.82 | 7.24 | 8.02 |
| 8 | 9.45 | 1.36 | 9.15 to 9.78 | 8.04 | 9.38 | 9.87 | 10.44 |
| 9 | 10.95 | 1.39 | 10.64 to 11.28 | 9.25 | 11.05 | 11.44 | 11.98 |
| 10 | 12.99 | 1.47 | 12.65 to 13.34 | 11.19 | 13.03 | 13.58 | 14.05 |
| 11 | 14.20 | 1.39 | 13.90 to 14.53 | 12.41 | 14.32 | 14.69 | 15.38 |
| 12 | 15.93 | 1.41 | 15.62 to 16.26 | 14.36 | 15.95 | 16.41 | 17.08 |
| 13 | 18.24 | 1.48 | 17.91 to 18.59 | 16.33 | 18.14 | 19.08 | 19.98 |

The x50 is in each rung's own LTS carrier SNR (`phy::ltsCarrierSnrDb`), the per-channel columns
each channel's own fit.

## The shifts (fit set, the four channels' mean)

| From | To | dB | AWGN | Good | Moderate | Poor |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| DQPSK | OFDM 4 | -9.81 | -9.59 | -9.94 | -10.14 | -9.57 |
| OFDM 4 | spread | 16.57 | 14.79 | 17.45 | 17.12 | 16.91 |
| OFDM 5, 6 | spread | 16.51 | 14.63 | 17.42 | 17.11 | 16.90 |
| OFDM 7, 8 | spread | 16.77 | 15.42 | 17.55 | 17.18 | 16.92 |
| OFDM 9, 10 | spread | 17.00 | 16.15 | 17.66 | 17.25 | 16.94 |
| OFDM 11-13 | spread | 17.21 | 16.81 | 17.76 | 17.30 | 16.97 |
| spread chirp | spread | 15.83 | 10.93 | 17.36 | 17.27 | 17.75 |
| spread chirp | DQPSK | 5.80 | 5.73 | 5.90 | 5.75 | 5.84 |
| spread chirp | OFDM 4 | -4.25 | -3.86 | -4.15 | -4.69 | -4.28 |
| spread chirp | OFDM 5 | -4.17 | -3.70 | -4.14 | -4.62 | -4.23 |
| spread chirp | OFDM 6 | -4.21 | -3.70 | -4.19 | -4.65 | -4.29 |
| spread chirp | OFDM 7 | -5.11 | -4.49 | -5.12 | -5.59 | -5.23 |
| spread chirp | OFDM 8 | -5.14 | -4.49 | -5.14 | -5.61 | -5.32 |
| spread chirp | OFDM 9 | -6.01 | -5.22 | -6.03 | -6.51 | -6.26 |
| spread chirp | OFDM 10 | -6.07 | -5.22 | -6.05 | -6.56 | -6.44 |
| spread chirp | OFDM 11 | -6.88 | -5.88 | -6.87 | -7.39 | -7.36 |
| spread chirp | OFDM 12 | -6.94 | -5.88 | -6.89 | -7.46 | -7.53 |
| spread chirp | OFDM 13 | -7.06 | -5.88 | -6.92 | -7.58 | -7.85 |

The OFDM rungs share a shift where they share a clip and limit (the LTS reads against the PEP).
The robust pair (spread and DQPSK, either way) is the robust study's, unchanged.

## Checked held out

`rate_curves.py predict` on the held-out set, `--fit` on the fit set: each channel's and SNR's
predicted odds against the decoded share's 95 % Wilson interval. A cell is points over / under; a
pair off at more than a third of its points is not used (README, the rule).

| Pair | By | AWGN | Good | Moderate | Poor | Off / points | Verdict |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| **The crossing up: DQPSK to rung 4** | | | | | | | |
| DQPSK to OFDM 4 | carrier | 2/2 | 0/0 | 0/0 | 1/3 | 8 / 52 | used |
| **The robust window's spread frames to rung 4** | | | | | | | |
| spread to OFDM 4 | carrier | 2/4 | 4/11 | 6/0 | 5/0 | 32 / 84 | not used |
| **The drop: each OFDM rung to spread (rung 2's curve)** | | | | | | | |
| OFDM 4 to spread | carrier | 0/4 | 1/3 | 1/4 | 0/4 | 17 / 84 | used |
| OFDM 5 to spread | carrier | 0/4 | 1/3 | 1/4 | 0/4 | 17 / 84 | used |
| OFDM 6 to spread | carrier | 0/4 | 1/3 | 1/4 | 0/4 | 17 / 84 | used |
| OFDM 7 to spread | carrier | 0/4 | 1/4 | 1/4 | 0/5 | 19 / 84 | used |
| OFDM 8 to spread | carrier | 0/4 | 1/4 | 1/4 | 0/5 | 19 / 84 | used |
| OFDM 9 to spread | carrier | 0/5 | 1/5 | 1/4 | 0/5 | 21 / 84 | used |
| OFDM 10 to spread | carrier | 0/5 | 1/5 | 1/4 | 0/5 | 21 / 84 | used |
| OFDM 11 to spread | carrier | 0/5 | 1/4 | 1/4 | 0/5 | 20 / 84 | used |
| OFDM 12 to spread | carrier | 0/5 | 1/4 | 1/4 | 0/5 | 20 / 84 | used |
| OFDM 13 to spread | carrier | 0/5 | 1/4 | 1/4 | 0/5 | 20 / 84 | used |
| **The drop: each OFDM rung to DQPSK** | | | | | | | |
| OFDM 4 to DQPSK | carrier | 3/3 | 3/1 | 4/4 | 5/3 | 26 / 52 | not used |
| OFDM 5 to DQPSK | carrier | 3/3 | 3/1 | 4/4 | 5/3 | 26 / 52 | not used |
| OFDM 6 to DQPSK | carrier | 3/3 | 3/1 | 4/4 | 5/3 | 26 / 52 | not used |
| OFDM 7 to DQPSK | carrier | 3/3 | 4/1 | 4/4 | 5/3 | 27 / 52 | not used |
| OFDM 8 to DQPSK | carrier | 3/3 | 4/1 | 4/4 | 5/3 | 27 / 52 | not used |
| OFDM 9 to DQPSK | carrier | 3/3 | 4/1 | 4/4 | 5/4 | 28 / 52 | not used |
| OFDM 10 to DQPSK | carrier | 3/3 | 4/1 | 4/4 | 5/4 | 28 / 52 | not used |
| OFDM 11 to DQPSK | carrier | 3/3 | 4/2 | 4/4 | 5/4 | 29 / 52 | not used |
| OFDM 12 to DQPSK | carrier | 3/3 | 4/1 | 4/4 | 5/4 | 28 / 52 | not used |
| OFDM 13 to DQPSK | carrier | 3/3 | 4/2 | 4/4 | 5/4 | 29 / 52 | not used |
| **The connect pick by the Connect's chirp, to every rung** | | | | | | | |
| spread chirp to spread | chirp | 0/1 | 0/2 | 0/2 | 0/2 | 7 / 84 | used |
| spread chirp to DQPSK | chirp | 0/1 | 0/0 | 0/0 | 3/0 | 4 / 52 | used |
| spread chirp to OFDM 4 | chirp | 2/2 | 0/0 | 0/1 | 1/0 | 6 / 84 | used |
| spread chirp to OFDM 5 | chirp | 1/3 | 0/0 | 0/0 | 3/0 | 7 / 84 | used |
| spread chirp to OFDM 6 | chirp | 2/3 | 0/0 | 1/0 | 3/0 | 9 / 84 | used |
| spread chirp to OFDM 7 | chirp | 1/4 | 1/0 | 2/0 | 4/0 | 12 / 84 | used |
| spread chirp to OFDM 8 | chirp | 1/3 | 0/0 | 1/0 | 4/0 | 9 / 84 | used |
| spread chirp to OFDM 9 | chirp | 1/3 | 0/0 | 1/0 | 4/0 | 9 / 84 | used |
| spread chirp to OFDM 10 | chirp | 1/3 | 0/0 | 1/0 | 5/0 | 10 / 84 | used |
| spread chirp to OFDM 11 | chirp | 1/3 | 0/0 | 1/0 | 4/0 | 9 / 84 | used |
| spread chirp to OFDM 12 | chirp | 1/3 | 0/0 | 1/0 | 5/0 | 10 / 84 | used |
| spread chirp to OFDM 13 | chirp | 1/3 | 0/0 | 1/0 | 5/0 | 10 / 84 | used |
| **Registered for the connect pick by spread's carrier SNR, superseded by the chirp** | | | | | | | |
| spread to OFDM 5 | carrier | 2/12 | 6/10 | 7/9 | 6/9 | 61 / 84 | not used |
| spread to OFDM 6 | carrier | 4/11 | 7/9 | 7/8 | 8/7 | 61 / 84 | not used |
| spread to OFDM 7 | carrier | 4/11 | 8/8 | 8/7 | 8/7 | 61 / 84 | not used |
| spread to OFDM 8 | carrier | 5/9 | 9/7 | 9/6 | 8/6 | 59 / 84 | not used |
| spread to OFDM 9 | carrier | 6/8 | 10/6 | 10/6 | 9/5 | 60 / 84 | not used |
| spread to OFDM 10 | carrier | 7/7 | 10/6 | 10/5 | 10/5 | 60 / 84 | not used |
| spread to OFDM 11 | carrier | 7/6 | 10/5 | 11/4 | 11/4 | 58 / 84 | not used |
| spread to OFDM 12 | carrier | 8/5 | 11/4 | 11/4 | 11/3 | 57 / 84 | not used |
| spread to OFDM 13 | carrier | 8/4 | 10/4 | 11/3 | 12/2 | 54 / 84 | not used |

## Why the refused pairs read off

- **OFDM to DQPSK.** The LTS reading floors near -9 dB. Held out on AWGN, rung 4's mean reading
  is -9.56 dB at -10 dB channel SNR, -9.19 at -8, -8.74 at -6, -7.63 at -4, then follows the
  channel at about 4 dB under it (-3.97 at 0, -0.07 at 4, 5.89 at 10); every reading finite, none
  dropped. DQPSK's decodes begin at -7.3 dB on that scale (x50 2.07 less the 9.37 shift), inside
  the floor's scatter (90th percentile -5.9 to -5.4 dB at -10 to -6), so 0.2-0.3 odds are read
  where nothing decodes, and the curve under-reads just above. Spread's decodes begin under the
  floor, so the drop to spread reads right, under-reading a little (conservative).
- **Spread to rung 4.** Spread's carrier SNR saturates with the channel's (README, the
  amendment): the four channels' shifts span -14.8 (AWGN) to -24.5 dB (Moderate), and no one
  shift reads them all.
- **Spread to OFDM 5-13 by carrier SNR**, registered for the connect pick before the amendment:
  the same saturation, worse at higher rungs. The pick reads the chirp instead, which passes at
  every rung.

## Rung 1 (amendment 2)

Registered on #328 before it ran: robust_fer rung 1 at ffc1a98f, -20 to 30 dB by 2, the same
seeds. `predict --by chirp --from 2/station --to 1/station` scores only the channel, SNR and seed
points both sets hold, and spread R3/7's sets start at -10 dB, so the registered check covers -10
to 30 dB: 6 of 84 points off, every one an under-read (Good -10 to -6, Moderate -10 and -8, Poor
-10: predicted 0.81-0.95 where 0.98-1.00 decoded), the safe direction. Below -10 dB, where rung 1's
decodes end (AWGN 84 % at -16, 100 % at -14), the pick's reading of rung 1 is **not validated**.

A diagnostic, not registered and not evidence for the registered source: rung 1 read through its
own frames' chirp (`--from 1/station --to 1/station`), -20 to 30 dB, 20 of 104 points off. Near the
chirp's detection limit the reading runs low on AWGN (0.11 predicted at -16 dB where 0.84 decoded)
and high on the fading channels, where only an up-faded chirp is heard (Moderate and Poor at -18
and -16: 18-44 of 90 frames heard, 0.19-0.36 predicted, none decoded). Neither moves the pick:
rung 1 is its floor, taken whenever no rung reads better, and none does there.

## Amendment 3: every set again, on the floorless LTS meter

Registered on #328 before it ran: every set at ec3d84c5 (cut14b, with #344's meter), the same
seeds and grids, fit 78001 and held 78101; the OFDM sets on the Windows desktop, the robust ones on
the Mac.

- **The meter.** Rung 4's members on AWGN read the channel down to -2 dB (median -6.27 at -2,
  -4.42 at 0; the old meter's -5.92 and -4.03). Below, the meter reads none where noise could make
  the pair's correlation: 12 of 90 members at -2 dB, 29 at -4, 45 at -6, 60 at -10.
- **Held out, passing:** the chirp to every rung 1-13 (6-11 of 52 or 84 points off); spread and
  DQPSK either way (10 and 4 of 52); DQPSK to rung 4 (8 of 52).
- **Held out, failing:** spread to rung 4 (38 of 84, spread's saturation); every OFDM rung to DQPSK
  (28-34 of 52); every OFDM rung to spread (29-34 of 84, every one an under-read).
- **Why OFDM to spread failed.** rate and `rate_curves.py` counted a member without a carrier SNR
  at odds 0 at a robust rung, a rule from when that meant no payload symbol heard; now the meter
  reads none on a heard pair below its resolution, and spread decodes every such frame (predicted
  0.32 at -10 dB AWGN, 1.00 decoded: the third of members with a reading, times their 0.95).
  Amendment 4 below.
- **Why OFDM to DQPSK fails on any meter.** DQPSK's decodes begin near -7.6 dB on rung 4's scale,
  and one LTS pair's resolution is about 1/sqrt(59), -8.9 dB: no single member reads where DQPSK's
  waterfall is.
- **The tables.** `kOfdmCarrierCurves`, the shifts and the chirp shifts are this fit's
  (`s6_tables.py` on the fit sets); the robust carrier curves too (spread R3/14 1.71 / 0.96, R3/7
  4.39 / 0.93, DQPSK 2.34 / 0.46: the curves the held-out checks read). Spread's information curves
  are separable on these grids and keep the curves study's. Spread to DQPSK moved from -12.96 to
  -11.64 dB and DQPSK to spread from 11.37 to 10.40; rung 4's x50 from -0.97 to -1.16 dB.

## Amendment 4: a none LTS reading casts no vote across

Registered on #328 before its held-out run: an OFDM member whose LTS the meter reads none casts no
vote at a robust rung (rate's `OfdmController::weigh` and `rate_curves.py` alike; announced
erasures still count 0, a robust frame without a carrier SNR keeps odds 0, an all-none burst adds
no robust evidence of its own). That burst alone never drops; in the four-burst window it counts 0
at the robust rungs, so a robust vote earlier in the window still stands, halved by it (Codex on
#347: the registration's "never drops" holds on an empty window only). `rate_curves.py` scores
single frames and cannot see a burst's erasures or the window; `test_ofdm_controller` tests those.
In sample (the fit set) OFDM to spread is then 12-15 of 84 points off and OFDM to
DQPSK 21-24 of 52. Held out on new seeds 78201-78290 (amendment 3's held set was seen; the OFDM,
DQPSK and spread rung 2 sets at ec3d84c5 on the Windows desktop), scored with this rule:

- **OFDM to spread passes at every rung:** 10-14 of 84 points off (rung 4: 14, 2 over and 12
  under; rungs 7 and 8: 10). It keeps its entries.
- **OFDM to DQPSK fails at every rung:** 23-28 of 52 (15-16 over, at -10 to -6 dB where a member
  with a reading is noise the meter let through, and 8-12 under). No entry.

## What rate does with it

- `kOfdmCarrierCurves`: the ten curves above.
- `kCarrierShiftDb`: spread and DQPSK either way, DQPSK to rung 4, every OFDM rung to spread. A
  pair without an entry has odds 0: an OFDM drop lands on spread and the robust controller climbs
  from there; a spread frame in the robust window counts as no decode at rung 4, and at the
  engine's rates one strong DQPSK burst crosses (rate.md).
- `kChirpShiftDb`: the chirp onto every scale; `connectPick` reads the Connect's chirp channel SNR.
- Spread's frames read the OFDM rungs by their chirp (`decodeOdds`: a pair without a carrier shift
  reads the frame's chirp through `kChirpShiftDb`), the pairs amendment 3 passed held out at every
  rung; spread's carrier SNR still saturates (it tracks the channel to about 0 dB, then flattens
  near 26 dB on its scale), which no pair it carries reads: spread to DQPSK's waterfall lies below.
  OFDM to DQPSK stays out on the floorless meter: a drop reaches DQPSK through spread and the climb
  from 2 to 3. The chirp reads Poor slightly over (4-5 of 21 points at
  the upper rungs, pooled shift 0.8 dB above Poor's own): within the rule, reported.
