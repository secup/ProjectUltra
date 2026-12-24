# rate

## Purpose

The rate controller (SPEC, Rate control): the receiver picks the rung from its own frames and
commands it in its ACK (link's `RungCommander`). This first part covers the robust rungs inside a
call: the spread modem R3/14 (code 1) and R3/7 (2), and DQPSK R1/4 (3). The connect pick and the
crossing to OFDM (M5) come later (Open).

## Interface

- `phy::bitInformation(llrs)` (phy/soft_bits.hpp): the soft bits' mean information per coded bit,
  1 - H_b(1 / (1 + e^|L|)), in bits. rx fills `FrameEvidence::bit_information` from the soft bits
  of the read it reports, before decoding, decoded or not (a join's frame keeps its own
  reception's). That is the first read, except a DPSK frame rescued by its other CFO reading
  (`robust_recovery.cpp`, `tryShape`): Significant's read when it decodes at once or nothing
  rescues it, else the other reading's, with its own carrier SNR and information (Open).
- `rate/decode_odds.hpp`:
  - `FrameReading {rung, bit_information, carrier_snr_db, decoded}` and `readingOf(event, rung)`:
    a reading only of an event read as `rung`'s data shape. The engine passes the robust rung of
    the burst's settled shape, the shape its events carry (`DataReceiver::close`, engine.md, the
    receiver's turn), not the rung the chirp's mark names: a burst marked for rung 2 whose members
    decode as DQPSK is read, and weighed, at the DQPSK rung. The mark keeps its part in timing and
    recovery (the burst's end, the ACK's place). Another shape's event, a control frame or a frame
    read at another modulation, gives none: its measurements are not the rung's, and its decode
    carried nothing at the rung (Codex on #144). rx reports a frame every shape refused as the
    named burst's shape.
  - `decodeOdds(frame, target)`: the chance the frame would have decoded at `target`
    (Prediction). Both rungs must be robust: any other pair (an OFDM reading, an OFDM target, a
    code no rung has) has odds 0 in every build (Codex on 8563f647: an OFDM QPSK reading carried
    to 16-FSK through no offset read as all but certain).
  - `kRobustCurves`: each robust rung's decode curve in bit information and in carrier SNR, the
    channels pooled (The curves).
  - `carrierShiftDb(source, target)`: the entry of `kCarrierShiftDb`, one per ordered pair of the
    robust rungs' modulations (spread and DQPSK: Carrying a reading over), or none: a pair of one
    modulation (its frames read each other's bit information) and any modulation with no robust
    rung (16-FSK, DBPSK, every OFDM one) have none, never a default, and a pair without one has
    odds 0.
- The engine's receiver turn (engine.md) feeds each closed burst through `readingOf` once, at its
  settled shape's rung, a member wire refused passed as not decoded, and gives `RobustRate`'s
  answer to `RungCommander::want`; a burst with no end (no mark named one and no DATA decoded)
  is not weighed.
- `rate/robust_rate.hpp`: `RobustRate(first, full_rate)`.
  - `burst(rung, frames)` takes a burst's frames as read at `rung` and returns the rung to want
    next (`RungCommander::want`).
  - `goodput(rung)` is the expected goodput over the window.
  - `full_rate(rung)` is the engine's: a rung's goodput when every frame decodes (its window's
    information over one turn).

## Prediction

A code of rate R decodes only where its soft bits carry more than R bits of information per coded
bit (the channel coding theorem). With calibrated soft bits a decoder's threshold sits at one
value of their mean information whatever the channel: the information folds the SNR, the fading
and the modulation's detection loss into the one quantity the code sees. So a frame read at one
rung tells, from its bit information, whether it would have decoded at any rung of its own
modulation. Rungs 1 and 2 share the spread modem, whose coded bit carries the same energy on
either (phy.md, Rung 2 on the spread modem), so a spread frame's information reads both; a DQPSK
frame's reads rung 3 only. Across modulations, the soft bits of one say nothing about the other's
detector. The frame's carrier SNR (rx's, per used FFT bin) carries it over, moved onto the
target's scale by the two modulations' measured shift (Carrying a reading over).

The odds are calibrated, not safe: the chance of a decode over the channels the curves were
measured on, each weighted alike (a uniform prior over AWGN, Good, Moderate and Poor; the receiver
cannot tell which it is on). The controller maximizes expected goodput, and an overrated rung
costs a failed try and then a growing wait (The controller); once there, the rung's own frames
judge it by their bit information. An underrated rung is never tried, so its cost never stops.
The worst channel's curve, safe on every channel, lost at the link (The link A/B).

Each frame counts once for each rung. A burst is one look at a fading channel, so the controller
weighs the last two bursts' frames (`kWindowBursts`).

## The curves

Measured with `tools/robust_fer` and fitted by `tools/robust_fer/rate_curves.py` (tools.md,
robust_fer): data frames (480 information bits) through a station's `rx::RobustReceiver` under a
read budget (`--read-budget`: decode_bound 18144 and one row, the measured rung's modem's, which
the option applies to every shape rx tries in that run, not a station's table of a row per modem),
90 frames per point on AWGN and ITU Good, Moderate and Poor, from below each rung's floor to
all-decoded, dial 7.3 Hz. Each curve is a logistic fit, P = 1 / (1 + e^(-(x - x50) / width)), by
maximum likelihood on every frame with a reading, the four channels pooled under a uniform prior
(each channel's frames weighted to one total, so a channel's grid does not weigh it); the
intervals are whole-seed bootstraps (95 %).

| Rung | Bit information x50 / width (pooled) | Per channel: AWGN, Good, Moderate, Poor | Carrier SNR x50 / width (pooled) | Per channel: AWGN, Good, Moderate, Poor |
| --- | --- | --- | --- | --- |
| 1, spread R3/14 | 0.264 (0.258-0.271) / 0.024 | 0.273, 0.252, 0.236, 0.197 | 1.54 (1.16-1.86) / 1.54 dB | 1.30, 1.86, 2.83, 2.37 |
| 2, spread R3/7 | 0.464 (0.455-0.472) / 0.033 | 0.478, 0.470, 0.421, 0.413 | 4.82 (4.58-5.04) / 1.07 dB | 4.48, 4.85, 5.68, 6.02 |
| 3, DQPSK R1/4 | 0.334 (0.329-0.338) / 0.015 | 0.333, 0.335, 0.335, 0.335 | 2.07 (1.99-2.16) / 0.40 dB | 1.66, 2.23, 2.73, 2.86 |

- **Bit information collapses the channels for DQPSK** (within 0.002), **not for spread** (R3/14
  0.197-0.273, R3/7 0.413-0.478): its frames decode on fading with less information as read
  (Open). In carrier SNR no rung's channels agree: fading moves a frame's threshold by up to
  1.5 dB (spread, AWGN to Moderate or Poor; DQPSK 1.2), so the pooled carrier curve is wider
  than any one channel's and reads AWGN low and fading high (Validation). Its fit also leans on
  the grid within a channel (the logistic is not the four channels' mixture): DQPSK's x50 is
  2.22 dB on the first grid alone, 2.10 with the pairs' fading points from -18 dB, 2.07 with rung
  2's pairs' too.
- **No x50 is held above its code's rate.** The information is the reported read's, before
  decoding, and a station's passes (rx.md, Decode: iterative demapping) decode on more than that
  read carries: spread's Poor frames decode half the time at 0.197 bits (R3/14) and 0.413 (R3/7),
  under the rates 0.214 and 0.429. With no pass the coding theorem's order holds (Calibration,
  on 16-FSK R1/2).
- **Carrier over channel SNR, AWGN** (the mean of every AWGN frame's carrier SNR less its channel
  SNR, each pair's AWGN shift: Carrying a reading over; the mean at each SNR stays within 0.01 dB
  of it for DQPSK, within 0.05 dB for spread R3/7, and within 0.1 dB for R3/14 from -17.5 dB up,
  0.24 dB high at -18 dB where 68 of 90 chirps were found):
  - Spread: 17.42 dB (16.99-17.81) on rung 1's frames, 17.38 (17.10-17.65) on rung 2's: one
    modem. Constant envelope at the PEP, read in one bin as a 16-FSK tone is, whose ideal is
    18.06 dB (10 log10(3000 x 1024 / 48000)); peak control keeps it about 0.65 dB under (16-FSK
    R1/2's frames read 17.41 when it was rung 2). Its carrier SNR scatters from frame to frame
    on AWGN (a standard deviation of 1.4-2.5 dB from -18 to -15 dB on rung 1, against 0.2-0.7
    for 16-FSK and DQPSK), hence the wide interval and rung 1's AWGN carrier curve's width (2.45
    dB; 0.75-1.03 on fading, where the fade and not the reading sets the spread; Open).
  - DQPSK: 5.88 dB (5.84-5.93), at its clip 1.2 (tx.md). Its peak is split over 8 carriers, and its
    average sits under the peak.
  - DBPSK: none. It carries control frames only; the connect pick (Open) measures its own.
  - These hold at one TX model (`sim::Air`'s peak control). A different peak control moves them,
    so tx should derive them from its own levels (Open).
- **Measured**, rungs 1 and 3, on `robust_fer` built from origin/v2-engine-robust-cost-table
  0d69ac42 with v2-rung1-spread's a2ae9645 and 4bf2a79b and the readings (macOS, Release), seeds
  69101-69190, each job:

  ```
  robust_fer --rung R --fading C --snr-db GRID --frames 90 --seed 69101 --jobs 2
             --read-budget 18144:READ:PASS --outcomes station_rR_C.csv --tx-label station
  rate_curves.py fit station_r*.csv
  ```

  GRID: spread AWGN -18 to -15 by 0.5, fading -18 to -6 by 2; 16-FSK R1/2 (rung 2 then) AWGN -14
  to -8 by 1, fading -14 to 0 by 2; DQPSK R1/4 AWGN -6 to -1 by 1, fading -6 to 6 by 2; then, on
  the same seeds, the pairs' fading points, so every modem has fading -18 to 6 dB by 2 (spread -4
  to 6, 16-FSK -18, -16 and 2 to 6, DQPSK -18 to -8). READ:PASS is rung R's modem's row (16-FSK and
  DQPSK 3541:339, spread 13838:785), applied alike to every shape rx tries on a frame in that run.
- **Measured**, rung 2, on `robust_fer` built from this branch's base (5077fb0d: #258's 84b572b2
  merged with v2 062e77eb; macOS, Release, sha256 21d8bab5...447a), seeds 75201-75290 (the
  16-FSK R1/2 frames' seeds are not reused): spread R3/7 on AWGN -15 to -11 by 0.5 and fading -18
  to 6 by 2 at the spread row (13838:785), and DQPSK R1/4 on the same seeds at fading -18 to 6 by
  2 (3541:339), for the pairs. The table is `rate_curves.py fit` over both fits' files: rung 1's
  curves are the first fit's, DQPSK's take in its frames on both seed sets (the second moves it
  0.03 dB and 0.001 bits).
- **DQPSK's row since.** The engine now times DQPSK on the Pi at 2816:963 (origin/v2-engine-robust-
  cost-table 14f6997f), which cuts some of its passes. DQPSK reads the same with no pass as with
  all of them (on the first grid, pooled: 0.338 against 0.335 bits, 2.26 against 2.22 dB), so its
  curves stand.

### Carrying a reading over

A frame read at one robust rung predicts a decode at a rung of another modulation through its
carrier SNR moved onto the target's scale, x = carrier SNR + shift(source, target), read on the
target's carrier curve (`kCarrierShiftDb`); between the spread modem's two rungs its bit
information carries it (Prediction). The window keeps two bursts' frames across a rung change,
so rate weighs every ordered pair among rungs 1 to 3: four through a shift, two entries.

- **On AWGN** a reading is its channel SNR plus its modem's offset (The curves) until it saturates,
  so the shift is the target's offset less the source's where the target decides.
- **On fading** the modems read one channel differently: spread's receiver gathers the paths'
  power, and DQPSK's eight carriers read the fade otherwise. On paired frames (one channel, SNR
  and seed: the same chirp and fading), the shift is the target's own reading less the source's,
  each SNR's mean weighted by s (1 - s), s the share of those frames the target decoded (where
  its odds decide; weighing each frame by its own reading would select the target's noise).
- **The pair's shift is the mean of the four channels**, the curves' uniform prior.
- **Keyed by modulation, every frame of a modulation pooled**: rung 1's and rung 2's frames
  together as a source, and as a target each rung's SNR points weighted at its own decisions, so
  `rate_curves.py` fits exactly the pairs `kCarrierShiftDb` holds (`test_rate_curves.py` checks
  its rung-to-modem map against robust_fer's rows, which print the catalog's). The two spread
  rungs do read a fading channel apart against DQPSK, a frame's carrier SNR being its own span's
  (rung 1's 10.24 s, rung 2's and DQPSK's 5.12 s): Good 1.41 dB, Moderate 0.55, Poor 0.43, AWGN
  0.04 on these frames. A shift per rung, fitted on them, predicts the held-out seeds no better:
  mean absolute error over each pair's held-out points 0.027 against 0.031 (rung 1 to 3), 0.063
  against 0.064 (2 to 3), 0.097 against 0.096 (3 to 1) and 0.077 against 0.074 (3 to 2), per
  rung against pooled.

| From, to | AWGN | Good | Moderate | Poor | Shift (mean) |
| --- | ---: | ---: | ---: | ---: | ---: |
| spread, DQPSK | -11.52 | -13.50 | -13.34 | -13.48 | -12.96 |
| DQPSK, spread | +11.52 | +11.14 | +11.21 | +11.59 | +11.37 |

- `rate_curves.py shift FILES` over every fit file: rung 1 and DQPSK on seeds 69101-69190, rung 2
  and DQPSK on 75201-75290 (every rung on fading -18 to 6 dB by 2: The curves, Measured); 2016 to
  2083 paired frames per fading channel and direction.
- A pair's two directions need not cancel (they sum to -1.59 dB): each is weighed where its own
  target decides, and the modems' difference moves with the SNR.

### Calibration of the tool

- **The old probe's own data** (2026-12-12, 6820 frames, the single decode), refitted by
  `rate_curves.py`, gives the table this one replaces within 0.03 of every entry: 16-FSK R1/4 0.304 /
  0.014 and 5.45 / 0.30 dB, R1/2 0.545 / 0.024 and 8.85 / 0.48 dB, DQPSK 0.332 / 0.013 and 2.66 /
  0.24 dB. Its offsets were not its data's: 16-FSK's frames read 17.35-17.37 dB (the table said
  17.2), DQPSK's 5.51 (5.56).
- **No pass, measured again** (`--read-budget 7082:3541:7083`: two initial decodes and no pass, so
  DQPSK reads at each CFO hypothesis where the old probe read one): 16-FSK R1/2 0.557
  (0.550-0.564) / 0.022 and 8.91 (8.69-9.14) / 0.50 dB, offset 17.41, each interval overlapping
  the old fit's (the worst channel's, as the old table gave). DQPSK R1/4's information curve
  agrees (0.338 against 0.332); its carrier curve and offset both moved up 0.36 and 0.37 dB with
  its clip (1.3 to 1.2, tx.md), leaving its channel-SNR threshold where it was, about -2.86 dB
  (2.657 - 5.513 before, 3.017 - 5.881 now, at full precision).
- **The passes**: 16-FSK R1/2's x50 falls 0.057 bits with them, its AWGN carrier x50 0.57 dB (rx.md
  measured about 0.5 dB at the AWGN 50 % point); DQPSK's moves under 0.01 bits and 0.06 dB.

### The 500 Hz tables

`src/rate/narrow_curves.hpp`: 48,000 OFDM and 9,600 robust frames behind a 1250-1750 Hz IF filter,
the four channels, -16 to 22 dB by 2, seeds 26400001-60; checked on as many at seeds 26500001-60.
A frame is read on the band it was heard on (`FrameReading::band`), and the pick, the first burst's
cap and both controllers take the band.

- **AWGN's shift is read where the target decides**, weighted by s (1 - s) as on fading. The spread
  reading saturates: one offset over every level put chirp to spread at 11.1 dB, not 17.1.
- **Against channel SNR** 29 of the 31 predictions lie outside the 95 % interval at a third of their
  80 points or fewer. Chirp to rung 4 (29 points) and rung 13 to 2 (27) do not. The rule was that
  such a table waits until the misses are explained. A station does not know its channel SNR: on
  fading a chirp that reads low is often a fade on a stronger channel.
- **By what the chirp read** (2 dB bins) rungs 5 to 12 hold within 0.13, rung 13 within 0.10 up to
  22 dB. Rung 4 reads high at -8 dB: 0.37 for 0.18 decoded. Spread's odds are too steep: rung 2
  0.96 for 0.76 at -10 dB, 0.01 for 0.23 at -18.
- **The pick**, by odds times rate, gets 0.57-0.89 of the rate of the one best rung for each channel
  and SNR, which no station knows; least below -8 dB.
- **An OFDM frame heard far under its floor** says little, and spread's narrow curve takes it as
  exact: read 0 dB on spread's scale, rung 2 gets 0.02 and decodes 0.54-0.63. A drop out of OFDM
  can go to rung 1 where rung 2 pays.
- **Open: a width for each reading.** A shift borrows the target's curve. Curves fitted on the chirp
  itself have OFDM's widths again (2.0-2.8 dB) but 2.5 for rung 2, not 0.9, and pick 0.83 against
  0.71 on AWGN below -8 dB, within 0.04 elsewhere. To be decided with the wideband refit.

### Validation: predicting one rung from another

On held-out seeds 75301-75390 (the curves' are 69101-69190 and 75201-75290), on the rung-2 fit's
binary and budgets: spread R3/14 on AWGN -17 to -14 by 1, -13.5 to -12 by 0.5 and -11, fading -16
to -2 by 2; spread R3/7 on the same AWGN points and -5 to -2 by 1, fading -16 to 4 by 2; DQPSK
R1/4 on AWGN -14 to -11 as those and -5 to -2, fading -16 to 4 by 2:

```
rate_curves.py predict --by carrier --from 2/station --to 3/station --fit FIT_FILES HELD_OUT_FILES
```

At each channel and SNR, the mean odds rate gives the source's frames against the target's decoded
share on the same seeds (the same chirp and fading from the burst's start, the target's frame over
its own span), read through the table as it ships (`kRobustCurves`, `kCarrierShiftDb`; the tool's
unrounded fit gives the same cells to 0.01). The mean is over every frame with a reading, the
frames rate sees, a frame read by carrier with no carrier SNR at odds 0 as `decodeOdds` counts it:
7 of spread R3/7's 3859 held-out readings have none (all failed, 4 at points DQPSK shares), none
of R3/14's or DQPSK's, and conditional on a finite carrier SNR every cell is the same to two
decimals. Each cell is predicted / decoded; "over" and "under" mark a prediction outside the
decoded share's 95 % Wilson interval (about 0.04 wide at 0 or 1 and 0.10 each side at one half,
for 90 frames).

Spread R3/14's frames predicting R3/7 by bit information (1 to 2, the climb):

| SNR dB | AWGN | Good | Moderate | Poor |
| ---: | --- | --- | --- | --- |
| -16 | 0.01 / 0.00 | 0.02 / 0.09 under | 0.00 / 0.00 | 0.00 / 0.00 |
| -14 | 0.22 / 0.03 over | 0.13 / 0.16 | 0.01 / 0.05 under | 0.01 / 0.02 |
| -13.5 | 0.42 / 0.21 over | | | |
| -13 | 0.67 / 0.72 | | | |
| -12.5 | 0.85 / 0.98 under | | | |
| -12 | 0.95 / 1.00 under | 0.33 / 0.34 | 0.18 / 0.32 under | 0.15 / 0.29 under |
| -10 | | 0.64 / 0.56 | 0.72 / 0.70 | 0.72 / 0.83 under |
| -8 | | 0.88 / 0.81 | 0.98 / 0.90 over | 0.98 / 0.99 |

Spread R3/7's frames predicting DQPSK R1/4 by carrier SNR (2 to 3):

| SNR dB | AWGN | Good | Moderate | Poor |
| ---: | --- | --- | --- | --- |
| -6 | | 0.10 / 0.10 | 0.05 / 0.02 | 0.02 / 0.00 |
| -5 | 0.01 / 0.00 | | | |
| -4 | 0.05 / 0.61 under | 0.26 / 0.30 | 0.26 / 0.19 | 0.24 / 0.09 over |
| -3 | 0.20 / 0.99 under | | | |
| -2 | 0.55 / 1.00 under | 0.45 / 0.49 | 0.64 / 0.52 over | 0.69 / 0.49 over |
| 0 | | 0.74 / 0.77 | 0.95 / 0.83 over | 0.96 / 0.94 |
| 2 | | 0.88 / 0.91 | 1.00 / 0.99 over | 1.00 / 1.00 |

DQPSK's frames predicting the spread rungs by carrier SNR (3 to 2 and 3 to 1, the drops):

| SNR dB | 3 to 2: AWGN | Good | Moderate | Poor | 3 to 1: AWGN | Good | Moderate | Poor |
| ---: | --- | --- | --- | --- | --- | --- | --- | --- |
| -16 | | 0.13 / 0.09 | 0.11 / 0.00 over | 0.08 / 0.00 | | 0.49 / 0.24 over | 0.53 / 0.05 over | 0.45 / 0.10 over |
| -14 | 0.23 / 0.03 over | 0.26 / 0.16 over | 0.26 / 0.05 over | 0.18 / 0.02 over | 0.74 / 1.00 under | 0.63 / 0.44 over | 0.67 / 0.52 over | 0.65 / 0.61 |
| -13 | 0.39 / 0.72 under | | | | 0.84 / 1.00 under | | | |
| -12 | 0.58 / 1.00 under | 0.45 / 0.34 | 0.48 / 0.32 over | 0.45 / 0.29 over | 0.91 / 1.00 under | 0.78 / 0.82 | 0.83 / 0.90 | 0.84 / 1.00 under |
| -11 | 0.77 / 1.00 under | | | | 0.95 / 1.00 under | | | |
| -10 | | 0.63 / 0.56 | 0.74 / 0.70 | 0.76 / 0.83 | | 0.89 / 0.92 | 0.93 / 1.00 under | 0.95 / 1.00 under |
| -8 | | 0.82 / 0.81 | 0.91 / 0.90 | 0.94 / 0.99 | | 0.95 / 0.98 | 0.98 / 1.00 | 0.98 / 1.00 |

- **Calibrated over the four channels, not on each.** Averaged over the four channels at one
  SNR, as the prior weighs them: 1 to 2 reads 0.09 / 0.06 and 0.40 / 0.49 at -14 and -12 dB, 2 to
  3 0.20 / 0.30 and 0.58 / 0.62 at -4 and -2 dB, 3 to 2 0.23 / 0.06 and 0.49 / 0.49 at -14 and -12
  dB, 3 to 1 0.67 / 0.64 and 0.84 / 0.93. Each channel apart, a pooled curve or shift reads AWGN
  low and fading high, by as much as the channels differ.
- **2 to 3 on AWGN reads late**: 0.20 / 0.99 at -3 dB, its odds crossing one half near -2.1 dB
  where DQPSK decodes half its frames near -4.2. The spread-to-DQPSK shift is -11.52 dB on AWGN
  and -13.34 to -13.50 on fading; their mean reads an AWGN spread frame 1.4 dB low on DQPSK's
  scale, and DQPSK's pooled curve sits 0.41 dB over its AWGN one. On AWGN the climb from rung 2
  waits about 2 dB longer than it pays (Open).
- **The drops over-read at the spread floors on fading** (3 to 1 0.45-0.53 at -16 dB, where R3/14
  decodes 5-24 %; 3 to 2 0.18-0.26 at -14, where R3/7 decodes 2-16 %) and under-read AWGN (3 to 2
  0.39-0.77 from -13 to -11 dB, where R3/7 decodes 72-100 %): DQPSK's readings scatter far under
  its own floor. `RobustRate::burst` compares every rung below the current one, so the over-read
  can weigh in a drop from rung 3.
- **The climb from rung 1 on AWGN** (it pays when rung 2's odds pass one half: they double the
  rate): the held-out mean odds cross one half at about -13.3 dB (0.42 at -13.5, 0.67 at -13), as
  does a reading at its mean (0.452 and 0.490 bits there), where R3/7 decodes half its frames at
  about -13.2: the climb comes about 0.1 dB early. On fading 1 to 2 holds within 0.14.
- **2 to 1 reads low on fading** (Poor 0.20 / 0.61 at -14 dB and 0.59 / 1.00 at -12, Moderate 0.62
  / 0.90 at -12): R3/14's pooled information curve already reads Poor low (1 to 1: 0.34 / 0.61 at
  -14 dB), and R3/7's frames read less information than R3/14's on one channel: 0.008-0.011 bits
  on AWGN from -14 dB up, up to 0.030 on Moderate and 0.063 on Poor (-12 dB). R3/7's frame has
  half the pilots, a likely cause, not isolated (Open). The drop to rung 1 comes late on fading.
- **A rung's own odds** (`--by information`): DQPSK within 0.04 at every point; R3/7 within 0.10
  on Good and Moderate, Poor up to 0.25 low (0.58 / 0.83 at -10 dB) and AWGN 0.19 over at -14 dB
  and 0.21 under at -12.5: its channels disagree (The curves).
- **The shifts keyed per rung** (fitted on the same frames, Carrying a reading over: -13.27 dB
  from rung 1, -12.67 from rung 2) score the held-out 2-to-3 readings (3593 paired) better in
  all, log-loss 0.414 against 0.431 (paired whole-seed bootstrap, -0.017 [-0.025, -0.009]), but
  all of it on AWGN (-0.122): worse on Moderate (+0.029) and Poor (+0.034), both intervals above 0,
  and level on Good. They move AWGN's crossing 0.3 dB of its 2.0 (-2.44 against -2.14, DQPSK -4.18):
  the late climb is the channels pooled into one shift (rung 2's AWGN-only shift is -11.50, its
  pooled -12.67), not the rungs. The pooled entries stay; information alone for 2 to 3 is far worse
  (log-loss 12.0). Codex's offline scoring of the fit's and held-out frames.
- **Across platforms.** Windows (MSVC) rerun all 33 fit and held-out files, 300 points and 27,000
  frames, on the same source: 15,176 decodes against 15,167 here, the counts of readings and of
  finite carrier estimates agreed at all 300 points, and the shipped table's 78 printed
  predictions are equal at two decimals. A Windows refit's 1,000-draw bootstrap holds every
  shipped centre and width inside its interval.

### The link A/B

Which rule for decodeOdds, measured where it decides, with 16-FSK R1/2 at rung 2 (before rung 2
went to the spread modem; the rule, pooled curves and mean shifts, carried over): whole calls in
`transfer_sweep` (1 KB, 0 Hz, 0 ppm, PTT; seeds 69301-69310 in every cell, paired across arms;
`--jobs 2`; macOS, Release). Its stations run a free decode budget (decode costs zero, the decode
bound unused), in every arm, as #165's did. Each arm is its own build:

- **0**: v2 cd5268c9, before the switch (16-FSK R1/4 at rung 1).
- **C**: 1622b9b3, the switched catalog with 876d6740's rate: AWGN offsets, worst-channel curves.
- **W**: 2fe77c8d, C with the worst channel's shift per ordered pair (`v2-rate-spread-worst-pair`).
- **P**: 9659da5d, C with this page's pooled curves and mean shifts (`v2-rate-spread-pooled`).

Every binary also carried one instrument overlay (tools/transfer_sweep/run.cpp only: each robust
frame the file's receiver heard, printed to stderr; observing only, the rows it reran matched the
plain binary's exactly), from which a burst's rung and its decoded members are read.

| Cell | Arm | Goodput bps median / min / max | A key-downs | Rung-2 bursts failed / heard | Paired span vs 0, 95 % |
| --- | --- | --- | ---: | ---: | --- |
| AWGN -13 | 0 | 12.5 / 8.6 / 17.2 | 50.8 | 0 / 0 | |
| | C, W, P | 13.4 / 9.3 / 14.8 | 49.7 | 0 / 0 | -15 +- 138 s |
| AWGN -10 | 0 | 56.9 / 56.9 / 56.9 | 9.0 | 0 / 70 | |
| | C | 36.7 / 28.8 / 56.9 | 16.4 | 0 / 31 | +80 +- 44 s |
| | W | 28.8 / 28.8 / 56.9 | 20.7 | 0 / 7 | +126 +- 32 s |
| | P | 56.9 / 49.4 / 56.9 | 9.6 | 0 / 68 | +7 +- 7 s |
| AWGN -7 | all | 56.9 / 56.9 / 56.9 | 9.0 | 0 / 70 | 0 |
| Good -10 | 0 | 22.6 / 16.8 / 28.0 | 25.2 | 13 / 78 | |
| | C | 21.3 / 16.7 / 24.9 | 26.1 | 11 / 96 | +26 +- 48 s |
| | W | 20.7 / 17.7 / 24.9 | 27.1 | 9 / 67 | +23 +- 40 s |
| | P | 21.3 / 17.3 / 28.4 | 25.3 | 13 / 98 | +15 +- 40 s |
| Good -7 | 0 | 40.5 / 32.5 / 45.2 | 12.7 | 0 / 99 | |
| | C, P | 44.6 / 37.1 / 50.0 | 11.8 | 1 / 94 | -15 +- 18 s |
| | W | 37.9 / 33.2 / 50.0 | 12.4 | 0 / 98 | -4 +- 13 s |
| Moderate -8 | 0 | 38.9 / 30.0 / 44.7 | 13.9 | 0 / 89 | |
| | C | 37.1 / 31.7 / 44.8 | 13.4 | 0 / 101 | +1 +- 22 s |
| | W | 37.1 / 31.7 / 44.8 | 13.4 | 0 / 100 | 0 +- 22 s |
| | P | 37.5 / 31.7 / 44.8 | 13.2 | 1 / 105 | -1 +- 23 s |
| Poor -8 | 0 | 35.4 / 28.4 / 41.4 | 15.7 | 3 / 84 | |
| | C | 37.0 / 32.3 / 50.0 | 13.2 | 2 / 98 | -27 +- 31 s |
| | W | 37.0 / 31.6 / 50.0 | 13.4 | 2 / 98 | -24 +- 32 s |
| | P | 37.2 / 33.3 / 50.0 | 12.6 | 1 / 98 | -36 +- 34 s |

Every call delivered (70 of 70 per arm), no TransferFailed. The paired span is each seed's time
from its first rung-1 data burst to the receiver's last decoded member, less arm 0's on the same
seed (mean and its 95 % t interval over the 10 seeds): it pairs the seeds the medians do not.

- **P is the rule.** Its goodput medians total 267.8 bps over the seven cells (0: 263.7, C: 247.0,
  W: 231.8), and it is never behind 0 by more than the seeds' noise but at AWGN -10 dB, where it
  matches 0's median and its paired span is 7 s (4.9 %) longer, at the edge of the noise
  (+7 +- 7 s). From the burst logs, 0 climbs after its first rung-1 burst in all ten seeds and P
  in six; two seeds take one more rung-1 burst first (+13 s each) and two take three more (+22 s).
- **Worst-channel rules lose on AWGN.** At -10 dB C climbs in 6 of 10 seeds after a median of
  81 s and W in 1 of 10 (rung 2 decodes everything there): -36 % and -49 % goodput. On fading the
  rules tie within the noise, and P's rung-2 bursts fail no more often than 0's (13 of 98 against
  13 of 78 at Good -10 dB, 1 of 98-105 at Moderate and Poor -8): an overrated rung costs little,
  the window's second look and the wait catch it.
- **What the switch itself moved** (P against 0, paired span): Poor -8 dB 15 % faster (-36 +- 34
  s), Good -7 dB 7 % and AWGN -13 dB 2 % faster and Good -10 dB 4 % slower, these three within
  the noise.

## The controller

- **Up one rung, down as far as the readings say.** The receiver wants the rung with the most
  expected goodput (full rate times the mean decode odds over the window) among its own rung,
  every rung below, and the one above. Up never skips, so each climb is checked by the frames it
  brings before the next. Down goes straight to the best rung below (Codex on this branch): a fade
  that leaves only the bottom rung usable would otherwise cost a dead burst per rung on the way.
- **Up only on a burst that carried.** A step up needs a decoded frame at the burst's own rung.
  Readings from a burst that carried nothing may be misreadings: a lost chirp, or a frame read as
  the wrong shape.
- **The crossing up counts a failed copy.** rx joins a frame's failed copies, and the OFDM side and
  the connect pick weigh a rung by the sends a frame then takes (The OFDM controller, Sends a frame
  takes; `rate/frame_sends.hpp`). The step from rung 3 to rung 4 is weighed the same way, both rungs
  alike, over the window's frames and their pairs (`joinedGoodput`). A pair is the power sum of the
  two readings the odds are taken from, and never less than two tries apart (`joinedOdds`). By the
  full rate times the mean odds the crossing was held back: at odds of 0.12 rung 4 looked worth 11
  bytes a second against rung 3's 15, joined it is worth 34.
  - **Two rules, not one ranking.** The steps among rungs 1 to 3 keep the full rate times the mean
    odds. Weighed joined too, files of 1,000 bytes at -6 dB took 6 % longer on Good, 12 % on Moderate
    and 14 % on Poor (8 calls each, seeds 23000911-918): rung 3 came too early. A step down that
    rule asks for stands before the crossing: only a burst that keeps its rung may cross.
  - **It needs link's half.** A crossing carries only if the sender stays for the second copy and the
    receiver credits it (link.md, Rung changes and crossings). With both, files of 5,000 and 16,000
    bytes from -3 to 3 dB on AWGN, Good, Moderate and Poor took 9.0 % less time (standard error 1.4,
    28 cells of 8 calls, seeds 23000941-948, `parity_call v2` built at 18c0b65b, its margin set
    to 1, against 6a844c2a); no cell was slower by 3 % and two standard errors.
  - **No margin.** Asking rung 4 to beat rung 3 by half took 7.2 % off the same calls (standard error
    1.2), 1.8 points less than no margin did (standard error of that difference 1.0, over the 8
    seeds): a crossing that fails comes back after two turns and waits.
- **A failed up step waits longer each time.** An up step whose burst carried nothing makes that
  rung wait 1, 2, 4 .. 16 bursts (`kMaxHoldBursts`) before the next try. A burst that carries at
  the rung clears its wait.
  - A rung the readings overrate is tried at most about 2 bursts in 17, since a try lasts two
    bursts (the window's second look). Measured in `anOverratedRungIsTriedLessAndLessOften`: under
    1 in 7 over 400 bursts.
  - link commands an up step that nothing decoded at back to the settled rung itself
    (`RungCommander::burst`). Rate's wait then keeps it from asking again at once.
- **Down on two looks.** One dead burst after a good one is a draw (the window holds both). The
  second sends the receiver down, to the best rung below. A deep fade shorter than a burst costs
  no rung.
- **Active again after the other side** (M5 S6, The crossing and the connect pick, proposed on
  #328): both controllers live for the call. `RobustRate::enter(r)` and `OfdmController::enter(r)`
  settle r with an empty window and keep every wait; `RobustRate::crossingFailed()` (a crossing up
  dropped back before the OFDM side settled `kOfdmWindowBursts` of its own) makes rung 4 wait as an
  up step that carried nothing, and `crossingHeld()` clears that wait. `waitBefore(r)` gives a
  rung's wait in robust bursts.

## The short call's codes

In `rate/short_answer.hpp`, `shortControlCode(band, bit_information, options)` selects the peer's
next control code from the signature just heard. The answer signature names frame 3's code
and the caller names frame 4's code in frame 3. The engine supplies the information and air
bit counts from the control code table (160/224 and 160/336). Every spread air bit carries
the same energy, so the signature's bit information estimates what the next frame can carry.
Choose the shortest option whose rate plus `kShortCodeGap` the reading reaches. Otherwise
choose the lowest rate. The gap of 0.24 has two parts.
- 0.18, a turbo code's finite-length distance from its rate. Both codes decode 99 % of frames at
  bit information 0.18 above their rate on calibrated BPSK LLRs: 160/224 at 0.895, about +2.7 dB
  per air bit; 160/336 at 0.65, about -0.9 dB. fec's `test_rs16.cpp` compares the signature on
  the same model.
- 0.06, the 196-bit reading's spread: 1.645 / (2 sqrt(196)).

The 224-bit code qualifies at 160/224 + 0.24, about 0.954 bits per coded bit or +4.4 dB.

At 500 Hz the choice is always the lowest rate, 336 bits. The band fades as one, so a signature
read through a crest does not speak for a frame seconds later, and the 224-bit code, with a third
less air and redundancy, is lost in the troughs. Frame 3 behind the full chirp (robust_fer
`--control short-chirp --band narrow --if-filter 1250,1750`, 200 seeds a point from 27950001, those
whose signature decoded), lost at 224 bits and at 336 by the signature's chirp reading:

| Reading, dB | Good | Moderate | Poor |
| --- | --- | --- | --- |
| 0 to 3 | 5.6 / 1.4 % | 15.6 / 3.7 % | 27.0 / 3.1 % |
| 3 to 6 | 3.7 / 0.9 % | 14.6 / 1.2 % | 19.1 / 1.5 % |

The shorter code saves 0.68 s of air, and a lost frame costs the fallback to the full Connect.
The short-call study checks this choice separately from the first DATA rung.

## The first burst's cap

In `rate/first_burst.hpp`. On a strong enough link the caller sends DATA straight behind the
answer to its call signature. The answering station does not know the payload's size, so it names
a cap, and the caller takes no more than its payload needs.
`firstBurstCap(signature_chirp_snr_db, times)` returns the highest OFDM rung allowed, or none.

- **The odds.** `firstBurstOdds` is `connectOdds` averaged over a normal spread of 4 dB
  (`kReadingSpreadDb`). Two readings of one call 5 s apart differed by 3.8-4.3 dB (standard
  deviation) on Good, Moderate and Poor. At a reading of 10 dB rung 4 has odds 0.925. Added up
  from separate measurements at a true 10 dB, a burst of one member fails at most 7.5 % of the
  time on Good, 5.6 % on Moderate and 4.3 % on Poor: the descriptor read with nothing known, then
  the member, without the chirp's own misses.
- **The thresholds are times.** Rung 4 is allowed while (1 - odds) x `failed` is under `setup`,
  the frames left out. A faster rung only saves a member's air, so its loss is held to `member`.
  The caller of the function supplies the three from its own timing.
- `failed` is the extra time over a burst that is acknowledged. A time that is not positive allows
  no first burst.
- **The caps on the callee's times.** It prices the longest burst that may answer it, two members
  behind the full chirp: `failed` is 362,090 samples (7.5 s). It then names rung 4 from a reading
  of 3.6 dB, 5 from 12.1, 6 from 15.2, 8 from 19.4 and 10 from 23.9.
- **The caller's own check.** Its payload sets the burst's length, which the callee could not
  know. A burst of more than two slots costs more when it is lost, so the caller asks
  `firstBurstCap` again at its own times and its own reading, and takes the lower of the two
  rungs, or the setup frames when its own answer is none. A lower rung can need more slots for
  the same payload, so the caller asks again at that length until the rung it holds passes.

## Short chirps

In `rate/chirp_choice.hpp`, `shortChirpPays(band, next, reading_db, prior_bound_hz, trade)` decides whether
a station names the short chirp for its peer's next frame, of shape `next` (its modulation and
code, rx's `RobustShape`; sync.md, Short chirps). The reading is the station's own of that peer (rx's `FrameEvidence::channel_snr_db` of
its last frame): the SNR the next frame's chirp is detected at, on the path it takes, so no
reciprocity margin enters. The short chirp pays when the frames it is missed on beyond the full
chirp's cost less in expected retries than the airtime it saves:
`extra_miss(next, reading) * retry_s < saved_s`.
The rows below are wideband's (`kWideShortChirpLosses`); 500 Hz's follow them.
- `kWideShortChirpLosses` is the measurement, one row per frame shape measured: the frames the
  short chirp loses that the full one delivers, robust_fer's paired `--chirp` arms through the
  station's receiver (tools.md), 200 seeds a point from 92001, dial 7.3 Hz, the short chirp read
  at a prior on the simulator's true offset (its bound the full chirp's phantom bound plus 10 s
  of drift). Spread's DATA frames (`kSpreadDataExtraMiss`, the rows of rungs 1 and 2): rungs 1
  and 2, whose frames the full chirp delivers at every point, give
  the chirp's own loss; the worst channel at each SNR: 17.5 % at -6 dB (Good; Moderate 13 %, Poor
  14 %), 5.5 % at -3 (Good's rung 2 read over a 19 Hz prior; 5 % over 5.3 Hz), 1 % at 0, 0.5 %
  at +3. Linear between points, the last share held above them;
  below -6 dB (not measured), without a reading, or for a shape with no row, the full chirp
  whatever a retry costs.
- Spread's table holds across the prior's bound. The station centres the prior on its peer's
  last decoded frame (rx's `cfo_hz`: the chirp's reading plus what the demodulator removed) and
  bounds it by that frame's read span plus the dial's drift since: 5.3 Hz after a full chirp's
  4.8 and 10 s. rx reads the short chirp at the prior only after its detector reported it, so the
  prior cannot find a chirp; the frame's spread grid and DQPSK's residual are read about it.
  robust_fer's `--prior-error-hz` arms (the same seeds, the prior 0.9 and 5.3 Hz off the truth
  either way, at -3 and 0 dB) lose on rungs 1 and 2 exactly the centred arm's frames (one frame in
  1200 differs, a gain): spread searches its CFO over the whole span.
- DQPSK's table (`kDqpskDataExtraMiss`) is measured at the prior a station holds. Rung 3 reads
  at the prior's centre and takes the residual from its own symbols, unambiguous within pi/4 a
  symbol (5.9 Hz, phy.md): at a centred prior its differences from the full chirp are inside their
  paired noise (-5 to +3.5 %), 0.9 Hz off it reads as centred, 5.3 Hz off it loses 6-15.5 % beyond
  the full chirp's. The prior's bound is the span its source was searched over, not that frame's
  error (Codex on cut23), so the table comes from robust_fer's `--prior previous` arms (tools.md):
  each frame after the sender's frame before it, read at `engine::namedChirpPrior` from that frame
  when it decoded, and paired only on those frames (a station names Short only then). Registered on
  #368 (2026-12-21), 200 seeds a point from 99001 at -3, 0 and +3 dB on Good, Moderate and Poor:
  the worst channel's frames the short chirp loses that the full one delivers are 15 of 91
  (Moderate, -3 dB), 11 of 182 (Moderate, 0 dB) and 7 of 185 (Good, +3 dB), rounded up to 16.5,
  6.05 and 3.79 %. Net of the frames only the short chirp delivers, each channel's pooled
  difference is +0.0 to +0.9 points, inside its interval: the real prior costs DQPSK nothing the
  noise shows. At a 10 s retry against 0.82 s saved (8.2 %) the short chirp pays from about
  -0.6 dB; at a 30 s retry (2.73 %) never, the held 3.79 % above it.
- OFDM's bursts (`kOfdmAnchorExtraMiss`, every OFDM rung's row; one row per DATA rung through
  `rx::dataShapeOf`) go Short from a 3 dB reading, Full below. What the short anchor loses beyond the full one is the
  anchor: a missed chirp loses the burst. Its worse lock (32 samples' spread on Poor at +3 dB,
  against 24 the window absorbs) does not place the burst: the descriptor's LTS pair does
  (sync.md, The burst's place). Its members are read at the station's prior from the frame before,
  the LTS correcting within the bound, as behind the full anchor, and a fade is the same either way
  in expectation. So the share is the short chirp's own measured miss (chirp_probe, sync.md: 3 of
  200 the worst at +3 dB, on Poor), held above; against a lost burst's retry (some 20 s, 4.1 % to
  break even) it pays at once. Whole calls against a limit of 10 dB, registered on #368, AWGN,
  Good, Moderate and Poor at 3, 5, 8 and 10 dB behind a 100-2900 Hz IF filter, slowest station
  costs: 40-byte messages 0.97 s faster (standard error 0.32, seeds 100201-100248), 5,000-byte
  files 2.50 s (0.73, seeds 100301-100324), every call delivered. At a true 10 dB half the calls
  read under 10.
- A table holds only at the priors rx reads its frames at (`shortChirpReadable`;
  `shortChirpPays` takes the bound of the prior the station's receiver would read the named frame
  at). rx reads a short chirp's frame at its prior while the prior's bound is under the short
  chirp's own phantom bound (19.2 Hz, `rx::kWideShortPriorLimitHz`), and at the chirp's own
  estimate from there, which no table measured. A station's prior grows past its first 5.3 Hz on
  every named frame (`namedChirpPrior` adds the dial's drift to the named frame's latest start), and
  spread searches its CFO across the whole bound, so spread was measured there too: registered on
  #368 (2026-12-21), robust_fer `--prior-bound-hz 19` on the table's seeds, rungs 1 and 2 at -6 to
  +3 dB on Good, Moderate and Poor (and 10 Hz at -6 dB). It loses the frames the 5.3 Hz prior loses
  but at -3 dB, 11 of 200 on Good's rung 2 against the table's 5 %, which the table now takes;
  over 10 and 19 Hz at -6 dB the same frames, seed for seed: what the short chirp loses is its
  detection, not the search's width. DQPSK reads at the prior's centre, the bound sizing nothing it
  reads, so its table, measured at the station's own priors, holds at any bound rx reads at. A
  joined decode reports no span: its prior is the full CFO range, and the next frame goes Full.
- The short call's frames 3 and 4 (`kShortCall224ExtraMiss`, `kShortCall336ExtraMiss`) share one
  shape per code: 160 bits in 224 or 336, 16 or 24 spread blocks. A lost one costs the fallback to
  the full Connect (~30 s), so 2.7 % extra loss spends the 0.82 s saved.
  - Measured with robust_fer `--control short-chirp` (tools.md, registered on #368): frame 3 at
    first contact behind each chirp on one draw, the short one at the prior the station keeps from
    the call signature, on the seeds whose signature decoded; 200 seeds a point from 81001, dial
    7.3 Hz, clocks 100 ppm, Good, Moderate and Poor. The worst channel's frames the short chirp
    loses that the full one delivers, at -3, 0 and +3 dB: 30 of 183, 13 of 197 and 2 of 200 at 224;
    11 of 183, 3 of 197 and 0 of 200 at 336, the last taken as 1 of 200. At 10 dB none of 600 at
    either code. Frame 4, whose caller knows some of its bits, is priced as frame 3.
  - So a 30 s fallback names Short from about +2 dB at 224 and -1 dB at 336.
  - Whole calls of 20 bytes, the rows against both frames forced Full, 100 pairs a cell from 81201:
    -1.60 s on Good, -1.65 on Moderate and -1.61 on Poor at 10 dB, -1.62 on AWGN at 20 dB, and
    -1.14 s (se 0.56) on Good at 3 dB, where half the frames went Short. Every call was delivered in
    both arms; the fallbacks were 1 against 2 in 500.
  - The same at 0 dB, 100 pairs a channel from 81401: -1.08 s (se 0.44) on Good, -0.42 (0.50) on
    Moderate and +0.54 (0.60) on Poor. All 600 calls were delivered, with 20 fallbacks against 18.
  - An earlier sweep on whole stations (10,800 arm runs at +3 and +6 dB, #368) asked for the worst
    cell's 95 % bound under the break-even and had too few pairs to give it. Its pooled net extra
    loss, 0.35 % at 224 and 0.44 % at 336, agrees with these rows. What decides is the calls' time
    with the fallbacks in it, not a bound on each cell's loss.
- A frame decoded alone was read at the CFO it reports (a CRC or a signature's code accepted it
  there). A joined decode (rx's `copies > 1`) confirms its payload but no copy's CFO, so rx
  reports its span unknown (NaN), and a short chirp named on it is read at its own reading and
  phantom bound.
- The detector's own misses (chirp_probe at the 64 ms gaps, Poor: 22 / 6.5 / 2.5 / 1.5 %) are
  another outcome on other seeds (a report inside the probe's timing margin, against a decoded
  payload), not the same loss measured twice.
- The table is indexed by the channel's SNR. Readings on fading average lower (a mean of dB:
  0.7-1.7 dB under the dial on either chirp, sync.md, Short chirps), so a lookup at the station's
  reading errs toward the full chirp.
- The caller supplies the costs: `retry_s` what a missed frame costs the call (the sender's wait
  and the full resend, session's timing), `saved_s` the full chirp's airtime less the short
  one's (0.82 s wideband, 1.57 s at 500 Hz, sync's geometries). At 10 s a retry the wideband short
  chirp pays from about -3.7 dB.
- A reading's age does not enter: the table's readings are mean SNRs over fading, and every
  naming site reads a frame of the same call. A reading from an earlier call is no reading.

**At 500 Hz** (`kNarrowShortChirpLosses`), all behind a 1250-1750 Hz IF filter, dial 7.3 Hz, 200
seeds a point, the worst of Good, Moderate and Poor:
- An OFDM burst (`kNarrowOfdmAnchorExtraMiss`) loses what the short chirp misses beyond the full
  one (chirp_probe, sync.md, Short chirps): 2.5 % at -3 dB, 2 % at 0, 0.5 % at +3 and above. The
  frames read behind it are the full chirp's: 1,590 of 1,600 against 1,585 on rungs 6, 8, 10 and 12
  (sync_cost, the prior exact), 1,578 with the prior 1.9 Hz off.
- Spread's DATA frames (`kNarrowSpreadDataExtraMiss`, robust_fer's paired `--chirp` arms at
  `--prior previous`, seeds from 27940001): 10 of 200 at -6 dB, 2 at -3, none at 0 and +3, taken as
  one. Wideband's short sweep, half as long, loses 17.5 and 5.5 % at -6 and -3.
- The short call's frames (`kNarrowShortCall336ExtraMiss`, frame 3 as above): 8.0 % at -3 dB, 2.6 %
  at 0, 1 % from +3. The fades draw most of it: over all twelve points the short chirp lost 39
  frames the full one delivered and delivered 56 it lost.
- A prior of any bound holds (`shortChirpReadable`): past the short chirp's own 2 Hz phantom bound
  rx reads the frame at the chirp's estimate, off by at most 1.3 Hz rms on Poor.
- Whole calls (transfer_sweep, `--arm commands --rung auto`, exploratory), every one delivered:
  - 4,000 bytes at 0, 5, 10 and 20 dB, eight seeds from 27930001, OFDM's rows alone: -3.7 % of the
    time (se 1.2); AWGN -6 to -7 % at every level.
  - With the robust rows and the 336-bit rule against that, 16 seeds from 27960001: no gain shown.
    40 bytes at 0, 3 and 10 dB -0.2 % (se 0.4), as most calls open with a first burst and send no
    frame 3; 600 bytes at -6, -3 and 0 dB -0.2 % (se 0.9), as they pick OFDM even at -6 dB and
    rarely send a robust burst. AWGN at -6 dB pays 1.3 % for the longer code.

## Tests

- `tests/rate/test_short_answer.cpp` checks the exact 224-bit threshold, the next lower
  reading and the lowest-rate fallback with the code options reversed.
- `tests/phy/test_bit_information.cpp`: certain bits read 1 bit, erased bits 0, and huge LLRs do
  not overflow. For calibrated BPSK LLRs at -3, 0 and 3 dB, the information read from |L| alone
  equals the information about the bits sent, within 0.005. Overconfident LLRs (times 3) read
  more than they carry.
- `tests/rate/test_decode_odds.cpp`:
  - A reading is its event's evidence at the marked shape, decoded or not; another rung's shape
    (rung 2's under rung 1's mark too) or a control code gives none.
  - A frame reads a rung of its own modulation through the information curve, whatever the
    carrier SNR: spread R3/14 at 0.264 bits and R3/7 at 0.464 decode half the time. Rungs 1 and 2
    read each other at one half at the other's x50 with no carrier reading (Codex on #258). A rung
    of another modulation reads the carrier SNR through the pair's shift, every such ordered pair,
    and none without a carrier reading.
  - The shifts are keyed by modulation: every ordered pair of robust rungs of two modulations has
    one (both spread rungs share theirs with DQPSK), a pair of one modulation none, and each entry
    is such a pair's, once.
  - Every curve rises from under 1 % to over 99 % within 5 widths. Only the robust rungs have
    curves. No x50 is held to its code's rate: the information is the reported read's, and a
    station's passes decode on more (The curves).
- `tests/rate/test_robust_rate.cpp`:
  - Goodput is the full rate times the mean odds: spread frames at AWGN -5 dB (12.28 dB carrier,
    0.977 bits, measured) give spread R3/7 its full rate.
  - Frames that read the rung above six widths over its x50 give it 1 / (1 + e^-6) of its full
    rate: rung 2 from rung-1 frames by bit information with no carrier reading, rung 3 from
    rung-2 frames through the modulations' shift (Codex on #258).
  - A strong channel climbs one rung a burst and stays on top.
  - A long clean run of spread frames on AWGN at -11 dB (the readings measured there: rung 2 at
    0.996) wants rung 2 on its first burst and holds it for 20 bursts; DQPSK is dead there.
  - No up step without a carried frame. An empty burst keeps the rung.
  - A failing channel goes down on its second look.
  - A deep fade that leaves only rung 1 usable (DQPSK frames at -12 dB carrier: spread R3/14
    0.031, R3/7 0.16 %, S6 amendment 3's curves) goes from rung 3 to rung 1 at once.
  - An overrated rung is tried less and less often: under 1 in 7 of 400 bursts, with the gaps
    between tries never shrinking until the wait is 16.
- `tools/robust_fer/test_rate_curves.py` (CTest `rate_curves_self_test`): `rate_curves.py` on
  curves of known truth (tools.md), and the two ways it must read as rate does: a frame with a
  reading and no carrier SNR counts at odds 0 (an OFDM member's casts no vote), and a shift pools every curve of a modem, its
  rung-to-modem map the one robust_fer's rows print from the catalog.
- Each test new with rung 2's curves fails once on a planted fault (macOS, Release): the carrier
  SNR checked before the information path fails the half-odds crossing and the six-widths test;
  every pair through the carrier path fails both and five more; a 16-FSK entry, a missing DQPSK
  entry or an entry twice fails the shift-keys test (the missing one three more); the tool's old
  denominator (a frame without a carrier SNR dropped) fails its odds-0 check, a shift per curve
  its pooling check, and rung 2 mapped to 16-FSK both the pooling and the robust_fer check.

## OFDM member estimates

`OfdmRungModel` estimates the information available on one candidate rung from
the [DATA evidence](phy.md#ofdm-data-evidence) of a member read on a known source
rung. This is a same-channel comparison at fixed peak envelope power. It makes
no prediction about how long the channel holds.

The receiver measures noise on pilots. The [transmitter](tx.md) restores the
pilots during peak control, so their distortion differs from that of DATA.
Configure each model with both coherent and distortion powers in each domain,
linear at unit peak envelope power, in carrier order. The model copies them
and builds the target constellation's [information curve](phy.md) once.

For a reading at linear SINR g, estimate the effective noise referred
to the transmitter as `q = P_pilot,source / g − D_pilot,source`.
Use `P_target / (q + D_target)` with the following powers.

- `meterFrom` uses target pilot powers to compare with another pilot reading.
  It preserves the original reading on the same rung.
- `decodeFrom` uses target DATA powers to estimate the decoder input,
  even on the same rung.

When q is nonpositive, count the carrier as censored. For a translated reading
use the lower of g and the target's distortion ceiling P/D, with no ceiling
when D is zero. This denies credit for a gain the measurement cannot resolve.

For carrier comparisons in calibration, weight the target curve by the
number of heard coded cells on each carrier.
Divide by **all** coded cells, including erasures. Invert that same curve for
the equivalent SNR and retain its limit flag. A wholly erased member yields
zero information. Absent or inconsistent evidence yields no estimate. The
caller must check the signalled rung and member identity before supplying the
source. Cell counts alone cannot identify the modulation.

`tests/rate/test_ofdm_rung_model.cpp` covers both geometries and every OFDM
rung, distinct pilot and DATA powers, erased and partially heard carriers,
censoring, saturation, invalid tables and inconsistent evidence.

### Reduction before enqueue

On a fading channel the carrier mean can hide deep fades. In a held-power
comparison on rung 11, translating the mean inflated equivalent SNR by
0.84 dB on wideband Moderate and 1.98 dB on 500 Hz Poor. These are averages
over the two crossing levels and seeds 52401–52416, using the same cells
in both calculations. The carrier model remains useful for meter checks.

`OfdmReducer::make` copies the four power arrays per rung in
`phy::kOfdmDataRungs` order. It verifies that all targets share a cell map.
For each heard cell, `reduce` computes q once from the signalled source
and applies the DATA translation and target information curve separately
for each target. Count a nonpositive q once, using the ceiling rule above.
Skip pilots and spares. Erasures contribute zero to the sum. Divide each
sum by all 2,592 coded cells. A wrong geometry, inconsistent shape or map,
missing cells or invalid gain leaves the entire reduction unavailable.

`equivalent` inverts the same target curve and retains the limit flag.
Calibration must pair each frame's own equivalent SNR with that frame's
CRC outcome. Injected noise omits the estimator's contribution to q.
The reduction itself makes no rate decision.

`tests/rate/test_ofdm_reducer.cpp` checks source and target selection,
within-carrier fades, erasures, censoring and invalid inputs.

## Open

- **The AWGN shifts from tx.** `kCarrierShiftDb`'s AWGN terms (each modem's carrier SNR over the
  channel SNR) should come from tx's own levels (PEP, peak control, carriers) rather than a
  measurement at one TX model.
- **The connect pick.** Proposed: The crossing and the connect pick (M5 S6).
- **Curves per pair or per channel.** The pooled curves read AWGN low and fading high (Validation:
  2 to 3 up to 0.79 low on AWGN, the drops up to 0.48 high at the spread floors on fading). On
  AWGN the climb from rung 2 to DQPSK waits about 2 dB past where it pays: the spread-to-DQPSK
  shift is 1.9 dB larger on fading than on AWGN (a shift per rung recovers 0.3 dB of it and reads
  Moderate and Poor worse, Validation). A curve per ordered pair fitted on paired seeds
  (the target's decodes against the source's reading, which also carries the source reading's
  scatter) would narrow it across modulations; a channel class the receiver could measure, per
  channel. Rungs 1 and 2 are one modulation now, read by bit information; 2 and 3 stay two.
- **Rung 2's frames read less information than rung 1's** on one channel: 0.008-0.011 bits on
  AWGN at rung 2's transition, up to 0.030 on Moderate and 0.063 on Poor at rung 1's (Validation),
  so 2 to 1 reads low on fading and the drop to rung 1 comes late there. R3/7's frame carries half
  R3/14's pilots; whether its channel estimate is the cause is not measured.
- **Spread's carrier-SNR scatter.** On AWGN a spread frame's carrier SNR scatters with a standard
  deviation of 1.4-2.5 dB from -18 to -15 dB on rung 1 (1.1-2.8 on rung 2's held-out frames from
  -17 to -11 dB), against 0.2-0.7 dB for 16-FSK and DQPSK. It widens spread's carrier curves (rung
  1: AWGN 2.45 dB, pooled 1.54) and makes one frame a weak witness: a
  receiver-side estimator question (rx).
- **Spread's information across channels.** The spread modem's frames decode with less bit
  information as read on fading than on AWGN (rung 1: x50 0.273 on AWGN, 0.252, 0.236 and 0.197
  on Good, Moderate and Poor, under the code's rate 3/14 there; rung 2: 0.478, 0.470, 0.421 and
  0.413, rate 3/7), so its pooled curves misread a rung's own odds by channel (Validation). An
  information read that the decoder's own gain does not outrun would collapse the channels again.
- **DPSK's evidence is the decoding read's.** A DPSK frame that its first CFO reading refuses and
  its other reading decodes reports the other reading's carrier SNR and information (Interface).
  The curves are fitted on the evidence as rx reports it, so they hold for rate as it reads; how
  far the selection bends the information curve at DQPSK's floor is not measured.
- **Calibration on fading.** DPSK's soft bits are overconfident on fading (phy.md, Open), so
  their bit information over-reads there. The per-channel x50s still agree within 0.03, but a
  calibrated LLR would let the curves be derived rather than fitted.
- **M5:** the crossing to OFDM: proposed in The crossing and the connect pick (M5 S6).

## OFDM rate control (M5 S5, proposal for review)

At the end of each anchored OFDM window, the receiver asks which rung would move
the most **new file bytes per second** on the next turns. A change costs airtime
even if its ACK gets through. The higher rung must pay for that cost before the
channel changes again. This decision covers rungs 4–13 within one geometry.
The robust controller above, connect selection and waveform crossing are separate.

### What the receiver can know

Use one record per physical DATA slot, including failures. Associate it with the
rung actually read, the descriptor verdict and the slot's accepted, staged, duplicate
or refused status. Preserve the distinction between a good radio decode and bytes
newly delivered. A repeated frame gives another channel observation but can deliver
its byte interval only once. Keep the W slots together as one turn when estimating
confidence. Descriptor and control frames have different codes and carry no DATA vote.

At `dd7b56df`, `FrameEvidence` supplies bit information and an aggregate LTS
carrier SNR. The LTS measures training. Request [DATA measurements](phy.md#ofdm-data-evidence)
from phy for each member and [the matching attempt](rx.md#ofdm-data-evidence)
from rx. Use the per-carrier linear SINR, coded and erased cell counts, and
hard-decision EVM SNR on successes and failures alike. The CRC-referenced EVM
is an offline check of decision bias. Never predict a CRC with its own result.

The engine supplies measured transmit powers, payload capacities and W as values.
`rate` uses `base`, `phy` and `rx` only. Prepare tables and fixed-size storage at
configuration time. At most ten candidates times 59 carriers per member, or 7,670
lookups per full wideband burst, plus one inverse per member and candidate.
No allocation, fitting or logging on the sample path. A measured erasure earns
zero information. Missing DATA evidence prevents a climb. Neither channel SNR nor
the LTS average substitutes for it.

### From a received frame to a candidate rung

1. **Change the transmit model per carrier.** For carrier k on source rung s,
   use the [TX clip model](tx.md) with coherent power P and distortion power D
   at equal peak envelope power. For a usable measured SINR γ, infer the remaining
   noise in input units as `q = P_s / γ − D_s`. Predict `γ_r = P_r / (q + D_r)`
   on candidate r. This assumes the propagation gain and remaining impairment
   stay fixed for the comparison. Check it on identical channel traces transmitted
   separately at both rungs. Preserve the source reading on identity, keep an
   erased carrier at zero, and mark an unresolved noise floor (q ≤ 0) as censored.
   In an unresolved bin, give a different rung no credit for a gain. Never shift
   the pooled result.
2. **Price the target constellation.** Let `I_r(x)` be
   `phy::bicmInformation(constellation_r, x)` in bits per point at linear x,
   divided by the target bits per point. Average it over the target's coded
   cells, using the corresponding carrier readings and zero for erasures.
   Invert that same monotone curve and convert to dB to get the AWGN-equivalent
   per-carrier Es/N0, x_r. Bound the inverse by the calibrated table and keep
   saturation explicit. A flat channel must round-trip. A faded-out carrier
   cannot regain information just because the trial constellation changed.
3. **Anchor the error curve.** Use the held basis in [phy.md](phy.md) and
   `tests/ofdm_awgn_thresholds.hpp`. For wideband CP 128, FFT advance 24,
   pilot spacing 8, the 50% frame-error points in dB for codes 4 through 13 are
   −2.2765, 1.0971, 3.2055, 4.2848, 7.0009, 9.1424, 10.4698, 12.6562,
   14.1856 and 15.8087. Call these a_r. Call the corresponding 10% points b_r.
   For a measured pair, the initial probability of a successful decode is

       p_r = 1 / (1 + exp(−ln(9) (x_r − a_r − m_r) / (b_r − a_r))).

   With zero margin it gives 0.5 at a_r and 0.9 at b_r. Use the measurements
   below, with b_r > a_r, separately for each geometry. Check the tail before
   extrapolating. Re-measure on any change to the held geometry or estimator.
4. **Measure the residual margin.** Calibrate the source's hard-decision EVM
   against its constellation on AWGN. Compare the observed EVM with the EVM
   predicted from that frame's carrier readings. Let e be predicted minus
   measured EVM SNR in dB, and v the cell-weighted standard deviation of I_r
   across carriers, erasures included. Trial a shift `m_r = c0 + c1 e + c2 v`
   in dB for each target and geometry. Fit on training bursts by minimizing
   decode log loss. Split whole calls by seed for training, selection and final
   testing. Start with zero shift. Keep extra terms only if they improve
   calibration on unseen fades and filters.
   Use identical time-aligned simulator traces for the source observations and
   target labels. Test prediction of the **next** turn separately from explaining
   the current one. No channel-class label is available in service. A fade the
   measurements predict already lowers p_r and must not add a second penalty.

The v1 measurements (`main`, `docs/EVM_RATE_SELECTION_2026_11_08.md`) put the
Good and Moderate 50% EVM points close together for warm QPSK R2/3 and 8PSK R2/3.
Cold acquisition and the availability of readings on failures changed the sample.
Recheck that result on v2 by reporting both unconditional failures and the curves
conditional on a usable reading. Compare Good and Moderate by rung with whole-seed
intervals. Include the erased-edge-carrier and cross-constellation checks from
v1's `INV-RATE-EVM-003` and `004`. None of v1's numeric thresholds sets a v2 command.

### AWGN anchors and the low-error tail

The 10% FER points b_r in per-carrier Es/N0 (dB) share [the 50% basis](phy.md).
Wideband uses CP 128, advance 24 and pilot spacing 8. At 500 Hz these are
192, 48 and 6. The grid is known, before sync and TX peak control.
The controller uses log odds. Tests convert the log odds back to probabilities
and check 0.5 and 0.9 at the measured anchors.

| Rung | Wide 10% | 95% interval | 500 Hz 10% | 95% interval |
| ---: | ---: | --- | ---: | --- |
| 4 | −1.9559 | −1.9900 to −1.8971 | −1.7433 | −1.7824 to −1.6482 |
| 5 | 1.3142 | 1.2937 to 1.3317 | 1.3879 | 1.3573 to 1.4133 |
| 6 | 3.4100 | 3.3883 to 3.4331 | 3.4333 | 3.4022 to 3.4638 |
| 7 | 4.5362 | 4.4985 to 4.5679 | 4.5285 | 4.4903 to 4.5573 |
| 8 | 7.2155 | 7.1989 to 7.2438 | 7.2191 | 7.2025 to 7.2433 |
| 9 | 9.3409 | 9.3125 to 9.3607 | 9.3341 | 9.3173 to 9.3528 |
| 10 | 10.6848 | 10.6569 to 10.7067 | 10.6892 | 10.6671 to 10.7130 |
| 11 | 12.8408 | 12.8170 to 12.8654 | 12.8471 | 12.8328 to 12.8610 |
| 12 | 14.3495 | 14.3257 to 14.3708 | 14.3527 | 14.3394 to 14.3663 |
| 13 | 16.0003 | 15.9672 to 16.0281 | 15.9692 | 15.9567 to 15.9867 |

* `ofdm_fer` at `d13742b9` (binary SHA-256 `0ea367a2…`), AWGN, design prior,
  residual noise, +7.3 Hz, no IF filter, 400 seeds per level at 0.1 dB spacing.
  Both archived manifests verified (`c427d9be…`, `a0590b6b…`). Rescoring 75,600
  frames reproduces the published counts, all 20 points at 50% FER and both
  rung 13 points at 10% with their intervals. Use seeds 1001–1400 including
  the separate 500 Hz rung 13 grid. One exception is 500 Hz rung 4. The archive ends at
  359/400 decoded. On development seeds 52001–52400 the separate grid −1.93
  through −1.53 dB gives 311, 334, 364, 372 and 380. Use only that grid for
  this crossing. No trajectory joins different seeds.
* Interpolate in dB at the first upward crossing of 360 decodes. Resample
  whole seed trajectories with replacement 20,000 times (PCG64 reset to
  127041 per grid). Take sorted draws 500 and 19,500, counting from one.
  Keep crossings below and above the grid at −∞ and +∞. Five wideband rung 4
  draws exceeded the grid. Intervals are per crossing. All grids here and
  below leave reserved seeds 54201–55400 untouched.

### The reading's own anchors

The table above is where a lone frame decodes against the **true** Es/N0. The controller has the
receiver's reading of a member instead, and the reading already holds the estimator's loss that the
thresholds hold too: counted twice, it made every rung look worse than it was. In calls held at
rung 5 at AWGN 5 dB 77 % of members decoded where the curve said well under half. Wideband's
anchors are therefore fitted to the readings themselves:

| Rung | 50% | 10% | 50% moved |
| ---: | ---: | ---: | ---: |
| 4 | −3.061 | −1.990 | −0.78 |
| 5 | 0.585 | 1.250 | −0.51 |
| 6 | 2.709 | 3.344 | −0.50 |
| 7 | 3.742 | 4.306 | −0.54 |
| 8 | 6.491 | 7.119 | −0.51 |
| 9 | 8.642 | 9.157 | −0.50 |
| 10 | 9.894 | 10.511 | −0.58 |
| 11 | 12.077 | 12.565 | −0.58 |
| 12 | 13.692 | 14.143 | −0.49 |
| 13 | 15.363 | 15.690 | −0.45 |

* 1,000 calls of 6,000 bytes held at their rung (`transfer_sweep --arm hold`, seeds
  23000201-205, +7.3 Hz, the slowest station's costs): each rung at eight AWGN levels from 0.5 dB
  under its threshold to 1.5 dB over and at four levels each on ITU Good, Moderate and Poor; 16,592
  members. A member counts as decoded only if it decoded alone.
* One logistic curve per rung, the four channels weighted alike (rung 13 on Poor decoded 4 of 73:
  left out by its own fit, kept in the pool). Bootstrap standard error of the 50 % points 0.02 to 0.04 dB.
* The mean log loss falls on every rung and channel (rung 5: AWGN 1.007 to 0.420, Good 0.252 to
  0.065, Moderate 0.181 to 0.056, Poor 0.431 to 0.102). Fitted alone, the channels' 50 % points lie
  within 0.5 dB at rungs 4 to 9 and 0.9 at 10: Poor's lowest, AWGN's highest.

At 500 Hz the same, behind a 1,250-1,750 Hz filter:

| Rung | 50% | 10% | 50% moved | Steady 50% | 10% | v (dB²) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | −2.824 | −2.025 | −0.69 | −2.65 | −2.34 | 0.20 |
| 5 | 0.641 | 1.204 | −0.49 | 0.78 | 0.98 | 0.08 |
| 6 | 2.591 | 3.056 | −0.62 | 2.82 | 3.01 | 0.07 |
| 7 | 3.496 | 4.081 | −0.79 | 3.91 | 4.12 | 0.06 |
| 8 | 6.324 | 6.805 | −0.69 | 6.57 | 6.74 | 0.06 |
| 9 | 8.353 | 8.884 | −0.80 | 8.66 | 8.82 | 0.05 |
| 10 | 9.565 | 10.178 | −0.93 | 9.96 | 10.10 | 0.04 |
| 11 | 11.627 | 12.419 | −1.05 | 11.99 | 12.18 | 0.06 |
| 12 | 13.082 | 14.110 | −1.11 | 13.54 | 13.71 | 0.05 |
| 13 | 14.771 | 15.779 | −1.03 | 15.15 | 15.41 | 0.08 |

* 1,035 calls of 400 s held at their rung (`fit_rung_curves.py run --band narrow`, seeds
  27300001-005): nine AWGN levels a rung, four each on Good, Moderate and Poor where the sweep's
  25 dB allows; 17,194 members, each its burst's first (a burst has two, and its last member is
  left out). As many calls of seeds 27400001-005 gave the same 50 % points within 0.07 dB.
* Scored on those other seeds with what the controller holds, both members of the last four bursts
  (eight readings): the share of the next four bursts' first members that decoded alone, in windows
  of the held calls. Squared error and bias with the AWGN table and with this one; the change's
  95 % interval from 1,000 resamples of whole calls:

  | Channel | Windows | Error, AWGN table | This table | Change | Bias, AWGN table | This table |
  | --- | ---: | ---: | ---: | ---: | ---: | ---: |
  | AWGN | 1,322 | 0.163 | 0.031 | −0.154 to −0.112 | −0.263 | +0.036 |
  | Good | 558 | 0.059 | 0.060 | −0.003 to +0.006 | −0.054 | +0.028 |
  | Moderate | 563 | 0.114 | 0.038 | −0.088 to −0.061 | −0.230 | −0.066 |
  | Poor | 574 | 0.159 | 0.053 | −0.126 to −0.088 | −0.271 | −0.098 |

  After one burst it is better on all four (Good 0.126 to 0.113). Worst on AWGN: rung 10, 11 points
  too many. The cells share their five seeds, so the intervals may be a little narrow. This is the
  error of a prediction.
* Whole calls with it and with the AWGN table (`transfer_sweep`, automatic rung, seeds 27700001-012,
  8,192 and 24,000 bytes, -3, 0, 3, 6, 10, 15 and 20 dB; 1,344 calls, none lost). The change in a
  call's time, each seed's averaged over its points, Student's t over the 12 seeds:

  | Channel | Time | 95 % interval |
  | --- | ---: | ---: |
  | AWGN | −0.8 % | −2.1 to +0.5 |
  | Good | −1.4 % | −3.3 to +0.4 |
  | Moderate | −3.9 % | −5.3 to −2.5 |
  | Poor | −5.4 % | −7.5 to −3.3 |
  | All | −2.9 % | −3.7 to −2.1 |

  The gain is on Moderate and Poor from 6 dB up; on AWGN and Good none is shown. AWGN at 6 dB took
  6 % longer at 8,192 bytes and 2 % at 24,000 (standard errors 3 and 2 %): the largest loss of 56
  points, neither shown to be real nor ruled out.

  With the new table 201 of the 672 calls dropped a rung at least once, 273 with the AWGN table.

  Old 642c46f0, new be969c92, which differ in `src` only in this table and its law.
  `transfer_sweep --arm commands --rung auto --geometry narrow --if-filter 1250,1750
  --short-attempts 1,1 --dial-hz 7.3 --clock-ppm 50`, PTT, `--timeout-s` 1800 at 8,192 bytes and
  3600 at 24,000. The change is `elapsed_s`, connect included, new less old on the same seed over
  the point's old mean.

### The share of a window that decodes

The curve above is the chance that a member decodes **given its own noisy reading**. A reading on a
steady channel has an error of 0.2 to 0.5 dB, more than the code's own step from 90 % lost to 10 %,
so the curve is flat. Averaged over a window on a steady channel it is too flat: the noise averages
out, and rung 6 loses 88 % at a mean reading of 2.68 dB and 1 % at 3.16, where the member curve says
53 and 17 %. The controller therefore takes both (`rate/reading_law.hpp`):

    p = f × mean of p_member(x_i) + (1 − f) × p_steady(mean x),   f = max(0, 1 − v / V),

V the readings' variance in the window and v one reading's on a steady channel, so that f is the
share of the spread that is the channel's. V has a weak prior (1 dB² with a quarter of a reading's
say): one reading alone is taken as fading. p_steady is widened by v / n, what is still unknown of
a mean of n. A pair of joined copies reads its power sum through the same law and the same f.

| Rung | Steady 50% | 10% | v (dB²) |
| ---: | ---: | ---: | ---: |
| 4 | −2.78 | −2.44 | 0.22 |
| 5 | 0.70 | 0.89 | 0.12 |
| 6 | 2.85 | 3.02 | 0.09 |
| 7 | 3.95 | 4.14 | 0.07 |
| 8 | 6.66 | 6.84 | 0.05 |
| 9 | 8.73 | 8.85 | 0.05 |
| 10 | 10.14 | 10.36 | 0.07 |
| 11 | 12.23 | 12.43 | 0.04 |
| 12 | 13.77 | 13.94 | 0.05 |
| 13 | 15.35 | 15.56 | 0.04 |

* Fitted to the AWGN calls of the section above: a level's members all at its mean reading, v the
  median of the levels' variances. Members five deviations off their level's median are left out.
* Predicting the next six members from the last 13 of the same calls, the squared error of the
  share falls from 0.061 to 0.024 on AWGN and stays 0.056 on the fading three; from the last 39,
  0.065 to 0.025 and 0.051; from the last 2, 0.069 to 0.060 and 0.086 to 0.089.
* The same calls gave the curves and the score. Calls of other seeds are the test of the choice.
* A single dB of the grid can sit on the tie of two rungs, where two readings' noise picks and half
  the picks lose. Rungs 5 and 6 on AWGN against the rule before the anchors moved, 12 paired calls a
  point, change in seconds a call (exploratory, seeds 23000801-812):

  | Bytes | 6.6 dB | 6.8 | 7.0 | 7.2 | 7.4 | 7.6 | 7.8 | all |
  | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
  | 5,000 | +1.4 | +0.1 | −0.5 | −4.7 | −6.7 | −4.8 | −1.0 | −2.3 ± 0.6 |
  | 16,000 | +1.7 | +1.2 | +2.2 | −7.8 | −16.2 | −2.7 | +0.8 | −3.0 ± 1.0 |

### The low-error tail of the AWGN anchors

Check the two-anchor prediction at 392 and 396 decodes with the same estimator
on independent wideband development seeds 52001–52400. Rung 4 spans −1.87 to
−0.97 dB, rung 13 spans 15.97 to 16.57 dB. One rung 4 draw at 2% fell below
the grid and 75 rung 13 draws at 1% exceeded it. The other two had none outside.

| Rung | FER | Predicted dB | Measured dB | 95% interval in dB |
| ---: | ---: | ---: | ---: | --- |
| 4 | 2% | −1.7086 | −1.5700 | −1.7771 to −1.3700 |
| 4 | 1% | −1.6060 | −1.3700 | −1.6200 to −1.1200 |
| 13 | 2% | 16.1481 | 16.1700 | 16.1271 to 16.2700 |
| 13 | 1% | 16.2094 | 16.2700 | 16.1623 to 16.4200 |

All four predicted crossings lie inside their intervals. The converse check at
fixed levels warns of optimism on rung 4. At −1.57 dB the prediction is 0.783%
FER against 8/400 (exact binomial 95% interval 0.867–3.903%). At −1.37 dB it
is 0.200% against 4/400 (0.273–2.540%). These are pointwise checks on correlated
levels. Test a third anchor for wideband rung 4, h = −1.57 dB at 2%. Use
log odds of success `ln(9) + (x_r − m_r − b_r) ln(49/9) / (h − b_r)`
when `x_r − m_r > b_r`, keeping the original curve below. This joins continuously.
Compare on fresh calls before keeping it. Neither tail study certifies other
rungs, bandwidths or fading. The extended grids and scorer are held off-tree
with the calibration results (CSV SHA-256 `682497da…`).

### What a change must earn

For settled rung s consider holding, the next higher rung and every lower OFDM rung.
For a backlogged sender let B_r be W times the frame payload capacity after
header and CRC. Every OFDM rung within a geometry sends 2,592 coded cells per
member and the same W. The rendered turn T, including the descriptor, filter
support, reply windows, ACK and both turnarounds, is common to all candidates.
Compare `U_r = B_r × mean(p_r)` in bytes per turn. Steady goodput is U_r / T.
S5 needs no per-rung timing input from the engine. Average slots within a burst,
then weight complete bursts equally. Check this full-frame estimate against
newly acknowledged bytes per elapsed second including retries and short jobs.

Measure switching cost C_sr as time: in matched runs start at the same window, compare changing
now with already running r, and take the excess time. The link would have spent that time
delivering at r, so the surplus prices it at U_r (corrected 2026-12-15: it said the incumbent's
rate, which understates a climb's cost by U_r / U_s). Include partial
frames from re-cutting holes, lost commands, a failed trial and the return turn.
Charge only excess over steady service. Estimate costs by direction and trial
outcome frequency. Count a repeated byte interval only once.

Measure H, the number of future turns for which the current ranking persists,
on Watterson traces with slow mean-SNR drift (QSB over tens of seconds to minutes).
Stationary traces can preserve the ranking indefinitely and favour premature
climbs. Select H and the observation window by next-turn prediction and
delivered bytes on training and validation calls. Freeze both before the gate.

For the paired experiments use sim's level profile (#211). Advance through
silence on the air clock. Each call draws one slow fade on a separate named
random stream. Reuse that trace and the Watterson and noise streams in both
arms, with the same start and duration. Cover the full timeout so no arm
runs into a held endpoint. Level truth belongs to the scorer alone.

* Predeclare a 3 dB standard deviation and a 60 s correlation time with
  1 s knots for the Gauss–Markov level in dB. These are experiment assumptions.
  They exercise changes across several adjacent rung thresholds over a few
  turns. Compare 1.5 and 6 dB at 60 s and 30 and 120 s at 3 dB, reporting
  every arm. Never choose the profile on which the controller wins.
* Separately test explicit steps, 40 s dips to 2 dB every 90 s and a two-minute
  20 → 0 → 20 dB excursion. These durations follow the v1 operator scenarios
  (`main`, `docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md` and the QSB trials in
  `docs/CHANGELOG.md`). A dip duration does not estimate the correlation time
  of a random process. State the v2 SNR scale and the exact time and level
  pairs with each run. Retain the stationary SPEC matrix separately.

At M9, recheck H and the slow-fade parameters against per-burst SNR series
from on-air calls, separating slow changes in the mean from the fast fading
already modelled by Watterson.

For each change the predicted surplus in bytes is

    H × (U_r − U_s) − C_sr × U_r.

For example, a 25% gain takes five turns just to repay a one-turn cost. Use the
largest surplus among eligible choices. Hold wins ties. Require a positive 95%
lower bound on surplus for a climb, a valid descriptor and at least one accepted
DATA member in the latest settled window. Use whole-call resampling offline to
tabulate uncertainty by available evidence. After a failed climb require fresh
settled evidence, and price the next attempt using costs conditional
on that failure. Count recovery once. A drop needs positive estimated surplus,
without requiring a success at s. A complete outage with no usable evidence supplies
no ranking. Leave recovery to link. Measure asymmetric steps, repeated failed
probes and alternation near equal service in turns lost and
unique bytes gained. These are proposed rules for the A/B, not measured constants.

### When a command takes effect

The receiver puts the requested rung in the ACK. The sender applies a legal command
at its next build boundary and re-cuts only unacknowledged ranges. Keep the current
settled rung and one outstanding target separate. A valid descriptor naming a rung
settles what the sender actually used, including an unchanged rung after a lost
command or a sender step-down. Attribute the new observations to that rung. Suppress
a further climb while settlement is unknown. A lost descriptor leaves the settled
rung intact. An attempted read at that rung can be the wrong shape, so exclude the
window from calibration and record its cost in elapsed turns. Keep the ACK on time
even on descriptor loss. Only link adopts the epoch, expands its base once and releases staged
members under the [re-cut rules](link.md#rung-changes-and-crossings). A member alone
can do none of these. Test lost ACKs, lost descriptors, repeats, caps on re-cuts and
sequence wrap before changing rate in a station.

### The OFDM controller (S5b build, 2026-12-15; reviewed by the engine owner and Codex)

`rate/ofdm_controller.hpp`, the rules above as code; the engine owns its wiring and the switch.

- **Interface.** `OfdmController(reducer, config)`; `burst(view)` once per settled burst, as its
  ACK is built, returns the rung to command or none (`kNoRung`, hold). The view: the decoded descriptor's rung (or none),
  the rung the members were read at, every member rx reported (its `MemberInformation`; accepted
  = decoded and not refused by wire, the engine's settled count, a wire-refused member's reading
  kept) and, with a decoded descriptor, how many members it announced. The config: the connect
  pick, R_r per rung (the engine's `fullRateBps` / 8 with the call's deaf-afters: file bytes per
  second of channel time when every member decodes), and the policy (`OfdmRatePolicy`: H and C_sr
  up and down in seconds, and the surplus bound table). The engine's switch is an optional policy
  in its settings: absent, the call holds its first rung; there are no defaults in src. Pure: no clock, no I/O.
- **Per second.** U_r in bytes per second (Sends a frame takes, below), H and C_sr in seconds, the bound in
  seconds of the larger of the two rates compared (a near-zero incumbent does not shrink it).
  On wideband OFDM today every rung's member is 53 symbols and
  W = 13, so every rung's turn is the same (`anOfdmRungsBurstIsTxsLayout`) and this ranks exactly
  as bytes per turn; per second stays right if turns ever differ (another geometry, a mixed
  comparison).
- **Sends a frame takes** (`rate/frame_sends.hpp`). rx joins a frame's failed copies, so a frame
  lost once is half decoded, not lost. A rung's rate is U_r = R_r / E[N_r], N_r the sends until a
  frame decodes:

      E[N] = 1 + F1 + F2 + F3 + ... ~ 1 + F1 + F2 / (1 - F2 / F1),

  Fk the chance that k joined copies still fail. The later terms are an estimate, taken to go on
  falling by F2 / F1 each (0.4 % low on rung 1's curve at its x50). F1 is over the window's members and F2 over its pairs (The share of a window that decodes):
  joined copies add their power ratios (one codeword, sent again), read through the same law or, at a robust
  rung, its carrier curve. An announced member never reported fails and leaves no copy (power 0).
  The rule it replaces, R_r x mean p_r, is what U_r would be if copies were never joined, and it
  held calls one or two rungs low. The window's pairs stand for a frame and its resend a turn
  later; its fade may differ from that pair's either way.
- **What a change costs.** Besides C_sr, a re-cut throws away what the receiver holds and the
  sender cannot use: the frames past the ACK's mask (link.md, The reach), sent again whole, and
  the failed members' copies. One held copy saves E[N] - (E[N] - 1) / F1 sends, each worth one
  member's bytes over E[N]. Both are bytes, taken off the surplus of every change, up or down. A
  failed member whose repeat decoded in the same burst is charged though rx dropped its copy: only
  a burst with fewer frames due than slots repeats: a tail, or a window whose reach is spent behind
  its oldest frame.
- **The end of the file is counted in bursts.** Near its end a rung is not worth its steady rate. A
  few whole turns are left, and a frame that fails costs another turn whatever the mean says: at
  AWGN 5 dB rung 6 at 2.00 sends a frame tied with rung 5 at 1.5 to 1.9, went first in half of the
  5,000 byte calls and took 58 s against 42 to 50. Where the stream's length is known,
  `finishSeconds` (`rate/finish_time.hpp`) prices every rung by its expected time instead:
  - **The frames.** Each unbroken run of the stream still owed is cut into frames of its own, as the
    sender's re-cut does (`FileAssembler::missingRuns`). Hold owes what this station lacks and
    starts with its failed copies held. A change owes what the ACK does not claim, the frames held
    past its mask included, and holds no copy.
  - **The bursts** are those the sender makes: `streamWindow`, and `tailFloor` behind the Full chirp
    for the last one. That one takes the length that costs least, from the floor to W, its frames
    going round again in the slots left: the best case, since the sender picks by its own losses
    (link.md, The tail). One frame at rung 3 is a whole burst of six. Frames held past the ACK's
    mask, which the sender sends again where the rung stays, take their slots in its next burst.
  - **The odds.** Each turn sends the held frames, then fresh ones, up to W; a frame fails first
    with F1, then with F2 / F1. Members are taken to fail independently, which a fade does not.
    Priced with every loss of a burst shared instead, 33 of 883 prices named another rung and the
    calls were no faster (1,000 and 5,000 bytes, 400 paired calls: +0.09 ± 0.09 s and +0.29 ± 0.41).
  - **The rest.** The last two windows and what is over are counted exactly; whole windows before
    them run at the steady rate. What is owed past H is taken out of both sides at its steady rate,
    since the channel is not trusted that far. The end's own price counts in full within H and
    fades to the steady one at 2 H, so there is no step where H ends and no byte far off decides.

  The surplus is the time saved less C_sr, at U_s in bytes, so that rungs rank by time. It costs
  1.5 ms a burst on an Apple M4, on the control step; the Pi 5's figure is an estimate so far, 10 ms.
- **What is still owed.** The bytes owed are the announced stream's less those placed and those the ACK claims, a byte in both counted
  once (after a re-cut a claimed piece may lie over bytes already placed); an announcement that
  names no end leaves the steady rates over H. The sender may owe more: what it cut again without knowing that it
  had arrived. A change the receiver commanded in an ACK the sender heard adds at most the frames
  past the mask; a step down on its own (two ACKs lost) may add every frame since the last ACK it
  heard. The end is then priced too near until ACKs cover those bytes: a commanded change after the step does
  not clear them (`test_owed_after_lost_acks.cpp`).
- **Measured** (`transfer_sweep --arm commands --rung auto`, 7.3 Hz, 100 ppm, 2026-12-22): the
  rules above, the climb to the best rung and the connect pick's same valuation against the rule
  before them (R_r x mean p_r, one rung a climb, C_sr alone, a fixed H), paired on seeds 97001+
  that chose nothing; speed, standard error in brackets. 24 KB, 16 seeds: Good 10 dB +4.4 % (1.8),
  Good 15 +9.4 (1.6), Good 20 +2.9 (1.1), Moderate 10 +3.9 (1.1), Moderate 15 +6.3 (1.7), Moderate
  20 +7.0 (2.3), Poor 10 +1.0 (0.8), Poor 15 +2.1 (1.3). 6,000 bytes, 16 seeds: Good 0 +22.8 (9.4),
  Good 5 +16.9 (3.7), Moderate 5 +13.8 (4.4), Poor 5 +0.4 (3.7). AWGN, 5 seeds: 0 dB 421 s to
  160 s (rung 3 held against rung 4), 5 dB +15.4 (3.5), 3, 10, 15 and 20 dB level. Every call
  delivered. Before it the best rung held for the whole call beat the controller by 9 % at Good
  10, 16 % at Good 15 and 7 % at Good 20 (20 seeds, 95001+, the set the rules were chosen on).
- **Hold is no wish; the command is link's.** `burst` returns rate's wish, `kNoRung` to hold,
  and the engine passes it to `link::RungCommander::want`, which ignores `kNoRung` (so a hold never
  puts a command on the air, even where link's view of the sender's rung, a mark adopted without a
  decode, differs from the controller's), owns the one outstanding command and never puts the
  rung it holds as the sender's on the air (a command
  naming the sender's own rung reads as unheard, `link/turns.cpp`, and two unheard step the sender
  down). Between OFDM rungs every decoded descriptor retires the outstanding command before
  `want` (agreed 2026-12-15, the engine's at S5b wiring): a command the sender missed is said again
  only when this burst's evidence wishes it again, so every up command on the air has its own
  eligible burst behind it and the controller is the only author of climbs (a repeat through a
  fade burst would climb on a burst that carried nothing). A decode at any rung other than the
  one held retires it too (the sender moved; link.md, One command outstanding).
- **Settlement.** A decoded descriptor settles its rung. A lost one adds nothing to the window
  (its slots may be wrong-shape reads) and wishes nothing; if a member was accepted at the read
  rung, that rung settles (the engine's proof, `data_receiver.cpp`, which link's commander follows),
  else the last settled rung stays (initially the connect pick). Without that, a drop applied and
  then a lost descriptor would leave the controller measuring from the rung the sender left, and a
  later wish could climb two rungs with no evidence (the review of 2026-12-15).
- **Lost descriptors in the window: tried, not taken** (2026-12-21). At 0 dB on Good 58 of 76
  bursts at rung 4 lost their descriptor, so the window holds the ones the fade spared and a dead
  call got no command. Counting them, with a drop across the boundary on two looks, saved those
  calls, but link's step down after a frame's last send saves them too, and over 40 paired calls
  each the change shows no gain, 1.0 % (se 1.8) more time there and 2.3 % (se 1.5) on Poor at
  3 dB: rung 4 carries as many bytes at 12 % of its members as rung 3 at 79 %.
- **A failed climb.** The first decoded descriptor naming a climbed-to rung, on a burst with no
  accepted member (no usable evidence included), is a failed climb: the window restarts from that
  burst, and the next climb to that rung or above needs a full fresh eligibility and pays `retry_up_s`, the
  cost measured conditional on a failed attempt, instead of `up_s`. A success at the rung or above clears
  it.
- **Per burst.** Each slot's x_r = `OfdmReducer::equivalent(information, r)`; p_r from the two
  anchors a_r, b_r (wideband: The reading's own anchors; m_r = 0; rung 4's third anchor stays out until tested on fresh calls).
  `CurveLimit::Invalid` drops the slot from the burst (missing evidence: a burst with none adds
  nothing, so no climb); `Low` and `High` use the bounded x. A member the decoded descriptor
  announced and rx never reported counts p = 0 at every rung: no reading, no delivery (dropping it
  would bias p up exactly when deep fades take whole members). The window's slots
  count alike, whatever burst they came in.
  The anchors move from `tests/ofdm_awgn_thresholds.hpp` into `rate` (both geometries, 50 % and
  10 %), the tests reading the same copy.
- **Window.** The last `kOfdmWindowBursts` = 4 contributing bursts, kept across rung
  changes (x_r already translates a burst read at s to every r). A climb whose
  first burst at the new rung carried no accepted member is a failed climb: the window restarts
  from that burst ("fresh settled evidence").
- **Choice.** Candidates: hold s, every lower rung, and every higher one when the burst is eligible (decoded
  descriptor = read rung = s, at least one accepted slot, and the burst itself contributed a valid
  reading: an all-invalid burst never climbs on an older window). One burst reads every rung alike,
  so a call picked low climbs in one step; climbing one rung a burst cost a re-cut each. Surplus
  S_r = H (U_r - U_s) - C U_r less the bytes the re-cut throws away, C = C_up or C_down. A drop
  needs S > 0; a climb needs S - bound[n - 1] x max(U_s, U_r) > 0 for a window of n bursts; an
  infinite entry forbids the climb. The largest qualifying surplus wins, hold (no wish) on ties. No usable evidence in the window: hold (recovery is link's).
- **Measured before the switch turns on** (none has a default; the engine's switch stays off
  until all are; Codex's review):
  1. p_r and the bound table from a burst calibration replay, not from station calls (a HOLD
     call's sender still recovers and steps down, and two calls' turns drift apart after one
     missed ACK): a predetermined air-clock schedule of full backlogged wideband bursts at every
     rung on identical continuous channel and noise streams, read by rx with the re-read (#230: a
     rescued member is accepted while its information is the failed primary's). Per source s,
     burst b and candidate r it saves the prediction from s alone, the validity, read and
     descriptor flags, and r's service over scheduled slots (a missing slot is a failure; an
     invalid predictor is not an outage). A valid source p is scored against the target's service
     in that slot: a lost target anchor or descriptor gives zero service even where the fallback
     read accepted a member, and that raw acceptance is kept apart. The window ending
     at b is scored against the service AFTER its ACK, never b itself. Split by seed across all
     profiles and arms, resample whole seed blocks, and test one-sided coverage on the climbs the
     rule would select, small n and near-zero U_s included; +inf is handled before any product.
  2. H from the same schedule: the signed future advantage of r over s against lag, by profile and
     direction, ties and censoring kept, on the #211 slow-fade profiles; never from the level's
     60 s correlation or the window's length. H and the window chosen on training seeds, validated
     on fresh calls (acknowledged service, failures, time) before they freeze.
  3. C_sr (up, down, and up after a failed climb) by harness-only intervention (settled 2026-12-15):
     controller off; a scripted wish enters `link::RungCommander::want` at one predeclared settled
     burst (the engine's harness-only seam), so repeats, retirement and recovery are link's own;
     arms identical up to that settlement (trace digests, else the pair is refused). Three arms:
     H holds s (the already-at-s state), M wishes r at the fork, R runs at r since the first OFDM
     burst; the fork is an air sample. Primary: distinct new file bytes credited at A over the same
     air window [fork, fork + 6 turns] in every arm, so every arm sees the same channel over the same
     air time; C = (B_R - B_M) / U_R in seconds, the cumulative gap reported per turn (the transition
     is over where it flattens; not extrapolated if it has not). Secondary: time to a fixed byte
     interval. Every intervention kept: no trigger, ignored, taken, carried, unresolved at the
     deadline; requested, heard, applied and the next descriptor apart; files that outlast the
     window, recovery charged once.
  Training, selection and final seeds disjoint, as above.
- **Tests.** A flat channel round-trips (x_r at the read rung equals its reading); equal evidence
  holds (no wish); a strong eligible burst climbs to the best rung at once; a lost descriptor never
  climbs and adds nothing, and settles only where a member was accepted (a drop then a lost
  descriptor read at the new rung measures the next climb from there); a burst without an accepted slot never climbs; an all-invalid burst
  never climbs on an older window; a fade drops below more than one rung at once; an announced
  member rx never reported counts as a failure at every rung; a lost descriptor then a confirmed
  higher rung with no accepted member is a failed climb (the window restarts, the retry cost
  applies); a sender's own step-down settles the lower rung.

### Evidence required for S5

**Order (the user's decision, 2026-12-16): the A/B first.** S5a runs the controller on a
provisional policy before any campaign below has measured one, against the same call holding its
first rung (`transfer_sweep --arm commands|hold`). A change re-cuts only unacknowledged bytes, so
it loses at most the one member in flight: C is one member's airtime (about 1.5 s; every wideband
rung's member is 53 symbols), the same up, down and after a failed climb. H is 60 s, about three
of the 21.2 s turns. With C that small the choice is the largest predicted service with a C/H
(about 3 %) hysteresis, nearly free of H. The bound table is zero: a climb needs a positive mean
surplus, as a drop does. A whole turn as C was rejected before any run: adjacent wideband rungs
differ by 11-107 % in full rate (rungs 9 to 10: 13 %, 10 to 11: 11 %), so with H at a few turns no
climb past rung 9 could ever pay. Each provisional value is replaced by the campaign below that
measures it only where the A/B shows the outcome depends on it: failed climbs and alternation
point at the bound and C_retry, a slow-fade loss with the stationary cells won at H.
The rules below stand for those campaigns.

**First results (tuning seeds 76006-76020, `--arm hold|commands`, 64 KB, 5 seeds a cell, the
binaries of 02a8bfcc and 8fa0ebd3).** The provisional controller delivered every call in all 32
cells (160 calls) and beat the held rung in every cell, its 95 % interval clear of hold's wherever
the held rung was not already the best. Stationary, from rung 4: AWGN 10/15/20 dB 1848/2363/2605 bps
against 732; Good 10/20/25 875/2067/2557 against 622-732; Moderate 15/25 1342/2452 against 728. From
rung 13, where hold delivered nothing below 25 dB, it dropped to a working rung every time (AWGN 20:
3663; Good 25: 3201 against hold's 2194). Slow fades (3 dB, 60 s), from rung 4: AWGN 10/15
1528/2141, Good 10/20 983/2045, Good 15 at 6 dB 1227; a two-minute 20 -> 0 -> 20 dB dip, AWGN 1522
and Good 1305 against 624-634. The one-rung-per-turn climb, not the policy, is what limits a 64 KB
file (AWGN 20 dB: 2605 from rung 4, 3663 from 13): S6's connect pick is the remedy. Whether climbs
fail and repeat (the bound and C_retry) is read from each call's climbs in `calls.csv` (failed and
repeated climbs from the receiver's settled bursts, tools.md); the acceptance A/B then runs on
76101-78000.

**S5a** starts with m_r = 0, measured C_sr and H, the 95% lower-bound climb
and the positive-surplus drop. Compare it against a fixed rung before fitting
margins. **S5b** trials c0, c1 and c2 against S5a one at a time, retaining each
only for better calibration on unseen calls. Repeat the goodput comparison for
any retained change. Use disjoint calls for selection and each final check.

* At frame level check flat-channel identity, the 50% and 10% anchors, erased bins,
  clipping saturation, wrong-shape reads and missing evidence. Report reliability
  by probability bin, log loss, rejected readings and sample counts by source,
  target, filter and channel. Compare the carrier model with and without the EVM
  correction. A better fit alone does not establish better goodput.
* In two production engines compare A, the same link holding its initial OFDM rung,
  with B, the proposed receiver commands. Use separate builds. Hold the connect
  pick, peak, geometry, file, station delays and channel settings fixed. Include
  a one-window job, a sustained transfer, a step down and recovery. Record every
  request, descriptor settlement, re-cut, lost turn and newly acknowledged byte
  range off the real-time path. Show where the decision changed the outcome.
* Run the SPEC matrix on AWGN, Good, Moderate and Poor, −12 through +25 dB,
  both bandwidths and at least five independent seeds per cell. Keep tuning seeds
  out. Compare whole-call results once decision times diverge. Report Shannon
  and raw-rung ceilings first, then unique delivered file bits per elapsed second,
  connect time, failures, uncertainty and the worst cell. Count failed calls and
  their airtime. Extend inconclusive cells. Require no regression beyond measured
  noise in any cell. The separate M5 gate is the complete wideband link at or above
  v1 in **every** cell, including crossings. A fixed-rung win cannot certify it.

## The crossing and the connect pick (M5 S6, proposal for review)

The link already carries a crossing: the ACK's rung field names any rung, the sender cuts each
burst at its own rung's waveform, and a re-cut makes the change lossless (link.md, Rung changes and
crossings). What is missing is the decision: each controller sees only its own side's rungs
(`decodeOdds` is 0 for an OFDM target, `OfdmController` ranks rungs 4-13). S6 lets each side see
the rung across the boundary, through the same curves and shifts it already reads by, and lets a
call start at a measured rung.

### One comparison across the ladder

- **Goodput in file bytes per second, for every rung.** Today the robust controller weighs
  `fullRateBps` in bits per second and the OFDM controller file bytes per second (Codex on #328).
  The engine normalizes all 13 rungs once at its boundary, file bytes per second of channel time
  with the call's directional deaf-afters. Both controllers and the connect pick share the
  same table (`rate::LadderRate`, kRungs order, `ladderIndex`). The engine checks the table
  against the physical turn lengths at rungs 3 and 4.
- **The rung across the boundary is a neighbour.** The robust controller's "one above" from
  rung 3 is rung 4; the OFDM controller's "every rung below" from any OFDM rung includes rungs 1-3.
  No new controller and no new rule: each keeps its own hysteresis (robust: up only on a burst that
  carried, the 1, 2, 4 .. 16-burst wait after a failed up step, down on two looks; OFDM: the
  surplus rule with C and H, a drop on positive surplus). A crossing up is a climb and pays the
  robust side's up rules plus the OFDM side's anchor (the first OFDM burst after a crossing up
  carries it, link.md); a crossing down is a drop.
- **The odds across.** A frame's carrier SNR moved onto the target's scale, read on the target's
  carrier curve, exactly as between the robust modems (Carrying a reading over):
  - Down, from an OFDM member read at rung s to rung r <= 3: the member's carrier SNR (rx's
    `FrameEvidence`, the LTS reading; `OfdmSlot` carries it as an optional) + `shift(OFDM s,
    modem(r))` on r's carrier curve: a rung's held clip and limit set where its LTS reads against
    the PEP, so every OFDM rung has its own shift. The odds come from the same members the OFDM
    side weighs, announced erasures kept at 0. A member without a carrier SNR casts no vote across,
    never 0 dB and never a failure: the meter reads none on a heard pair below its resolution (rx.md,
    What the LTS meter reads; two in three members at -10 dB AWGN, where spread decodes every
    frame), which says nothing about a robust rung (S6 amendment 4). A burst with no carrier
    reading adds no robust evidence: alone it never drops, and in the window it counts 0 at the
    robust rungs, so a vote earlier in the window still stands. One reading among a burst of nones
    carries the burst's robust odds: a dead OFDM burst drops on it, the right move when nothing
    OFDM carries.
  - Up, from a robust frame to rung 4: its carrier SNR + `shift(modem, OFDM)` on rung 4's carrier
    curve, a new curve fitted as the robust ones are (pooled over the four channels, uniform prior).
    A pair without a carrier shift reads the frame's chirp instead, the one every robust frame is
    found by: its channel SNR + the chirp's shift onto the target's scale (`kChirpShiftDb`, the
    connect pick's), so a spread frame reads every OFDM rung, spread's own carrier SNR saturating
    with the channel's. An OFDM member has no chirp.
  - The OFDM side's own rungs keep their per-carrier reduction (`OfdmReducer`); only the
    crossing reads an aggregate carrier SNR, because the robust frame has no per-carrier
    information to give.
- **A call has no type.** The side (robust or OFDM) is the current rung's, wherever it is
  needed: the sender's floor is rung 1 on every call, any catalog rung is obeyable, and the
  sender's own walk down after unheard windows crosses the boundary and goes on down: one OFDM
  rung after two, rung 3 after two more (link.md, Timeouts and failure). One rung at a time, with
  every ACK lost, could not reach the boundary from a high rung (Codex at b971422a; "20 windows
  from 13" ignored the cap): each step-down is a re-cut (another capacity), and link opens at most
  four unconfirmed generations, the start and three re-cuts (link.md, The span stays under 64). A
  sender starting at 7 or above stops at its start less three (13 -> 12 -> 11 -> 10, 9 refused at
  window 8) and keeps that rung until an ACK confirms or the sends limit ends the call. Now a start
  at 4 keys 3 on turn 3 and any higher start on turn 5. The lost-ACK study reports the calls that
  never crossed, and why, apart from the turns to a successful crossing (v1 crossed in one round).
  The last legal re-cut goes to rung 3 as well.
- **Both controllers live for the whole call.** The receiver's active controller is the settled
  rung's side; a descriptor or robust frame settling a rung of the other side switches the active
  one. Only the newly active side's window resets (the other side's readings are of another
  waveform's shape); its waits and back-off are kept.
- **A crossing up that does not hold is a failed climb.** A drop back across the boundary before
  the OFDM side has held a full window of its own (4 settled bursts, the entering one first, the
  span its ranking needs) doubles rung 4's wait on the robust side, even though the bursts at 4
  carried: the next 1, 2, 4 .. 16 robust bursts settled, the return burst first, may not cross
  again. Holding that window with an accepted DATA member in it clears the wait; four bursts
  without one do not.
- **A crossing that never settles fails too** (Codex on #328): its two OFDM bursts lost whole,
  probation steps the sender back, and no OFDM rung ever settles. The engine tracks the pending
  crossing until the next proof. Hearing only the flipped chirp can make link request the
  previous rung even though the receiver has no proof and sends no ACK. The attempt stays
  pending. If a robust burst settles first, the engine calls `crossingFailed()` once and
  retires the command. The return burst counts toward the wait before retrying. A lost ACK
  the sender never heard counts the same. If an OFDM burst settles first, its trial starts
  at that proof. Tests:
  a lost command, a refused re-cut, a lost descriptor with a valid member, a burst lost whole, a
  lost reverse ACK. Without it the boundary can cycle: the robust side reads rung 4
  on an aggregate carrier SNR, the OFDM side drops on its per-carrier reduction, and each lap costs
  an anchor and a re-cut.

### Measured values (tuning, not a decision)

- **The shifts** `shift(OFDM, spread)`, `shift(OFDM, DQPSK)` and back: `rate_curves.py shift` on
  paired frames, robust_fer's and ofdm_fer's at the same seeds, channels and SNRs (one chirp and
  fading per seed, as the robust pairs), weighted where the target decides, the four channels'
  mean.
- **Rung 4's carrier curve**, and rungs 5-13's for the connect pick: `rate_curves.py fit` on
  ofdm_fer's frames over the robust curves' grid. Down shifts from every OFDM rung (a drop can
  leave any of them), each direction fitted on its own (weighted where its target decides, so a
  pair's two directions need not cancel). A four-channel mean with a channel missing (no weight
  where its target decides) is refused, each pair's coverage printed. The connect pick's shifts
  from the Connect's chirp onto every rung's scale, the same way (`shift` with spread's frames read
  by their chirp, `kChirpShiftDb`).
- **Checked before use**: `rate_curves.py predict --by carrier` across the boundary both ways and
  `predict --by chirp` from spread to every rung, each channel's predicted odds against the
  decoded share within its Wilson interval (as the robust pairs, Validation); a pair that reads
  over or under is reported, not hidden.
- **Measured** (docs/study/s6_curves/RESULTS.md, amendments 3 and 4): DQPSK to rung 4 and every
  OFDM rung to spread pass by carrier SNR; OFDM to DQPSK does not (DQPSK's decodes begin inside one
  LTS pair's resolution), nor spread to rung 4 (spread's carrier SNR saturates). Spread reads the
  OFDM rungs by its chirp instead, which passes at every rung; OFDM to DQPSK has no odds, so a
  drop lands on spread and the robust controller climbs. A spread frame in the robust window reads
  rung 4 at its chirp's odds; the crossing waits until rung 4's worth beats rung 3's, both with
  failed copies joined, and probation answers a crossing that fails.

### The connect pick

- **The receiver of the data picks.** Both call lengths use the request's chirp SNR
  (`channel_snr_db`, the chirp's power over the floor measured before it). The request is
  Connect on a full call and ShortConnect (frame 3) on a short one. For each rung 1-13 the
  pick reads that SNR + `chirpShift(modem(r))` on r's carrier curve and takes the rung with the
  most expected goodput (full rate over the sends a frame takes, two joined copies read 3 dB up). On the S6 AWGN fit set, the difference
  between spread's carrier SNR and channel SNR ran +17.4 dB at -10 dB, +9.7 at 16 and -4.1
  at 30. Distortion of the despread symbols kept that reading from distinguishing 12 dB from
  30. The chirp's per-point mean followed the channel within 0.3 dB from -10 to 30
  (docs/study/s6_curves, the amendment). The answer repeats the same choice throughout setup.
  The controllers adapt it once DATA arrives.
- **Checked end to end in the deferred acceptance** (docs/study/s5a; the user's decision: no
  campaign of its own): calls from the pick against calls from a robust start on the held-out
  seeds, by channel and SNR, short and long files, with fading through the ACK delay, the peak-
  limited TX and filters: the pick's first-turn misses, completion and goodput. A within-channel
  fit cannot show a prediction made one Connect earlier holds.
- **Carried in the reply.** Session's `connectRung` applies the caller's waveform mask
  and gives precedence to the caller's forced rung, then the answerer's configured rung
  (session.md, The connect pick). The receiver names the selection in ConnectAck or
  ShortConnectAck (frame 4).
- `rate::connectPick(connect_chirp_snr_db, full_rate) -> std::optional<RungCode>` handles
  the automatic choice. The shifts are `kChirpShiftDb`, one per carrier scale. Without a
  finite reading it returns no choice and session falls back to the most robust offered rung.
  The OFDM entries use the catalog's OFDM index for membership. A compile-time test
  checks the scale's modulation and code against the catalog and requires no OFDM
  identity for every other byte value.
- `rate::connectOdds(connect_chirp_snr_db, rung) -> std::optional<double>`: the one member's
  decode odds the pick weighs, for a rung on its own. A payload that fits one burst is picked on
  these, not on full rate: every wideband OFDM member is the same air, so the rungs that carry it
  in one burst differ in their losses and copies, not their rate. Session composes the pick:
  link's delivery cost over those rungs with p = 1 - odds, compared with delivering the whole
  stream at the full-rate pick (link.md, The first rung). The sender chooses copies with its own
  prior. The answerer uses its chirp reading to price the resulting burst.

### Dual listen (rx)

- The chirp's order separates one crossing: rx arms the OFDM burst only for a chirp of the OFDM
  expectation's order and reads any other robust (`RobustReceiver::armBurst`), and link flips the
  mark at every change touching a robust rung, so a crossing either way, and the step-down from 4
  to 3, arrive under the other order. Two flips do not (win dev and Codex on #328): after 4 -> 3 -> 2
  with 3 unheard, rung 2's burst comes back in the anchor's order. Under an OFDM anchor rx therefore
  also reads the chirp's own frame as each robust DATA shape the expectation lists, once the
  descriptor is lost (#332, rx.md, Robust bursts in the OFDM order): a heard OFDM burst, a returning
  4 included, pays nothing, and a robust CRC wins as a control's does. The engine lists every
  robust data rung on every call; its test loses both rung-3 turns and hears rung 2 (one ACK at 2).
- That robust burst with its first member lost as well (Codex's reproduction on #332: neither
  waveform's identity carrier heard, read as the OFDM burst with every member failed, one more turn
  lost) is read on both hypotheses (#333, rx.md, Robust bursts in the OFDM order): the robust burst
  the chirp's order names (link names the step-down rung there) beside the anchor's members, the
  first member of either that decodes deciding; the anchor's events wait for the robust burst's
  places until one does. Its members are evidence; staged, not delivered, until their epoch's
  origin is proven (link).

### Owners and order

- **Mac (rate, rx, tools):** the shift and curve measurement, `decodeOdds` across the boundary,
  each controller's neighbour across it, `connectPick`, transfer_sweep `--rung auto`
  (the pick) and the crossing cells in the S5a plan.
- **Windows (engine, link, session):** `DataReceiver` owning both controllers with an active
  side and the failed-climb carry-over, `DataSender` with no call-type floor (rung 1) and any
  catalog rung obeyable, probation (two missing ACKs after a crossing up step back), `RungCommander`'s mark and parity at a crossing (the mark flips at a change touching a
  robust rung, already the rule), the pick in ConnectAck in place of `CallSettings::data_rung`.
  The anchor after a crossing up is written and tested as a trace fact now; every OFDM burst
  carries the anchor until S7, so it bites from S7.
- Tests before a station changes: a crossing down and back on a level step, a lost crossing
  command, lost first OFDM bursts after a crossing up (probation), a pick lost in the ConnectAck,
  and on a stationary channel clearly on one side of the boundary at most one crossing per call
  (near it, no more tries than the robust back-off allows).
