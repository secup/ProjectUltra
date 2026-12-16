# rate

## Purpose

The rate controller (SPEC, Rate control): the receiver picks the rung from its own frames and
commands it in its ACK (link's `RungCommander`). This first part covers the robust rungs inside a
call: the spread modem R3/14 (code 1), 16-FSK R1/2 (2) and DQPSK R1/4 (3). The connect pick and the crossing
to OFDM (M5) come later (Open).

## Interface

- `phy::bitInformation(llrs)` (phy/soft_bits.hpp): the soft bits' mean information per coded bit,
  1 - H_b(1 / (1 + e^|L|)), in bits. rx fills `FrameEvidence::bit_information` from a frame's soft
  bits as first read, before decoding, decoded or not (a join's frame keeps its own reception's).
- `rate/decode_odds.hpp`:
  - `FrameReading {rung, bit_information, carrier_snr_db, decoded}` and `readingOf(event, rung)`:
    a reading only of an event read as `rung`'s data shape. The engine passes the robust rung of
    the burst's settled shape, the shape its events carry (`DataReceiver::close`, engine.md, the
    receiver's turn), not the rung the chirp's mark names: a burst marked for 16-FSK whose members
    decode as DQPSK is read, and weighed, at the DQPSK rung. The mark keeps its part in timing and
    recovery (the burst's end, the ACK's place). Another shape's event, a control frame or a frame
    read at another modulation, gives none: its measurements are not the rung's, and its decode
    carried nothing at the rung (Codex on #144). rx reports a frame every shape refused as the
    named burst's shape.
  - `decodeOdds(frame, target)`: the chance the frame would have decoded at `target`
    (Prediction). Both rungs must be robust: any other pair (an OFDM reading, an OFDM target, a
    code no rung has) has odds 0 in every build (Codex on 8563f647: an OFDM QPSK reading carried
    to 16-FSK through no offset read as all but certain).
  - `kRobustCurves`: each robust rung's decode curve in bit information and in carrier SNR.
  - `carrierOverChannelDb(modulation)`: the modulation's row of `kCarrierOverChannelDb`, a table in
    phy's robust-modem order (`phy::kRobustModulations`, `robustModemRow`), or none: DBPSK (control
    frames only, no data rung) and every OFDM modulation (no robust row) have no offset, never a
    default, and a pair without one has odds 0.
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
modulation. No two robust rungs share one (spread, 16-FSK, DQPSK), so the information reads a
frame's own rung only. Across modulations, the soft bits of one say nothing about the other's
detector. The frame's carrier SNR (rx's, per used FFT bin) carries it over through both
waveforms' carrier SNR at one channel SNR.

Each frame counts once for each rung. A burst is one look at a fading channel, so the controller
weighs the last two bursts' frames (`kWindowBursts`).

## The curves

Measured with `tools/robust_fer` and fitted by `tools/robust_fer/rate_curves.py` (tools.md,
robust_fer): data frames (480 information bits) through a station's `rx::RobustReceiver` and read
budget (decode_bound 18144 and each modem's row, `--read-budget`), 90 frames per point on AWGN and
ITU Good, Moderate and Poor, from below each rung's floor to all-decoded, dial 7.3 Hz. Each curve
is a logistic fit, P = 1 / (1 + e^(-(x - x50) / width)), by maximum likelihood on every frame with
a reading; the intervals are whole-seed bootstraps (95 %).

| Rung | Bit information x50 / width (pooled) | Per channel x50: AWGN, Good, Moderate, Poor | Carrier SNR x50 / width (worst channel) |
| --- | --- | --- | --- |
| 1, spread R3/14 | 0.260 (0.254-0.266) / 0.024 | 0.273, 0.252, 0.236, 0.197 | 2.83 (2.36-3.26) / 0.75 dB, Moderate |
| 2, 16-FSK R1/2 | 0.500 (0.493-0.506) / 0.022 | 0.475, 0.504, 0.519, 0.505 | 8.27 (8.12-8.40) / 0.24 dB, Poor |
| 3, DQPSK R1/4 | 0.336 (0.330-0.341) / 0.016 | 0.333, 0.337, 0.334, 0.341 | 3.00 (2.85-3.12) / 0.26 dB, Poor |

- **Bit information collapses the channels for 16-FSK and DQPSK** (within 0.044 and 0.008 of each
  other), **not for spread** (0.197-0.273): its frames decode on fading with less information as
  first read (Open). In carrier SNR no rung's channels agree: fading moves a frame's threshold by
  dB, so a carrier SNR reading takes the worst channel's curve, safe for every channel.
- **No x50 is held above its code's rate.** The information is the soft bits' as first read, and a
  station's passes (rx.md, Decode: iterative demapping) decode on more than that read carries:
  16-FSK R1/2 decodes half its frames at 0.500 bits (0.475 on AWGN), spread's Poor frames at
  0.197 against its rate 3/14. One read alone keeps the coding theorem's order (Calibration).
- **Carrier over channel SNR, AWGN** (`kCarrierOverChannelDb`, the mean of every AWGN frame's
  carrier SNR less its channel SNR; the mean at each SNR stays within 0.01 dB of it for 16-FSK and
  DQPSK, and within 0.1 dB for spread from -17.5 dB up, 0.24 dB high at -18 dB where 68 of 90
  chirps were found):
  - 16-FSK: 17.41 dB (17.32-17.49), from rung 2's frames. One tone holds the whole peak power in
    one bin, whose ideal is 18.06 dB (10 log10(3000 x 1024 / 48000)); peak control keeps it 0.65
    dB under.
  - Spread: 17.42 dB (16.99-17.81). Constant envelope at the PEP, read on 16-FSK's bin: 16-FSK's
    level within 0.01 dB. Its carrier SNR scatters from frame to frame on AWGN (a standard
    deviation of 1.4-2.5 dB from -18 to -15 dB, against 0.2-0.7 for 16-FSK and DQPSK), hence the
    wide interval and its AWGN carrier curve's width (2.45 dB; 0.75-1.03 on fading, where the fade
    and not the reading sets the spread).
  - DQPSK: 5.88 dB (5.84-5.93), at its clip 1.2 (tx.md). Its peak is split over 8 carriers, and its
    average sits under the peak.
  - DBPSK: none. It carries control frames only; the connect pick (Open) measures its own.
  - These hold at one TX model (`sim::Air`'s peak control). A different peak control moves them,
    so tx should derive them from its own levels (Open).
- **Measured** on `robust_fer` built from origin/v2-engine-robust-cost-table 0d69ac42 with
  v2-rung1-spread's a2ae9645 and 4bf2a79b and this change's readings (macOS, Release), seeds
  69101-69190, each job:

  ```
  robust_fer --rung R --fading C --snr-db GRID --frames 90 --seed 69101 --jobs 2
             --read-budget 18144:READ:PASS --outcomes station_rR_C.csv --tx-label station
  rate_curves.py fit station_r*.csv
  ```

  GRID: spread AWGN -18 to -15 by 0.5, fading -18 to -6 by 2; 16-FSK R1/2 AWGN -14 to -8 by 1,
  fading -14 to 0 by 2; DQPSK R1/4 AWGN -6 to -1 by 1, fading -6 to 6 by 2. READ:PASS is the
  modem's row (16-FSK and DQPSK 3541:339, spread 13838:785).

### Calibration of the tool

- **The old probe's own data** (2026-12-12, 6820 frames, the single decode), refitted by
  `rate_curves.py`, gives the table this one replaces within 0.03 of every entry: 16-FSK R1/4 0.304 /
  0.014 and 5.45 / 0.30 dB, R1/2 0.545 / 0.024 and 8.85 / 0.48 dB, DQPSK 0.332 / 0.013 and 2.66 /
  0.24 dB. Its offsets were not its data's: 16-FSK's frames read 17.35-17.37 dB (the table said
  17.2), DQPSK's 5.51 (5.56).
- **One read, measured again** (`--read-budget 7082:3541:7083`: two reads and no pass, the single
  decode): 16-FSK R1/2 0.557 (0.550-0.564) / 0.022 and 8.91 (8.69-9.14) / 0.50 dB, offset 17.41,
  each interval overlapping the old fit's. DQPSK R1/4's information curve agrees (0.338 against
  0.332); its carrier curve and offset both moved up 0.36 and 0.37 dB with its clip (1.3 to 1.2,
  tx.md), leaving its channel-SNR threshold where it was (2.66 - 5.51 = 3.02 - 5.88 = -2.86 dB).
- **The passes**: 16-FSK R1/2's x50 falls 0.057 bits with them, its AWGN carrier x50 0.57 dB (rx.md
  measured about 0.5 dB at the AWGN 50 % point); DQPSK's moves under 0.01 bits and 0.06 dB.

### Validation: predicting one rung from another

On held-out seeds 69201-69290 (the curves' are 69101-69190), the same binary and budgets: spread
on AWGN -18 to -15 by 0.5 and -14 to -8 by 1, on fading -18 to 0 by 2; 16-FSK R1/2 on its grid;
DQPSK R1/4 on spread's lower one (AWGN -18 to -15, fading -18 to -6):

```
rate_curves.py predict --by carrier --from 1/station --to 2/station --fit FIT_FILES HELD_OUT_FILES
```

At each channel and SNR, the mean odds rate gives the source's frames that have a reading, against
the target's decoded share on the same seeds (the same chirp and fading from the burst's start, the
target's frame over its own span). Each cell is predicted / decoded; "over" marks a prediction
above the decoded share's 95 % Wilson interval.

Spread's frames predicting 16-FSK R1/2 (1 to 2, the climb):

| SNR dB | AWGN | Good | Moderate | Poor |
| ---: | --- | --- | --- | --- |
| -14 | 0.00 / 0.00 | 0.00 / 0.03 | 0.00 / 0.00 | 0.02 / 0.00 |
| -12 | 0.00 / 0.01 | 0.07 / 0.12 | 0.02 / 0.03 | 0.03 / 0.01 |
| -11 | 0.02 / 0.87 | | | |
| -10 | 0.16 / 1.00 | 0.28 / 0.28 | 0.32 / 0.26 | 0.35 / 0.11 over |
| -9 | 0.59 / 1.00 | | | |
| -8 | 0.96 / 1.00 | 0.58 / 0.69 | 0.81 / 0.67 over | 0.94 / 0.67 over |
| -6 | | 0.82 / 0.84 | 0.99 / 0.96 over | 1.00 / 0.99 over |
| -4 | | 0.98 / 0.94 over | 1.00 / 0.99 over | 1.00 / 1.00 |
| -2 | | 0.99 / 0.97 over | 1.00 / 1.00 | 1.00 / 1.00 |

DQPSK's frames predicting spread (3 to 1, the deep fade):

| SNR dB | AWGN | Good | Moderate | Poor |
| ---: | --- | --- | --- | --- |
| -18 | 0.12 / 0.00 over | 0.20 / 0.09 | 0.12 / 0.00 | 0.14 / 0.00 |
| -17.5 | 0.14 / 0.00 over | | | |
| -17 | 0.17 / 0.07 over | | | |
| -16.5 | 0.21 / 0.28 | | | |
| -16 | 0.26 / 0.76 | 0.32 / 0.23 | 0.23 / 0.10 over | 0.28 / 0.00 over |
| -15.5 | 0.33 / 0.99 | | | |
| -15 | 0.41 / 1.00 | | | |
| -14 | | 0.56 / 0.47 | 0.51 / 0.57 | 0.52 / 0.72 |
| -12 | | 0.75 / 0.77 | 0.76 / 0.92 | 0.78 / 0.99 |
| -10 | | 0.87 / 0.95 | 0.93 / 1.00 | 0.96 / 1.00 |

- **1 to 2 over-predicts on multipath**: by 0.26 on Poor at -8 dB and 0.25 at -10, 0.15 on
  Moderate at -8, at most 0.04 elsewhere; never on AWGN, where the worst channel's curve reads
  low (0.02 against 0.87 at -11 dB: the climb waits for -8 dB). On the same seeds spread's carrier
  SNR reads above 16-FSK's own reading through the two offsets: 1.0-1.1 dB on Poor and 0.2-0.6 on
  Moderate from -12 to -8 dB, 0.04 on AWGN, while 16-FSK's and DQPSK's agree within 0.42 dB on
  every channel. The spread receiver gathers the paths' power that a 16-FSK tone does not, a gain the
  AWGN offsets cannot see (Open). A climb pays when rung 2 decodes over half its frames (it
  doubles the rate): on Poor and Moderate the prediction and the decoded share both cross 0.5
  between -10 and -8 dB.
- **3 to 1 over-predicts only where spread decodes 10 % or less** (AWGN -18 to -17 dB by up to
  0.15, Moderate and Poor at -16 dB by 0.14 and 0.28) and reads low above (AWGN -16 to -15 dB by
  0.5-0.66). Spread's carrier curve is fitted on its own scattered reading, flatter than its
  decodes against DQPSK's steady one. Rung 1 is the bottom: an over-read there moves no decision,
  and the reading still sends a fade from rung 3 to rung 1 when rungs 2 and 3 read dead.
- **The other pairs never over-predict**: 2 to 1 (reads low by up to 0.33, AWGN -14 dB), 3 to 2
  and 2 to 3 (within 0.15, fading -14 to -6 dB, where their grids meet).
- **A rung's own odds** (`--by information`, a rung's frames at their own rung): 16-FSK R1/2 and
  DQPSK R1/4 within 0.11 at every point (over once, 16-FSK on Good at -10 dB by 0.11) but 16-FSK
  on AWGN at -11 dB (0.30 low). Spread's pooled curve reads AWGN high at its floor (0.10-0.27 over
  from -18 to -16.5 dB, where 0-28 % decode) and Poor low at -14 dB (0.31): its channels disagree
  (Open). At the bottom rung neither moves a decision.

## The controller

- **Up one rung, down as far as the readings say.** The receiver wants the rung with the most
  expected goodput (full rate times the mean decode odds over the window) among its own rung,
  every rung below, and the one above. Up never skips, so each climb is checked by the frames it
  brings before the next. Down goes straight to the best rung below (Codex on this branch): a fade
  that leaves only the bottom rung usable would otherwise cost a dead burst per rung on the way.
- **Up only on a burst that carried.** A step up needs a decoded frame at the burst's own rung.
  Readings from a burst that carried nothing may be misreadings: a lost chirp, or a frame read as
  the wrong shape.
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

## Tests

- `tests/phy/test_bit_information.cpp`: certain bits read 1 bit, erased bits 0, and huge LLRs do
  not overflow. For calibrated BPSK LLRs at -3, 0 and 3 dB, the information read from |L| alone
  equals the information about the bits sent, within 0.005. Overconfident LLRs (times 3) read
  more than they carry.
- `tests/rate/test_decode_odds.cpp`:
  - A reading is its event's evidence at the marked shape, decoded or not; another rung's shape
    or a control code gives none.
  - A frame's own rung reads the information curve, whatever the carrier SNR: spread at 0.260
    bits and 16-FSK R1/2 at 0.500 decode half the time. Every other robust rung reads the carrier
    SNR through both offsets, every ordered pair, and none without a carrier reading.
  - Every robust rung's modulation has an offset; DBPSK and every OFDM modulation have none.
  - Every curve rises from under 1 % to over 99 % within 5 widths. Only the robust rungs have
    curves. No x50 is held above its code's rate: the information is the first read's, and a
    station's passes decode on more (The curves).
- `tests/rate/test_robust_rate.cpp`:
  - Goodput is the full rate times the mean odds: spread frames at 10 dB carrier give 16-FSK
    R1/2 its full rate.
  - A strong channel climbs one rung a burst and stays on top.
  - A long clean run of spread frames on AWGN at -8 dB (the readings measured there) wants rung
    2 on its first burst and holds it for 20 bursts; DQPSK is dead there.
  - No up step without a carried frame. An empty burst keeps the rung.
  - A failing channel goes down on its second look.
  - A deep fade that leaves only rung 1 usable (DQPSK frames at -4.64 dB carrier: spread R3/14
    0.996, 16-FSK R1/2 0.003) goes from rung 3 to rung 1 at once.
  - An overrated rung is tried less and less often: under 1 in 7 of 400 bursts, with the gaps
    between tries never shrinking until the wait is 16.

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

- **The offsets from tx.** `carrierOverChannelDb` should come from tx's own levels (PEP, peak
  control, carriers) rather than a measurement at one TX model.
- **The connect pick.** The rung a call starts at, from the Connect's own readings: the same
  curves read at the Connect's modulation.
- **Spread's multipath gain in its carrier SNR.** Through the AWGN offsets, spread's reading
  lands 1.0-1.1 dB above 16-FSK's own on Poor and 0.2-0.6 dB on Moderate (Validation), so the
  climb from rung 1 over-predicts there by up to 0.26. Either a pair's offset taken on the channel
  where the source reads highest against the target (safe on every channel, as the worst
  channel's curve is), or a curve per ordered pair fitted on paired seeds (the target's decodes
  against the source's reading, which also carries the source reading's scatter).
- **Spread's information on fading.** The spread modem's frames decode on fading with less bit
  information as first read than on AWGN (x50 0.273 on AWGN, 0.197 on Poor, under the code's rate
  3/14), so its pooled curve misreads rung 1's own odds by channel (The curves). An information
  read that the decoder's own gain does not outrun would collapse the channels again.
- **Calibration on fading.** DPSK's soft bits are overconfident on fading (phy.md, Open), so
  their bit information over-reads there. The per-channel x50s still agree within 0.03, but a
  calibrated LLR would let the curves be derived rather than fitted.
- **M5:** the crossing to OFDM using the measured per-cell information.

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
  in its settings: absent, the call holds its first rung; there are no defaults in src. Pure: no allocation after construction, no clock.
- **Per second.** U_r = R_r x mean p_r in bytes per second, H and C_sr in seconds, the bound in
  seconds of the larger of the two rates compared (a near-zero incumbent does not shrink it).
  On wideband OFDM today every rung's member is 53 symbols and
  W = 13, so every rung's turn is the same (`anOfdmRungsBurstIsTxsLayout`) and this ranks exactly
  as bytes per turn; per second stays right if turns ever differ (another geometry, a mixed
  comparison).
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
- **A failed climb.** The first decoded descriptor naming a climbed-to rung, on a burst with no
  accepted member (no usable evidence included), is a failed climb: the window restarts from that
  burst, and the next climb to that rung needs a full fresh eligibility and pays `retry_up_s`, the
  cost measured conditional on a failed attempt, instead of `up_s`. A success at the rung clears
  it.
- **Per burst.** Each slot's x_r = `OfdmReducer::equivalent(information, r)`; p_r from the two
  anchors a_r, b_r with m_r = 0 (rung 4's third anchor stays out until tested on fresh calls).
  `CurveLimit::Invalid` drops the slot from the burst (missing evidence: a burst with none adds
  nothing, so no climb); `Low` and `High` use the bounded x. A member the decoded descriptor
  announced and rx never reported counts p = 0 at every rung: no reading, no delivery (dropping it
  would bias p up exactly when deep fades take whole members). The burst's p_r is its slots'
  mean.
  The anchors move from `tests/ofdm_awgn_thresholds.hpp` into `rate` (both geometries, 50 % and
  10 %), the tests reading the same copy.
- **Window.** The last `kOfdmWindowBursts` = 4 contributing bursts, equal weights, kept across rung
  changes (x_r already translates a burst read at s to every r). U_r = R_r x mean p_r. A climb whose
  first burst at the new rung carried no accepted member is a failed climb: the window restarts
  from that burst ("fresh settled evidence").
- **Choice.** Candidates: hold s, every lower rung, and s + 1 when the burst is eligible (decoded
  descriptor = read rung = s, at least one accepted slot, and the burst itself contributed a valid
  reading: an all-invalid burst never climbs on an older window). Per window burst b, surplus
  S_r,b = H (U_r,b - U_s,b) - C U_r,b with C = C_up or C_down. A drop needs mean S > 0; a climb needs
  mean S - bound[n - 1] x max(U_s, U_r) > 0 over the window's n bursts; an infinite
  entry forbids the climb. The largest qualifying mean surplus
  wins, hold (no wish) on ties. No usable evidence in the window: hold (recovery is link's).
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
  holds (no wish); a strong eligible burst climbs one, never two; a lost descriptor never
  climbs and adds nothing, and settles only where a member was accepted (a drop then a lost
  descriptor read at the new rung measures the next climb from there); a burst without an accepted slot never climbs; an all-invalid burst
  never climbs on an older window; a fade drops below more than one rung at once; an announced
  member rx never reported counts as a failure at every rung; a lost descriptor then a confirmed
  higher rung with no accepted member is a failed climb (the window restarts, the retry cost
  applies); a sender's own step-down settles the lower rung.

### Evidence required for S5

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
