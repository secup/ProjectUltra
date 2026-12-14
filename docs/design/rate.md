# rate

## Purpose

The rate controller (SPEC, Rate control): the receiver picks the rung from its own frames and
commands it in its ACK (link's `RungCommander`). This first part covers the robust rungs inside a
call: 16-FSK R1/4 (code 1), 16-FSK R1/2 (2) and DQPSK R1/4 (3). The connect pick and the crossing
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
modulation. Across modulations, the soft bits of one say nothing about the other's detector. The
frame's carrier SNR (rx's, per used FFT bin) carries it over through both waveforms' carrier SNR
at one channel SNR.

Each frame counts once for each rung. A burst is one look at a fading channel, so the controller
weighs the last two bursts' frames (`kWindowBursts`).

## The curves

Measured through `rx::RobustReceiver` (a scratch probe, to become a tool: Open). Data frames
(480 information bits) were sent on `sim::Air` with peak control, 90 frames per point on AWGN and
ITU Good, Moderate and Poor, from below each rung's floor to all-decoded. Each curve is a
logistic fit, P = 1 / (1 + e^(-(x - x50) / width)).

| Rung | Bit information x50 / width (pooled) | Per channel x50 | Carrier SNR x50 / width (worst channel) |
| --- | --- | --- | --- |
| 1, 16-FSK R1/4 | 0.304 / 0.014 | 0.300-0.307 | 5.48 / 0.30 dB |
| 2, 16-FSK R1/2 | 0.545 / 0.024 | 0.532-0.565 | 8.85 / 0.50 dB |
| 3, DQPSK R1/4 | 0.332 / 0.014 | 0.328-0.336 | 2.65 / 0.25 dB |

- **Bit information collapses the channels.** The four channels agree to within 0.03 of each
  rung's x50, and each x50 lies above the code's rate, as it must. In carrier SNR they do not:
  fading moves a frame's threshold by dB. So a carrier SNR reading takes the worst channel's
  curve, which is safe for every channel.
- **Predicted 1 to 2 from rung-1 frames' bit information**, against rung-2 frames sent on the same
  channels: within 0.1 of the measured decode rate at every point on every channel.
- **Carrier over channel SNR, AWGN** (`carrierOverChannelDb`):
  - 16-FSK: 17.2 dB. One tone holds the whole peak power in one bin.
  - DQPSK: 5.56 dB. Its peak is split over 8 carriers, and its average sits under the peak after
    peak control.
  - These hold at one TX model (`sim::Air`'s peak control). A different peak control moves them,
    so tx should derive them from its own levels (Open).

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
  - Same modulation reads the information curve, whatever the carrier SNR. Another modulation
    reads the carrier SNR through both offsets, both ways, and none without a carrier reading.
  - Every curve rises from under 1 % to over 99 % within 5 widths. Every information threshold
    lies above its code rate. Only the robust rungs have curves.
- `tests/rate/test_robust_rate.cpp`:
  - Goodput is the full rate times the mean odds.
  - A strong channel climbs one rung a burst and stays on top.
  - No up step without a carried frame. An empty burst keeps the rung.
  - A failing channel goes down on its second look.
  - A deep fade that leaves only rung 1 usable (DQPSK frames at -4.64 dB carrier: 16-FSK R1/4
    0.99, R1/2 0.02) goes from rung 3 to rung 1 at once.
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
- **The probe as a tool.** The curves' measurement belongs in `tools/` so anyone can reproduce
  it, on every channel and after any phy change.
- **Calibration on fading.** DPSK's soft bits are overconfident on fading (phy.md, Open), so
  their bit information over-reads there. The per-channel x50s still agree within 0.03, but a
  calibrated LLR would let the curves be derived rather than fitted.
- **M5:** the crossing to OFDM using the measured per-cell information.
