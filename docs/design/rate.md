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
- **M5:** the crossing to OFDM, with per-carrier information (each carrier's SNR through its
  constellation's capacity) on the same principle.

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

There is an interface gap to close before implementation. `FrameEvidence` at
`dd7b56df` supplies bit information and an aggregate LTS carrier SNR. The latter
measures the training symbols. [PHY measurements](phy.md#measurements) and the
[receiver design](rx.md) call for two further readings from the same decode
(accepted attempt, otherwise primary).

* Per occupied carrier, effective DATA signal to interference plus noise ratio
  (SINR, linear), number of coded cells and which were erased. Exclude pilots,
  training and filler. Include the erased coded cells in the denominator.
* Data-cell error vector magnitude (EVM) after gain correction. Retain the
  hard-decision reading on successes as well as failures so the predictor sees
  the same statistic in both cases. The re-encoded CRC-passing reference gives
  an independent check of decision bias. Use its difference from the hard reading
  to validate the meter offline. The CRC result cannot enter a feature used to
  predict that same result. Report EVM SNR as 10 log10 of summed reference
  energy divided by summed squared error over those same cells.

The engine supplies measured transmit powers and turn costs as values. `rate`
uses `base`, `phy` and `rx` only. Prepare tables and fixed-size storage at
configuration time. No allocation, table fitting or logging on the sample path.
A missing measurement carries a validity flag. No energy is zero information.
A missing carrier vector prevents a climb. Neither channel SNR nor the LTS
average substitutes for the missing DATA measurement.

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

   With zero margin it gives 0.5 at a_r and 0.9 at b_r. Only rung 13's b_r
   (16.0003 dB wideband) is held in the tree. Measure 4–12 before fitting
   slopes. Use the same `ofdm_fer` residual-noise configuration, +7.3 Hz dial
   offset, seeds 1001–1400 and 0.1 dB spacing. Expand a bracket until it crosses
   10%, interpolate the straddling points and bootstrap whole seeds. Require
   b_r > a_r and validate the interpolation on new seeds. The earlier CP 96
   table and a slope borrowed from another rung cannot fill a missing point.
   Keep the CP 192, advance 48, spacing 6 measurements separate for 500 Hz.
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

### What a change must earn

For settled rung s consider holding, the next higher rung and every lower OFDM rung.
For a backlogged sender let B_r be W times the engine's frame payload capacity after
header and CRC. T_r is the engine's rendered turn in seconds, including the descriptor,
filter support, reply windows, ACK and both stations' turnaround. The first estimate
is `G_r = B_r × mean(p_r) / T_r`. Average slots within a burst, then weight complete
bursts equally. This estimates steady service with distinct full frames. Validate
it against new bytes acknowledged per elapsed second, including retries. Never infer
an unseen file length, a second delivery from a repeat, or a gain from staging bytes.

Use a measured persistence horizon H in turns and a switching cost C_sr in **turns
at the incumbent's rate**. In matched simulations start at the same window, compare
changing now with already running r, and divide the extra time to acknowledge the
same fresh byte range by T_s. Include partial frames left by re-cutting holes, lost
commands, a failed trial and the turn to return. Charge only the excess over steady
service. Estimate C separately by direction and trial outcome frequency. Measure H
from how many future turns the present ranking predicts on held-out traces, including
SNR steps. Select the observation window and H by next-turn prediction and delivered
bytes on training and validation calls. Freeze them before the gate.

For each change the predicted surplus in bytes is

    H × T_s × (G_r − G_s) − C_sr × T_s × G_s.

For example, a 25% gain takes four turns just to repay a one-turn cost. Use the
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

### Evidence required for S5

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
