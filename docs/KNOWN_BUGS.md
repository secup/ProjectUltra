# Known Bugs

Last updated: 2026-12-11

## Purpose
Track only currently relevant issues that can affect reliability, throughput, or release quality.
Fixed/obsolete historical deep dives belong in `docs/CHANGELOG.md`; a bug fixed or closed moves to
`docs/KNOWN_BUGS_FIXED.md` (newest at the top) with its evidence.

## Active Issues

**Triage 2026-12-06.** Every entry below was checked against the code at 1b899659 (CHANGELOG
"2026-12-06: KNOWN_BUGS triage"). Entries the code has fixed, or whose mechanism was deleted or
replaced, moved to the top of `docs/KNOWN_BUGS_FIXED.md` with the evidence. Each open entry carries an
**UPDATE 2026-12-06** line with its current state and next step; entries marked
**NEEDS MEASUREMENT** list the GUI cases that would settle them. Priorities re-rated on that
evidence are marked "(re-rated 2026-12-06)". Open entries by priority:

| P | entries |
|---|---|
| P1 | none |
| P2 | BUG-FADING-CLASS-LATCHED-AT-CONNECT, BUG-OFDM-Z-HIGH-SNR-FLOOR, BUG-FADING-INDEX-IF-FILTER, BUG-FADING-THETA-TAIL-BIASED, BUG-TURN-TOKEN-LOST-IN-FADES, BUG-CLOSE-LOST-IN-LONG-FADE (TNC list), BUG-SNR-BLIND-TO-CRASHES, BUG-NARROW-CONNECT-PICK-SCATTER, BUG-COHERENCE-THRESHOLD-PLATFORM-BROKEN |
| P3 | every other entry below |
| P4 | "Anchor age ignores light-LTS singletons" (TNC list), BUG-MEASURE-ACK-FER-SESSION-CONFIGS, BUG-ESCAPE-MODECHANGE-ON-HEARD-LINK |

NEEDS MEASUREMENT: none left; the ten from the triage were measured 2026-12-06 (results in each entry; five closed, BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND raised to P2 and fixed 2026-12-06, GUI race pending). Rig-only (no GUI race settles them):
BUG-COHERENCE-THRESHOLD-PLATFORM-BROKEN, BUG-PHYSICAL-SNR-RIG-REF, BUG-ENTRY-PROBE-COST.
Added 2026-12-07 (after the triage): BUG-PRX-NO-SESSION-OFDM-DATA (fixed 2026-12-10),
BUG-CONNECTED-DATAMODE-OVERTAKEN (P3, fixed 2026-12-09); from the monitor's
mixed-audio gate: BUG-STALE-GROUP-EATS-LONE-FRAME (P3, NEEDS MEASUREMENT on a station); from the monitor's mid-QSO
gate: BUG-MONITOR-MCDPSK-NO-JOIN (P3, fixed 2026-12-10); from file interception: BUG-MONITOR-INTERCEPT-GOOD5-COPY (closed 2026-12-08: the
monitor's own path, not a defect). Added 2026-12-08: BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK (P3),
BUG-MONITOR-TONE-CONNECT-ACK (P4), BUG-VOX-ATTACK-BEYOND-FILL (P3), BUG-TONE-ACK-ERRORED-CRC-PASS (P3, measured: 0 in 24,000 under the production test), BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER (P3). Added 2026-12-09: BUG-EVM-R14-HOLD-AFTER-EMPTY-GROUP (P3). Fixed 2026-12-09 (`docs/KNOWN_BUGS_FIXED.md`): BUG-MCDPSK-TAIL-LOST-NO-ACK (added and fixed the same day); BUG-MODEM-RESET-RACES-DECODE, BUG-TONE-MONITOR-ARM-CROSS-THREAD (added and fixed the same day), BUG-OFDM-FILTER-CHANNEL-UNMEASURED (added and fixed the same day), BUG-PING-SSB-FILTER-TRAINING-UNSEEN, BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK, BUG-MONITOR-TONE-CONNECT-ACK; BUG-CONNECT-ACK-TONE-STALE-STAIRCASE (added and fixed the same day, on the station-id branch before main). Fixed 2026-12-08: BUG-GATE-POLL-ABORT, BUG-TONE-ACK-LOWERED-FLOOR-INERT, BUG-FAILED-FRAME-CFO-LATCH, BUG-MONITOR-MISSED-DISCONNECT-NO-END, BUG-LOG-LABEL-ADDRESS-FILTER, BUG-TEARDOWN-ACK-SEQ-ONLY (each added and fixed the same day). Fixed 2026-12-07: BUG-MONITOR-FOREIGN-DESCRIPTOR,
BUG-MONITOR-LONE-FRAME-NO-PICK, BUG-STATION-RX-FILENAME-WEAK, BUG-STATION-RX-DECOMPRESS-CAP,
BUG-OFFAIR-TEXT-DISPLAY-INJECTION. Added 2026-12-10: BUG-PING-ANSWERED-BY-ANY-STATION (P3, fixed the same day: the CONNECT opens the call),
BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR (P3, fixed the same day), BUG-OTASIM-TX-NOT-UNKEYABLE (P3, simulator fidelity),
BUG-HALF-OPEN-FALLBACK-DOUBLE-DELIVERY (P4), BUG-MCDPSK-SESSION-READS-HANDSHAKE-FRAME-LATE (P4, the receiver rebuild removes it),
BUG-SESSION-REPORT-ZERO-ARQ (P4),
BUG-GUI-RADIO-TX-CAPTURE-GAP (P1, fixed the same day, in KNOWN_BUGS_FIXED.md).

### BUG-TNC-CWID-NOT-SENT (open, 2026-12-11; Layer 9 slice 2) — P3: the TNC answers `CWID ON` with OK and never sends a CW identification

- Evidence: `TNCSession::cmdCwid` (`src/tnc/tnc_session.cpp`) stored the flag in `cwid_enabled_`, which
  nothing read (deleted 2026-12-11); no CW keyer exists anywhere in `src/` or `tools/`. A mail client
  turns CW ID on for the operator, gets OK, and the station identifies only by the callsigns its
  handshake frames carry (data frames carry 24-bit hashes).
- Why a bug, not only an inert option: the host asked for an identification the TNC says it will
  give. Whether a CW ID is needed is the operator's and the band's rule; the TNC must not claim one.
- Since 2026-12-11 the TNC logs `CWID ON accepted, no effect: this TNC never sends a CW identification`.
- Fix options: a CW ID at the end of a session (a keyed tone at the station's callsign, inside the
  passband, with its own T/R timing), or answer `CWID ON` with WRONG. Either is a behaviour change
  (the second changes a reply mail clients send at startup: check what they do on WRONG first).

### BUG-OFDM-CHANNEL-SNR-HIGH-READS-LOW (open, 2026-12-11; tools/rig_snr_truth.py) — P3: an OFDM burst member's channel SNR reads ~0.5 dB low from 20 dB up

- Evidence: GUI gate AWGN seed 42 with `--record`, each OFDM burst member's journaled `channel_db`
  (`burst.frame`) against the truth `tools/rig_snr_truth.py` measures from the TX and RX recordings
  (the truth itself reads the dial within 0.06 dB at 10-30 dB). Modem minus truth, mean of the burst
  members: dial 20 -0.38 (n 8), 30 -0.47 (n 8), 20 with 7.3 Hz CFO -0.58, 20 with 50 ppm -0.46; at 10 dB
  +0.31 (n 12) and +0.02 (with CFO and clock offset). Per-frame scatter about +-1 dB. Docs:
  docs/RIG_SNR_PROCEDURE_2026_12_12.md.
- Inside the channel meter's certified tolerance (1 dB bias, CTest SnrTruthOfdm, whose 32QAM rows read
  -0.03..-0.14 dB), so no decision is wrong by more than its claim, and the low-SNR decisions (OFDM
  entry at 0.5 dB) sit where the bias is ~0. Not yet explained: SnrTruthOfdm's channel rows do not show
  it, the gate's members do. Suspects to test, in order: the members' LTS span vs the table's span level
  per rung (QPSK R1/2, R2/3 here); a residual-CFO / timing term in the LTS pair difference that only
  shows above ~20 dB; the gate's TX path (`--tx-model hardware`) vs the test's.
- Next: the rig session (2026-12-12) gives the same comparison on hardware; then a SnrTruthOfdm row
  at the gate's exact rung and dial.
- 2026-12-12: a CFO term found - the receiver leaked its real input's mirror image into every carrier at
  any nonzero CFO (BUG-OFDM-RX-MIRROR-IMAGE, fixed): the LTS pair difference holds it (the image's
  phase p_s^2 moves between the two symbols), so it read as noise from ~20 dB up, more at 7.3 Hz
  (-0.58) than at 0 Hz (-0.38). Re-measure with the fix before chasing the other suspects.
- 2026-12-12 (INV-TX-LTS-UNCLIPPED-001): the LTS is no longer clipped and sits at the data's gain at every
  rung; SnrTruthOfdm's channel rows moved mean |error| 0.31 -> 0.24 dB (45 / 43 rows). The first suspect
  (the members' LTS level per rung) changed with it: re-measure on the gate with that build too.

### BUG-OFDM-FFT-WINDOW-NO-CP-GUARD (open, 2026-12-12; SnrTruthOfdmLinearTx on Windows) — P2: the FFT window starts at the timing lock, with no guard into the cyclic prefix

- Evidence: CTest SnrTruthOfdmLinearTx, 500 Hz QPSK R1/2, E9 per-carrier decoding SNR at truth +39 dB:
  -0.98 dB (macOS, sd 0.06) and -1.09 dB (Windows, sd 0.03; fails its 1.06 bound), on main 0205ee93 and
  on 9bfce7b6 alike (not the CFO change); the +31 dB cell reads -0.47, the +23 dB cell -0.28. Noise-free
  (noise -200 dB), the receiver's LTS-pair meter reads +38.4 / +45.3 dB in-band: the two LTS windows
  differ by ~-40 dB with no noise at all. An uncommitted build of the low-crest LTS branch locked the same
  bursts one sample earlier (160736 vs 160737) and read +139 dB noise-free, -0.43 dB at +39 dB.
- Mechanism (from the code): `abs_fft_start = A + (T + s) * S + CP` (`src/ofdm/symbol_timing_contract.hpp`)
  with A the matched-filter lock (`OFDMChirpWaveform::detectDataSync`): no advance into the CP. A lock one
  sample late puts the next symbol's first sample - through the band filter's precursor - into the window;
  for the LTS pair the second symbol's next is the data, the first's is the second's CP, so the pair
  difference holds it and the meter counts it as noise; every data symbol carries the same ISI.
- Consequence: an implementation floor near 45 dB in-band at 500 Hz: the SNR readings fall below the truth
  from ~30 dB up, and the dense rungs lose ~0.1-0.4 dB of EVM at 25-30 dB.
- Fix direction: advance every FFT window g samples into the CP, g from the lock's timing jitter and the
  TX/RX filters' precursor span (a multiple of 1/B, the matched filter's main lobe), within the CP left
  after the design delay spread; the channel estimate absorbs the phase ramp (same window for LTS and
  data). Behaviour change: frame-level A/B on dense rungs + SnrTruthOfdm + GUI gate.

### BUG-OFDM-SNR-8PSK-LOW-END-HIGH (open, 2026-12-12; SnrTruthOfdm) — P3: wideband 8PSK R2/3's channel SNR reads ~+1.4 dB at a true 4 dB

- Evidence: CTest SnrTruthOfdm's channel row for W 8PSK R2/3 at truth +3.9 dB: mean error +1.38 dB
  (sd 0.27, 3 frames) with the low-crest LTS, +1.43 (sd 0.50, 3) before it - every other rung reads
  within ~0.5 dB from 4 to 40 dB (QPSK R1/2 +0.39, 16QAM R2/3 +0.17, 32QAM +0.04 at the same truth).
  Inside the row's statistical bound (1.0 + 3.49 s.e. = 2.66 dB), so the test passes; but it is a bias
  on three frames, not scatter (sd 0.27).
- Consequence: small - an 8PSK R2/3 frame at a true 4 dB does not decode, so the reading comes from
  frames the receiver would not run that rung on; the decisions there read the QPSK rows.
- Next: more frames at 2-6 dB on 8PSK R2/3 (the test's TRUTH_FOCUS) to tell a meter bias (the LTS meter
  at low SNR on the 8PSK rung's level table entry) from the frame sample.

### BUG-FADING-CLASS-LATCHED-AT-CONNECT (open, 2026-12-11) — P2: in a session the protocol layer's channel class is the handshake's
**Evidence** (gate run logs, debug level, truth-align 2026-12-08..10; docs/CFAR_FADING_INDEX_DESIGN_2026_12_11.md
Addendum 3):
- **(a) OFDM.** Burst sessions never refresh `fading_index_` or the coherence verdict. In 5 of 5 OFDM runs
  the receiver's quality feeds after `Now CONNECTED` number 0. good_10_s8 BRAVO: `[ 10.600] SNR feed: CONNECT
  ... fading=0.39 ... (quality)` and nothing until DISCONNECT, while its decoder's verdict went valid at
  97.717 s (`[GOOD] ... doppler=0.088 Hz`) and its LTS index moved 0.39 -> 0.18.
- **(b) MC-DPSK.** Sessions re-feed the latched CONNECT index. ackbatch/good_0_50_500_s1: 17 DATA feeds,
  all `fading=0.42` = the CONNECT's, while the demodulator's per-frame temporal fading ranged 0.00-4. Each
  one adds the copy to the connect-SNR pool and resets the wire freshness.

**Effect:** every in-session consumer of the class (the follow's ladder pick, the tone-ACK staircase,
the coherence-adjusted pacing on the receiver) runs on one handshake reading.
**Fix:** the receiver's per-frame evidence feed (Layer 5, the Mac workstream: each MC-DPSK frame's
temporal index, each OFDM burst's LTS index and Doppler verdict, one pool entry per measurement). It
must not land before the sender's agreed codeword count (CHANGELOG 2026-12-11, done), or a receiver's
Moderate verdict would mispredict a lost descriptor's count.
**Progress (2026-12-11):**
- Step 1, the evidence, done (INV-FADING-EVIDENCE-001): each frame's own `SnrReading::frame_fading`, and
  for an OFDM burst member (which never passes `deliverFrame`) the group path's
  `getLastGroupFadingEvidenceFrames()`; journaled `ff_*` on `frame.rx` / `burst.frame`; measurement only.
- Step 2, the decision: `fading_cfar::classify` (FADING / AWGN / UNKNOWN, INV-FADING-CFAR-001, CTest
  `FadingCfar`); the MC-DPSK temporal z at the source on `win/mcdpsk-temporal-z`. OFDM's design z needs
  the carrier spacing on `LtsPowers` (after the L3 slice).
- Step 3: the binding feeds both paths to every consumer and the latched feed goes; one GUI A/B.
  Slice 1 (2026-12-11, INV-FADING-VERDICT-001): the session pool (`FadingVerdictPool`: 4 Tc window,
  AWGN over >= 2 Tc span, carry until a FADING window) and `Connection::noteFrameFadingEvidence`,
  traced and replayed; logged only. Slice 2 (2026-12-11): the binding's feed (`wireModemToProtocol`: decoded
  frames of the link, failed MC-DPSK frames, a proven group's members by their mask bits, at the event's capture
  time `rx_ms`); still logged only. Next: the consumers one per slice (entry
  pick, follow ladder, tone-ACK staircase, pacing/coherence, window/file-block sizing, the wire byte as a
  class: the data sender has no frame evidence of its own, BUG-SENDER-FADING-NEVER-MEASURED).
  OFDM z's power, measured (GUI, 2026-12-11, 8 KB, 7.3 Hz): FADING on every window look from the first
  OFDM frame on Good 8/15 and Moderate 20 (z median 5-92). Its short-session null was fixed 2026-12-11
  (BUG-OFDM-Z-PROFILE-VARIANCE, cc7676ae); its high-SNR null is not (BUG-OFDM-Z-HIGH-SNR-FLOOR): no
  consumer acts on an OFDM-only contradiction of a carried AWGN until that lands. OFDM frames carry no
  z_design yet, so OFDM evidence alone can never prove AWGN (a 500 Hz session stays UNKNOWN).

### BUG-OFDM-Z-HIGH-SNR-FLOOR (open, 2026-12-12) — P2: a strong clean OFDM link reads FADING; the class test has no effect-size floor
**Symptom.** Offline (production ModemEngine TX -> RX, lone flat frames, the z fix in): OFDM z mean at
35 dB per carrier: 0 Hz dial -0.05; 0.002 Hz 7.4; 1 Hz 8.5; 3.65 Hz 9.1; 7.3 Hz 1.6; 25 dB about a
tenth of that, 15 dB ~0. GUI AWGN 20 at 7.3 Hz logged "Channel class -> FADING" in 2 of 3 seeds (batch 4
A/B).
**Mechanisms (two).** (1) The receiver's mixer had no image rejection: each carrier's mirror leaked into
the lowest carriers at a nonzero dial offset (-21 dB on the lowest carrier at 7 Hz; fixed by mac dev,
ofdm-mirror 9ec8f562). (2) Physical, in the TX waveform: x = Re{s e^{j w_c t}} folds s's sidelobes
below audio DC onto the low carriers; any dial offset rotates that fold against the main content, so the
lowest ~10 carriers' LTS power moves 0.1-0.3 dB frame to frame at 35 dB (an ideal FFT shift reproduces
it; a TX high-pass at 60-120 Hz does not remove it: mean z 7.1-8.0). A real rig shifts the real audio
x, so it is on air too. TX spectral shaping (mac dev) would shrink it.
**Design flaw.** `fading_cfar::classify` tests "no temporal variation"; at high SNR any variation that
costs nothing (this fold, an ALC wobble of 0.1 dB) is significant.
**Fix (agreed 2026-12-12):** an effect-size floor per frame: FADING iff sum (z - z_floor) / sqrt(N) > 3,
z_floor = rho z_design, rho = CV^2_floor / CV^2_design at the reading's lag, CV_floor = sigma ln10 / 10,
sigma = 4.343 / sqrt(N_cells) dB (the frame's own EVM noise: the rate selector cannot see a variation
below it; the same yardstick as `steadyEvmSpreadBoundDb`). Needs OFDM's z_design (the design pair),
which this bug's slice adds; baselined on the mirror fix. A peer whose ALC pumps 0.5-1 dB still reads
FADING: that costs margin and is no false alarm.

### BUG-FADING-INDEX-IF-FILTER (open, 2026-12-11) — P2: a clean channel behind a real IF filter reads as fading
**Mechanism.** The MC-DPSK CONNECT fading index adds the frequency CV of the per-carrier (per-tone)
magnitudes to the temporal CV. A receiver's IF/SSB filter shapes the carriers' amplitudes (ripple,
skirts), so the frequency CV measures the station's filter, not the channel.

**Measured** (`lowsnr_floor --connect` with `LOW_IF_CHEB`, a 6-pole Chebyshev-I IF model, AWGN 20-30 dB;
against 0.090 with no filter and the 0.13 AWGN boundary):

| filter | DBPSK | 16-FSK |
|---|---|---|
| 2.8 kHz (100-2900, 200-3000) | 0.130-0.135 | 0.166-0.172 |
| 300-2400 Hz | 0.230-0.246 | (same range, both frames) |
| filter edge on the outer carriers | 0.33-0.37 (both frames) | |

**UPDATE 2026-12-11 (win/cfar-table):** the ~0.09 no-filter floor was `lowsnr_floor`'s own receive
FIR (the in-band reference FIR, which no production receiver or OTASim station runs), not the TX chain.
The tool no longer applies it (`LOW_RXBP=1` restores it). Without it, the production TX chain reads
0.0385 = 0.0035 freq + 0.0350 temporal on DBPSK and 0.003 on 16-FSK (30 dB AWGN). The table above
includes the FIR. Re-measured without it (30 dB, 5 trials, index = freq + temporal):

| filter | DBPSK | 16-FSK |
|---|---|---|
| none | 0.039 = 0.004 + 0.035 | 0.003 = 0.000 + 0.003 |
| 100-2900 / 200-3000 | 0.101-0.102 = 0.065 + 0.035 | 0.128-0.136 = 0.063 + 0.065-0.072 |
| 300-2400 | 0.202 = 0.162 + 0.041 | 0.209 = 0.098 + 0.111 |
| 500-2500 | 0.125 = 0.080 + 0.045 | 0.142 = 0.064 + 0.078 |

On DBPSK the temporal term does not depend on the filter (0.035-0.045). On 16-FSK it does: one tone per
symbol turns the filter's gain across the tones into time variation. "Temporal alone" therefore holds
for DBPSK only. For 16-FSK the temporal statistic must first normalise each tone by its own mean power
(a src/psk change; ping mac dev first).
**UPDATE 2026-12-11 (win/mfsk-tone-temporal):** the 16-FSK temporal term is now per tone
(INV-MFSK-TONE-TEMPORAL-001). Clean CONNECTs classed fading (index >= 0.13), 16-FSK, 10 per SNR at -6/0/10/30 dB:
behind 100-2900 Hz 37/40 -> 6/40 (all 6 at -6 dB); behind 300-2400 40/40 -> 11/40 (8 at -6, 3 at 0). ITU Good
37/38 and Moderate 39/39 unchanged. What is left is the FREQUENCY term (0.064-0.10 behind these filters) and
low-SNR spread. DBPSK is unchanged (bit-identical readings); its frequency term carries the filter
(0.066-0.16): the CFAR / temporal-only classification is still open.

**Effect.** Every in-session consumer that reads the raw index against 0.13 treats the clean link as
fading: the tone-ACK staircase (a 408 ms ACK becomes 850 ms at 1-13 dB) and the coherence-adjusted
pacing. The connect pick shrinks the reading by 0.129/sqrt(N_eff) first, so it still classes AWGN
behind 2.8 kHz at N_eff = 1; behind 300-2400 it flips to fading once two readings are pooled.
The OTASim gate's `--rx-filter` (a flat windowed sinc) does not show it unless its cutoff sits on a
carrier.

**Fix** (design: docs/CFAR_FADING_INDEX_DESIGN_2026_12_11.md, branch win/cfar-fading-index-design): class AWGN vs fading on the temporal CV
alone (a static filter cannot make a carrier's power vary in time). Test it against a CFAR null table
per frame type and measured SNR, in one function for the connect pick and the session.
**Next:** the low-SNR temporal null table (-8..30 dB, both frames, three filter widths, median variant).

### BUG-MCDPSK-TEMPORAL-WEAK-CARRIER-BLOWUP (pole FIXED 2026-12-11; absolute dead-carrier test open) — P3: one unmeasurable carrier sent the DBPSK temporal index to 10-40
**Where:** `noiseBinFadingAndSnr` (`src/psk/multi_carrier_dpsk.cpp`, the per-carrier loop): the temporal index
is the MEAN over carriers of 0.5 sqrt(fade_var_c) / a2_c, with a2_c floored at 1e-3 x the carrier's noise.
**Effect:** a carrier whose signal the frame cannot measure (a deep flat fade, a filter skirt, at low SNR) has
a2_c near the floor, so its CV, and with it the frame's mean, explodes. Measured (`lowsnr_floor --connect`, ITU
Good, 40 CONNECTs per cell): temporal 20.3 and 37.1 at -2 dB, 11.1 at 3 dB, 3 of ~2500 decoded DBPSK CONNECTs,
all behind an IF filter. One such reading dominates any mean pool of the index (the connect pool, the staircase's
window) for its whole span. It classes a fading channel as fading, so the direction is right but the magnitude
is meaningless. Also, the dead-carrier skip (`carrier_mag_sum[c] / valid_symbols < 0.001f`) is an absolute
receive-level test (INV-RX-LEVEL-001): at -40 dB receive gain every carrier passes it, at +10 dB a filtered-out
one may not.
**Fixed (the pole), 2026-12-11:** a carrier enters the temporal pool only if its a2 clears 3 sigma of the
noise's own power variance (INV-MCDPSK-TEMPORAL-MEASURED-001); a frame with none reports NaN (unmeasured).
Paired `lowsnr_floor`: 20.3 -> 0.18, 37.1 -> 0.15, 11.1 -> 0.35; AWGN without a filter bit-identical.
**Still open:** the absolute `0.001f` dead-carrier test. Replace it with the same a2-over-noise test for the
signal/noise sums as well (it moves the SNR reading of a frame with a filtered-out carrier, so it needs the
MCDPSKSnrCalibration CTest and a paired GUI A/B).

### BUG-ENTRY-CAP-RAISES-RATE (open, 2026-12-11) — P3: `capInitialOFDMRate` raises a fading entry pick to QPSK R2/3
**Where:** `waveform_selection.hpp:563`, the 4-argument `capInitialOFDMRate`: on QPSK, channel >= 18 dB and
fading index >= 0.13 it returns R2/3 whatever the ladder picked, against its own contract ("never above
what the ladder supports"). **Effect:** on ITU Good it never binds (8PSK R2/3 is picked first); on a
Moderate verdict (the follow's OFDM entry, `connection_follow.cpp:291`) at a channel of ~20-23 dB it
raises a QPSK R1/4/R1/2 pick to R2/3. Found by the decision-constants inventory
(`docs/DECISION_CONSTANTS_REGISTER.md`). **Next:** make it a cap (`min(ladder, R2/3)`), GUI A/B on
Moderate 20 dB.

### BUG-WIENER-UNRESOLVED-SELECTIVITY-PRIOR (open, 2026-12-11) — P3 candidate: an unresolved selectivity frame gets the 1 ms Good prior
**Where:** `channel_equalizer_lts.cpp:714`: `FLAT_OR_GOOD` (`classifySelectivity`, neither the Moderate nor the
Poor test confident, `frequency_selectivity.hpp:264`) sets the Wiener frequency prior to 1 ms. The
comment says "a selective or unread frame keeps the robust 2 ms", but unresolved is not flat: about half
of ITU Poor snapshots are unresolved (59 of 124, `lts_cfo_update.hpp:76-79`), and every frame at low
SNR. A 2 ms channel then interpolates with a prior half its width (BUG-WIENER-PRIOR-TOO-NARROW's
mechanism). **Next:** measure ITU Poor 5-15 dB with the 1 ms prior on unresolved frames against 2 ms
(`measure_ack_fer`, post-tail-fix), then the GUI gate.

### BUG-OFDM-NARROW-POWER-RATIO-LOW-OUTLIER (open, 2026-12-11) — P3: one 500 Hz member's LTS power ratio read 24 % low at the floor
**Where:** the OFDM channel SNR's power ratio (`frameLtsSpanPower` over the receiver's floor,
`populateOfdmDecodeMetrics`), a 500 Hz 16QAM R2/3 member at a true -0.75 dB channel on ITU Good.
**Evidence:** `TRUTH_CHANNEL=good TRUTH_BURSTS=4 TRUTH_VERBOSE=1 TRUTH_FOCUS="N 16QAM R2/3|0"
build/tests/test_snr_truth_ofdm`, seed 26, member 1 (a late join at member 2 of 2): the power ratio read
-8.1 dB (R - 1 = 0.074 where the truth gives ~0.41, about 4 sigma of its stated sd 3.64 dB); its sync 33
samples early (the other members -20..+15), its LTS meter's pair noise 20 % above the other bursts' at the
same noise. Inside the truth tests' bound-miss rate (1 of 6 on that run) and in the low (safe) direction,
on a frame that cannot decode there; not yet explained. **Next:** print the span's measured power and the
floor against their truths for that frame (span placement vs floor bias).

### BUG-FADING-THETA-TAIL-BIASED (open, 2026-12-11; BUG-SIMCHANNEL-FADED-TAIL-HELD) — P2: the latent controller's fading anchors were measured on a simulator that cut each frame's last 18.7 ms
**Where:** `rung::OfdmRung::theta_wide_db` (`rung_catalog.hpp`, read by `latentThetaForRung`,
`latent_rate_controller.hpp`), the ITU Good 50 %-FER points of `docs/LATENT_ANCHOR_MEASUREMENT_2026_11_08.md`
(`tools/latent_anchor_sweep.py` -> `measure_ack_fer --channel good|moderate`), and the rung verdicts of
`docs/FADING_ANCHOR_MEASUREMENT_2026_07_26.md` (8PSK R3/4's "38.9 % FER @24 dB, keep disabled").
**Evidence:** `measure_ack_fer --config data4_full --channel good --n 24`, seeds 11-89 (144 frames a cell),
the held-tail simulator vs the fixed one: 16QAM R2/3 18 dB 36.8 -> 16.0 % FER, 22 dB 11.1 -> 2.8 %; 8PSK
R2/3 16 dB 25.0 -> 11.1 %; QPSK R3/4 12 dB 36.1 -> 27.1 %. The bias grows with the constellation (a
part-zeroed last symbol gives a QAM's amplitude bits confidently wrong; QPSK has sign bits only), so it
changes the rungs' SPACING, which the controller's one latent offset cannot absorb: the dense rungs'
Good thetas sit too high. AWGN anchors and the EVM thresholds (GUI-gate frames, AWGN harness runs) are
unaffected. **Next:** re-run the Good/Moderate half of the latent sweep on the fixed simulator, refit
theta, re-check 8PSK R3/4 on fading, then a GUI A/B (Good/Moderate 12-24 dB, 3 seeds).

### BUG-PHYSICAL-SNR-PRESENCE-GATE-ON-DECODED (open, 2026-12-10; found in the SNR-SANITY A/B) — P2: a DQPSK session at in-band 1-3 dB never crosses up to OFDM
**Symptom:** GUI AWGN 2 dB seed 43 (cc7e8b9d): the receiver climbed 16-FSK-F -> DQPSK, and from then on
every follow judgement read "pick OFDM_CHIRP QPSK R1/4 (sel -0.4 dB ...) - not physically bounded,
physical 0.0 dB x0 -> stay". The session stayed on DQPSK at 90 bps (18 judgements); the base arm's
session crossed from 16-FSK-F at its first judgement (sel -3.5 dB, at the threshold) and ran 530 bps.
In all eight A/B runs at AWGN 1-2 dB, every crossing up came from a 16-FSK-F burst, none from DQPSK.
**Root cause:** `MultiCarrierDPSKDemodulator::updateDataSpanPhysicalSNR` / `updateTrainingSNREstimate`
publish the physical SNR (P_rx - N) / N only when P_rx > 2 N (a 3 dB signal-presence gate: a noise-only
PING training span must never latch). That gate refuses every physical SNR below 0 dB. A DQPSK DATA
span at in-band 2 dB measures ~-0.5 dB, so it has none; 16-FSK carries kMfskOverDbpskReadingDb more
power and passes. The follow's up-crossing requires a physical reading in the burst
(`Connection::upCrossingWordForAck`, `pick.physical_n > 0`), so a DQPSK spell can never cross.
For a frame whose CRC passed, the presence question is already answered: the gate discards valid
evidence. (The compact MC-DPSK DATA paths call `populateDecodeMetrics` only for decoded frames.)
**Fix direction:** publish the physical SNR of a CRC-verified frame whenever P_rx > N, keeping the 3 dB
gate for spans no CRC vouches for; then GUI A/B at AWGN 1/2/3 and Good 2/5, several seeds. The L7
WaveformFollow rebuild owns the up-crossing evidence rule itself.

### BUG-MCDPSK-TRAINING-SNR-CEILING (open, 2026-12-10; SnrTruth) — P3: the MC-DPSK training-fit SNR caps at ~20-26 dB
**Symptom:** CTest `SnrTruth`: the training SNR (`updateTrainingSNREstimate`, a rectangular-symbol fit)
reads within 1 dB to +16 dB, then -1.2 dB (CONNECT) to -10.9 dB (16-FSK-F) at a 26 dB span; on a linear
TX worse (DBPSK DATA -10.6). The symbol-boundary splatter of the band-limited TX was one cause (fixed:
interiors only, 2026-12-10); the rest of the interior residual is not explained (frame timing is the
first candidate: the fit takes the chirp's timing as exact).
2026-12-11 (SnrTruthLinearTx, other noise draws): the ceiling is per FRAME, and bites inside the old
certified range: at a 26 dB span two of three CONNECTs read 16.7-16.8 and the third 26.06; a DQPSK first
frame at 15.7 dB read 13.4 (a ~16.8 dB ceiling in power sum: -2.3 dB). Same noise level, same TX audio,
so the frame-to-frame difference is the receive timing - the candidate above. The certified range is
now -6..+10 dB (the ceiling's 1 dB point, 10.9 dB).
**Impact:** small: it is routed only for a frame that did not decode (`populateMcDpskDecodeMetrics`),
rare above 10 dB. **Fix:** delete it with the one-scale channel SNR (the physical covers the same span,
certified -10..+40 dB); a failed frame publishes its training span's physical.

### BUG-CS-THRESHOLD-LEANS-ON-FLOOR-BIAS (open, 2026-12-10; SnrTruth) — P3: the carrier sense meets its false-busy budget only with a +0.1 dB biased floor
**Symptom:** with the floor's order statistic made unbiased (k = p_t (n + 1) on the truncated law),
CTest `SpectralCarrierSense` counted 13 noise-only false busies in 2400 s against the budget's 4.
**Cause:** not found: `thresholdTable` derives the thresholds from the noise law and the floor's
estimation error at rank floor(p n); something in that model is off by about what the rank's bias
hides. **Workaround in place:** the busy reference (`floor_`) keeps the old rank; only the in-band noise
power (`raw_floor_`) is unbiased. **Fix:** re-derive the threshold table for the unbiased floor and
check the false-busy rate on noise alone.

### BUG-TX-RF-ENVELOPE-NOT-AUDIO-PEAK (open, 2026-12-10; SnrTruth span levels) — P2: the TX normalizes the AUDIO sample peak; an SSB transmitter limits the RF envelope, which 16-FSK overshoots by ~2.8 dB
**Physics:** an upper-sideband transmitter sends audio x(t) as s(t) = x cos(w t) - H{x} sin(w t): its RF
envelope is |x + j H{x}|, the analytic signal's magnitude, after the transmitter's SSB filter. The ALC
and the PA limit THAT peak. Every TX path here (ModemEngine's peak normalization, the hardware TX model
`radio::normalizeTxBurstForHardware`, the gate's `--tx-model hardware`) normalizes the audio sample peak.
**Measured** (CTest `SnrTruth`, TRUTH_LEVELS_ONLY=1, the production render through a 300-2700 Hz SSB
band-limit): the RF envelope peak over the audio sample peak is +2.84 dB on a 16-FSK DATA burst and
+0.65 dB on DBPSK / DQPSK. An ideal continuous-phase 16-FSK (500-2500 Hz, 1024-sample symbols, numpy)
gives +2.47 dB (99.9th percentile +1.09): the overshoot sits at the abrupt FREQUENCY jumps between
tones, not in a bug of the modulator. Unfiltered, the analytic envelope also spikes at the
chirp->training and training->16-FSK junctions (+1.1 / +2.9 dB).
**Impact:** on a rig whose ALC/PA acts on the RF peak, 16-FSK goes out ~2.2 dB lower relative to DPSK
than the simulator and the span-level table assume (its "full PEP" claim, CLAUDE.md, is ~2.5 dB
optimistic), and every waveform's level below the RF peak shifts by its own overshoot. The gate does
not see it (it normalizes the audio peak).
**Fix direction:** (1) model it: OTASim's hardware TX normalizes the SSB-filtered analytic envelope
(fidelity); (2) remove it at the source: shape the 16-FSK frequency transitions (a raised-cosine
frequency ramp over a few ms of the 21 ms symbol) so the RF envelope stays constant; (3) reference the
one-scale span table to the RF envelope peak, measured on the render.

### BUG-PEAK-CONTROL-SDR-MODEL (open, 2026-12-10; SnrTruthOfdm, for L7's rate rebuild) — P3: the clip model D(h) under-states the clipped rungs' SDR by 2.3-7.2 dB on wideband
**Symptom:** CTest `SnrTruthOfdm` renders each rung's warm burst noise-free on the production TX and
reads the receiver's own EVM floor; with the pad cells taken out (BUG-OFDM-EVM-PAD-CELLS) what remains is
the clip's data-cell SDR as the receiver sees it. `peak_control::chooseHeadroom(...).sdr_db`, the D(h)
the EVM selector uses to carry a reading between rungs (`ClipCarry`, `predictEvmAcrossRungsDb`,
`evm_rate_selector.hpp`), is lower: QPSK R1/2 h = 1: model 12.85 / measured 15.1 dB; 8PSK R2/3 h = 3:
16.14 / 20.3; 16QAM R2/3 h = 4: 18.45 / 24.4; 32QAM R2/3 h = 5: 21.36 / 28.6; 64QAM R3/4 h = 6: 24.94 /
31.6. At 500 Hz: QPSK 12.85 / 13.6, 16QAM 18.45 / 20.5.
**Impact:** not measured. The selector predicts a denser rung's EVM pessimistically on a clean channel
(a climb judged short of its threshold), and the error partly cancels between the current and the
target rung. **Fix direction:** derive D(h) per geometry in the receiver's EVM domain (the noise-free
floor the truth test prints), or measure the clip per frame; then a GUI climb A/B on AWGN 15-30.

### BUG-OFDM-LTS-METER-LOW-CENSOR (open, 2026-12-10; SnrTruthOfdm) — P3: the OFDM LTS meter publishes nothing below a 0 dB per-carrier SNR, and a stale value near it
**Symptom:** the meter's glitch guard (`updateLastSNREstimate`, `channel_equalizer_lts.cpp`: signal
power <= 2 x noise -> no update) censors every frame whose per-carrier SNR is <= 0 dB (in band ~ -0.3 dB
wideband): at a true -3 dB no reading is published while the EVM SNR is; near the cut a lucky value is
(+1.5..+2.4 dB at a true 1 dB). **Impact:** the meter and the follow see no OFDM reading where OFDM
still carries data (QPSK R1/4 decodes near 0 dB). **Fix direction:** the guard exists for timing-slip
frames (one injected -19.5 dB into the EMA on the rig); replace the fixed ratio by a test against what
the frame's LTS sync statistic proves (`getLastLTSPairChi`), then publish the debiased estimate.

### BUG-OFDM-DENSE-EVM-LOW-SNR (open, 2026-12-10; SnrTruthOfdm) — P4: dense rungs' EVM SNR reads +1.3..+5.4 dB high below ~5 dB
**Symptom:** 16/32/64QAM frames at a true 0-5 dB per cell: E8 and the MI-effective SNR read 1.3-5.4 dB
high. The decision model's inverse is ill-conditioned there (16QAM: 0.33 dB of reading per dB of truth
at 0-2 dB), so a small reading bias is multiplied 3-10x; the bias itself is not isolated (candidates:
the carrier-erasure gate, channel-estimate noise the model does not hold). **Impact:** none found:
those rungs do not decode there and the selector reads the decoding rung's EVM.

### BUG-OFDM-FAILED-MEMBER-READING (open, 2026-12-10; SnrTruthOfdm) — P3: a failed 500 Hz group's member reads its EVM 8-9 dB under the channel
**Symptom:** 500 Hz 16QAM R2/3 at a true 7 dB: member 1 of a fully failed group read 8-9 dB below its
channel. The reading is right about the frame (badly demodulated after member 0 failed) but wrong as a
channel SNR. **Fix direction:** the one-scale channel SNR (from the LTS meter, a power ratio) carries
the channel; the EVM reading stays the frame's decoding SNR.

### BUG-DQPSK-DATA-READING-FLOOR (open, 2026-12-10; Q1c, for the receiver rebuild) — P3: a DQPSK DATA frame's SNR reading tops out at ~4.4 dB, and reads high near the bottom of its range
**Symptom:** found by CTest `SnrReadingCalibration` (INV-SNR-READING-001). The data-aided reading of
a DQPSK DATA frame sent in a burst never exceeds ~4.4 dB, on any channel:
- 4.5 dB on a channel where the CONNECT reads 27 dB, and with the clip off 25 dB;
- GUI AWGN 12 dB: 2.9-3.6 dB, against a physical 8.4 dB from the same frames;
- on a noisy channel the ceiling combines with the noise: 2.6 dB, where DBPSK reads 7.0 (the
  ceiling predicts 2.56).

The data clip (h = 0) causes it. DBPSK carriers all sit at 0 or pi, so the clip's distortion lands
in phase and the phase-based estimator does not see it. DQPSK's quarter-turn phases let it through.
At the bottom of its range the reading runs high instead: GUI AWGN 1 dB reads -0.6 dB, where the
level model with the ceiling predicts -2.5, probably decision errors folding into the estimate.
**Cost:** the follow's crossing from DQPSK to OFDM is judged low. It needs a burst at >= -0.4 dB
(AWGN), so it crosses, but the first OFDM rung is picked on the capped reading: GUI AWGN 1 -> 12 dB
step: QPSK R1/4 at "3.2 dB" on a 12 dB channel. The EVM climb takes over after the first groups.
**Status 2026-12-11:** the follow's up-crossing and its entry rung read the burst's channel SNR (slice
3b; an MC-DPSK frame's from its physical span), not this reading; `connectSelectionSnrDb` was deleted in
slice 3e (R27). The reading's ceiling itself is unchanged (CTest `SnrReadingCalibration`).
**Fix:** read the channel, not the waveform's own distortion. Either the physical reading when the
data-aided one is distortion-limited (the AWGN rule `connectSelectionSnrDb` already has, which the
follow cannot use without the physical spread), or an estimator that removes the clip's known
floor, as it removes the ICI floor.

### BUG-PAPR-OFFSET-ONE-RUNG (open, 2026-12-10; for L7's rate rebuild) — P3: the connect-time rate pick credits every OFDM rung with the lowest rung's TX level gap
**Symptom:** found by CTest `TxLevelModel` (INV-SNR-PAPR-001). The connect pick and the follow
choose the OFDM entry rate at `reading - offset`. The offset is the crest gap of the lowest rung,
QPSK R1/4, at -3.13 dB. Under one peak each denser rung rides lower:
- 16QAM R2/3 at -1.03 dB;
- 64QAM R3/4 at +0.93 dB.

A dense rung is therefore judged up to 4.06 dB above the SNR its payload gets
(`connection_handlers.cpp` `recommendDataMode(ofdm_selection_snr_db)`, `connection_follow.cpp`).
OFDM candidacy is judged correctly; this is only about the rate.
**Not fixed blindly:** the ladder's connect-time anchors may have absorbed the over-credit. They
were set and checked with the same single offset. The receiver's EVM climb takes over after the
first groups, so the cost is the first groups at most.
**Fix:** judge each candidate rung at `reading - tx_level::ofdmBelowHandshakeDb(rung)`, then check
the anchors on the GUI gate.
**Status 2026-12-11:** the mechanism is gone - since slice 3b the connect pick and the follow judge each
OFDM rung at its own data span's channel SNR (`recommendDataModeOnChannel`, INV-SNR-SCALE-001), and
slice 3e (R27) deleted the single offset (`TxLevelModel`, `setTxPaprOffsetDb`). Still open: the anchor
check on the GUI gate (DECISION_CONSTANTS_REGISTER work order step 3).

### BUG-AIRTIME-MODELS-DRIFT (open, 2026-12-10; L6 round_timing removes it) — P3: the protocol's timing models price airtime the encoder does not send
**Symptom:** found by an encoder-vs-model inventory and confirmed against ModemEngine by CTest `Airtime`
(INV-AIRTIME-001). The protocol's own copies of the geometry disagree with the air:
- `wideOFDMFrameTimingForCodewords` / `wideOFDMBurstAirtimeMs` price wideband symbols at 1152 samples
  (long CP). The wire sends 1120: data_ms runs +2.9 %. `wideOFDMBurstAirtimeMs` also leaves out the
  10,080-sample descriptor.
- `wideOFDMWireBurstSamples`, `physicalDataRoundTiming` and `wideOFDMBurstAirtimeMs` count the
  descriptor's 57,600-sample chirp on every burst. The encoder drops it on a warm burst after a warm one.
  The 500 Hz models add the 1.2 s anchor always, though steady groups also drop the descriptor.
- The OFDM `ack_ms` prices a 1-codeword frame at the DATA rung. Control frames ride QPSK R1/4: 9
  symbols wideband, 23 at 500 Hz, for every rung.
- `mcDpskFrameTiming` rounds each codeword up to a whole symbol. The modulator rounds the whole frame.
Found by reading, consumers to check when replaced:
- the ACK timeouts price the returning tone ACK as a control frame's `ack_ms`;
- `kLongestAckMs` is 34 x 100 ms, though the staircase reaches 200 ms;
- `currentBurstAnchorAirtimeMs` is 0 on OFDM_NARROW;
- `kDefaultTxLeadInMs` is used as a constant, so the lead-in override is ignored there.
**Not removed blindly:** the phantom warm-burst chirp is slack that 1.6 % of ACKs land in (2026-12-04).
round_timing must carry a derived decode/ACK margin before the phantom goes.
**Fix:** L6's round_timing reads `ultra::airtime` and a queued burst's actual samples; the copies go.

### BUG-SESSION-REPORT-ZERO-ARQ (open, 2026-12-10) — P4: the operator's session report says no frame was sent after a good transfer
**Symptom:** GUI gate, AWGN 20, 4 KB, CRC OK (land-c, `diagnostics/alpha/sessions/session-*.txt`). The report reads
"ARQ: 0 frames sent, 0 retx, 0 timeouts, 0 failed", "Channel: not measured", "Session outcome: CONNECTED",
"Disconnect: session stopped". It is the report an operator would send after a bad session, and it states nothing true
about the link.
**Mechanism (not verified):** the ARQ line is read only from `session.stats`, which `ProtocolEngine` emits from the
disconnect callback with `SelectiveRepeatARQ`'s counters (`protocol_engine.cpp`, `selective_repeat_arq.cpp`
`frames_sent++`). Either the OFDM burst transport sends without those counters, or the gate ended the GUI before the
event was written. "Channel" needs events no code emits.
**Fix:** with N4: the per-frame TX/RX journal events that the scored replay needs feed the report too.

### BUG-MCDPSK-SESSION-READS-HANDSHAKE-FRAME-LATE (open, 2026-12-10; TNC sweep 38 `cancel` at AWGN 3) — P4: a connected MC-DPSK receiver reads a handshake-profile frame only after a session frame's span fails
**Symptom:** a call cancelled after its CONNECT went out (AWGN 3 dB, seeds 44-46). BRAVO answered, and its session
opened on MC-DPSK 16-FSK-F. ALPHA's one DISCONNECT keyed at 15.7 s, a 1-codeword DBPSK frame of 3.1 s. BRAVO
found its chirp at 17.1 s but decoded it only at 24.4 s, ending the session 20.3 s after the cancel.
`sc_cancel` checked at a fixed cancel + 20 s and failed 2/2 (it now waits for the line, up to 30 s).
**Mechanism:** a connected MC-DPSK decoder demodulates every synced frame at its session rung first
(`peekMcDpskFirstCodeword`). Only when that rung's first-codeword span fails does it switch to the handshake profile
(DBPSK) and wait for the 2-codeword CONNECT, whose codeword 0 also reads a 1-codeword control frame
(`decodeMCDPSKFrame`). A frame from a station outside the session (a CONNECT retry, a cancelled call's DISCONNECT)
therefore waits one session-rung span: ~6 s at 16-FSK-F.
**Fix:** none in the old decoder. The receiver rebuild (docs/ARCHITECTURE_PLAN.md Step 4) tries every frame a station
outside the session can send as soon as its span is in, beside the session rung, not after it.

### BUG-HALF-OPEN-FALLBACK-DOUBLE-DELIVERY (open, 2026-12-10; found by win dev in TncScenarioSessions "cancel") — P4: one handshake-waveform frame delivered by two decoders, answered twice
**Symptom:** a half-open responder on an OFDM session (tnc_cancel4, AWGN 10, seed 42) received the cancel's one
DISCONNECT twice: at 20.8 s from the primary decoder's half-open MC-DPSK fallback
(`StreamingDecoder::tryDecodePendingHandshakeMCDPSKConnect`), and at 24.7 s from the dual-listen MC-DPSK listener,
running 5.7 s behind live, which decoded the same air as a 2-codeword handshake span. Connection took the second
as the initiator's retransmit and keyed a second close ACK ("Re-sent disconnect ACK (retransmit detected)").
**Mechanism:** the primary runs the MC-DPSK demodulator on the handshake span only through that fallback; the
listener runs it on everything. Each decoder's frame callback (`installDecoderCallbacks`, was `wireDecoderCoreCallbacks`) delivers its frames as they come, with no
test that another decoder already delivered the same transmission. Only this fallback lets the two decoders
decode the same waveform; a CONNECT retry heard by both is the other case (the cached CONNECT_ACK replayed
twice). Zero fallback recoveries in the 2026-12-10 GUI proofs (40+ runs): the path is rare.
**Cost:** one extra close ACK (or CONNECT_ACK replay) key-down, inside a window the initiator is not using.
**Fix (not designed):** a delivered frame carries its position on one engine-wide sample clock (each decoder's
`streamPosOfAbs` is per decoder); the engine drops a frame whose bytes and air span match one another decoder
delivered: one transmission is one span, and a half-duplex peer's retransmission starts after it ends. Never a
time window on equal bytes: a real retransmit is bit-identical.

### BUG-VOX-ATTACK-EATS-TONE-ACK (open, 2026-12-10; found by win dev in a CallSetup GUI gate) — P3: a VOX radio whose attack is longer than ~130 ms never gets a tone CONNECT_ACK on the air whole
**Symptom:** `gui_qso_scenario.sh --channel good --snr-db 15 --vox 300:500` fails with no session, on the build
before CallSetup (seeds 42 and 7) and after it (seed 42). BRAVO decodes ALPHA's CONNECT and answers with a tone
CONNECT_ACK. It replays the ACK to each retry its listener decodes (35.5 s, 60.9 s, ...). ALPHA hears none of them
and times out after 6 CONNECTs. The documented `--vox 50:500` passes on both seeds (1010 and 1250 bps).
**Cause (from the log, not yet proven by an A/B):** a VOX radio drops the first ATTACK_MS of a transmission. The
modem puts a VOX trigger fill ahead of a tone ACK: the lead-in minus the silent relay floor, about 130 ms
(`ModemEngine` tone-ACK path, `encodeToneBurstAckWithLeadFill`; `voxTriggerFill`). A 300 ms attack therefore cuts
about 170 ms of the tone's Costas header. A station is told its radio's VOX delay (the hang, `--vox-delay-ms`) but
never its attack. The long CONNECT chirp survives the same cut.
**Open question:** whether real VOX attack times reach 300 ms. Measure them, or find them in radio manuals, before
sizing the fill from an attack setting.

### BUG-FAILED-PROBE-CAPS-EVM-CLIMB (open, 2026-12-10; A6, found by reading; the RateController rebuild removes it) — P3: a failed startup probe caps the measured EVM climb at QPSK R1/2 for the QSO
`Connection::updateRxAuthorityCommand` (`connection_rate.cpp`, `latent_startup_probe_failed_`) clamps EVERY later rung
command to QPSK R1/2 once the one-shot startup probe failed or its outcome was unknown - the EVM window's measured climb
too, not only the latent posterior's exploration the ceiling exists to stop. Inert unless a probe fails: none of 16 GUI
sessions (Good 10/15 dB seeds 1-3, the five engine-trace fixture cells) failed one, so no on-air harm is measured; a
one-line fix (`&& !evm_decided`) was written and dropped under the rebuild rule. **Rebuild removes it:** the
RateController binds an exploration ceiling to exploration only. Test: RxAuthority
`test_failed_startup_probe_does_not_cap_evm_climb` (red today; the rebuild enables it).

### BUG-ESCAPE-OFF-LADDER (open, 2026-12-10; A6, found by reading; the RateController rebuild removes it) — P3: the stuck-frame escape from 32QAM/64QAM R2/3 asks for R1/2 of the same constellation, no rung
`Connection::executeEscapeDrop` takes 8PSK/16QAM to fixed exits and every other constellation through the code-rate
walk (`moreRobustOfdmCodeRate`), keeping it: 32QAM R2/3 -> 32QAM R1/2, 64QAM R2/3 -> 64QAM R1/2, neither a ladder rung
(`coherentRungIndexFor` names none), so the authority and the descriptor have no rung for the mode it asks for. Not seen
on air: an AWGN 30 dB session stepped to 12 dB and to 4 dB (3 + 1 seeds, all PASS) never escaped - the receiver's commands
step down first. **Rebuild removes it:** the RateController steps on `RungCatalog` entries only. Test: RxAuthority
`test_escape_lands_on_an_enabled_rung` (red today: "32QAM R2/3 asked for 32QAM R1/2").

### BUG-LATENT-BINS-TOP-25 (open, 2026-12-10; A6, found by reading; the RateController rebuild removes it) — P3: the latent posterior's grid stops at x = 25 dB, below the dense rungs' operating points
`LatentRateController` bins x over [-5, +25] (`kBins = 61`, `kBinLo = -5`, `kBinStep = 0.5`), while 64QAM R3/4's
50 %-FER point is theta 25.7 and the seed/credit points of 32QAM R2/3 and 64QAM (theta + logit(0.9)/slope, +5.4 dB)
sit at ~27.7-31 dB: the posterior can never place the link where those rungs are credited at the 0.9 cap, so its
command for them rests on the clamp, not the evidence. Not measured on air (the EVM selector carries the dense climb).
**Rebuild removes it:** the RateController derives its grid from its rung table (the top theta plus the credit margin).

### BUG-OTASIM-TX-NOT-UNKEYABLE (open, 2026-12-10; found by win dev in TncScenarioSessions "cancel" after the PING removal) — P3, simulator fidelity: a station on OTASim cannot unkey a burst it already queued
**Symptom:** a host that cancels a call while its CONNECT is on the air (TNC `DISCONNECT` while calling,
4 s into a 5 s 2-codeword CONNECT): the CONNECT still plays out whole, the target decodes it and connects.
**Mechanism:** on a radio, the frontend unkeys by dropping its sound card queue (`TNCBridge::abort` and the
GUI's Stop TX: `AudioEngine::clearTxQueue`); the device drains that queue in real time, so what has not
played is never transmitted. In sim mode both frontends hand each burst whole to
`OtaAudioBackend::queueTxSamples` (`src/otasim_client/ota_audio_backend.cpp:187`), which sends every packet at
once; the server schedules them ahead on the session clock (`OtaSimulatorService::onAudioPacket`). The cleared
queue is empty and nothing can be taken back: every Stop TX, cancel and abort on the gates transmits its whole
burst, which no radio does. On a radio TncScenarioSessions "cancel" would have cut its CONNECT; on the sim the
target connected, which exposed BUG-CANCELLED-CALL-LEAVES-TARGET-CONNECTED (a cancel after a CONNECT that was heard,
real on every radio; fixed with INV-CALL-CANCEL-001).
**Fix (not designed):** either a client-side TX queue drained at the sample clock with a bounded lead, as a
sound card's (~50-200 ms), that the frontends' unkey clears; or an unkey message that drops the station's
samples scheduled past the server's clock. Both move every gate run's TX path: prove with a paired GUI A/B
and a TNC sweep.

### BUG-EVM-R14-HOLD-AFTER-EMPTY-GROUP (open, 2026-12-09; found in BUG-OFDM-FILTER-CHANNEL-UNMEASURED's GUI A/B) — P3: after an empty first QPSK R1/2 group the receiver commands R1/4 and holds it where R1/2 decodes
**Symptom:** GUI, AWGN 10 dB behind a 300-2100 Hz IF filter, 2 KB, seeds 41/42. In both arms QPSK R1/2 is marginal
there (frame EVM QPSK 0.5-1.3 dB). The base arms' first group decoded 3 of 5 frames and they stayed on R1/2:
600 / 650 bps, 8 of 13 R1/2 frames decoded. The test arms' first group decoded 0 of 5, and the receiver then
commanded R1/4 for the rest of the file: 390 / 300 bps. Its window's estimate of R1/2's success, computed from the
R1/4 frames, read P 0.07-0.30 with a learned margin of m = +0.8 dB. Main reaches the same state from the same first
group; the fix only made the empty group commandable.
**Mechanism (verified below):** `EvmRateSelector`'s outer-loop margin (`kMarginStepDb` x the group's residual,
`evm_rate_selector.hpp:356`) moves R1/2's margin on one empty group. Once the receiver stops commanding R1/2, no R1/2
group recalibrates that margin: a rung that is never retried keeps its worst reading.
**Measured 2026-12-09 (log trace, the A/B's runs):** it is the held margin. Seed 41's first R1/2 group predicted 2.0
of 5 and delivered 0: m = 2.0 x 0.4 = +0.8 dB on R1/2. The window's R1/2 estimate from the R1/4 frames then read
P 0.07 / 0.09 / 0.21 / 0.30 as the frames' SNR rose, and climb-must-pay held R1/4 (goodput 2 x P < 0.9) for the
rest of the file. Seed 42 did climb back (P 0.58), went 0/5 and then 2/5 (m +0.6), and dropped again. The base arms'
first groups went 3/5, 2/5, 3/3 (m -0.1..+0.2, P 0.40-0.70) and held R1/2.
**Why a better estimator alone does not fix it:** the exact MAP of a constant margin under a N(0, 1 dB^2) prior on
that group (5 frames at p 0.4, slope 3 /dB) is m = 15 sigma(-0.405 - 3m) = +0.82 dB, the fixed step's own answer;
its Laplace sd ~0.55 dB moves the integrated P only 0.30 -> 0.36. A 0.5 dB prior gives +0.5 dB and a climb by the
fifth group, so the outcome rests on the prior: 0/5 at p 0.4 has probability 7.8 % with no miscalibration at all.
On the simulator the true margin is ~0 (99 recent GUI runs: final |m| >= 0.5 dB in 13, >= 1.0 in 1; the largest
excursions, 1.6-1.7 dB, are AWGN 20 high rungs, where clipping makes a real model error).
**Next (design):** exploration, not estimation. A rung held off by a margin learned from one group is never
measured again. The principled rule is a value-of-information probe: one group at the held rung when the margin
posterior gives it a non-negligible chance to pay, weighed against a failed group's airtime over what remains to
send (the sender knows the remaining bytes; the receiver commands the rung).

### BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER (open, 2026-12-09; found verifying BUG-PING-SSB-FILTER-TRAINING-UNSEEN's fix; DBPSK half fixed 2026-12-09) — P3: a wideband call through an IF filter that removes some of its carriers
Behind a 300-1800, 300-1500 or 900-2100 Hz filter the PING is answered now (first try, PONG at 9.4 s), but the CONNECT
that follows rarely decodes: the handshake's 8 DBPSK carriers and 16 tones run 500-2500 Hz, and the filter
removes 3 of 8 carriers / 6 of 16 tones (300-1800), 4 / 8 (300-1500). Measured (GUI, fix 523389c5, AWGN 20,
4 KB, seeds 42-43, `--narrow-filter-wideband`): 300-1800, 300-1500 and 900-2100 PONG first try in 6 of 6;
300-1800 seed 42 then connected after 8 CONNECTs (202 s), the other 5 never (10 CONNECTs each). Mechanism: the MC-DPSK soft bits are phase-only with one scale per frame
(`MultiCarrierDPSKDemodulator::computeSoftBits`), so a removed carrier decides at random with the passed
carriers' confidence (derived at 300-1800 Hz, 20 dB: its DBPSK LLRs carry ~0.3 bit per coded bit, where
an erasure for each removed carrier would leave ~0.6); 16-FSK's metric uses one noise level and one gain for every tone, so a symbol on a removed tone is
decided, confidently, as the loudest noise tone. Real-radio relevance: low for the filter (data operators use
>= 1.8 kHz, and 300-2100 connects), but the same phase-only single scale gives a fade's notch, a filter edge or
a steady QRM carrier full weight. **DBPSK half fixed 2026-12-09** (INV-MCDPSK-CARRIER-LLR-001, each carrier's
LLRs on its own phase noise): the CONNECT through 300-1800 at 5 / 10 / 20 dB decodes 25 / 30 / 30 of 30 (was
0 / 1 / 0); in the GUI the call connects on the first CONNECT. **16-FSK half fixed 2026-12-09**
(INV-MFSK-TONE-LLR-001, each tone's own noise and signal). Through 300-1800 the 16-FSK CONNECT decodes 22-28 of 30
(was 0-2) and 16-FSK-F DATA 17-28 (was 0 at <= 0 dB). Still open: (1) through 300-1800 the 16-FSK CONNECT
falls with SNR (27 / 25 / 21 of 30 at 10 / 20 / 30 dB; 30 / 30 / 30 unfiltered): the removed tones' cells hold
neighbour leakage, not exponential noise (the DBPSK CONNECT decodes first there); (2) DQPSK keeps ~0.1 bit per coded bit
on a removed carrier (the decided error saturates at pi/4: a von Mises law would make it an erasure); (3) the
OFDM pick behind the filter (QPSK R1/2 with 46 % of the carriers removed) - **fixed 2026-12-09**
(BUG-OFDM-FILTER-CHANNEL-UNMEASURED: the receiver now commands R1/4 after the first empty group whose members it
demodulated, and R1/4 carries the filter; GUI 2 of 3 seeds 40 -> 250 bps). When the members are not even acquired
(the third seed) nothing reads the channel and the follow still crosses to MC-DPSK. An operator behind a narrow
filter still does best at 500 Hz.

### BUG-STALE-GROUP-EATS-LONE-FRAME (open, 2026-12-07; found on the monitor, NEEDS MEASUREMENT on a station) — P3: a frame past a declared group's air span is dropped as its unarmed member
The control-first peek's fall-through (`runControlFirstOfdmPeek`) sends a sync-accepted DATA frame to
`handleUnarmedBurstGroupMember` (a HEADNULL drop, no decode) whenever a descriptor is active
(`sync_controller_.have_burst_descriptor_`, `streaming_ofdm_decode.cpp:1205-1207`). The readiness path already knows a lock past the declared group's air span is
"the next turn" (`structureLockInDeclaredGroup`, `streaming_sync_acquisition.cpp:1218`,
BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT) but only skips the member wait; the routing does not test the span. A group whose
members all went unsynced never finalizes (its drops count toward it only when members are found), so the peer's next
lone frame - a message, a turn's first frame - is eaten. Seen on the monitor (BUG-MONITOR-FOREIGN-DESCRIPTOR: the
group was 23 s old). On a station it needs a peer group lost whole after its descriptor decoded, then a lone frame:
measure before changing (replay corpus, GUI two-way message gate on Good 5-10 dB).

### BUG-TONE-ACK-ERRORED-CRC-PASS (open, 2026-12-08; found in the staircase sweep; measured under the production predicate the same day) — P3 (silent false ACK, low SNR): a real ACK decoded with symbol errors can pass Hamming + CRC-12; production's ARQ test has rejected every one so far
The 2026-12-08 staircase sweep (tools/measure_ack_staircase monitor, ~37k trials over every rung, a LOOSE bench
predicate: any ACK-typed payload within +-span of the sent seq) logged 3 distinct wrong ACKs, all at the 200 ms rung
inside its 50-95 % band: AWGN -14 dB (sent seq 27 mask 0xA4FE, heard seq 26 mask 0xA4F2), Moderate -12 dB (seq 15 ->
63, mask 0xA56A -> 0xA566), Good -12 dB at span 2 (seq 41 -> 39, mask 0xA58C -> 0x9822). Each is the real ACK with a
coin-flip symbol (min confidence 1.00-1.01): the monitor tries many timing/frequency hypotheses per ACK, and each
CRC-failing attempt passes the 12-bit CRC 1 in 4096. **Measured under production** (`measure_ack_staircase
monitor_prod`: the ACK a receiver forms at 1-3 frames in flight - an in-order prefix, a SACK bitmap, a random rung word
- judged by the sender's own `SelectiveRepeatARQ::isToneBurstAckPlausible`, every field compared): **0 wrong ACKs in
24,000 trials** (2000 a cell; 200 ms rung AWGN -15/-14/-13 dB at spans 1-3, Good -13/-12, Moderate -12/-11; 100 ms AWGN
-12), success 59-99 %. 95 % bound: below 1.25e-4 per ACK at the 200 ms rung's edge, the rung only MC-DPSK sessions under
~-8 dB key. The sweep's three would all fail production's test (mask bits beyond the frames in flight). Kept open, P3:
a wrong ACK that claims an undecoded frame loses data, and nothing but the ARQ's support test stands behind CRC-12.
**If it is ever seen:** a soft-decision acceptance test (the decoded codeword's likelihood against the next best, or
a per-attempt budget like the H0 floor's) in place of a fixed CRC count. Re-measure: `monitor_prod` (the mode prints
each wrong ACK classified hazard / under-ack / wrong command).

### BUG-VOX-ATTACK-BEYOND-FILL (open, 2026-12-08; found in the broad GUI A/A/B) — P3 (VOX-keyed stations): a VOX that keys slower than ~120 ms loses every session
A VOX-keyed radio drops the first ATTACK ms of each transmission. The trigger fill (INV-TX-RELEASE-001,
`ModemEngine::voxTriggerFill`) is the lead-in after the 30 ms relay floor, `configuredTxLeadInMs()` 150 ms - 30 =
120 ms, a fixed length the station does not know is enough. GUI gate, ITU Good 10 dB, 4 KB, VOX hang 500 ms (main
01cd8520 / branch cc4cddf5): attack 50 ms PASS 2/2 seeds both, 100 ms PASS 2/2 both (59-64 s, PTT 59-62 s); 150 ms
base PASS slowly (90 s) / branch FAIL; 200 ms FAIL both; 300 ms FAIL 3/3 seeds in every arm. The failure is a cliff:
the clipped starts of the 0.4-0.85 s tone ACKs lose their Costas preamble, the sender hears no ACK, steps down to
16-FSK and the link is declared lost (~200 s). Rig VOX keys in tens of ms (the 2026-11-30 VOX fix was verified at a
30 ms attack), so this binds only on slow keying chains (some external VOX interfaces). **Next:** the attack is a
property of the operator's keying chain, not derivable here: a "VOX attack (ms)" setting beside "VOX delay" sizing
the fill (default 120), or a receiver-side diagnostic (frames heard with their first ms missing) that tells the
operator. Until then: PTT/CAT keying, or a VOX attack under ~120 ms.

### BUG-TURN-TOKEN-LOST-IN-FADES (open, 2026-12-07; was BUG-LIGHT-TURNOVER-UNHEARD-AT-LOW-SNR, misdiagnosed) — P2 (TNC turn changes, ITU Good 5 dB): an OFDM turn token is lost when its one codeword lands in a fade

A turn token (TURN_REQUEST, TURNOVER) on wideband OFDM is one R1/4 codeword behind a light (0.21 s) or full
(1.41 s) preamble. At ITU Good 5 dB a slow flat fade takes it whatever the preamble: TNC sweeps 13-16, first-try
TURN_REQUESTs lost - light 32 of 93, forced to the full anchor 41 of 80 (Good 5 dB); AWGN 3 9 of 64 / 11 of 46;
Good 10 9 of 96 / 7 of 64; Poor 15 4 of 94 / 5 of 66; Moderate 15 0 of 160. Light TURNOVERs at Good 5 dB 21 of 48
(sweeps 13/14). Not collisions: 1 of 118 lost requests overlapped the peer's transmission, and lost and heard
requests both arrived ~4 s after the peer's last. A lost request found behind its full anchor (Good 5 dB seed
44, `bulk_then_short`, 185.4 s): LTS in-band 0.0 dB, EVM effective QPSK -2.4 dB, the codeword failed. A miss
costs the retry interval (~8.4 s) and a robust MC-DPSK exchange (~10 s; the MC-DPSK replies are heard), and at
Good 5 dB it shifts the rest of the session onto other fades (sweep 16's largest losses, +97..+124 s, start at
one). The evidence-priced TURNOVER preamble (b2bb8120) was tried and reverted: it rarely fired and changed
nothing measurable (CHANGELOG 2026-12-07). **Next:** price a turn token's WAVEFORM on this session's evidence -
R9 already chooses OFDM or MC-DPSK for the first TURN_REQUEST (`turnRequestRobustIsFaster`); a TURNOVER always
rides its request's waveform (R1) - with what the station knows of the link's fades (its own decoded frames'
EVM spread, the OFDM control frames it lost), measured before choosing. Time diversity is the other lever: a
token repeated after the fade's coherence time.
**Retry cost cut (2026-12-08):** a lost LIGHT first request now retries after its own exchange's round trip
(`Connection::lightTurnRequestRetransmitMs`, 3.9 s PTT / 4.4 s at 500 ms VOX) instead of the full-anchor 8.4 s: a
lost first request 18.7 -> 14.2 s, turn-change time -14.5 % over 266 TNC runs (CHANGELOG 2026-12-08). The token
still dies in the fade; the losses' rate is unchanged.
**Lost tokens split (2026-12-09, TNC sweep 29 logs, both arms):** of the light OFDM tokens a station sent, the
peer decoded 75 of 105 at Good 5 dB, 118 of 124 at Good 10, 123 of 126 at Poor 15 and all 128 at Moderate 15. Of
the 30 lost at Good 5 dB, 22 were never acquired: no structure lock in the 3 s after the send. The other 8 were
acquired and failed their codeword. An acquired token that failed read in-band 1.8 dB (`STRUCTURE sync` chi 35.0 at
T 30.7). Tokens that decoded read 3.0 dB (chi 41.2) and 5.7 dB (chi 78.7). So acquisition (the structure statistic
crosses its false-alarm threshold at ~1.5-2 dB in-band on this frame) and the R1/4 codeword fail at about the same
SNR. A more sensitive detector alone (a coherent sum over the lag groups at a residual-CFO hypothesis would gain
~1 dB in the statistic's threshold) would mostly turn unacquired losses into failed codewords: the token needs
more energy (a longer or repeated token) or another fade, not a better search.

### BUG-NARROW-CLOSE-TIMED-ON-DATA-RTO (open, 2026-12-06) — P3 (close latency, 500 Hz): the 500 Hz close is timed on the DATA frame's ARQ timeout, and its key-down leaves out the chirp anchor

Found checking the 500 Hz grace for BUG-DISCONNECT-GRACE-DEAF-TO-PING. The responder's grace
(`disconnectResponderGraceMs`: max(N R, T - R) + K + 30 ms) is derived from the closer's retry schedule
and covers it exactly; the schedule is what is long. Off wideband OFDM the DISCONNECT retry R is
`turnRequestRetransmitMs()`, whose narrowband term is the ARQ's one-frame timeout
(`computeNarrowOFDMAckTimeoutMs`: the anchor, the descriptor, one 8-codeword DATA frame, the tone-ACK
hold and margins), 23 071 ms on both stations - so T = 4R + K = 93 557 ms (3 retries) and the
grace 71 789 ms, while a measured 500 Hz DISCONNECT exchange (TNC bw_switch, AWGN 10 dB: queue 32.50 s,
DISCONNECT 2.27 s on the air, ACK decoded 38.12 s) takes 5.7 s. And K = `disconnectControlKeydownMs()`
= 1273 ms counts no anchor (`currentBurstAnchorAirtimeMs()` returns 0 for OFDM_NARROW) against 2273 ms
on the air (109 120 samples), so the ACK copies come due every 2 s while the previous copy is still
keyed (held by the TX-busy gate: "repeat due but channel/TX busy; polling"). Since the close grace hears
PINGs (INV-CLOSE-GRACE-PING-001) its length no longer delays a call; what remains is a closer whose ACKs
all fade waiting 93.6 s for its hard timeout, and the responder held in a session for 72 s when nobody
calls. Next: derive the narrowband DISCONNECT retry from the control exchange (two anchored 1-CW frames
and two search windows, the `round_trip_ms` term of `turnRequestRetransmitMs`), count the 500 Hz anchor
in the control key-down, and measure 500 Hz closes at low SNR and on fading before changing it
(BUG-DISCONNECT-TIMING-NON-OFDM was a retry keyed over the peer's ACK).

### BUG-DIAG-BUNDLE-NO-SESSION-AUDIO (open, 2026-12-04) — P3 (diagnostics): a field report bundles no audio of a simulated session, and `ultra_report --create` none of any session

**UPDATE 2026-12-06 (triage):** All four points hold at HEAD: `App::pollOtaRx` (`app.cpp:1349-1385`)
never calls `recordRx` (its only caller is `audio_engine.cpp:459`); `ultra_report --create` still starts
its own recorder (`tools/ultra_report.cpp:124-138`); `ts_utc` is 1 s resolution with no `t_ms`
(`event_buffer.cpp:52-63`); waveform labels are display names (`app.cpp:805-821`). Next: record RX in
the shared OTASim consumer and add a monotonic `t_ms` to the journal.

(1) In `-sim` the GUI feeds its modem from OTASim (`App::pollOtaRx`), which never calls
`DiagnosticsRecorder::recordRx` (only `AudioEngine::appendCapturedSamples` does), so a simulated
session's ring holds no RX audio even with consent. (2) `ultra_report --create` calls
`DiagnosticsRecorder::start()` in its own process: a fresh session with empty rings and two events of
its own; it bundles nothing of the GUI's or TNC's session (the GUI's Report button, which freezes the
live recorder, is the only path that does). (3) Journal lines carry `ts_utc` at 1-second resolution and
no `t_ms`, so `ultra_replay` aligns events to audio to +-1 s; and the manifest's `rx_start_t_ms`
assumes the first captured sample came at recorder start. (4) Waveform labels are journaled as display
names ("OFDM 500 Hz", "MC-DPSK 8 carriers"; the replay parser now accepts them). The replay corpus works
around (1)-(3) from the gate's `--record` audio and the GUI log (`tools/make_replay_bundle.sh`).

### BUG-FOLLOW-UPCROSS-FADING-COINFLIP (OPEN 2026-12-02) — P2: ITU Good 5 dB seed 44: 8 KB never finished (main 6e6a1331 and the StationCore branch) (P2 -> P3 2026-12-06)

**MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** Good 5 dB, 8 KB, seeds 44/42/43/45/46: all PASS, 176/129/125/112/110 s (seed 44: 16 RTOs). The original symptom (seed 44 never finishes) is gone. The expected-throughput up-crossing rule remains the design item: P2 -> P3.


**UPDATE 2026-12-06 (triage):** STILL OPEN, NEEDS MEASUREMENT. 12996a09 (2026-12-05) replaced only the
OFDM LTS index: the connect reading here is the MC-DPSK handshake index (0.07 after the shrink, still
AWGN against the new `kFadingAwgnMax` 0.13, `connection_policy_connect_snr.hpp:332-336`), so the entry
pick is unchanged; the fallback spell's up-crossing class now comes from the new pooled OFDM index
(`follow_spell_fading_`, `connection_follow.cpp:245-250, 466-477`; NaN falls back to
`rateSelectionFadingIndex`). No expected-throughput up-crossing rule exists: `UpCrossingGate`
(`connection_policy_follow.hpp:30-65`) is still the run gate. 520c634d took Good 5 s44 2 KB 108 -> 90 s,
but nobody re-ran this 8 KB case. GUI cases: `tools/gui_qso_scenario.sh --channel good --snr-db 5 --seed
44 --file-kb 8 --cfo-hz 7.3`, then seeds 42, 43, 45, 46 (read `fading` / `sel` in the `WAVEFORM FOLLOW
rx` lines and count unacknowledged first OFDM bursts). PASS on all five at HEAD would close the seed-44
symptom; the expected-throughput rule stays the design item.

_Filed as:_ BUG-FOLLOW-UPCROSS-FADING-COINFLIP (OPEN 2026-12-02) — ITU Good 5 dB seed 44: 8 KB never
finishes (both main and the StationCore branch)

GUI gate `--channel good --snr-db 5 --seed 44 --file-kb 8`: FAIL at 1200 s on main 6e6a1331 and on the
branch alike (identical step by step). The connect reading is low (0.7 dB in-band, raw fading 0.20,
shrunk to 0.07 "AWGN" by `entryClassificationFadingIndex`), OFDM QPSK R1/4 is entered, two empty
groups cross the session down to MC-DPSK 16-FSK-F (which delivers ~9 B/s), and then the receiver's
up-crossing pick keeps commanding OFDM - `sel -2.7 dB` + fading basis + the TX PAPR offset (-2.9) +
the 16-FSK-to-data scale (-2.9) judge OFDM at ~+7 dB on a burst whose physical SNR reads -0.4 dB -
and every first OFDM burst goes unacknowledged (~17 s each, plus the requeue).
Measured over ~600 past gate runs (226 commanded up-crossings): AWGN up-crossings at a physical
-4..+6 dB succeed ~95 %; ITU Good below a 2 dB physical reading fail 31/62 (50 %), 2-8 dB ~25 %.
Tried and REJECTED (2026-12-02): shrinking the entry fading index toward the Good centre instead of
always down (seed 44's raw 0.20 then classifies Good). It did not fix seed 44 (the Good class's fading
basis lifts the selection 0.7 -> 3.0 dB, above Good's 2.0 entry floor, so OFDM is entered anyway) and
it cost the recorded-noise channel (`real_hf_loop`, no fading, but impulsive noise reads 0.15-0.28):
8 dB 1140 -> 810, 3 dB 230 -> 180 and 380 -> 130 bps; Good 12 dB 680 -> 940, Good 15 dB equal.
Next: an expected-throughput rule for the up-crossing (a success buys OFDM until the next fade, a
failure costs one burst + one timeout + the requeue), in the same terms as the rate model's missing
empty-round cost (LATENT-RATE prices every round at the cycle time; a fully lost round costs the
sender's full timeout).

### TNC host-facing gaps found 2026-11-23 (`tools/tnc_scenario.py`) — the open items

**UPDATE 2026-12-06 (triage):** the items of this list that the code has fixed
(BUG-HANDSHAKE-CFO-SEED-STALE, BUG-SESSION-CFO-SINGLE-CHIRP, BUG-PEER-CFO-ZERO-SENTINEL,
BUG-CONTROL-CFO-CERT-PRECISION, BUG-OBJECT-REGRID-RESTARTS, BUG-FRAGMENT-ROUTED-AS-FILE,
BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK, BUG-OFDM-PROBE-PUNISHES-MCDPSK-RUNG, BUG-SIMULTANEOUS-CALL-FADING,
the GUI Good 3 dB ceiling) and BUG-FIRST-OFDM-FRAME-LTS-CFO (obsolete) moved to `docs/KNOWN_BUGS_FIXED.md`. The sticky
narrowband receiver became its own entry (BUG-STICKY-NARROWBAND-DETECTION, fixed 2026-12-06).

- **BUG-ACK-12MS-EDGE-ON-FADING** (P3, open; fix REVERTED 2026-11-26): a TNC log join (~6000 ACKs
  matched to the sender's armed monitor) read the 12 ms rung losing 15 % at a 10-12 dB OFDM reading on
  ITU Good and 9 % at 12-14 (25 ms: 3-5 % at 6-10), so the fading edge went 8 -> 12 dB (e48fa196). The
  GUI gate disagreed: main's 12 ms ACKs at a 12-14 dB reading lost 0/17, and the 12 dB edge ran ITU Good
  15 dB 15 % slower (seeds 61-67, 7.3 Hz, 8 KB: 576 s vs 500 s; the same build with the 8 dB edge 496 s
  vs main's 496 s). Back to 8 dB. Open question: why the TNC path loses 12 ms ACKs the GUI path keeps
  (0 Hz vs 7.3 Hz dial, TNC timing) - measure on the GUI before moving any staircase edge.
  **UPDATE 2026-12-06 (triage):** edge unchanged at 8 dB + the 2 dB margin (`kAck12msFadingEdgeDb`,
  `tone_burst_constants.hpp:197`, revert 5424e773). The TNC-vs-GUI gap predates StationCore (the TNC
  runs the GUI's wiring since 2026-12-02, BUG-TNC-STATION-DRIFT) and the new fading index the staircase
  reads (`fading_present`, 12996a09). Re-join ACK-loss logs on GUI ITU Good 10-15 dB before moving the
  edge.
- (BUG-ACK-STAIRCASE-UNMEASURED-FADING, BUG-ACK-OUTLIVES-RESEND, BUG-FOLLOW-SPELL-WINDOW-UNBOUNDED:
  FIXED 2026-11-26, see `docs/KNOWN_BUGS_FIXED.md`.) Still open from that analysis:
  the staircase picks by a 95 % edge, not by expected cost T_ack + P_loss(snr, fading) x C_round.
  **UPDATE 2026-12-06 (triage):** partly done: the fading column below 12 ms picks by expected airtime
  (T + P_loss x RTO) since 7b82c844 (CHANGELOG 2026-12-02, `tone_burst_constants.hpp:210-237`); the 12
  ms fading edge and the whole AWGN column are still 95 %-edge + 2 dB (`:241-251`).
- **BUG-TNC-BUFFER0-NOT-REPORTED** (open, 2026-11-25) — P3: TNC ITU Good 8 dB seed 506, short scenario:
  "a2b_250B: ALPHA never reported BUFFER 0 after delivery" at ~180 s, in the genie-CFO arm and both
  candidate arms alike (the old build passed it in 383 s). MECHANISM (2026-11-26, fix4 log): BRAVO
  delivered the 250 B in one OFDM burst at 114.7 s, ALPHA never heard that burst's ACK, crossed to
  MC-DPSK 16-FSK-F at 128 s and re-sent the WHOLE object (BUFFER 250 -> 96 by 172 s at ~4 B/s);
  BRAVO drops it as a duplicate by id, but the sender pays the airtime and the step deadline expires.
  OBJECT_RESUME cannot help (no ACK = no confirmed prefix). Again 2026-11-26, seed 515 (gate A/B): the 900 B block
  delivered in one OFDM burst at 264.9 s, its ACK lost, resumed from byte 572 and 331 B re-sent at
  16-FSK-F past the step deadline - now the main remaining TNC short-scenario failure at 8 dB
  (2 of ~150 sessions). The lost ACK was a 25 ms ACK at
  1.1 dB on fading (BUG-ACK-STAIRCASE-UNMEASURED-FADING, fixed 2026-11-26). Not done: a receiver "object id N already delivered"
  signal would also save the re-send, but the tone ACK has no spare bit and the event is rare (1 in
  192 A/B sessions); the sender could then drop the object's unsent fragments except its last (no
  ARQ sequence yet, so ARQ-safe; the receiver drops the truncated copy as a duplicate by id). The same A/B's other
  failure: 11 sessions stalled at exactly 323/1223 B of a2b_900B (old build 5, candidates 6, genie 0;
  seeds 504/508/511/521/522/524) - the stall seen in sweep 21 (BUG-HOP-DESCRIPTOR-DROPS-WARM-TIMING).
  **UPDATE 2026-12-06 (triage):** still open: a resent, already-delivered object is dropped silently
  (`connection_handlers.cpp:1351/1384/1398`), nothing tells the sender. The last sentence's attribution
  is stale: the 323/1223 B stall was BUG-OBJECT-REGRID-RESTARTS and BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK
  (both fixed 2026-11-26). Re-run TNC Good 8 dB seeds 506 / 515 short at HEAD (StationCore) before
  designing an "already delivered" signal.
- **BUG-FOLLOW-UNBOUNDED-RESETS-RUN** (P3, open; fix A/B-NEUTRAL 2026-11-26, not shipped): the up-crossing
  gate's run (1, doubling to 8 after failed crossings) restarts on any clean burst whose pick is not a
  physically bounded OFDM rung, including clean MC-DPSK bursts whose data-aided reading has no physical
  cross-check (TNC Good 8 dB: -1.2..+0.3 dB readings, ~5 dB under the channel on a peak-limited TX):
  18 broken runs of 2-8 in 48 sessions. Fix tried: such a burst is neutral, a loss still restarts
  (`UpCrossingGate::observe(clean, rung, evidence)`). TNC short, Good, seeds 525-548 vs e48fa196:
  48/48 both, 8 dB 0.97x (t -0.5), 15 dB 1.04x (t 1.0); OFDM commands 43 -> 38. No gain: patch in
  `git stash` ("up-gate neutral evidence").
  **UPDATE 2026-12-06 (triage):** unchanged: `UpCrossingGate::observe(clean, rung)` has no evidence
  argument (`connection_policy_follow.hpp:47-56`); a pick without a physical reading still passes
  `kRungIdxNone` and restarts the run (`connection_follow.cpp:565-571`). The A/B was neutral; low
  priority.
- **BUG-HOP-DESCRIPTOR-DROPS-WARM-TIMING** (P3 2026-12-06, open 2026-11-25): an up-crossing's first OFDM burst gets
  **MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** Good, 21 KB, profile 2 -> 8 dB and 2 -> 15 dB at 80-90 s, seeds 51-54: 8/8 PASS (232-357 s and 183-209 s). A first OFDM burst got no ACK in 2 of 8 runs (seed 54, both profiles). It still happens, rarely, and costs one round.
  no ACK and the sender crosses back (TNC sweep 16, ITU Good 8 dB seed 415 bulk_then_short: four up/down
  cycles). BRAVO's OFDM listener decoded the descriptor (R1/4 -> R1/2, `current_anchor=LIGHT`), reset to
  COLD expecting a full chirp anchor, missed member 1, joined at frame 2 (LATE-JOIN) and decoded 0/40
  codewords. Sender and receiver disagree on a rate-switch group's anchor: under structure acquisition
  (ULTRA_FAST, default since 2026-11-09) the sender never sends the full anchor on a descriptor-committed
  switch (`desc_switch_anchor ... && !structure_acq`, connection.cpp) and the descriptor says so
  (`current_group_full_anchor` = the encoder's `force_full_group_start`), but
  `decode_policy::keepDescriptorWarmHandoff` still demotes warm handoff on every mode hop (the F164 rule,
  from when every commit carried a full anchor). Sweeps 14-17: all 86 hop groups took the cold path
  (0.73 mean delivered, 15 % zero) vs 449 warm same-mode groups (0.88, 6 % zero) - confounded by the
  channel change that caused the hop.
  **A/B REJECTED the obvious fix (2026-11-25):** keeping warm timing on a LIGHT rate-switch group
  (follow the descriptor's flag, drop the hop rule) lost ~9 % on the GUI gate - ITU Good 15 dB 21 KB
  1808 -> 1648 bps mean, a 2 -> 15 dB crossing profile 970 -> 883 bps, 7 of 8 seed pairs slower, all 16
  PASS. The groups after a switch decoded worse warm (3/4, 2/4, 1/4) than through the cold re-acquisition
  (mostly 4/4): the warm state is stale across a rate switch, as the F164 rule says. Reverted. What
  remains is the crossing case where the cold search MISSES member 1 entirely (seed 415: no member-1
  acquisition after the descriptor, a LATE-JOIN at frame 2, 0/40): the next step is why the cold
  search missed a light member whose position the descriptor fixes.
  Found: structure acquisition at the floor - member 1 fell under the detector (the seed-415 crossing ran
  at a physical 2.8 dB; frame 2 acquired at rho 0.63), in the good runs it acquires at rho ~0.96.
  **Second A/B, also no ship (2026-11-25):** a full chirp+LTS anchor on the first burst after every
  up-crossing (one-shot, structure acquisition or not; patch kept in the session scratchpad,
  `follow_up_anchor.patch`, with a WaveformFollow test that fails without it). GUI, ITU Good, profile
  2 dB -> 8 or 15 dB at 80-90 s, 21 KB, seeds 51-54, 16/16 PASS: 2->15 948 -> 983 bps (+3.7 %),
  2->8 668 -> 613 bps (-8 %, one seed 740 -> 440 with five crater groups later in the run), totals
  flat; first-burst no-ACKs 3 -> 2. The failure is rare on the GUI (3 of 16 baseline runs) and the
  fix costs ~1.2 s per crossing: not proven, reverted. Both arms crossed up at 72 s while the profile
  still read 2 dB - the crossing is decided on fading-crest readings, which is the 0-5 dB tuning item.
  More occurrences (TNC sweep 21, 2026-11-25): ITU Good 8 dB seed 425 short (11 crossings, 323/1223 B in
  240 s) [the 323/1223 B stall was BUG-OBJECT-REGRID-RESTARTS, fixed 2026-11-26], AWGN 3 dB seed 426 bulk_then_short (4096/6000 B in 600 s). Sweeps 17-20: 0 of 280.
  **UPDATE 2026-12-06 (triage):** STILL OPEN, P1 -> P2 (re-rated 2026-12-06: 3 of 16 GUI baseline runs,
  0 of 280 TNC runs in sweeps 17-20, and the cold path has changed since). Structure acquisition is
  unconditional since 2026-12-04 (R15/R19; `structure_acq` is gone), and the sender anchors only a 500
  Hz switch to a low rung (`desc_switch_anchor`, `connection_arq.cpp:1349-1352`,
  `rateSwitchCarriesAnchor`). The hop demotion is unchanged (`keepDescriptorWarmHandoff`,
  `streaming_decode_policy.hpp:20-26`, called at `streaming_ofdm_decode.cpp:1700-1705`); its comment at
  `streaming_ofdm_decode.cpp:1683-1691` ("the SENDER arms a full chirp+LTS anchor on EVERY mode commit")
  is stale. Member-1 acquisition changed since: the structure template spans the shortest frame
  (9e344875), the light search runs only on the warm cadence (c14d5a84), and a descriptor-lost member is
  tried at the commanded rung (520c634d). NEEDS MEASUREMENT: `tools/gui_qso_scenario.sh --channel good
  --snr-profile 0:2,80:2,90:8 --file-kb 21 --cfo-hz 7.3 --seed S` and the same with `90:15`, seeds
  51-54; count first-burst no-ACKs after the up-crossing (3 of 16 on 2026-11-25).
- **BUG-CHIRP-HINT-UNVERIFIED** (P3, open; the hint STAYS): removing the dual-listen chirp hint was tried
  2026-11-24 and REVERTED. In the first sweep without it (sweep 13, 70 runs) two transfers ended with
  "never reported BUFFER 0": the receiver had the whole file, its final ACK was lost, and the sender's
  one-frame resends (each behind a full chirp) were locked by the receiver's MC-DPSK decoder and never
  found by its OFDM decoder, whose structure detector missed every one; none of ~700 earlier runs with
  the hint showed it. The "6 delivered frames from 365 hints" count was too crude to see that these
  resends are the frames it rescues. Still true: most hints fire on genuine MC-DPSK frames, and hinted
  decodes of OFDM frames often read the LTS at the noise floor. Next: hint only after the MC-DPSK
  decode failed, and a CTest that exercises the replay (the floor-consumed check dropped it in a test).
  **UPDATE 2026-12-06 (triage):** unchanged: the hint fires on every connected MC-DPSK chirp lock
  (`streaming_sync_acquisition.cpp:724-728` -> `modem_dual_listen.cpp:203-215` ->
  `StreamingDecoder::noteExternalChirpAnchor`, `streaming_decoder.cpp:1663-1669`). A CTest now drives a
  late hint after a delivered group (`BurstStaleGeometry`,
  `tests/test_burst_stale_geometry.cpp:820-845`). Next unchanged: hint only after the MC-DPSK decode
  failed.
- **BUG-OFDM-FLOOR-STAYS-MCDPSK** (CLOSED 2026-12-06, measured): at a true AWGN 3 dB on a peak-limited TX, OFDM QPSK R1/4 lost
  **MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** AWGN 3 dB, 6 KB, seeds 201-205: all ran OFDM QPSK R1/4 to the end, 138-143 s, 0 RTOs; seed 203 started on MC-DPSK 16-FSK-F and crossed UP at 46 s. No run stayed on MC-DPSK after a crossing down.
  whole rounds (two ARQ aborts), the sender crossed down, and the DQPSK selection (reading -0.8 dB, PAPR
  correction -2.9 dB) stayed under the 2.5 dB floor for the rest of a 6 KB transfer (~25 bps, TNC seed
  203). The marginal zone the floors were set in; needs a multi-seed GUI look, not a threshold nudge.
  **UPDATE 2026-12-06 (triage):** STILL OPEN, NEEDS MEASUREMENT. The follow's up-crossing floor is still
  AWGN 2.5 / Good 5 (`kOFDMFollowFloorAwgnDb`, `waveform_selection.hpp:105-106`, applied via
  `ofdmFollowFloorShiftDb`), while the connect pick uses 0.5 / 2.0 (`:45`, `:67`): the same two-scale
  issue as BUG-FOLLOW-ENTRY-TWO-SCALES, which owns the fix. **UPDATE 2026-12-11:** that bug is closed
  (f8b31018, slice 3b): the follow and the connect pick judge the one channel SNR against one floor
  table (`kOfdmChannelFloor*`, 0.5 / 0.5 / 11.5 dB on the dial, `waveform_selection.hpp`); the follow
  floors and `ofdmFollowFloorShiftDb` are gone. This bug's own check is still unrun on the new floors. GUI cases: `tools/gui_qso_scenario.sh
  --channel awgn --snr-db 3 --file-kb 6 --cfo-hz 7.3 --seed S`, seeds 201-205; settled if no run spends
  the rest of the file on MC-DPSK after one crossing down.
- **BUG-CLOSE-LOST-IN-LONG-FADE** (P2): on ITU Good 8 dB a close can still miss the peer when its copies
  (8 s apart on OFDM, the last on MC-DPSK) all land in one fade - at 0.1 Hz Doppler a deep fade lasts
  ~10 s (sweep3 good_8_s101 pingpong: copy 2 |llr| 0.1, copy 3 the MC-DPSK one failed LDPC in the same
  trough). The peer, idle, then stays CONNECTED until its host ends the session (an idle session has no
  supervision). Candidate fixes: space the close's last retry beyond the coherence time
  (`coherenceTimeMsForDoppler`), and an idle-session keepalive with a link-loss bound. Needs measuring.
  **UPDATE 2026-12-06 (triage):** still open. The DISCONNECT retry spacing is
  `min(coherenceTimeMsForDoppler(...), 8000 ms)` (`connection_session.cpp:851-857`,
  `kRetxTroughDeferAbsCapMs`), i.e. still under a ~10 s Good fade; 3 retries, the last on MC-DPSK
  (`connection.cpp:916-936`). A link-loss bound now exists only while data or an ACK is owed
  (`peerSilentLinkLostMs`, 180 s, `connection_session.cpp:661-670`, BUG-IRS-NEVER-NOTICES-LOST-PEER); an
  idle session still has no supervision (`connection.cpp:611-616`).
- **BUG-FOLLOW-UPCROSS-FLAPS-ON-MODERATE** (CLOSED 2026-12-06, measured): TNC sweep3 moderate_16_s102 short: the receiver
  **MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** Moderate 16 dB, seeds 102-106, three 'Relay' messages and an 8 KB file: 10/10 PASS (messages 39-64 s, files 62-85 s, 1000-1590 bps). One crossing in total (seed 103, up). No flapping.
  commanded OFDM QPSK R2/3 cw8 twice (30 s apart), the sender's first OFDM burst got no ACK each time
  and it fell back to MC-DPSK; each crossing re-gridded the 120-byte message and after two it was
  abandoned (`attempt limit 2`) - the TNC then ended the session (BUG-TNC-SEND-FAILURE-SILENT, as
  designed). The up-crossing pick is too optimistic on Moderate (R2/3 at a 16 dB reading), and a
  crossing the link forced should perhaps not count against the message's regrid budget. PHY rate
  policy: needs a multi-seed GUI look (with BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB).
  **UPDATE 2026-12-06 (triage):** half fixed: a receiver-commanded crossing no longer spends the
  message's regrid budget (`receiver_commanded_geometry_change_`, BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP,
  2026-11-24) and OBJECT_RESUME (2026-11-26) resumes instead of restarting. The sender's own fall-back
  after an unacknowledged first OFDM burst still counts against `kMaxMessageGeometryRegridAttempts` = 2
  (`connection_follow.cpp:635`, `connection.hpp:1014`), and the up-crossing pick on Moderate is
  unchanged. NEEDS MEASUREMENT: `tools/gui_qso_scenario.sh --channel moderate --snr-db 16 --cfo-hz 7.3
  --message-only --message Relay --message-count 3 --seed S`, seeds 102-106, and the same with
  `--file-kb 8`; count failed first OFDM bursts after an up-crossing and abandoned messages.
- **BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB** (FIXED 2026-12-06, INV-FADING-CLASS-001; was NOT REPRODUCED on main d063b121, 2026-11-27, kept for
  watch): TNC marathon ITU Good 10 dB seed 43, session 4 (connected on 16-FSK-F in a fade) once read a
  selection SNR of 8-14 dB on every clean burst and still picked Robust-Mid 16-FSK-F (~105 bps for
  >10 min). Re-run on d063b121 (7.3 Hz): seed 43 full marathon PASS 5/5 sessions in 2436 s, seeds 44-45
  four sessions each; every MC-DPSK spell crossed up on its first clean burst ("COMMAND OFDM (run 1)",
  fading 0.15-0.34, sel 0.4-6.8 dB), none picked an MC-DPSK rung. Mechanism if it returns: a session
  that CONNECTS on MC-DPSK has no OFDM spell, so `sessionLadderPick` classifies on the handshake's
  pooled fading index (a fade at connect can read Moderate -> 14 dB floor) - read `fading` in the pick
  log first.
  **UPDATE 2026-12-06 (triage):** P4 (watch). Not reproduced since 2026-11-27. The mechanism is still
  possible: a session that connected on MC-DPSK has `follow_spell_fading_` NaN and classifies on the
  handshake pool (`rateSelectionFadingIndex`, `connection.hpp:808-812`). Close if the next TNC marathon
  at Good 10 dB does not show it.
  **REPRODUCED 2026-12-06, P4 -> P3:** TNC sweep on ea23b77d, ITU Good 5 dB seed 42, bulk_then_short.
  The CONNECT met a fade: two DBPSK copies failed and the 16-FSK retry decoded at -4.3 dB. Its own
  fading index, 0.99, was the only fading reading of the session. The pick was Robust-Mid at sel
  -1.4 dB, correct at that SNR. Every follow pick in the next 590 s then classified on that 0.99
  (Moderate, shrunk to 0.86-0.92 by the cluster count), so the follow floor stayed at 14 dB through
  burst selections of 1-10 dB. The session stayed on 16-FSK-F / DQPSK at 39-147 bps and moved 3.3 of
  6 KB in 600 s. Seed 43 connected on OFDM (fading 0.23) and passed in 305 s.

  Why nothing refreshed the class:
  - In a session, MC-DPSK frames publish no fading (`noteDecodedFrameFadingIndex` notes it only for
    handshake frames and OFDM data frames).
  - The dual-listen OFDM listener reads each MC-DPSK burst's training as an LTS. Its "single frame"
    index on that is garbage (0.923, 0.000; `no pair evidence; chi=0.5`), but its decode fails, so
    nothing reaches the class.
  - Publishing the MC-DPSK demodulator's own index would not fix it as it stands. The DBPSK-path
    temporal term read 16-FSK frames at 5-80 (medians across the sweep's sessions, tails 200-1000),
    and the connect-time 16-FSK index does not separate the classes on one reading: Good read
    0.36 / 0.49 / 0.99, Moderate 0.59.

  **Measured, then FIXED (2026-12-06, INV-FADING-CLASS-001):** one CONNECT's fading reading over 40
  frames per cell (`tools/lowsnr_floor --connect`, -4..20 dB):

  | index | AWGN | ITU Good | ITU Moderate | ITU Poor |
  |---|---|---|---|---|
  | 16-FSK | 0.06-0.08 | 0.47-0.64, sd 0.15-0.24 | 0.58-0.68, sd 0.10-0.20 | 0.60-0.71 |
  | DBPSK | 0.08-0.13 | 0.39-0.53, sd 0.12-0.15 | 0.48-0.57, sd 0.07-0.13 | 0.50-0.57 |

  The index separates AWGN from fading and nothing else. The Good/Moderate centers the 0.76 boundary
  was derived from (0.62 / 0.90) belong to the July estimator. A reading above 0.76 is the upper tail
  of any fading channel (about a quarter of single 16-FSK readings on Good), not evidence of Moderate.

  Fix: `connection_policy::fadingIndexClassInput`. The index alone classes AWGN or fading (Good); a
  reading at or above the Good boundary enters as the representative Good channel (0.40), in
  `entryClassificationFadingIndex` and `coherenceAdjustedFadingIndex`. Moderate comes only from a
  confident Doppler-coherence verdict. The connect pick's Moderate saturation bound became unreachable
  and was deleted; the Good class's affine basis still takes the saturated MPM@20 reading into OFDM.

  **A/B** (A = 4153c7fe, B = 2d879d2b, --cfo-hz 7.3, 2 KB wideband; TNC bulk_then_short Good 5 dB):
  - **Where the rule fired**, B classed a high reading Good where A classed it Moderate:
    - GUI Good 2 s45: A raw 0.95 -> Moderate, Robust-Mid, 16 Moderate follow picks, ended on DQPSK
      (401 s, 50 bps); B raw 0.98 -> Good, OFDM (142 s, 170 bps), 2.8x.
    - TNC Good 5 s42, the reproduction: B raw 0.98 -> Good, the follow crossed up (163 s against A's
      288 s; this time A's reading was 0.79 -> Good).
  - **Everywhere else** both arms made the same class decisions, so the rule did not fire:
    - GUI Good 0 s42-44 and Good 2 s42-44;
    - Moderate 10 s43 and Moderate 15 s42 (both arms classed them Good, as the measurement predicted);
    - TNC s43-45;
    - the Moderate 10 s42 / s44 reruns (55 / 55 s, 44 / 42 s).

    The gaps there run both ways (Good 2 s44 115 vs 176 s, TNC s44 245 vs 292 s against Good 2 s42
    428 vs 343 s, TNC s43 418 vs 288 s): the Good 0-5 dB fading spread, not attributed.
  - **Full `ctest -LE slow`:** 129/129 pass. **Replay corpus:** IDENTICAL.
- **Interactive turn cost** (P2, by design for now): a direction change costs the TNC's 1.5 s
  bulk-quiet staging + the TURN_REQUEST/TURNOVER exchange (two full-anchor control frames) + the data-turn
  guard: a short reply takes ~10 s (AWGN 10 dB, TNC ping-pong) against ~4 s for a same-direction message.
  The 1.5 s keeps one host send from being split across the interactive and bulk paths (independent ARQ
  sequences: a split could reorder it); cutting it needs a single ordered transport for both.
  **UPDATE 2026-12-06 (triage):** P2 -> P3 (re-rated 2026-12-06): the TURN_REQUEST / TURNOVER pair rides
  the 0.21 s light preamble since 2026-11-30 (8772a16c, `modem_engine.cpp:388`), not two full-anchor
  frames (reply 11.7 -> 9.0 s per the 2026-11-30 CHANGELOG). The 1.5 s staging is unchanged
  (`kDataTxBulkQuietMs`, `tnc_session.hpp:146`); cutting it still needs one ordered transport.
- **Anchor age ignores light-LTS singletons** (P3): `ModemEngine::msSinceLastGroupAnchor` reads only the
  primary decoder's last full anchor; a standalone frame acquired by light LTS does not stamp it. Moot for
  marked singletons (their ACK is a completed-turn ACK) but stale for unmarked asynchronous ACKs.
  **UPDATE 2026-12-06 (triage):** P4, narrowed: `msSinceLastGroupAnchor` now reads the latest group
  start from any path (accepted anchors including structure acquisition, group arms, late joins, a
  delivered group's own anchor - `streaming_decoder.hpp:631-661`, 2026-11-27). Only a standalone frame
  acquired by light LTS on the warm cadence stamps nothing, and the listener decoder is not read.

### BUG-CFO-DRIFT-NOT-FOLLOWED-ON-AIR (open, 2026-12-01; downgraded by measurement) — P3: kChirpTrustCorr (0.85) is a simulator-SNR prototype

**UPDATE 2026-12-06 (triage):** unchanged: `kChirpTrustCorr = 0.85` (`cfo_policy.hpp:22`) still gates
the median vote (`cfo_tracker.hpp:192-193`) and the low-confidence clamp (`cfo_policy.hpp:60-88`);
e44be0f0 (a CFO step proven by the CRC of the frame that failed) added a step path but no on-air vote.
Next unchanged.

`kChirpTrustCorr` gates the session median's vote (`CFOTracker::noteTrustedChirp`) and the
low-confidence clamp. Chirps on air lock at 0.36-0.6 (noise, not multipath: the chirp's 31 dB
processing gain keeps its timing to ~0.1 Hz of CFO even at -10 dB), so no on-air reading votes and a
drift inside the 4.8 Hz phantom bound is clamped to the first value until it crosses the bound
(INV-CFO-007 then takes it as a step). Measured (GUI `--cfo-profile`, 2026-12-01): the clamp is
harmless there - the MC-DPSK DPSK demod fits and removes each frame's residual dial CFO (+-5.9 Hz
DQPSK) and OFDM's pilot feedback follows it: AWGN 12 dB OFDM +4.5 Hz in 2 min 2010 / 1910 bps (main /
fixed), AWGN 2 dB MC-DPSK +4.5 Hz in 3 min PASS both; a drift that crosses the bound is followed by
steps (ITU Good 12 dB +30 Hz in 3 min: main FAIL, fixed 370 bps). Remaining: replace the raw
correlation test by the peaks' significance against the correlation floor and the distortion
against the noise-limited ceiling sqrt(s/(1+s)), so on-air chirps vote in the median.

### BUG-BLANKER-FADE-UP-LAG (open, 2026-12-01) — P3: a fast fade-up can outrun the blanker's envelope

**UPDATE 2026-12-06 (triage):** unchanged: `kEnvelopeTimeConstantS` 0.085 and the 2x level-step re-seed
(`src/dsp/impulse_blanker.hpp:44-49`, `:109`) are as first committed (294dc33d).

The receive blanker (INV-RX-BLANKER-001) judges |x| against a slow envelope (tau 85 ms). On ITU Poor
(1 Hz Doppler) a fade recovering by 15-20 dB within ~100-200 ms leaves the envelope behind by up to
~3x, so clipped-OFDM peaks (~3x the mean |x|) can cross 7.3x before the block median trips the 2x
level-step re-seed. GUI ITU Poor 15 dB: 113 samples blanked in a 147 s session (76 at the first PING's
arrival, ~2 events during data); Moderate 20 / Good 15: 56-61. Small, but it is signal, not noise.
TRIED 2026-12-01, not shipped: judging against max(envelope, block median x E|x|/median|x| of Gaussian
audio = 1.183). A synthetic test (clipped OFDM rising 25 dB in 120 ms, once a second) went from 710
blanked samples to 0, and ITU Poor GUI sessions from ~155 to 0-58 - but the Poor transfer times did not
improve (3 seed pairs: 102 / 122 / 101 s with the envelope, 114 / 157 / 152 s with the median), and QRN
0 / 3 dB got slower too (124 -> 233 s, 111 -> 173 s), while the 80m QRN bed lost 77 % of its blanking (0.596 -> 0.135 % of samples: inside a crash
the block median rises and the impulses in it are no longer cut). The cost of these false blanks on
fading is not established (GUI fading OFDM sessions with 20-48 blanked samples had 1-3 more resends in
2 pairs). A fix must keep blanking inside crashes - e.g. cap how fast the reference may rise at the
fastest physical fade (ITU Poor's Doppler) - and needs a paired multi-seed measurement.

### BUG-SNR-BLIND-TO-CRASHES (partly fixed 2026-12-01) — P2: the receiver's noise estimates miss atmospheric crashes

**UPDATE 2026-12-06 (triage):** items (2) and (3) unchanged: the data-aided reading is still the mean of
per-block ratios (`multi_carrier_dpsk.cpp:1367-1430`) and the physical reading's noise the inter-chirp
gap (`streaming_sync_acquisition.cpp:770-827`, `measureBurstNoiseReference`). The noise-bin SNR is computed
(`multi_carrier_dpsk.cpp:1827`, `getNoiseBinSNRdB`) but only logged. Next: route the noise-bin reading
and re-tune the entry cap, fading basis and codeword thresholds in the same change as
BUG-PHYSICAL-SNR-RING-MIXED-SCALES.

Atmospheric noise (QRN) is crashes of tens of ms over a quieter floor; the blanker (INV-RX-BLANKER-001)
removes only the impulses over 7.3x the envelope. Every noise estimate the connect pick used saw the
floor BETWEEN crashes: (1) the MC-DPSK fading index subtracted the median decided-step residual, so the
crashes' power swings read as fading (0.26-0.44 at 0 / -4 dB on an 80m QRN bed, a Good class), and the
pick added the fading basis (+6.6 dB) and entered OFDM at a true 0 dB (GUI: one frame resent 8+
times, 1 KB in 168-269 s); (2) the data-aided reading averages per-block SNRs over 0.2 s blocks (the
mean of the ratios, ruled by the clean blocks) with a bounded phase error, ~2 dB high on QRN; (3) the
physical reading's noise is the ~60 ms inter-chirp gap, one snapshot, 4-8 dB high at a true 0 dB;
(4) the DPSK LLRs carried one scale per frame, full confidence inside a crash.
FIXED (1), (4) and (5): the noise bins between the DPSK carriers and the non-maximal 16-FSK tones
measure each symbol's noise (INV-MCDPSK-NOISE-BINS-001); the fading index subtracts the noise's own
variance, each symbol's LLRs carry its own noise, and the 16-FSK reading uses the frame's mean noise. OPEN (2), (3): the noise-bin SNR (ratio of the means) reads AWGN
within 0.5-1.9 dB of the calibrated reading where the gap-referenced physical reads 2-8 dB low
(17.4 vs 25.4 at 25 dB), so it is the principled physical reference - but the entry cap, the fading
basis and the codeword-count pick are tuned on the old offset (BUG-PHYSICAL-SNR-RING-MIXED-SCALES)
and move together with it. On the GUI the CONNECT's noise-bin SNR read within ~1 dB of the truth on
AWGN, Moderate, QRN and power-line noise where the data-aided reading read +2.4..+4 dB high on the
three real-noise beds (QRN 8 dB: 6.5 vs 2.55) - it is the candidate MC-DPSK reading once the connect
pick's fading basis (which exists to lift the fade-effective reading) goes with it.

### BUG-PHYSICAL-SNR-RING-MIXED-SCALES (open, 2026-12-01) — P3: the physical-SNR ring mixes chirp- and data-span-referenced samples, ~5 dB under the dial under a peak-limited TX

**UPDATE 2026-12-06 (triage):** unchanged: the ring takes chirp samples with the lift taken back off
(`streaming_sync_acquisition.cpp:840-921`, `noteChirpSpanPowerSample`) and data-span / OFDM samples (`streaming_decode_metrics.cpp:63`, `:156`). Do it with
BUG-SNR-BLIND-TO-CRASHES (one peak-referenced convention, then re-measure).

The decoder's physical-SNR ring (the entry cap's "dial convention", the SNR sanity test) holds chirp
samples (pre-lift chirp: 4-6 dB under the burst peak) and data-span / OFDM samples (average power
under the peak by each waveform's crest). Under the gate's peak-limited TX model (`--tx-model
hardware`, default since 2026-11-21) the ring reads ~5 dB under the dial at AWGN 20 dB (15.1 +- 2.1)
and the entry cap, the fading basis and the codeword-count pick are tuned on that offset: reading the
lifted chirp at the dial (19.3 +- 4.1) raised the ITU Good 6 dB entry to 8-codeword frames and lost
throughput. INV-MCDPSK-CHIRP-PEAK-001 now keeps the chirp samples on the pre-lift convention. A
principled fix references every sample to the transmit peak and re-measures the cap / basis / CW
thresholds against it.

### BUG-MEASURE-ACK-FER-SESSION-CONFIGS (open, 2026-11-22) — P4 (tool; re-rated 2026-12-06)

**UPDATE 2026-12-06 (triage):** P3 -> P4, narrowed: `burst_chunk` recovers bursts again
(BUG-HARNESS-BURST-CHUNK-STALE, fixed) and served as verification bench for 520c634d and
INV-RATE-EVM-004. Remaining gaps: its TX chain is `StreamingEncoder::encodeBurstLight`
(`tools/measure_ack_fer.cpp:1475`), not `ModemEngine::transmitBurst` (no TX filter, lead-in or chirp
lift), and the burst descriptor is off by default (`:131`). `data4_light` is a single light-preamble
frame.

_Filed as:_ BUG-MEASURE-ACK-FER-SESSION-CONFIGS (open, 2026-11-22) — P3 (tool)

- `measure_ack_fer` configs `data4_light` and `burst_chunk` do not model a connected session's
  burst (descriptor, compact frames, structure acquisition); their FER does not predict the GUI.
  Use the GUI gate or the `--frame-log` paths that run the production geometry.

### BUG-ESCAPE-MODECHANGE-ON-HEARD-LINK (open, 2026-11-27) — P4 (re-rated 2026-12-06): the sender's escape-drop handshakes even when the peer is heard

**UPDATE 2026-12-06 (triage):** P3 -> P4: code unchanged (`executeEscapeDrop`,
`connection_rate.cpp:81-161`; its comment at `:122-126` still says escapes fire on silence while
`escapeHasPeerEvidence`, `:1118-1131`, requires an ACK), but 0 escapes in 35 GUI runs since the
hold-must-pay demotion.

_Filed as:_ BUG-ESCAPE-MODECHANGE-ON-HEARD-LINK (open, 2026-11-27) — P3: the sender's escape-drop
handshakes even when the peer is heard

`executeEscapeDrop` always goes through `requestModeChange` (comment: escapes "fire on zero-ACK
evidence"), but `escapeHasPeerEvidence` lets them fire only after the latest round drew an ACK. GUI
ITU Good 20 -> 6 dB, seed 63 (84e66262): "ESCAPE-drop R1/2 -> R1/4 (frame stuck, missing from 5 ACKs)"
at 226 s, the MODE_CHANGE timed out four times (60 s) while the descriptor and ACKs still got through,
then the follow crossed down. Since the hold-must-pay demotion (d063b121) the receiver demotes first:
0 escapes in 35 GUI runs (the pad-only arm: 1). Direction if it reappears: with an ACK in hand, ride a
DESC-SWITCH like the receiver-commanded demote (era-safe via the commit's ARQ abort).

### BUG-ENTRY-PROBE-COST (open, 2026-11-12) — P3: every session's first OFDM group runs at QPSK R1/2 whatever the connect pick

**UPDATE 2026-12-06 (triage):** still open; the A/B switch it names is gone: `ULTRA_ENTRY_PROBE` was
frozen ON and deleted in 8fe92b8f (2026-11-29), so a rig A/B needs a temporary switch.
`capRxAuthorityInitialRung` (`waveform_selection.hpp:475-483`) applies wideband only
(`entryRateCapsApply`, `connection_rate.cpp:41-43`); the rig-history comment is at
`connection_handlers.cpp:420-424`.

`capRxAuthorityInitialRung` (waveform_selection.hpp) sends the first coherent group at QPSK R1/2
when the receiver authority is on ("the CONNECT measurement is made on MC-DPSK and does not predict
the first coherent-OFDM payload margin reliably on a fading channel"). Evidence from the 2026-11-12
GUI matrices (245 sessions, all starting at 20-25 dB: ITU Good 20 and AWGN 20/25): the connect pick
was 8PSK R2/3 every time; the QPSK R1/2 first group delivered 5/5 in 243/243 sessions with a verdict,
and the next command was at or above the pick in all of them (8PSK R2/3 x172, 16QAM R2/3 x39 on Good;
32QAM R2/3 x28, 16QAM R2/3 x4 on AWGN). At 20 dB the cap never saved a group; it costs one group at
half the pick's bytes, ~3-5 s per session (5 % of a 20 KB transfer). Not measured where it matters:
marginal SNR on fading (Good 12-16, Moderate 14-20), where the pick sits near its threshold.
Rig history (comment at `connection_handlers.cpp`): five real MPG@20 transfers disproved the former
R3/4 first-group cap - every first group was incomplete (11/25 frames) despite healthy acquisition,
while QPSK R1/2 then ran 24/24 groups clean. That predates the PAPR-corrected connect pick, the
control-frame whitening, the LTS timing fix and the CFO session reference, and hardware effects
(ALC/AGC settling on the first OFDM burst, the TX level gap) are not in the simulator - so the
answer is a rig A/B, not a sim one. `ULTRA_ENTRY_PROBE=0` (lockstep, added 2026-11-12) starts the
first group at the pick for that A/B. Direction if the rig agrees: choose the first rung by the
predicted first-group success at the connect reading's uncertainty for the measured class (the
latent controller's seed posterior), not by a fixed rung.

### BUG-CONTROL-RETRY-OVER-UNDECODED-ACK (open, 2026-11-12) — P3: a MODE_CHANGE retry keys while the peer's ACK is still in the decoder's backlog

**UPDATE 2026-12-06 (triage):** unchanged: the MODE_CHANGE retry gates only on `channel_busy_query_`
(`connection.cpp:851`); the decoder-evidence query `rx_activity_query_` is used only by
`handshakeChannelBusy` (`connection_session.cpp:571-575`). Cheap fix: hold the retry on
`rx_activity_query_` too, as the handshake retries do.
**UPDATE 2026-12-06 (spectral carrier sense):** not covered by INV-CS-SPECTRAL-001 - the ACK here had
ended on the air and was still in the decoder's backlog; the spectral sensor hears the air, not the
backlog.

The MODE_CHANGE retry waits only for the carrier sense to clear (`channel_busy_query_`, 30 ms polls; the
energy CCA when this was written, the spectral sensor since 2026-12-06);
the decoder runs ~1-2 s behind live audio, so a retry can key right after the peer's ACK ends but
before that ACK is decoded, and the key-down's echo clear discards it (GUI, follow off, Good 100 s
dip, seed 44, 152.58 s: the peer's ACK aired 151.18-152.6 s, the decoder was at 150.49 s of audio).
Listen-before-ACK holds a deferred ACK on new decoder evidence (INV-TONE-ACK-005); a control retry
has no such hold. Rare since the escapes need evidence (MODE_CHANGE now comes almost only from
them and the startup-probe rollback).

### BUG-MCDPSK-DOWNSTEP-PER-BURST (open, 2026-11-12) — P3: the MC-DPSK rate controller's down rule depends on the burst size

**UPDATE 2026-12-06 (triage):** unchanged rule: any loss at the commanded rung steps down
(`McDpskRateController::observe`, `connection_policy_rungs.hpp:215-222`, now with a `lowest_allowed`
floor; rungs 16-FSK / 16-FSK-F / DQPSK). `ULTRA_MCDPSK_WINDOW_MAX` was deleted in 8fe92b8f (window fixed
at 1-3, `kMcDpskMaxWindow`, `connection_policy_arq.hpp:435`), so the window interaction is bounded.
Still: decide on FER against break-even.

`McDpskRateController` steps DQPSK down on any frame lost in a burst. That is a decision on
P(burst holds a loss) = 1 - (1 - FER)^n, not on the frame error rate: at FER 10 % a 3-frame burst
steps down 27 % of the time, a 6-frame one 47 %. GUI 2026-11-12 (ULTRA_MCDPSK_WINDOW_MAX=8 vs 3, ITU
Good +3 dB): rate changes 10/3/8 vs 7/2/0 (follow off), 17 vs 5 in one follow-on run, and the
6-frame window's 13 % per-frame airtime gain (AWGN +3 dB: -8.5 %) did not carry to fading (mean
305 vs 304 s follow off). Direction: decide the down-step on the frame error rate against the
rung's break-even FER (the up-step already prices a failed probe), so the window and the rate
decision stop interacting.

### BUG-MCDPSK-SNR-HIGH-SNR-MODEL (open, 2026-11-11) — P3: both MC-DPSK SNR estimates drift above ~18 dB when the channel is not ideal

**UPDATE 2026-12-06 (triage):** unchanged for DPSK frames (analytic rectangular-symbol ICI subtraction,
`multi_carrier_dpsk.cpp:1350-1365`; no joint training fit). 16-FSK frames use their own ratio-of-means
reading since 2026-11-23. The noise-bin reading (BUG-SNR-BLIND-TO-CRASHES) is the cheaper fix path.

The MC-DPSK carriers are not orthogonal on the symbol grid (10.67, 16.76, ... cycles per 1024-sample
symbol), and both estimators model their mutual leakage approximately. Measured in
`MCDPSKSnrCalibration` (AWGN, 5 seeds) after the BUG-MCDPSK-TRAINING-SNR-CFO fix:
- **Training estimate, dial offset, high SNR.** Each carrier's channel is a separate correlation, so
  leakage from the other carriers and their images biases it. With an offset the image part turns
  with the absolute CFO phase and the bias swings: at 30 dB, -23.5 Hz reads 21.8 dB but -23.4375 Hz
  reads 25.7 (+-7.3 Hz 27.3 / 26.0; +-11.72 Hz 22.4 / 22.2; +-40 Hz 23.8 / 24.1). At 18 dB, -1.1 dB at
  -23.5 Hz. Within 0.3 dB of 0 Hz at 6-12 dB (gated).
- **Data-aided estimate, band-limited channel.** It subtracts an inter-carrier leakage computed
  analytically for unfiltered rectangular symbols. Any band-limiting (OTASim's shifter here, a radio's
  SSB filter on air) leaves less leakage, so the subtraction overshoots: +1.1 dB at 24 dB with the
  shifter engaged at 0.01 Hz, +1.6 dB at +7.3 Hz. +0.1-0.2 dB at 12 dB.

**Impact.** The training value is routed only for a failed MC-DPSK frame (the scalar session SNR, not
the connect pool), where the channel is below the OFDM entry floor. The data-aided over-read at 20+ dB
names OFDM there either way. **Fix direction:** one joint least-squares fit of all carriers (their
Gram matrix, image terms included) for the training channel, and the same leakage model for the
data-aided estimate; or the RRC pulse shaping of BUG-TX-SPLATTER-SYMBOL-EDGES, which makes the carriers
orthogonal enough to remove the problem.

### BUG-FOLLOW-DIP-COST (open, 2026-11-11) — P3: a dip cost ~9 % with follow on (now -3 %, see below)

**UPDATE 2026-12-06 (triage):** what remains is the 60 s-outage case: one-frame fallback-spell bursts
exist (`connection_follow.cpp:435-450`), probation exists only on the up-crossing (`:616-640`), none on
the down-crossing. BUG-POST-CROSSING-OVERCLIMB, named as remaining, was fixed 2026-11-12. The follow-off
arm this was measured against no longer exists (follow is unconditional since 2026-12-04), so a
re-measure can only be absolute.

GUI gate, ITU Good 20 -> 0 -> 20 dB (32-150 s), 20 KB, 6 seeds, dual-listen with the landing fix:
237.7 s mean against 218.0 s with follow off (paired +19.7 s, sd 15.8; 5 of 6 seeds slower). Follow
crosses to MC-DPSK after 60 s of silence; MC-DPSK carries ~6 B/s in the dip (a few hundred bytes) and
coming back costs (1) the MC-DPSK burst in flight when the channel returns (3 frames, 16 s) plus its
ACK, against OFDM's own resend at half an RTO, and (2) OFDM restarting with fresh ladder controllers
(short groups, authority climb) where follow-off resumes exactly where it was. Candidates: a fallback
spell that starts with single-frame bursts until MC-DPSK proves itself (faster return; costs MC-DPSK
throughput in a permanent drop), keeping the OFDM ladder state across a short spell, and for total
outages (60 s outage: +12..+20 %) a down-crossing on probation (no ACK for the first MC-DPSK burst ->
back to the OFDM rung). Worth it: the wins elsewhere are step-ups 3.3x and ramps/drops that fail or
stall without follow.
Part 1 (2026-11-11): one-frame bursts at the start of a fallback spell (transmit-side cap) and the
up-crossing pick bounded to the burst being acknowledged. Part 2: the pick's physical bound from the
same frames (the decoder's spell-wide ring held the dip: returned bursts at 10-15 dB selected at
-3.4..4.4 dB). Also the crossing ACK's repeat rejected as a candidate, and the spell no longer reads
the channel as AWGN. Most of the measured cost was other bugs (BUG-CCA-SILENCE-FLOOR,
BUG-MCDPSK-RESEND-NO-TURN-END). After the fixes (GUI, CHANGELOG): dips -3.0 % (follow faster), dip
length sweep -2.0 s, QSB even, 60 s outage +10 s (patience worst case). Remaining: the 60 s-outage
case and BUG-POST-CROSSING-OVERCLIMB; downgraded to P3.

### BUG-TX-SPLATTER-SYMBOL-EDGES (open, 2026-11-11) — P3: data symbols switch hard; their splatter shows on every waterfall

**UPDATE 2026-12-06 (triage):** unchanged for DPSK (each symbol restarts the carrier phase,
`multi_carrier_dpsk.cpp:155-160`, rectangular) and OFDM (no window in `src/ofdm/modulator.cpp`); the
16-FSK data rungs are phase-continuous (`mfsk_phase_`, `multi_carrier_dpsk.cpp:77-99`).

**What.** Operator report: the waterfall "isn't smooth". Measured on the transmitted audio
(`ultra ptx` = ModemEngine's TX path, `tools/tx_spectrum.py`):
- MC-DPSK: rectangular DPSK symbols. Each symbol also restarts every carrier's phase at 0, and the
  carriers (500-2500 Hz, evenly spaced) run 10.67, 16.76, ... cycles per 1024-sample symbol, so every
  boundary steps in phase: the 12 largest sample steps of a burst all sit at offset 1023 of 1024.
  Splatter: worst bin -20 dB against the in-band average, -36 dB average outside the band.
- OFDM: no symbol windowing and hard frame edges: worst bin -20 dB, edge rows -28/-30 dB.
The chirp edges (full-width clicks, the worst part on the waterfall) are fixed (2026-11-11).

**Modelled options (MC-DPSK, random DQPSK).** Whole-cycle carriers alone change nothing (the data
steps dominate). A raised-cosine transition of 2 ms gives -26 dB worst, 5 ms -47 dB, but blends ~23 %
of each 21 ms symbol: about 1 dB at the floor with today's rectangular-window receiver. The cost-free
path is root-raised-cosine pulse shaping with a matched receiver (the carriers are 285 Hz apart, so
each is shaped inside its own spacing): a receiver rework (filtering, timing, the data-aided SNR and
the margin test). OFDM: WOLA inside the cyclic prefix plus ramped frame edges.

**Impact.** Decoding is unaffected (the receiver integrates its own carriers). On air the radio's SSB
filter removes what falls outside its passband; what remains is inside our own channel. Below the
throughput work in priority.

### BUG-BACKSTOP-RACES-RTO (MITIGATED 2026-11-12: a re-confirm that cannot end before the resend is withheld) — P3: the backstop's re-confirm ACK fires as the sender's resend starts

**UPDATE 2026-12-06 (triage):** mitigation in code (`kAnchoredBackstopWindowMs`,
`anchoredBackstopReconfirmFits`, `connection_policy_arq.hpp:36/46-53`). Stale: `ULTRA_MCDPSK_ACK_REPAIR`
was frozen OFF and deleted in 8fe92b8f; a lost MC-DPSK first frame now continues its burst
(BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST, 2026-12-02). Remaining: an earlier re-confirm.

**What.** The anchored-burst ACK backstop (`streaming_sync_acquisition.cpp`, F165) fires 14.6 s
after an accepted anchor that framed no group and asks for a re-confirm ACK. Its comment says this
"beats the sender RTO (~air-end + 11.4 s) by ~9 s"; the sender's RTO has since shrunk (INFLIGHT-RTO
table, 8.0-15.6 s from the burst start), so on the GUI gate the backstop fires within about a second
of the sender's RTO resend: Moderate@10 s43, BRAVO backstops at 48.83 / 74.46 / 99.84 s against
ALPHA resends at 49.61 / 74.98 / ... (separate clocks, ~0.5 s apart); dial-15 hardware-TX run,
1.2 s before ALPHA's ACK window closed. A re-confirm keyed then lands on the resend's anchor: the
receiver blanks the chirp it needs to re-acquire, the next backstop fires, and the cycle repeats
(the 2026-11-10 run that keyed them: seven re-confirms over seven resends, 112 retransmissions,
FAIL). Listen-before-ACK cannot see that resend yet (no decoder evidence in its first ~1.5 s; the
energy CCA of the time missed it on fading; the spectral sensor since 2026-12-06 was not measured on this
case), so the re-confirm keeps the old age rule (INV-TONE-ACK-005), which
drops it — i.e. the backstop's ACK is effectively dead.

**Fix direction.** Derive the backstop deadline from the sender's RTO policy for the anchored
group (or its minimum when the descriptor is lost) so the re-confirm can land inside the sender's
listen window, minus the ACK airtime; or stop emitting a re-confirm that cannot arrive before it.

**Analysis 2026-11-12 (not implemented).** The sender listens from its burst's end to
start + RTO(n), with RTO(n) ~ 2 x air(n) + tail (INFLIGHT-RTO table: `burst_n + sack_hold_n +
tails`), n = frames in the burst - unknown to a receiver that lost the descriptor. No fixed timer
fits every n: it must fire after air(n_max) (~12 s) yet before 2 x air(n_min) (~6 s for one frame).
What can place it: (1) the burst's energy tail - fire when the in-band power reads as noise
(`frame_policy::inBandPowerReadsAsNoise`, as the MC-DPSK compact tail does), synchronous provenance,
right at the start of the listen window; the risk is a fade that reads as a tail mid-burst (the
ACK then keys over the burst, unheard, and blanks the frames the classic path could still decode);
(2) the receiver's last framed group at the commanded rung as the estimate of n. The listen-before-
ACK deadline rule ("energy-only busy sends it" after 2.5 s) is why an early asynchronous backstop
is not enough on its own. In the 2-minute 0 dB dips the backstop fires 1-5 times per follow-off
run and its re-confirm is lost to the channel anyway; the race matters at marginal SNR on fading
(Moderate@10), where a campaign is needed to judge any change. The MC-DPSK counterpart (a lost
compact burst draws no ACK) is handled by `ULTRA_MCDPSK_ACK_REPAIR` (turn-loss ACK at the burst's
tail).

**Update 2026-11-12 (mitigated).** Measured: in twelve GUI runs at ITU Good 5 dB every backstop keyed
0.4-2.1 s into the resend - the 14.61 s window (timed, besides, from the search's acceptance, 0.5-1.5 s
late) exceeds the INFLIGHT-RTO of most groups (QPSK R1/2 x4: 15.7 s; 16QAM R3/4 x16: 15.5 s), so the
re-confirm almost never fitted. Now timed from the anchor's training start, and withheld unless it
can end before the resend of the last framed group (`anchoredBackstopReconfirmFits`); the crater
verdict rides the next ACK. Extended the same day to re-confirms with decoded payload (the payload is
delivered; the next, cumulative ACK reports it), and the withheld one's pending delayed SACK is dropped
too - GUI 5 dB seed 46 keyed one 1.9 s into the resend, and a delayed SACK the provisional air gate held
to its 12 s ceiling keyed 0.5 s before it. Silent rounds at 5 dB (22 runs, 72): 37 the receiver's ACK
lost (12 keyed into the sender's own transmission), 24 a group start without its descriptor, 11
nothing acquired. Remaining: an EARLIER re-confirm (at the expected group's air end) would
reach the sender a round sooner - it needs the descriptor-lost group's size and the novelty rule for
the timer re-confirm (the age rule drops any re-confirm younger than 13 s).

### BUG-TX-LEVEL-HANDSET (open, 2026-11-10) — P3 cleanup: the OFDM data level is a hand-set number

**UPDATE 2026-12-06 (triage):** constants unchanged (`output_scale = 40`, `include/ultra/types.hpp:244`;
the 0.8 peak, `modem_engine.cpp:956`, and in the chirp lift, `:890`). Since 2026-12-02 500 Hz data is
clipped too (BUG-NARROW-NO-PEAK-CONTROL), so the "narrowband ~1 dB" figure is unverified; re-measure the
500 Hz data-vs-chirp peak with peak control on before counting it.

`ModemConfig::output_scale = 40` sets OFDM data loudness relative to the chirp ("to match chirp /
preamble levels"); since 2026-11-10 the modulator keeps the per-symbol power across geometries from
that reference (Parseval, N/sqrt(Ncar)), but the reference itself is arbitrary. Every transmission is
then peak-normalized to 0.8 (`ModemEngine::postProcessTx`, a headroom convention). Constant-free form:
set the data RMS so the expected per-frame maximum of the ~Gaussian OFDM signal, sqrt(2 ln n) x sigma
for n samples, equals the chirp amplitude, so data and chirp share the peak budget by construction.
Worth: wideband 0 dB (its data peaks already set the 0.8 peak), narrowband ~1 dB (data peak 0.71
under the chirp's 0.8). The receiver reads no level (SNR from ratios), and the simulator's 0.3048
in-band reference is a noise convention of the simulator only.

### BUG-NARROW-PILOT-REVISIT (open, 2026-12-02) — P3: narrowband pilots revisit each carrier every 373 ms (measured: small net effect)

**UPDATE 2026-12-06 (triage):** two-sided Wiener interpolation and the per-frame Doppler prior are the
only path since 015752ee (`ULTRA_WIENER_SMOOTHING`, `ULTRA_WIENER_DOPPLER_EST` deleted;
`prefillWienerPilots`, `channel_equalizer_pilot.cpp:122`); pilot spacing is still a per-rate count, the
same on both geometries, with no override (`ofdm_link_adaptation.hpp:53-93`; the per-rate spacing knobs
went in d1067910). Next: re-measure 500 Hz Moderate 22-26 dB 16QAM R3/4 against the 6.7 % genie carrier
before considering a seconds-based (wire-visible) spacing.

`recommendedPilotSpacing(mod, rate)` picks the scattered-pilot spacing per rung (8 for every coherent
rung up to R3/4, 5 for 32/64QAM R3/4), the same on both geometries. A scattered grid of spacing d
revisits each carrier every d symbols: 8 x 23.3 ms = 187 ms on wideband, 8 x 46.7 ms = 373 ms on
narrowband, whose symbols are twice as long. Light frames without a pre-roll on ITU Moderate
(0.5 Hz Doppler) put clipped 16QAM R3/4 at a 31-41 % FER floor from 18 to 26 dB, while a genie-
decision single carrier on the same channel reaches 6.7 % at 26 dB: the floor is mostly the estimate,
not the channel. PRELIMINARY spacing test (light frames WITH a noise pre-roll, a method later found to
mislock light sync on fading, see CHANGELOG 2026-12-02 night): spacing 8 53 % FER, 6 30 %, 5 23 %
(frames 13 % longer). Re-measured with full-preamble frames after a noise pre-roll (30 frames,
clipped, equal peak; best rung's goodput, spacing 8 -> 5): Moderate 16 / 20 / 26 dB 557 -> 565,
606 -> 635, 654 -> 699 bps (+1..+7 %); Good 14 / 20 dB 654 -> 609, 934 -> 889 (-5..-7 %); AWGN 14 dB
1078 -> 953 (-12 %). Denser pilots lower the FER (Moderate 20 dB 16QAM R3/4 57 -> 33 %, 8PSK R2/3
17 -> 7 %) but pay for it in airtime; a fixed change loses. Worth at most ~7 % as a channel-adaptive
density (receiver-commanded on Moderate-like fading). The Moderate 16QAM floor survives it (27-33 % at
spacing 5): its cause is elsewhere. The rule should be the revisit time in
SECONDS (coherence time), not a per-rung count; matching wideband's 187 ms gives d = 4 on narrowband.
Wire-visible (both stations must agree). Matrix across rungs and channels in progress
(`/tmp/phy500/pilot.sh`).

**Update 2026-12-03.** The staleness this entry measured is answered by two-sided interpolation
instead of denser pilots: `ULTRA_WIENER_SMOOTHING` (default on) pre-fills every pilot of the frame
into the Wiener history, so a cell's nearest pilot in time is at most half the revisit away and it is
interpolated, not predicted. Moderate 22 dB 16QAM R3/4 FER 42 -> 22 % with no pilot added. Kept open:
the residual gap to the genie single carrier (6.7 % at 26 dB) is not explained yet.

### BUG-NARROW-CONNECT-PICK-SCATTER (partly fixed 2026-12-03, AWGN class) — P2: the narrowband session's start rate came from a distortion-capped CONNECT reading

**UPDATE 2026-12-08 (a second consumer):** the FAST first CONNECT's threshold
(`ModemEngine::fastHandshakeForFirstConnect`, 6 dB) reads the same physical PONG reading. Measured with
`tools/lowsnr_floor --fast-policy` (paired FAST vs robust CONNECT per PONG reading, 60 trials per point):
the pair-excess bound (1 - T_fast/T_robust)/2 = 18 % holds from a reading of ~4 dB on a 500 Hz call
without an IF filter, ~8 dB behind one (`LOW_IF=1250-1750`: AWGN 10 reads 12.6 there, 5.8 without), so a
filtered 500 Hz call on ITU Good / Moderate at a reading of 6-8 dB sends a FAST CONNECT that fails
+0.27 more often than the robust one (~3 s expected loss per such call). An in-band (500 Hz) noise
reference fixes both consumers; no second threshold.

**UPDATE 2026-12-06 (triage):** AWGN-class rule in code (`connection_policy_connect_snr.hpp:499-502`).
Still open: the physical reading's noise reference is the 50-2950 Hz power
(`streaming_sync_acquisition.cpp:783-785`, signal `multi_carrier_dpsk.cpp:1239-1244`), so it
over-reads behind a 500 Hz IF filter; the ladder (`kNarrowCoherentLadder`,
`waveform_selection.hpp:222-228`) is still the cw4 8 / 12 / 15 / 17 dB column. An over-read pick matters
more since the 500 Hz adaptation is climb-only (it demotes only off a dead rung,
`flatFadingRungCommand`). Stale: `ULTRA_NARROW_RATE_ADAPT` (deleted 015752ee; climb-only adaptation is
unconditional). Next: an in-band noise reference, then the cw8 ladder re-measure.

The narrowband connect pick (`recommendDataModeForWaveform`, `kNarrowCoherentLadder`) reads ONE
4-carrier MC-DPSK CONNECT's data-aided SNR (+2.9 dB PAPR correction) and the session keeps that rate
(BUG-NARROW-NO-ADAPT). GUI 2026-12-02, AWGN, `--rx-filter 1250-1750`, seed 42: dial 20 -> data-aided
13.9 dB (QPSK R3/4); dial 15 -> 4.1 dB on one station, 9.8 on the other (-> QPSK R1/4: 110 bps,
476 s for 6 KB; the same session with rate adaptation climbed to 8PSK R2/3 and ran 450 bps);
dial 10 -> 2.0. The reading's average sits under the peak on a peak-limited TX like the wideband
CONNECT's (AWGN 10 wideband reads 3.9), but the single-frame scatter (~6 dB) decides the whole
session. Rate adaptation (`ULTRA_NARROW_RATE_ADAPT=1`) makes the start rung matter far less.

**Root cause (2026-12-03): the receive IF filter, which every 500 Hz station will have.** The scatter
is not reading noise. A calibration harness (the `MCDPSKSnrCalibration` method on the narrowband
preset, AWGN, 4 seeds; scratch, not committed) shows the 4-carrier estimators exact without a filter
(training / data-aided within 0.1 / 0.5 dB from -3 to 30 dB) and CAPPED behind a 500 Hz IF filter
(OTASim's `RxBandpassChannelModel` 1250-1750): true 10 / 20 / 30 dB read 12.3 / 14.3 / 14.6 (training)
and 7.0 / 9.6 / 10.0 (data-aided). The filter reshapes the rectangular handshake symbols, so the
carriers stop being orthogonal and leak into each other - a distortion floor in every phase-based
reading (a per-carrier arithmetic average instead of the pooled one was tried: 10.8 at true 20, no
fix). The power-ratio "physical" reading goes the other way: its noise reference is the
50-2950 Hz power, and the filter removes the noise outside 500 Hz, so it reads ~6.5 dB HIGH (26.5 at
true 20). The OFDM data decodes through the same filter (cyclic prefix, per-carrier equalization),
so only the readings are wrong. On fading the connect pick's fade basis lifts the capped reading and
lands near 8PSK R2/3 by accident; on AWGN the reading is used as is (GUI: dial 20 -> 5.1 dB ->
QPSK R1/2, 260 bps against 530 for the adapting arm).
Fix, in order: (1) a noise reference in the band the signal occupies, scaled to the in-band
convention (white noise: identical to today; behind any filter at least as wide as the signal:
correct), so the physical reading is filter-invariant; (2) the narrowband pick consumes it; (3) the
narrowband ladder re-measured on the 8-codeword frames (its thresholds QPSK R1/2 8, R2/3 12, R3/4 15,
8PSK R2/3 17 dB are cw4, Moderate-driven; the cw8 data put 8PSK R2/3 best from ~10 dB on Good and
~14 dB on Moderate). Meanwhile climb-only narrowband adaptation (`flatFadingRungCommand`) rescues a
low pick from the decoded frames' EVM, which the filter does not distort.

**2026-12-03, AWGN class fixed by the selection.** In the GUI (OTASim's noise and the idle-floor reference)
the physical reading behind the filter is close: 12.8 / 17.7 / 21.2 dB at dial 10 / 15 / 20, where the
data-aided read 4.6 / 9.3 / 14.1. `connectSelectionSnrDb` now takes the physical mean on an AWGN-class
reading when the data-aided one sits more than the two error budgets (kPhysicalEntryCapMarginDb +
kDataAidedAwgnToleranceDb, 3 dB) below it AND the physical readings themselves hold still (n >= 2, spread
<= kPhysicalEntryCapMarginDb; a fading channel read as AWGN has crest and trough snapshots). GUI (8 KB,
500 Hz IF filter): dial 10 QPSK R1/4 -> QPSK R3/4 pick, dial 15 QPSK R2/3 -> 8PSK R2/3, dial 20 -> 8PSK R2/3
(2 seeds), 430-460 bps; wideband AWGN 3 / 10 / 20 and Good 10 unchanged (the rule does not fire:
reading and physical agree). Still open: the physical mean over-reads behind the filter (selection
24.5-25.5 at dial 20: its noise reference is the 50-2950 Hz power, the filter removed most of it), which
an in-band noise reference would fix; on fading the pick still lands on 8PSK R2/3 through the fade basis.
(2026-12-11: the pick reads the channel SNR since slice 3b; `connectSelectionSnrDb`, its AWGN rule and the
fade basis were deleted in slice 3e, R27. Not re-measured behind the 500 Hz filter since.)

### BUG-NARROW-DESCLESS-ACQ-FADING (root cause found 2026-12-03; by design: descriptors stay on fading) — P3: a 500 Hz group without its descriptor is acquired late or lost on a fading channel

**UPDATE 2026-12-06 (triage):** the descriptor skip is unconditional and receiver-gated since 015752ee
(`peer_reports_steady_`, `connection_data.cpp:1605-1607`; applied only on OFDM_NARROW,
`connection_arq.cpp:1394-1397`; `ULTRA_NARROW_DESC_SKIP` deleted). The anchored backstop is still the
fixed wideband window (`kAnchoredBackstopWindowMs` = 14610 ms, `connection_policy_arq.hpp:36`), so on
500 Hz it is always withheld. Next unchanged: derive the window from the session's own group geometry.

**Found** by the ungated descriptor-skip A/B (GUI, 500 Hz IF filter, 8 KB; `ULTRA_NARROW_DESC_SKIP=1` with
the sender's own one-clean-group gate): AWGN +6-8 %, but every fading case lost - Good 15 440 -> 320 /
480 -> 390 / 440 -> 280, Moderate 20 380 -> 280 / 490 -> 250, Good 10 260 -> 210 - with 4-10 ACK
timeouts per run against 0-2 with descriptors. The losses are NOT fading losses the descriptor would also
have suffered: the descriptor arm lost 0-1 whole groups per run, and on Good 15 seed 44 it lost no frame
at all while the skip arm abandoned two groups ("Unproven burst marker abandoned (declared span contained
no CRC physical tail)") and acquired one group start 5.6 s late (normally 1.07 s after the key-up). Most
of the timeouts follow groups the receiver never framed. In two runs the THIRD descriptor-less group in a
row was the one lost (aging warm state without the descriptor's re-anchor is a candidate, not verified).

**Also found.** The anchored-burst backstop (the re-confirm ACK for an anchor that framed no group) fires
on 500 Hz but is always withheld: its fit test prices the longest tone ACK (3.4 s) after the fixed
`kAnchoredBackstopWindowMs` (14.6 s, the wideband's longest group), which ends after a 500 Hz sender's
17.5 s RTO. A 500 Hz QPSK two-frame group with its descriptor (~14 s) also approaches that window.

**Root cause (Good 15 seed 44, the group sent at 134.4 s).** A descriptor-less group stands on its first
frame's group-start marker: two LTS symbols, ~93 ms. That marker arrived in a fade (the receiver's input
read rms 0.028, against 0.12 a second later); the structure search ran every second from 134.4 to 139.7 s
and found nothing until the SECOND frame's ordinary LTS at 140.0 s. That frame decoded standalone and its
compact header (index 1 of 2) let the receiver ACK the hole correctly (mask 0x0002) - the position proof
works. The loss is the marker's: 93 ms of known signal is not fade-tolerant at 500 Hz, where a fade is
flat and lasts seconds. The descriptor (a whole 1.07 s robust codeword with 82 known bits) is what makes a
group start survive a fade, so it stays on any channel that fades. In the current code a hole resets the
receiver's clean streak before its ACK is sent, so that ACK no longer reports steady and the sender's
next burst carries its descriptor again. A fade-tolerant descriptor-less start would need a longer
marker, which costs what the descriptor costs.

**Mitigation in place.** The skip is gated on the RECEIVER's steadiness verdict
(`kDriveAdvisorySteadyHold`), which no fading case reached: the gated A/B is identical to the descriptor
arm on every fading case. **Fix direction:** derive the backstop window from the session's own group
geometry (500 Hz: two frames at the current rung), then find why a descriptor-less group start is
missed or late (data-frame marker template vs the descriptor's).

### BUG-GATE-SCRIPT-SILENT-EXIT (open, MITIGATED 2026-12-06: every exit now names its cause) — P3, test tooling

**MITIGATED 2026-12-06:** two more on 2026-12-06, in A/B races: Moderate 10 s42, both arms at the same
second; QRN 3 dB s46, one arm. Each ended ~5-18 s after connecting, with only `CAFFEINATE_PID` in
summary.env. The script now records why it ends: an ERR trap under `set -E` names the failing
command, its exit code and its line; TERM / INT / HUP traps name the signal. `cleanup` then appends
`RESULT=FAIL` and `REASON=script_exit_rc<code>: <cause>` whenever no result was written. A/B tables see
these runs as FAIL with a reason, and the next occurrence names its cause. Open until that cause is fixed.

**UPDATE 2026-12-06 (triage):** unchanged and seen again (2026-12-03,
docs/NARROWBAND_500HZ_2026_12_02.md, Good 15 s45): `set -euo pipefail` (`tools/gui_qso_scenario.sh:33`);
the EXIT trap (`:857-864`) only stops the processes; RESULT / REASON come only from `write_summary`
(`:737-855`); two inline FAIL exits write `RESULT=FAIL reason=...` without a `REASON=` line (`:942`,
`:1017`). Next: have the trap append `RESULT=FAIL` / `REASON=script_exit_<code>_line_<LINENO>` when
`summary.env` has no RESULT.

About 1 in 70 `tools/gui_qso_scenario.sh` runs ends ~27 s in, during the connect, with nothing
but `CAFFEINATE_PID=...` in its output and `summary.env`, and both stations shut down cleanly
(`RX decode loop exiting`). The script runs under `set -euo pipefail` with `trap cleanup EXIT`, so
a check command that returns non-zero in the polling loop ends the run silently and the trap stops
the stations; no modem failure is involved. Seen 2026-11-10 in three builds alike (batch runs of
~210). A/B tables count only pairs where both runs completed. Fix: find the failing command (run
with `bash -x`) and guard it, so every exit writes RESULT and REASON.

### BUG-HARNESS-TURBO-NO-RESULT (open, 2026-11-09) — P3, measurement tooling

**UPDATE 2026-12-06 (triage):** still true for turbo, now the only OFDM data frame: a failed frame
(`codewords_ok` 0) never reaches the frame queue (`streaming_ofdm_decode.cpp:2984-2986`), so
`--frame-log` marks it unmeasured (`tools/measure_ack_fer.cpp:536-551`, `:721-725`). The LDPC half is
moot (LDPC data frames deleted, db8f0d37). Next unchanged: publish the failed frame's metrics.

`tools/measure_ack_fer` (classic single-frame path) emits no `DecodeResult` for a turbo data
frame that fails to decode, and none for an LDPC frame whose header codeword fails, so
`--frame-log` records those frames as unmeasured (`has_evm=0`) instead of as low-EVM failures.
LDPC EVM thresholds are only slightly affected (they agree with the GUI's burst-path frames to
0.1-0.4 dB, the harness on the conservative side); turbo thresholds cannot be fitted at all — use
GUI-gate frames (`docs/EVM_RATE_SELECTION_2026_11_08.md`). Fix: publish the frame's metrics
(EVM included) on the failure path too.

### BUG-TONE-ACK-PREAMBLE-FADE (open, 2026-11-08) — P3, physical

**UPDATE 2026-12-06 (triage):** unchanged: the timing search scores only the 4 Costas symbols
(`tone_burst_detector.cpp:363-390`, `kCostasSymbols`, `tone_burst_constants.hpp:273-274`).

The tone-ACK timing search keys on the 4 Costas symbols at the START of the burst only. On
Moderate@20 an ACK whose first ~80 ms sat in a deep two-subband fade was lost although its
remaining 330 ms were strong (GUI gate, OTASim client RMS trace). A sync statistic that also
integrates the payload symbols' energy (non-coherent max-tone energy over all 34 symbols, CRC
arbitrating the symbol-shift ambiguity) would remove that single point of failure.

### BUG-GUI-RX-CONSUMER-STALL-OVERRUN (open, 2026-08-04) — P3 (re-rated 2026-12-06), APPARATUS/REAL-TIME

**UPDATE 2026-12-06 (triage):** P2 -> P3 (re-rated 2026-12-06: one occurrence, on the Pi 5 rig in
2026-08, the transfer completed; not seen in the GUI gate since). Code unchanged: the render loop drains
at most 8 x 2048-sample chunks per frame (`pollRadioRx`, `app.cpp:3587-3612`) from a mutex-guarded
vector the capture callback appends to and front-erases (`audio_engine.cpp:436-494`, cap 96000 samples);
the overrun log still reports an accumulated drop count; no high-water or stall telemetry. Next
unchanged.

_Filed as:_ BUG-GUI-RX-CONSUMER-STALL-OVERRUN (open, 2026-08-04) — P2, APPARATUS/REAL-TIME

**Observed.** During immutable IONOS A/B pair 1 OFF, the Pi SDL capture callback kept
producing across a 3.145-second consumer-service gap coincident with the two-second FIFO
overrun. About 1.1 seconds of old CONNECT_ACK-tail/silence audio was discarded.
The event happened before the first DATA burst and the exact 51,200-byte transfer still
completed, but the predetermined runtime marker correctly voided the arm.

**Attribution.** All 16 DATA groups in that arm were physically matched. A later missed
ACK occurred roughly 100 seconds afterward with no second overrun, so it is unrelated.
This is a consumer scheduling/ownership defect, not evidence that the FIFO should simply
be enlarged. The render loop drains only a bounded number of chunks per frame and can be
stalled by GUI/protocol mutex work or OS scheduling while the audio callback continues.

**Fix direction.** Drain raw capture audio on a dedicated real-time-safe pump into a
bounded SPSC handoff. Add FIFO high-water, longest consumer-stall, and per-event dropped
sample telemetry; the current warning can make an accumulated drop count look like one
callback's loss. Keep the total jitter cushion independent from the device callback
period. Do not paper over this with a larger latency buffer.

### BUG-QAM16-MMSE-SLICER-BIAS (open, inherited 2026-06-12) — P3, UNVERIFIED ON CURRENT CODE

**UPDATE 2026-12-06 (triage):** the mechanism is real but the proposed fix was measured. The equalizer
is MMSE (`channel_equalizer_equalize.cpp:195-200`) and the 16 / 32 / 64QAM demappers slice against fixed
grids (`soft_demap.hpp:132-136`, `:143-198`, `:209-215`); 8PSK is decision-immune. The 1/beta unbias was
built as `ULTRA_ZF_LLR_UNBIAS` (acd151c8, CHANGELOG 2026-07-06), measured marginal on LDPC frames (Good
20 16QAM R2/3 decode fails 88/103/86 -> 82/102/84) and deleted (be47cff0). Stale: "all 16QAM rungs ship
DISABLED" (16QAM-64QAM are enabled, `waveform_selection.hpp:262-266`). The CARRIER_ADAPTIVE_K
ring-spread claim is fixed by R14 (`ofdm_symbol_demap.cpp:176-184`). Next: re-measure the unbias on
turbo frames with `measure_ack_fer` before acting.

**Rescued from `fable_analysis/02_LLR_CALIBRATION_THE_MISSED_FIX.md` §4.4 when that folder was
deleted 2026-08-03.** Filed so the finding is not lost; the line references are from June 2026
and `soft_demap.hpp` has changed since, so **verify before acting**.

**Claimed defect.** MMSE equalisation outputs a SHRUNKEN estimate: mean is `beta * x` with
`beta = |H|^2 / (|H|^2 + sigma^2)`. The 16QAM demapper was said to compare that shrunken
magnitude against an UNBIASED fixed slicer grid (`2/sqrt(10)` = 0.6325), with no bias
compensation. On any low-gamma carrier the outer constellation points then read as inner ones,
giving deterministic wrong-sign ring-bit LLRs.

QPSK is immune by construction: its sign-bit LLR is proportional to `eq/nv` and therefore
invariant to the shrinkage. This is a 16QAM-structural asymmetry that fires even with an
ACCURATE channel estimate.

**Proposed fix (unverified).** Scale the slicer grid by `beta`, or divide the equaliser output
by `beta` before slicing.

**Scope.** Vanishes at high SNR, so it would explain fading-carrier fragility, NOT a broad
decline. Relevant only while the 16QAM rungs are enabled — all of them currently ship
DISABLED (measured 51.4% FER on Good at 20 dB for R2/3), so this is not on any live path today.

**Also inherited from the same document, unverified:** a CARRIER_ADAPTIVE_K constant-modulus
bias (the |eq|-EMA instability detector reading 16QAM's three rings as channel instability),
and LLR scale conventions reported as ~4x (8PSK) and ~3.16x (16QAM) overconfident versus the
QPSK-exact convention, which advances the +/-20 clip and erases CSI dynamic range.

### BUG-GUI-GATE-EARLY-EXIT-FLAKE (open, 2026-07-29) — P3 (re-rated 2026-12-06), MEASUREMENT

**UPDATE 2026-12-06 (triage):** P2 -> P3 (re-rated 2026-12-06: no occurrence recorded since 2026-07-29
in the CHANGELOG or this file, across hundreds of gate runs). stderr is still discarded
(`tools/gui_qso_scenario.sh:974`, `:1012`); `ULTRA_ITERATIVE_CHEST` was deleted (3364c8ea). Unverified
lead that fits the signature (both stations stop within 0.5 s, logs cut mid-line, no crash report): the
script `pkill`s every `ultra_gui` of its tree at start and in `cleanup` (`:858`, `:888`), so an
overlapping run in the same tree kills both stations (a 2026-11-11 operator rule already forbids
overlapping runs in one tree), and macOS handles no SIGTERM in `main_gui.cpp`. Next: send stderr to
files and log the signal.

_Filed as:_ BUG-GUI-GATE-EARLY-EXIT-FLAKE (open, 2026-07-29) — P2, MEASUREMENT BLOCKER

**Symptom.** `tools/gui_qso_scenario.sh --channel good --snr-db 20 --file-kb 21` intermittently
ends with `RESULT=FAIL REASON=process_exit_before_pass`. Both `ultra_gui` processes stop within
~0.5 s of each other, their log files truncated MID-LINE (unflushed), and **no macOS crash report
is written**. Two observed timings: during handshake (~14.6 s, `ELAPSED_SEC=21`) and mid-transfer
(~70 s). stderr is discarded by the harness (`>/dev/null 2>&1` at
`tools/gui_qso_scenario.sh:497/507`), so the termination cause is currently invisible.

**NOT caused by `ULTRA_ITERATIVE_CHEST`.** Measured on the SAME tree, interleaved, ITU Good @20,
21 KB:

| seed | knob ON | knob OFF (baseline) |
|---|---|---|
| 42 | PASS 2100 bps | PASS 1840 bps |
| 7 | **FAIL** (died ~70 s) | PASS 2110 bps |
| 11 | PASS 1890 bps | **FAIL** (died ~14.6 s) |
| 23 | PASS 1540 bps | PASS 1630 bps |

The baseline fails with the identical signature, so this is a property of the working tree /
harness, not of the feature.

**Impact.** It makes the faithful gate unusable as a *reliability* instrument until fixed: a
one-seed FAIL cannot be attributed. Any A/B run on this gate right now must report per-seed
results and must NOT quote a pass rate.

**First step when picking this up:** re-run with stderr captured (a copy of the harness with the
two `>/dev/null 2>&1` redirections pointed at files) and read the termination message. Do not
theorise first — the harness is hiding the answer, not lacking one.

### BUG-PHYSICAL-SNR-RIG-REF (open, 2026-07-07) — P3: the physical in-band SNR read below the effective SNR on the IONOS bench

**UPDATE 2026-12-11 (IONOS firmware source):** the "S:N-machine tracker" hypothesis is REFUTED. The
IONOS firmware (github.com/ARSFI/HFSimulator, MIT; `AdjustS_N` in both the 2.03 sketch the rig ran in
July and 2.06) sets the noise and signal mixer gains from the dial alone, from a fixed-amplitude noise
source (`whiteOut.amplitude(.6452)`); the measured input level only feeds the display. Its noise floor
is FIXED, so the gap cannot carry more IONOS noise than the training span. The dial is calibrated for
a 1000 mV p-p sine at its input (the calibration comment: 150 mV rms at mixIQ1234 against 235 mV
noise, +4.28 - 0.41 dB): S:N_true = dial + 20 log10(Vrms_in / 353.6 mV), so the channel SNR is
dial + 20 log10(Vpp_peak / 1000 mV) - 1.29 dB for every waveform. In July the receiver was a Mac
(USB Sound Blaster, CoreAudio, no capture processing), so the remaining suspect is our own gap
measurement on real audio. The 2026-12-12 rig session measures the noise per span (chirp, gap,
training, data) from the recordings (`tools/rig_snr_truth.py`, docs/RIG_SNR_PROCEDURE_2026_12_12.md).

**UPDATE 2026-12-06 (triage):** no longer display-only: the physical reading caps the fading entry pick
(`boundByPhysicalEvidenceDb`, `connection_policy_connect_snr.hpp:391-411`) and feeds the connect pool;
it is per frame since 2026-07-08. The noise reference is now max(gap rms, the receiver noise floor)
(`StreamingDecoder::measureBurstNoiseReference`; since 2026-12-10 the floor is the carrier sense's,
INV-NOISE-FLOOR-001), which guards a gap reading LOW, not the rig's gap reading
4-5 dB hot. The IONOS bench experiment was never run. Rig item (not a GUI race): a low-reading reference
would now under-pick the OFDM entry on that bench.

_Filed as:_ BUG-PHYSICAL-SNR-RIG-REF: the new physical in-band SNR readout is wrong on the IONOS bench
(read 4.4 dB below effective 6.7 — physically impossible) and stale after handshake

- Status: **OPEN (filed 2026-07-07; display-only — nothing consumes it).** The two-SNR model
  (CHANGELOG 2026-07-07) computes physical = (P_train − N)/N with N = the burst-time
  inter-chirp-gap RMS. On sim it reads 9.0 at a true 10.0 (known −1 dB training-window
  geometry bias). On the rig (WGN@10) it read 4.4 vs effective 6.7 — impossible (physical ≥
  effective always), so the reference is polluted: the IONOS gap noise measured ~4-5 dB hotter
  than the noise present during the training span (S:N-machine tracker dynamics inside the
  100 ms gap, and/or gap-window geometry on the corrected chirp positions). Also STALE: only
  computed on ping-check paths (handshake), then the atomic latches — data-frame logs reprint
  the connect-era value.
- Fix path: (1) move the measurement into `updateTrainingSNREstimate` where the training
  geometry is exact (per-symbol span, settled FIRs); (2) characterize the IONOS gap-noise
  level vs during-signal noise (one bench experiment: long chirp train, compare gap RMS vs
  post-burst decay curve); (3) recompute per decoded frame, not per ping-check.
- The EFFECTIVE (routed) SNR is unaffected and remains the rate-selection input (#74).
- Context: rig effective 6.5 vs wire-truth 9.3 at WGN@10 = real hardware implementation loss
  (~1.2 Hz clock/jitter wander over the 144 ms training window explains it exactly; sim reads
  10.1 dead-on). The operator display should eventually show BOTH numbers.

### BUG-DECODE-BACKLOG-COLLISIONS (open, mitigated) — P3: under deep-fade search thrash the decoder fell 10-20 s behind live audio

**UPDATE 2026-12-06 (triage):** mitigated, not closed: the load-shed caps the backlog
(`sync_controller.cpp:415-466`, cap max(96000, min_search + step)) but since 2026-12-04 it holds while
the cursor is before a decoded descriptor's group (`shed_protected`), so "bounded at ~2 s" no longer
strictly holds; there is no per-buffer search-cost budget (search cost fell with structure acquisition,
R15, and the warm-cadence light search, 2026-12-05). Next: read `peak_unsearched_samples` from GUI
fading runs at HEAD before deciding on a budget.

_Filed as:_ BUG-DECODE-BACKLOG-COLLISIONS: under deep-fade search thrash the decoder falls 10-20 s
behind LIVE audio — every receiver response (ACK, backstop, adopt) leaves stale, colliding with the
sender's already-airing recovery bursts

- Status: **OPEN — pinned 2026-07-07 (F176 rig, MPG@20).** Hard evidence: a burst
  AIRED at t≈218, its anchor was ACCEPTED by the decoder at t≈239 (**~20 s of
  processing lag**), the anchored-burst backstop (sample-clock, correct by its own
  basis) therefore fired at t=251 — exactly as the sender's next recovery burst
  keyed. Operator waterfall shows the ACK tones over the burst head.
- **Mechanism:** when fades deepen (F176 post-80%: CFO drift to −0.49, 2/5
  groups), the sync search THRASHES — full-anchor-wait reject streaks with
  decaying thresholds, weak-DATA fallbacks, repeated correlation over the same
  audio — and per-buffer processing cost exceeds real time. The ring keeps
  filling; the decoder's "now" detaches from the antenna's "now".
- **Why no receiver-side gate can fix collisions while this holds:** the
  geometric ACK gate (F176 fix), CCA, and decoder-evidence checks all consume
  DECODED state; a burst the decoder hasn't reached yet is invisible to all of
  them. With the decoder 20 s behind, the receiver is answering questions from
  20 s ago. This is the same #56/RXQ class that defeated warm-sync in June
  (rig turnaround forensics) — now shown to also manufacture TX collisions.
- **MITIGATED 2026-07-07 (same night):** search LOAD-SHED landed — real-time
  decoders (production engine opts in; batch tools/tests never shed) cap the
  search backlog at 2 s: the search floor jumps forward and eats the loss
  (WARN-logged with shed seconds). Receiver staleness is now bounded at ~2 s —
  the collision class and 20 s-stale responses are structurally gone. The
  original fix direction below remains for the underlying thrash cost:
- **Fix direction (deeper, next session):**
  bound the search cost per fed buffer (correlation work budget per real-time
  interval; skip-ahead instead of re-correlating overlapping windows on reject
  streaks), and/or a load-shedding rule: when unsearched backlog exceeds ~2 s,
  jump the search floor to (write_pos − backlog_cap) and eat the loss — a
  real radio that falls behind MUST drop audio, not time-travel. Measure
  backlog_ms (already in DecoderStats: current/peak_unsearched_samples) around
  fade episodes to size the budget.
- **Impact:** the top remaining source of ACK/burst collisions and late-response
  stalls; also inflates every ack round-trip during fade episodes (the F163
  budget's "RTO dead-air" rows are partly this).

### BUG-FILE-ACK-IDENTITY (open, contained) — P3: ARQ send-complete dispatch is identity-blind

**UPDATE 2026-12-06 (triage):** still contained, still identity-blind: the ARQ completion callback
carries no origin (`std::function<void(bool)>`, `selective_repeat_arq.hpp:102`; installed at
`connection.cpp:304-321`, not `Connection::setSendCompleteCallback`); one-logical-operation
serialization contains it (`connection_data.cpp:1096-1108`).

_Filed as:_ BUG-FILE-ACK-IDENTITY: ARQ send-complete dispatch is identity-blind — a non-file frame
retiring while a file is SENDING pops a file-chunk ledger entry / inflates chunks_acked_

- **Status: CONTAINED by strict logical-operation serialization (2026-08-04); ideal ARQ
  origin tagging remains deferred.** Found 2026-07-02 by adversarial review of the
  requeue-ledger fix; pre-existing in kind (the same blindness inflated the old count
  arithmetic). `Connection::setSendCompleteCallback` still dispatches a successful DATA
  retirement by current `FileTransferState`, not by the retired slot's application origin.
  If a non-file slot could retire while the controller was `SENDING`, it could still pop the
  file ledger, resume a later requeue one chunk forward, and over-count completion.
- **Public trigger closed:** message, binary, and file requests now share one enqueue order and
  one logical application operation owns ARQ retirement at a time. A queued file starts only
  after older payloads retire and the real local DATA turn is held. The non-interactive burst
  bypass starts a file only at a genuinely empty logical boundary; it no longer skips live or
  queued message/binary work. A newer payload cannot bypass queued survivors after a failure,
  and queue overflow refuses the newest operation instead of evicting accepted work. GUI
  messaging is restored, but its manual and automated paths consume this same serialization.
- **Why this is containment, not closure:** the callback's type contract is unchanged. Future
  work must not permit mixed logical operations in one ARQ window until each TX slot carries an
  origin such as `FILE_CHUNK` / `MESSAGE_FRAGMENT` / `BINARY_FRAGMENT` and completion reports
  that origin. The longer-term structural fix is still `on_send_complete_(success, origin)`
  dispatch rather than state inference. The current one-operation boundary deliberately trades
  cross-class pipelining for integrity and half-duplex predictability.
- **Regression evidence:** focused `ConnectionAdaptive` cases require binary-before-file FIFO,
  queued files to wait for the actual DATA turn, queue-survivor order after a head failure, and
  exactly one terminal result per accepted message. See the 2026-08-04 CHANGELOG entry for the
  complete message/turn/geometry verification boundary.

### BUG-COHERENCE-THRESHOLD-PLATFORM-BROKEN (open, 2026-07-25) — P2 (re-rated 2026-12-06): the coherence override pins Moderate on rig-scale scores

**UPDATE 2026-12-06 (triage):** STILL OPEN, re-scoped; P1 -> P2 (re-rated 2026-12-06). The rung symptom
is gone: the receiver authority (latent controller + MI selector) reads no SNR and no fading class
(`connection_rate.cpp:221-232`; the legacy ladder was deleted in R14, 91cf0d95). The pin itself is
unchanged (`connection_policy_channel.hpp:68-70`, `:100`) and still feeds the waveform follow's OFDM
judgment and `ofdmFollowFloorShiftDb` (`connection_follow.cpp:269-297`), the connect pick
(`connection_handlers.cpp:359`), codeword counts (`connection_rate.cpp:787/837/1927`), the trough
Doppler fallback and the GUI class label. If the rig scale still holds, a real-radio session would read
Moderate after ~31 frames and judge its follow on the Moderate floor (14 dB). Rig measurement (not a GUI
race): log the coherence score on a real radio link before deciding.

_Filed as:_ BUG-COHERENCE-THRESHOLD-PLATFORM-BROKEN (open, 2026-07-25) — P1

**Symptom.** On the IONOS rig the RX-authority raw ladder pick oscillates between idx 8
(16QAM R2/3) and idx 3/2 (QPSK R2/3 / R1/2) on a **22-26 dB** channel — a 5-rung swing.
Measured across 3 A/B runs (both arms, so it is NOT the crater knob):

```
raw seq: 8 8 3 8 3        (OFF_2)
raw seq: 8 8 8 8 8 3 3 3 3 (OFF_3)
raw seq: 8 8 2 8 3 8      (ON_1)
```

**Every** low pick carries `fading=0.85` **exactly**; every idx-8 pick has fading <= 0.73.
The class boundary is `kFadingGoodMax = 0.76`.

**Root cause.** 0.85 is not a measurement — it is the literal constant
`kRepresentativeModerateFadingIndex` (`connection_policy.hpp:318`), returned by
`coherenceAdjustedFadingIndex()` when `coherence_score <= kCoherenceModerateThreshold`
(0.30). That threshold is **SIM-scale**, and the code comment directly above it already
says so:

> "The legacy lag-1 score above is SIM-calibrated and platform-broken (needs ~0.045 on
> the IONOS rig, ~0.30 on sim — a flat re-base would break sim)."

Every coherence score observed on the rig is <= 0.11 (measured: 0.00, 0.08, 0.09, 0.11,
-0.11, -0.15, -0.18, -0.23, -0.27, -0.29). So on this platform
`score <= 0.30` is **always true** once the estimator goes valid, and the channel is
pinned to the representative-Moderate fading index for the rest of the transfer. The
Good column of the anchor table becomes unreachable and the ladder drops ~5 rungs on a
channel whose own SNR estimate says 22-26 dB.

This is the same family as BUG-MPG20-OVER-DEMOTE-R14 (a class-boundary defect starving
the rate ladder), but the mechanism is different: there the boundary constant was
mis-placed; here a sim-calibrated THRESHOLD is applied to rig-scale data, so the override
fires unconditionally.

**Why it was invisible.** The verdict log printed the PRE-clamp pick's modulation next to
the POST-clamp index, so the trajectory looked incoherent rather than bimodal. The `raw=`
field added 2026-07-25 (same-day CHANGELOG entry) is what exposed it.

**Do NOT fix by re-tuning the threshold.** The comment is right that a flat re-base breaks
sim; a per-platform constant is exactly the bench constant the ADAPTIVITY rule forbids.
The fix must be a statistic that is scale-invariant BY CONSTRUCTION. Candidate already
built and rig-validated: the demeaned |H|^2 frequency-autocorrelation discriminator
(`src/ofdm/frequency_selectivity.hpp`, `test_frequency_selectivity.cpp`), whose decision
threshold is 0 with a null sigma of 1/sqrt(N-L) — a probability constant, not a bench
constant. Rig validation: MPM 18/20 MODERATE and 0/20 GOOD; MPG 16/19 Good-ish with
per-frame Good->MODERATE 0/706.

**Also note** `coherenceArea` is NOT a valid substitute here (d' ~3.0, 12.5%
Moderate-read-as-Good; a passing Good run logged area=-0.461). See
project_channel_class_discriminator_2026_07_25.

**Cost NOT yet established — an initial claim here was overstated and is retracted.**
Whenever it fires the ladder loses ~5 rungs (in OFF_3 it held for the last 4 of 9
verdicts; in OFF_2, 2 of 5), so the per-event cost is real. But a dose-response test over
8 interleaved runs does NOT support it being the dominant throughput driver:

| pins (fading=0.85 verdicts) | mean bps | n |
|---|---|---|
| <= 1 | 1567 | 5 |
| >= 2 | 1197 | 3 |

Pearson r(pins, bps) = **-0.40** (n=8, not significant, p ~0.32), and the WORST run of the
batch (OFF_6, 823 bps) had **zero** pins — which alone refutes "pin count drives
throughput". The naive <=1 vs >=2 split suggests ~24% but is confounded by exactly that
run. So: the defect is proven (0.85 is a literal constant, not a measurement, and the
threshold is documented as platform-broken), the per-event rung loss is proven, and the
aggregate throughput cost is UNMEASURED. Establish it with a proper interleaved A/B once a
scale-invariant discriminator exists to A/B against — do not budget a gain from it before
then.

## Release Blockers

An issue is release-blocking if it causes any of:
- reproducible data loss,
- deterministic disconnect deadlock,
- non-deterministic gate failure in default mode ladder.

Current blockers (2026-12-06):
- None identified for the default ladder.

## Fixed Bugs

The fixed and closed record (289 entries on 2026-12-06, newest at the top) is
`docs/KNOWN_BUGS_FIXED.md`.
