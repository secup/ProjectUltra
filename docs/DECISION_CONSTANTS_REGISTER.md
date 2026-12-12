# Decision constants register (live)

Every number that turns a measurement into a decision, and what it rests on. Started 2026-12-11,
when the certified channel SNR (INV-SNR-SCALE-001; CTests SnrTruth / SnrTruthOfdm) made one
question answerable for every threshold: **was this number measured on the scale and the tool the
modem now uses, derived from first principles, or inherited?** Inherited numbers are not wrong by
default; they are unproven. A decision built on them is re-measured before it is trusted, and in
the order below.

Keep it live: a constant added, re-measured, derived or deleted changes its row in the same commit
(like `MODEM_INFRASTRUCTURE_MAP.md`).

## Basis key

| Tag | Meaning | Trust |
|---|---|---|
| **CERT** | measured on the channel scale, on a faithful tool (GUI gate, or a CTest against simulator truth), on or after 2026-12-11 | trusted |
| **DER** | derived: a noise law, a false-alarm budget, geometry, a physical bound (F.1487, Clarke), a TX render | trusted if the derivation's inputs are |
| **DEC** | a threshold on the frame's own decoding SNR / EVM / MI: scale-independent, but its numbers came from a tool run | as good as that run |
| **POL** | a policy choice (a risk budget, a patience, a cost ratio): not a measurement, stated as policy | legitimate if stated |
| **SUSP** | measured, on a tool or scale since found wrong: `measure_ack_fer` fading before 2026-12-11 (BUG-SIMCHANNEL-FADED-TAIL-HELD cut each frame's last 18.7 ms), `lowsnr_floor` before 2026-12-06 (average-level TX, BUG-TOOLS-PEAK-MODEL-UNDONE), GUI `--tx-model sim` before 2026-11-21, or the old judged/reading SNR scale | re-measure |
| **HAND** | no stated basis, or one observation of logs | re-derive or measure |
| **FIT** | chosen to make one estimator agree with another (the old 6.5 dB anti-pattern) | replace |
| **ZOO** | old-scale code with no live reader, deleted by R27 (`REMOVAL_BACKLOG.md`) | delete |

## Why the A/B results stand while the constants are re-measured

The GUI gate (`tools/gui_qso_scenario.sh`) scores a change by wall-clock and the received file's
CRC; it reads no SNR and trusts no constant. A wrong threshold shows up there as lost speed, not as
a false pass. Its channel (`ota_channel_core` streaming models in `ota_simulator serve`) is not the
`SimulatedChannel` the tail bug lived in. So every A/B stands; what the register questions is how
close each decision sits to its best value.

## 1. Waveform choice (connect pick, follow) — channel scale

| Constant | Where | Value | Basis |
|---|---|---|---|
| `kOfdmChannelFloorAwgnDb` / `FadingDb` | waveform_selection.hpp:40-41 | 0.5 / 0.5 | **CERT** (GUI forced crossover, seeds 42-44, 2026-12-11) |
| `kOfdmChannelFloorModerateDb` | waveform_selection.hpp:42 | 11.5 | **SUSP**: the old judged 14 carried by arithmetic; never measured |
| `kMfskCrossoverAwgnDb` / `FadingDb` (16-FSK vs 16-FSK-F; MC-DPSK loss floor) | connection_policy_selection.hpp:129-130 | -11 / -12 | **SUSP**: lowsnr_floor 2026-11-23 (average-level TX; its comment says "on the dial"); the 12-06 rerun reads ~2 dB lower |
| `kFadingAwgnMax` | waveform_selection.hpp:81 | 0.13 | **SUSP?** fading_index_sweep 2026-12-05 on SimulatedChannel (reads the frame start, so the tail cut may not matter; one rerun settles it) |
| `kFadingGoodMax` | waveform_selection.hpp:86 | 0.76 | **HAND** ("July ML midpoint"; that estimator is gone). Comments at connection_handlers.cpp:250 and connection.hpp:924 say 0.65 |
| `kConnectFadingSigmaGood` | connection_policy_connect_snr.hpp:254 | 0.129 | **SUSP**: rig N=48 on the July estimator |
| `kCoherenceGood/ModerateThreshold` | connection_policy_channel.hpp:49-50 | 0.45 / 0.30 | **SUSP**: GUI sweep 2026-06; its own comment: "SIM-scale, ~0.045 on the rig" |
| `kConnectPickFrames` | channel_snr_pool.hpp:86 | 4 | **POL** (copied pool size) |
| Span levels, `kPepOverChannelDb` | phy/core/snr_scale.hpp | per rung | **CERT** (TX render, SnrTruth/SnrTruthOfdm) |
| ~~Old entry/follow floors, `mcDpskLadderRung`, `kMcDpskReadingBelowChannelDb` 5.4, fade basis 5 / affine 19.55, PAPR offsets, `ULTRA_PAPR_SNR_CORRECTION`~~ | (deleted) | — | **ZOO / FIT: DELETED 2026-12-11 (slice 3e, R27)**, with the selection SNR `connectSelectionSnrDb`, the physical cap, the old ladder `selectLadderRung` / `selectLadderRungPaprCorrected`, `recommendWaveformAndRate` and the reading-to-channel map (`channelSnrDb(SnrReading)`, `readingBelowChannelDb`). `ULTRA_PAPR_SNR_CORRECTION` went with the operator's approval |

## 2. Entry rung and CW — data-span scale

| Constant | Where | Value | Basis |
|---|---|---|---|
| `connect_db` QPSK R1/2..R3/4, AWGN/Good | rung_catalog.hpp:184-207 | 10/10, 12/15, 15/20 | **SUSP**: 2026-06-02 LDPC PHY, sim TX; R2/3, R3/4 AWGN = floor + hand margin |
| `connect_db` 8PSK R2/3 | same | 16 / 17 | AWGN **HAND** ("geometry estimate"); Good **SUSP** (2026-07-26 throughput crossover) |
| `connect_db` 16QAM..64QAM Good | same | 26/27/28/30/32 | **HAND**: 26 "extrapolated", the rest placed above it for ordering |
| `connect_db` Moderate R1/2 | same | 18 | **HAND** ("unmeasured") |
| `narrow_connect_db` | same | 8 / 12 / 15 / 17 | **SUSP** (MAF narrow 2026-11-10) |
| `capInitialOFDMRate` fading gate | waveform_selection.hpp:453 | QPSK, >= 18 dB, fading -> R2/3 | **HAND**, and a defect: it RAISES a lower ladder pick to R2/3, against its own "never above the ladder" contract (bites the follow on Moderate at channel ~20-23 dB) |
| `capRxAuthorityInitialRung` | waveform_selection.hpp:361 | first group <= QPSK R1/2 | **DEC/POL** (GUI 243/243 sessions) |
| `kOFDMCodeRateDescriptors` CW, per-mod CW | waveform_selection.hpp:109; connection_policy_timing.hpp:340 | 4 / 8 / 12 / 16 | **DER** (equal airtime) + one hardware run |
| Coherence walk (0.1 / 0.5 Hz, Clarke 0.423) | connection_policy_channel.hpp:20-30 | — | **DER** (F.1487, Jakes); the R1/2 limit **HAND** |
| ~~`isNearAwgnOFDM` 25 dB~~ | (deleted) | 25 | **DELETED 2026-12-11 (slice 3e, R27)** with `decisionSnrDb` / `wireSnrDb` / `decisionSnrFromWire`: it was inert (no caller passed a Doppler, and the AWGN class walks at the Good design Doppler 0.1 Hz, Tc 4230 ms, which every baseline frame fits). `recommendCWCountForChannel` reads no SNR; CTest `ConnectionPolicy` pins the walk equal to the baseline on all 270 waveform x modulation x rate x AWGN-fading cases |
| `ofdmWindowSize`, `kBurstGroupFrames` | connection_policy_arq.hpp | 16/8, 6 | **DEC** (+31 % GUI) / **HAND** ("not swept wider") |

## 3. Rate within a session — outcome and decoding scales

| Constant | Where | Value | Basis |
|---|---|---|---|
| `theta_wide_db`, `kThetaSlopeWidePerDb` | rung_catalog.hpp, :74 | 4.9..25.7, 0.41 | **SUSP** (MAF Good 2026-11-08; BUG-FADING-THETA-TAIL-BIASED). Re-measured by win dev 2026-12-11 (Good 1.2-3.9 dB lower, slope ~0.52): GUI A/B pending |
| `evm_eta_db` | rung_catalog.hpp | 3.8..17.95 | **DEC**, fading part **SUSP** (MAF 2026-11-08 + GUI frames before peak control) |
| `mi_gap_bits`, `kMiGapJointBits` | rung_catalog.hpp, :71 | 0.030-0.090, 0.045 | **DEC**, fading part **SUSP** (MAF 2026-12-04) |
| `kMiWaterfallBits` | evm_rate_selector.hpp:171 | 0.012 | **HAND** |
| `kEvmDecodeSlopePerDb`, window 20 / 4 / 2 | evm_rate_selector.hpp:151, 198-206 | 3, 20/4/2 | **DEC** (fits 3-4) / **POL** |
| EVM margin loop | evm_rate_selector.hpp:223-225 | 2 / -3 / +6 dB | **HAND** |
| `kLatentSeedSuccessMeasured`, seed sigma 3 dB | latent_rate_controller.hpp:192; connection_rate.cpp:277 | 0.9, 3 dB | **DER** (anchor definition) / **SUSP** (old reading spread) |
| `kDeadProb` / `kCapProb`, `kDecilePessimism`, `n_eff` 2.2 | latent_rate_controller.hpp:279-331 | 0.10/0.90, 0.25, 2.2 | **POL** / **POL** / **DER** |
| `kRelaxDb` | connection_rate.cpp:337 | 0.35 | **HAND** (its comment: "must be MEASURED") |
| Latent bins | latent_rate_controller.hpp:270 | [-5, +25] dB | **HAND**; 64QAM R3/4's seed (theta + 5.4 = 31) lies above the top bin |
| Startup probe, `kStuckRetransmitEscape` | connection_rate.cpp:292, 37 | 2/4/2/4, 5 | **HAND** |

## 4. 500 Hz

| Constant | Basis |
|---|---|
| `theta_narrow_db`, slope 0.29 | **SUSP** (MAF narrow, Good, ~2026-12-03) |
| `narrowRungCap`, `flatFadingRungCommand` | **DEC** (GUI A/Bs) |
| `kSteadyEvmSigmas` 5 (~0.5 dB), 3 groups | **DER** noise law with a **HAND** 5 sigma |
| `kSteadyMaxWithinFrameDipDb` 1 dB | **DER** bound, checked on **SUSP** MAF CVs |
| narrow CW 8 / 16 per burst | **DEC**, fading cells **SUSP** |

## 5. MC-DPSK and follow

| Constant | Basis |
|---|---|
| `up_margin_db` 16-FSK -> 16-FSK-F | 3.0 dB: **SUSP** (lowsnr_floor 11-23) |
| `up_margin_db` 16-FSK-F -> DQPSK | 11.0 dB: GUI gate 2026-11-23 (pre-certification scale; it is a gap, so the scale cancels) |
| `kDpskConstellationStepDb` 6.02 | **DER**, but dead (DBPSK is not a session rung) |
| `McDpskRateController` probe 2 / backoff x8, 16-FSK on the 2nd timeout | **DER** cost model / **HAND** floor of 2 |
| Follow `UpCrossingGate` 1/8/2, down-crossing 2 groups + ski rental, `kFollowPatienceMs` 60 s | **POL** / **DER** (ski rental) / **POL** |

## 6. Tone ACK

| Constant | Basis |
|---|---|
| AWGN edges -1/-4/-7/-10, sweep-to-dial -0.92 | **CERT-equivalent**: measure_ack_staircase 2026-12-08 (production detector, pads >= 100 ms so the tail cut does not apply) + **DER** conversion |
| `kAckEdgeMarginDb` 2 | **HAND** ("one sweep step") |
| Fading "from" points 2 / -2 / -8 | measured 2026-12-08 + **HAND** cost C = 20 s |
| `kAck12msFadingEdgeDb` 11 | **FIT** (GUI-tuned 8 dB on the old LTS reading, converted) |
| H0 false-alarm model (19/h, k 12, F0 1.5) | **SUSP**: fitted on the 2026-11-22 detector, not re-fitted to the 12-08 one (its comment: an upper bound) |
| `kCostasNoiseRatioFloor` 2.2 | measured (1260 noise windows, undated) |
| Staircase ring 5 | **HAND** |

## 7. Receiver

**Derived and trusted:** the chirp noise floor (Rayleigh, 1 false lock/h), `ltsPairNoiseThreshold`
(Beta tail, 1/h), the structure-anchor Gamma survival, the whole LTS/CPE CFO chain (`kEvidenceChi`
ln 1000, t(n-1) 3 sigma, phantom bound from F.1487 Poor, uniform priors), SCO 3 sigma, `kRiseZ`
(1e-3), PING-gap Pfa, carrier sense (6 false busy/h, Gamma quantiles), `kDigitalSilenceRms`,
`ltsMeterInBandGainDb`, `kMfskOverDbpskReadingDb` 7.06 (TX render), the handshake-combining z tests.

**Suspects, by kind:**

| Kind | Constants | Basis |
|---|---|---|
| Absolute levels (INV-RX-LEVEL-001) | `kMinLTSSignalPower` 1e-3 AND `kMinLTSChannelMagnitude` 0.05 (false-lock reject, false_lock_policy.hpp:102); \|h\|, \|H\| > 0.01 in the LTS CFO pair and pilot fading stats; MC-DPSK 0.001 gates (multi_carrier_dpsk.cpp:197, 271, 1439, 1504) | **HAND**, absolute. Estimated to trip 35-65 dB down; MC-DPSK's may sit inside the -40 dB `--rx-gain-db` range: run it to know |
| Correlation gates beside a derived law | light-LTS accept 0.52/0.45, 0.50/0.40, 0.65/0.55 + relax/rescue/weak-accept ladder (cold window); `kWarmWindowFloor` 0.50 (warm window); `kExpectedAnchorHoldCorr` 0.60 (`kMinSyncRecoveryCorrelation` 0.80 went with the nearby-sync retry, 2026-12-12); timing-placement 0.95/0.5/0.45 | **HAND**. `ltsPairNoiseThreshold` already gives the noise law: 0.44 for the wideband warm window (the 0.50 floor sits just above it), 0.66 for the 500 Hz one (the floor admits a noise peak ~1 % of passes), 0.70 / 0.46 over the fallback's 8-symbol region (the 500 Hz 0.50/0.40 sits below it). No gate reads the rung since 2026-12-11: the QPSK/BPSK-only 0.90/0.85 (`is_coherent`), the sqrt-narrowed 0.25 every other rung took in the warm window and the 0.55 `kS16WarmHandoffMinCorrelation` override are deleted (BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION). Until 2026-12-11 the 500 Hz group start had no window rule at all (BUG-NARROW-WARM-GROUP-START-COLD-GATE) |
| Second fixed floor | `CORR_DETECT_THRESHOLD` 0.15 on the 500 Hz dual-listen candidate (streaming_sync_acquisition.cpp:639) and the CFO-establish gate | **HAND**; contradicts chirp_sync.hpp's "no second fixed floor" |
| Chirp trust | `kChirpTrustCorr` 0.85 | **HAND** ("PROTOTYPE"); a correlation, so SNR-dependent: at low SNR no chirp may move the CFO |
| CFO clamps | `kMaxSyncCFODriftHz` 1 (`kMaxPilotCFODriftHz` 2 deleted 2026-12-12: a frame's reading is `frame_cfo::read`, INV-CFO-FRAME-001) | **HAND** next to a derived chain |
| LLR false-lock gates | `kMinLLR*` 1.5, `kNoiseZeroDominatedFraction` 0.50, `kMaxErasureLikeFraction` 0.30 | **HAND** (log observations) |
| Equalizer / LLR | `CARRIER_ADAPTIVE_K` 10, `CE_MARGIN_*` 1.0-2.5, `MAG_EMA_ALPHA` 0.3, `RX_ERASURE_GAMMA_FLOOR` 0.25, `DEFAULT_SNR_LINEAR`, fading-meter timing gate 24 / 0.12 / 1.5 / 0.08, the 3.01 dB decode-path noise scale | **HAND**; the 3.01 dB "washed" only on **SUSP** fading runs |
| Measured on suspect fading runs | `kRobustDelaySpreadS` / `kRobustDopplerHz`, `kHerrLlrK` 1.0, `kWienerDopplerEstimateMargin` 2, the control-prescreen-off evidence | **SUSP** |
| Wiener frequency prior | an UNRESOLVED selectivity frame (`FLAT_OR_GOOD` = neither test confident, frequency_selectivity.hpp:264) gets the 1 ms Good prior | **HAND**, and a defect candidate: about half of Poor frames are unresolved (59/124, lts_cfo_update.hpp:76-79), so a 2 ms channel gets 1 ms. The comment says an "unread frame keeps the robust 2 ms" |
| MC-DPSK | physical presence 2 x p_n (not the chi-square test beside it), LLR variance 0.5/0.01/20, jitter-tracker gates, 16-FSK posterior 0.9, trim 0.2, beta 1 | **HAND** |
| Conventions | `kSelfNoiseZ` 2.0 (its comment cites a z the rise test no longer uses), `kGapInformativeMarginDb` 3 | **POL** without a budget |

**Dead:** `last_delay_spread_ms` (computed, unread), `ACTIVITY_GATE_*` (log only). (Deleted 2026-12-11:
`kMinBurstContinuationLLR`, ARCHITECTURE_PLAN Layer 2 slice 1; `TIMING_ALPHA` and
`PHASE_INTERPOLATION_THRESHOLD`, Layer 3 slice 1.)

## Work order

Each step re-measures on a faithful tool (GUI gate; `measure_ack_fer` / `lowsnr_floor` /
`fading_index_sweep` now that their channel is fixed; truth CTests), then lands behind a GUI A/B.

1. ~~**R27 (slice 3e):** delete the ZOO and the FIT bridge (`kMcDpskReadingBelowChannelDb`); delete
   `isNearAwgnOFDM` with `decisionSnrDb`. Ask the operator before deleting `ULTRA_PAPR_SNR_CORRECTION`.~~
   **DONE 2026-12-11** (the operator approved `ULTRA_PAPR_SNR_CORRECTION`'s deletion; behaviour-neutral:
   the engine-trace fixtures replayed record for record before the trace format changed).
2. **Defects found here:** `capInitialOFDMRate`'s fading override (a cap that raises); the 0.15
   second floor; the unresolved-selectivity Wiener prior (measure Poor 5-15 dB both ways first).
3. **Every-session waveform/rung numbers, channel scale:** the wideband and 500 Hz `connect_db`
   ladders (forced-rung GUI sweeps per class); `kMfskCrossover*` and the 3 dB up-margin
   (`lowsnr_floor` on the peak-limited TX, post-fix); the Moderate floor; `kFadingAwgnMax` (one
   `fading_index_sweep` rerun).
4. **Session rate:** win dev's thetas (GUI A/B); then `evm_eta_db` / `mi_gap_bits` fading cells and
   the narrow thetas on the fixed `measure_ack_fer`; `kRelaxDb`.
5. **Receiver suspects:** `--rx-gain-db -40/0/+10` run for the absolute gates, then ratios in their
   place; correlation gates onto `ltsPairNoiseThreshold`-style noise laws; `kChirpTrustCorr` from a
   peak-position-variance test; the equalizer **HAND** table re-measured on the fixed fading channel.
6. **Tone ACK:** re-fit the H0 model to the 12-08 detector; re-measure `kAck12msFadingEdgeDb`.
7. **Rig-only:** `kCoherenceGood/ModerateThreshold`, `kConnectFadingSigmaGood` (the sim cannot
   settle a "SIM-scale" constant).
