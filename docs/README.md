# Documentation index

Last updated: 2026-11-29

`docs/` holds two kinds of file: **living** documents, kept current and treated as
authoritative, and **reference** write-ups, dated measurements and designs that living docs
or source comments still cite. Everything else (superseded investigations, session logs,
handoffs, finished or abandoned plans) is in [`archive/`](archive/README.md).

Treat every doc as a claim to verify against the code. When a living doc and the code
disagree, fix the doc in the same change.

## Living documents

### Start here
- [PROJECT_GOALS.md](PROJECT_GOALS.md) - mission, priorities, throughput/reliability targets, task filter.
- [AI_COLLABORATION.md](AI_COLLABORATION.md) - how the AI contributors work together: brief format, verification gates.
- [INVARIANTS.md](INVARIANTS.md) - rules that must not be weakened; read before changing the subsystem.
- [KNOWN_BUGS.md](KNOWN_BUGS.md) - open bugs (unique IDs); [KNOWN_BUGS_FIXED.md](KNOWN_BUGS_FIXED.md) - the fixed-bug record.
- [CHANGELOG.md](CHANGELOG.md) - every fix and behaviour change, with its verification (before 2026-11: [archive/CHANGELOG_2026_01_TO_08.md](archive/CHANGELOG_2026_01_TO_08.md)).

### Modem internals
- [MODEM_INFRASTRUCTURE_MAP.md](MODEM_INFRASTRUCTURE_MAP.md) - file:line map of every stage, env knob and waveform, classified active/experimental/legacy/dead.
- [REMOVAL_BACKLOG.md](REMOVAL_BACKLOG.md) - decided-dead code, with what to delete and what to keep.
- [ADAPTIVITY_AUDIT_2026_05_29.md](ADAPTIVITY_AUDIT_2026_05_29.md) - register of subsystems checked for modulation/channel adaptivity.
- [PROTOCOL_V2.md](PROTOCOL_V2.md) - protocol behaviour and frame formats.
- [CFO_CORRECTION_FLOW.md](CFO_CORRECTION_FLOW.md) - the CFO pipeline from chirp to feedback.
- [ADDING_NEW_WAVEFORM.md](ADDING_NEW_WAVEFORM.md) - how to add a waveform implementation.

### Application and build
- [GUI_ARCHITECTURE.md](GUI_ARCHITECTURE.md) - GUI structure and components.
- [AUDIO_SYSTEM.md](AUDIO_SYSTEM.md) - audio I/O architecture.
- [CONFIGURATION_SYSTEM.md](CONFIGURATION_SYSTEM.md) - configuration model and runtime flow.
- [BUILD_SYSTEM.md](BUILD_SYSTEM.md) - build targets, dependencies, coverage entry points.

### Operators
- [RUNNING.md](RUNNING.md) - runbook for the `ultra_tnc` operator flow.
- [TNC_INTERFACE.md](TNC_INTERFACE.md) - the TCP command/data interface of `ultra_tnc`.
- `../README.md` - top-level overview, build instructions, current performance.

### Testing and quality
- [TESTING.md](TESTING.md) - how the modem is tested and the rules for quoting a throughput number.
- [PERFORMANCE_HISTORY.md](PERFORMANCE_HISTORY.md) - floor and calibration archive, with methodology.
- [QUALITY_STRATEGY.md](QUALITY_STRATEGY.md) - test, coverage, CI and refactor policy.
- [QUALITY_AUDIT.md](QUALITY_AUDIT.md) - quality baseline, coverage gaps, hardening backlog.
- [COVERAGE_MAP.md](COVERAGE_MAP.md) - per-module critical coverage expectations.
- [ALPHA_RELEASE_GATE.md](ALPHA_RELEASE_GATE.md) - alpha readiness criteria and gate commands.
- [GIT_WORKFLOW.md](GIT_WORKFLOW.md) - commit, push and release workflow.

Lab tools: `tools/gui_qso_scenario.sh` (the faithful full-protocol gate: two real
`ultra_gui -sim` stations over `ota_simulator serve`), `tools/measure_ack_fer.cpp`
(ACK/FER over the real encoder/decoder), `ultra ptx/prx` (send or decode frames through
ModemEngine).

## Reference write-ups

Dated; each is cited by a living doc or a source comment. Later work may have moved the
numbers, so check CHANGELOG for anything newer.

### Measurements
- [FADING_ANCHOR_MEASUREMENT_2026_07_26.md](FADING_ANCHOR_MEASUREMENT_2026_07_26.md) - per-rung FER on ITU Good; its throughput-ceiling verdict is superseded by the next entry.
- [LATENT_ANCHOR_MEASUREMENT_2026_11_08.md](LATENT_ANCHOR_MEASUREMENT_2026_11_08.md) - rate-controller anchors re-measured on the current PHY (measured-noise LLRs, CFO fixes).
- [EVM_RATE_SELECTION_2026_11_08.md](EVM_RATE_SELECTION_2026_11_08.md) - a frame decodes iff its DD-EVM SNR clears a per-rung threshold that is the same on Good and Moderate.
- [ANALOG_CHAIN_VERIFIED_2026_07_26.md](ANALOG_CHAIN_VERIFIED_2026_07_26.md) - the rig's analog path measured clean (tilt, SNDR, PAPR).
- [SNR_CALIBRATION_HANDOFF_2026_07_08.md](SNR_CALIBRATION_HANDOFF_2026_07_08.md) - SNR estimator calibration plan and the legacy anchor-offset consumers.
- [RATE_LADDER_ANCHORS.md](RATE_LADDER_ANCHORS.md) - measured anchor table and methodology for the coherent rate ladder.
- [CONNECT_ENTRY_CALIBRATION_2026_07_03.md](CONNECT_ENTRY_CALIBRATION_2026_07_03.md) - connect-time SNR/fading readings extracted from rig runs at MPG 20.
- [ACK_FRAME_FER_BASELINE_2026_05_20.md](ACK_FRAME_FER_BASELINE_2026_05_20.md) - isolated ACK-frame FER over 24 AWGN cells.
- [WARM_SYNC_LTS_VERIFICATION_2026_05_20.md](WARM_SYNC_LTS_VERIFICATION_2026_05_20.md) - warm-sync light-preamble ACK detection FER on AWGN.
- [F163_TIME_BUDGET_2026_07_06.md](F163_TIME_BUDGET_2026_07_06.md) - forensic time budget of a 51 KB rig transfer at MPG 20.
- [IONOS_MPG20_CAMPAIGN_2026_08_04.md](IONOS_MPG20_CAMPAIGN_2026_08_04.md) - rig throughput campaign at MPG 20, incl. the rejected descriptor-only repair.

### Diagnoses
- [16QAM_DECODABILITY_DIAGNOSIS_2026_05_29.md](16QAM_DECODABILITY_DIAGNOSIS_2026_05_29.md) - why uniform 16QAM decoded ~20 % of frames on Good 20.
- [8PSK_GOOD_FADING_DIAGNOSIS_2026_05_29.md](8PSK_GOOD_FADING_DIAGNOSIS_2026_05_29.md) - why 8PSK R3/4 failed on Good 20 (the DD-tracker bug).
- [SYSTEM_PICTURE_FADE_SURVIVABILITY_2026_05_29.md](SYSTEM_PICTURE_FADE_SURVIVABILITY_2026_05_29.md) - every receiver subsystem against the fade-survivability mission.
- [SYNC_SUBSYSTEM_AUDIT_2026_05_29.md](SYNC_SUBSYSTEM_AUDIT_2026_05_29.md) - end-to-end audit of the sync state and thresholds.
- [TNC_B2F_HALFDUPLEX_FINDINGS_2026_06_03.md](TNC_B2F_HALFDUPLEX_FINDINGS_2026_06_03.md) - half-duplex B2F message exchange over the TNC.

### Designs and decisions
- [WAVEFORM_FOLLOW_DESIGN_2026_11_11.md](WAVEFORM_FOLLOW_DESIGN_2026_11_11.md) - a session crossing between MC-DPSK and OFDM.
- [DUAL_LISTEN_DESIGN_2026_11_11.md](DUAL_LISTEN_DESIGN_2026_11_11.md) - the receiver decodes both waveforms; only the sender switches.
- [PEAK_CONTROL_DESIGN_2026_11_21.md](PEAK_CONTROL_DESIGN_2026_11_21.md) - peak control for OFDM bursts on a peak-limited transmitter.
- [LINK_STATE_MACHINE_DESIGN_2026_11_24.md](LINK_STATE_MACHINE_DESIGN_2026_11_24.md) - the link control state machine replacing `Connection` booleans.
- [BURST_Z_LDPC_LIFECYCLE_2026_05_31.md](BURST_Z_LDPC_LIFECYCLE_2026_05_31.md) - LDPC lifting-Z lifecycle and the carrier-LDPC air-block model.
- [LDPC_Z_DERIVATION_DESIGN_2026_05_30.md](LDPC_Z_DERIVATION_DESIGN_2026_05_30.md) - lifting-Z derived in code via the burst descriptor.
- [OFDM_COHERENT_ONLY_DECISION_2026_05_31.md](OFDM_COHERENT_ONLY_DECISION_2026_05_31.md) - why differential OFDM was retired.
- [SYNC_ACQUISITION_FIX_PLAN_2026_05_31.md](SYNC_ACQUISITION_FIX_PLAN_2026_05_31.md) - OFDM connected-data sync root cause and fix plan.
- [TRANSPORT_MERGE_DESIGN_2026_06_06.md](TRANSPORT_MERGE_DESIGN_2026_06_06.md) - collapsing the overlapping OFDM data transports into one.
- [PHY_ADAPTATION_DESIGN_2026_05_26.md](PHY_ADAPTATION_DESIGN_2026_05_26.md) - channel/traffic-adaptive pilots, LDPC, interleaver and ARQ.
- [CHANNEL_ESTIMATE_REINFORCEMENT_DESIGN_2026_05_30.md](CHANNEL_ESTIMATE_REINFORCEMENT_DESIGN_2026_05_30.md) - full-chirp-quality channel estimates at light-LTS airtime.
- [CHANNEL_DISCRIMINATOR_DESIGN_2026_06_15.md](CHANNEL_DISCRIMINATOR_DESIGN_2026_06_15.md) - Good/Moderate channel discriminator and its sounder proof.
- [WITHIN_FRAME_COHERENCE_DESIGN_2026_06_17.md](WITHIN_FRAME_COHERENCE_DESIGN_2026_06_17.md) - per-symbol coherence discriminator (rejected on hardware, partly overturned).
- [SCALE_INVARIANT_COHERENCE_DISC_2026_06_20.md](SCALE_INVARIANT_COHERENCE_DISC_2026_06_20.md) - the scale-invariant coherence estimate that superseded the two above.
- [LLR_NOTCH_CALIBRATION_2026_07_06.md](LLR_NOTCH_CALIBRATION_2026_07_06.md) - per-carrier LLR calibration at parked fading notches.
- [MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md](MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md) - rate/modulation moves riding the data plane.
- [RETX_PACING_DESIGN_2026_07_03.md](RETX_PACING_DESIGN_2026_07_03.md) - retransmit pacing and collapse-conditioned escape.
- [DESC_ARMED_ACCUMULATION_DESIGN_2026_07_05.md](DESC_ARMED_ACCUMULATION_DESIGN_2026_07_05.md) - late-join accumulation after a lost burst head.
- [GROUP_SIZE_LEVER_2026_07_07.md](GROUP_SIZE_LEVER_2026_07_07.md) - group size against the fixed per-cycle turnaround.
- [RX_AUTHORITY_PREDICTIVE_2026_07_07.md](RX_AUTHORITY_PREDICTIVE_2026_07_07.md) - per-carrier virtual-rung evaluation at the receiver.
- [CHEAP_CARD_ROBUSTNESS_PLAN.md](CHEAP_CARD_ROBUSTNESS_PLAN.md) - MC-DPSK handshake robustness on low-cost sound cards.

## Archive

[`archive/`](archive/README.md) keeps superseded write-ups for traceability; its README lists
each file in one line. Archived docs are not source-of-truth: verify against current code
before acting on one. `archive/.ignore` keeps them out of default `rg` searches
(`rg -u docs/archive` to include them).

`data/` holds the CSVs behind several measurements; `references/` holds external reference material.
