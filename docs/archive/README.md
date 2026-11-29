# Archived documentation

Retained for traceability: superseded investigations, session logs, handoffs, finished or
abandoned plans, interim analyses. **None of it is authoritative for current behaviour.**
Do not act on an archived doc without first verifying the current code; the living docs are
indexed in [`../README.md`](../README.md).

This directory has a local `.ignore` so default `rg` searches skip archived Markdown. Use
`rg -u docs/archive` only when a task needs history.

Files moved here on 2026-11-29 kept their names; references elsewhere point at
`docs/archive/<name>`.

## Early architecture and plans (2026-01 to 2026-05-08)
- `BURST_INTERLEAVER_PLAN.md` - plan for a burst-level long interleaver against fading nulls.
- `CFO_PHASE_HARDENING_PLAN.md` - pre-demod CFO phase hardening plan (completed 2026-02).
- `D8PSK_CONTROL_PATH_HARDENING_PLAN.md` - making D8PSK usable on fading via control-path fixes.
- `DUAL_CHIRP_CFO_ANALYSIS.md` - dual-chirp CFO estimation and position handling (2026-01).
- `MODEM_ENGINE_ARCHITECTURE.md` - ModemEngine internals ahead of a refactor (2026-01).
- `OTA_CONTROL_PATH_HARDENING_PLAN.md` - post-handshake collapse seen on two-station HF logs.
- `REFACTOR_PROGRESS.md` - tracker for an early architecture refactor.
- `RESEARCH_DIRECTIONS.md` - early long-term research goals.
- `STREAMING_DECODER_REDESIGN.md` - streaming decoder redesign plan (2026-01).
- `TESTING_METHODOLOGY.md` - testing approach before the GUI gate existed (2026-01).
- `WAVEFORM_SELECTION_DATA.md` - waveform selection test data at 20 Hz CFO (2026-01).
- `CODEX_QUALITY_REVIEW_2026-05-03.md` - review findings on TNC session/bridge and HARQ.
- `HARQ_AUDIT_2026-05-02.md` - soft-combine audit (LLRs were averaged, not summed).
- `PAT_E2E_VALIDATION_2026-05-02.md` - first end-to-end TNC validation with a mail client.
- `QUALITY_PASS_2026-05-03.md` - test coverage and code-quality pass.
- `SESSION_2026-05-02_NIGHT.md` - session summary, 10 commits.
- `SESSION_2026-05-05_NIGHT.md` - session report: rate-adapter hysteresis.
- `SESSION_2026-05-08_CARRIER_MASK_FIX.md` - carrier-mask regression forensics.
- `THROUGHPUT_PUSH_2026-05-04.md` - experimental throughput branch toward 10 kbps.
- `CLEANUP_OVERNIGHT_2026-05-07.md` - overnight cleanup branch log.
- `RESOURCE_FOOTPRINT_ANALYSIS.md` - CPU/memory footprint review for a Pi 5 class target (2026-05-08).
- `RESOURCE_MANIFEST.md` - inventory of binary resources under recordings/fixtures/tests (2026-05-08).
- `OPERATOR_POLISH_BACKLOG.md` - operator first-run friction items (2026-05-08).
- `MODEM_IMPROVEMENT_BACKLOG.md` - early ROI-ranked modem improvement backlog.
- `PHASE2_CARRIER_MASK_DESIGN.md` - per-frame carrier mask design, never implemented.

## Simulator and radio realism (2026-05)
- `OTA_SIMULATOR_DESIGN_LOG.md` - multi-round design log for the OTASim live-channel server.
- `OTA_SIMULATOR_LIVE_CHANNEL_PLAN.md` - OTASim live-channel plan v3 (locked 2026-05-16).
- `OTASIM_AUDIT_FINDINGS_2026_05_19.md` - OTASim audit findings.
- `RADIO_VS_MEDIUM_ARCHITECTURE_2026_05_19.md` - half-duplex belongs to the radio, not the medium.
- `SIMULATOR_RADIO_REALISM_DESIGN_2026_05_20.md` - modelling two real radios in the old CLI simulator.
- `PTT_SETTLING_ENVELOPE_2026-05-16.md` - supported PTT settling envelope at v0.3.5.
- `ALC_TOLERANCE_WORKSTREAM.md` - ALC tolerance spec, never started (TX PA/ALC now modelled by `--tx-pa` and peak control).

## SNR and calibration (2026-05)
- `CALIBRATION_AUDIT.md` - layer-by-layer calibration audit (honest in-band SNR branch).
- `HONEST_SNR_ESTIMATION.md` - OFDM SNR estimator feasibility (2026-05-14).
- `SNR_METER_DESIGN.md` - calibrated absolute-SNR meter design.

## ARQ, ACK and link layer (2026-05-19 to 2026-05-30)
- `ACK_LOSS_DEAF_WINDOW_DIAGNOSIS_2026_05_19.md` - ACKs lost in the client's deaf window.
- `RESIDUAL_ACK_LOSS_DIAGNOSIS_2026_05_19.md` - residual ACK loss after the PTT drain fix.
- `HARQ_AUDIT_2026_05_19.md` - HARQ soft-combine audit of the R1/4 Good 15 dB retransmit storm.
- `HARQ_SOFT_COMBINE_2026_05_19.md` - HARQ soft combining design for OFDM_CHIRP.
- `RATE_LADDER_INVESTIGATION_2026_05_19.md` - ground-up rate ladder investigation.
- `CARRIER_SENSE_THRESHOLD_DESIGN_2026_05_20.md` - adaptive carrier-sense threshold design.
- `WARM_SYNC_LTS_DESIGN_REVIEW_2026_05_20.md` - review of the warm-sync LTS design.
- `ZERO_RETX_AWGN_DESIGN_REVIEW_2026_05_20.md` - zero-retransmission-on-AWGN design review.
- `ACK_RTO_AIRTIME_FINDINGS_2026_05_22.md` - ACK RTO versus airtime findings.
- `LINK_LAYER_REDESIGN_REVIEW_2026_05_22.md` - turnaround/ARQ redesign review.
- `OVERNIGHT_CARRIER_SENSE_2026_05_22.md` - overnight carrier-sense report.
- `THROUGHPUT_RECOVERY_2026_05_22.md` - transport-timing throughput attempt, nothing kept.
- `TRANSFER_SPEED_VERIFICATION_2026_05_22.md` - independent data-phase speed verification.
- `FILE_TRANSFER_UNGATE_DESIGN_2026_05_30.md` - FILE_START design, superseded the same day by the real fix.

## Coherent ladder, 16QAM and fading (2026-05-22 to 2026-06-01)
- `COHERENT_LADDER_FLOOR_MAP_2026_05_22.md` - coherent ladder floor sweep.
- `COHERENT_LADDER_SELECTOR_DESIGN_2026_05_22.md` - adaptive selector design, never wired live.
- `FAILURE_ATTRIBUTION_2026_05_22.md` - QAM16 R1/2 Good failures are fade-limited, not estimator-limited.
- `QAM16_DD_TRACKER_ROUND4_FINDINGS_2026_05_22.md` - QAM16 decision-directed tracker, round 4.
- `QAM16_8PSK_ROUND6_FINDINGS_2026_05_22.md` - first coherent 8PSK OFDM rung, round 6.
- `SOFT_CSI_LLR_2026_05_22.md` - soft CSI LLR weighting tuning.
- `CHANNEL_ESTIMATION_LIT_2026_05_25.md` - channel estimation proof notes.
- `QAM16_ADAPTIVE_REANCHOR_2026_05_25.md` - adaptive short re-anchor for QAM16 on Good 20.
- `QAM16_FAILURE_ATTRIBUTION_2026_05_25.md` - forced-cell QAM16 failure attribution.
- `QAM16_LADDER_TEST_SCENARIO.md` - the QAM16 ladder test scenario of 2026-05-25.
- `FADING_RELIABILITY_CAMPAIGN_2026_05_26.md` - fading reliability and throughput campaign.
- `GOOD20_COHERENT_QPSK_PHASE1_DIAGNOSIS_2026_05_26.md` - coherent QPSK on Good 20, phase 1.
- `CHAIN_VALIDATION_HARNESS_2026_05_26.md` - scope of a per-stage chain-validation harness.
- `BURST_OPTIMUM_METHODOLOGY_2026_05_28.md` - method for finding the best burst recipe per rate and channel.
- `OVERNIGHT_STATUS_2026_05_28.md` - overnight status toward 3000 bps on Good 20.
- `COMPONENT_DECOMPOSITION_PLAN_2026_06_01.md` - plan to decompose the orchestrator classes.

## Rig campaigns and tooling (2026-06 to 2026-08)
- `PI5TNC_SETUP.md` - Raspberry Pi 5 station bring-up checklist (2026-06-15).
- `TNC_CLIENT_AUDIT.md` - what TCP TNC clients expect of the interface.
- `CAMPAIGN_HANDOFF_2026_07_03.md` - 3000 bps campaign continuation brief.
- `CAMPAIGN_LEDGER_2026_07_03.md` - overnight 3000 bps campaign ledger.
- `IONOS_THROUGHPUT_CAMPAIGN_2026_08_02.md` - rig MPG 20 transfer campaign.
- `IONOS_AB_RECIPE.md` - recipe for a throughput A/B on the rig.
- `ENV_KNOBS_DEFAULT_OFF.md` - default-off env knob register as of v0.5.1 (superseded by `docs/MODEM_INFRASTRUCTURE_MAP.md`).
- `COMPETITIVE_BENCHMARK_TARGET.md` - goodput targets of an industry-leading commercial modem (2026-05-19).
