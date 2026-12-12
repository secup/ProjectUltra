# Removal Backlog (the demolition list)

A single tracked list of code / features / experiments **slated for deletion** —
superseded models, failed experiments, dead paths. This is the *action* list for
removals; it complements (does not duplicate) the broader cleanup register in
`docs/MODEM_INFRASTRUCTURE_MAP.md §7`, which also covers *consolidate / rename /
codify* work that is **not** deletion.

**How to use:** add an entry the moment something is decided-dead (don't let it rot
silently). Each entry states **what**, **why dead**, **scope** (exactly what gets
deleted), **KEEP** (what must NOT be touched — the anti-footgun), **blocker**, and
**status**. Verify file:line against the infra map before cutting — a wrong "dead"
here causes a wrong deletion later. Move finished items to *Completed* with the commit.

**Status:** `QUEUED` (decided, not started) · `BLOCKED` (needs X first) · `IN-PROGRESS` · `DONE`.

---

## Decided removals (architecture direction — confirmed)

### R1. (`use_burst_transport_` itself inlined and deleted 2026-11-29 — the follow-ups below that name it are done.) Legacy OFDM-wideband **file routing** (NOT "SR-ARQ") — `SUPERSEDED 2026-06-06 by the Transport Merge — see R1b`

> **2026-06-06 — REVERSED by the Transport Merge (R1b).** This entry wanted to KEEP
> `burst_transport_` (the `BurstStopAndWaitController` group controller) and DELETE the
> wideband-file routing through `arq_`. The Transport Merge inverts that decision: the
> **unified `arq_` path is now THE keeper** (one 16-bit seq space, one tone-burst ack, one
> retransmit window — it still bursts+interleaves via `encodeBurstLight`), and the
> **`burst_transport_` controller is the legacy to delete.** So R1's "scope (delete)" below is
> VOID (those `arq_`-file branches survive as the unified path). The live deletion is **R1b**.
> R1 kept here only for history.

> **2026-06-02 — env gate REMOVED (user directive).** Per the user ("burst transport is the
> only valid way to transfer files now … we shouldn't gate it"), the `ULTRA_BURST_TRANSPORT`
> opt-out was deleted (all 3 env reads: `connection.cpp:353`, `app.cpp:593`,
> `modem_engine.hpp`) and the inconsistent RX default `burst_transport_rx_` flipped
> `false→true`. **This SUPERSEDES the BLOCKED rationale below** — the "keep the `=0` fallback
> until burst is throughput-proven post-ladder-rework" caution is overridden by the product
> decision that burst is the only file method. Motivating bug fixed: `ultra_tnc` owns a raw
> `StreamingDecoder` and never enabled burst-RX, so it transmitted bursts (TX default ON) it
> couldn't decode (RX default was OFF) → TNC file transfer failed; data-burst sync went
> reject@0.25 → accept@0.99 after the flip. **Remaining R1 scope:** delete the now-DEAD
> `!use_burst_transport_` windowed-file branches + the `use_burst_transport_` member (kept as
> dead code for now so the low-SNR fallback stays in-tree until burst is floor-proven
> post-ladder; delete in a focused follow-up). KEEP section below still holds.

- **What:** the legacy path that sends a wideband OFDM **file** through the continuous
  windowed `SelectiveRepeatARQ arq_` instead of the burst transport.
- **Why dead:** burst transport (`BurstStopAndWaitController burst_transport_`) is THE
  OFDM-wideband file method going forward (default ON since 2026-05-30, commit `c40a0b5`).
  We are not going back to the windowed-file model.
- **Scope (delete):** the `!use_burst_transport_` branches in `connection.cpp`
  (file-routing sites ~`1632`/`1707`/`1855`/`2327`/`2366`/`2394`/`2759`), the
  `use_burst_transport_` member + its `false` default, and the `ULTRA_BURST_TRANSPORT`
  opt-out knob (`connection.cpp:353`, `app.cpp:593`, `modem_engine.hpp:432`). Make burst
  unconditional for OFDM-wideband file transfer.
- **⚠ KEEP (do not over-cut):**
  - **`SelectiveRepeatARQ arq_` stays** — it still serves **MC-DPSK data, OFDM_NARROW
    data, and ALL control ACKs**. Only the *wideband-file routing through it* is removed.
  - **Burst is itself selective-repeat** (GROUP_ACK 6-bit SACK `frame_mask`,
    resend-failed-only + refill). This is NOT a "remove SR-ARQ" task — SR semantics are
    shared by both controllers. Do not rip out SACK / selective-repeat machinery.
- **Blocker:** the auto rate ladder is mid-rework (floors not re-established), so the
  burst default path is not yet throughput-proven end-to-end on the GUI gate. Keep the
  `=0` fallback until burst is proven post-ladder-rework, THEN delete the legacy routing
  + knob. (Tracking: the burst-default flip itself already shipped regression-free.)

### R1b. Legacy `burst_transport_` group-burst controller (Transport Merge) — `DONE 2026-06-06` (unified is the default; controller deleted)

> **DONE 2026-06-06 (uncommitted, NOT pushed).** Flipped `kUnifiedSeqEnabled()`/
> `kInteractiveToneAckEnabled()` (connection.cpp) + the two modem-side reads (`modem_engine.cpp`,
> `streaming_burst_interleave.cpp`) to unconditional → unified is the default, no env needed.
> Deleted (~1000 lines from connection.cpp): `startBurstFileTransfer`, `formAndSendBurstGroup`,
> `formAndSendBurstGroupSR`, `formOneNewBurstFrame`, `onBurstGroupReceivedSR`, `collectBurstGroupFrame`,
> the 4 `burst_transport_` callbacks, the legacy `onBurstGroupReceived`/`onToneBurstAck` branches, the
> GROUP_ACK/NACK switch cases + their `setAckTimeoutMs`/`tick` plumbing, the route fork in
> `startFileTransferNow`, the `BurstStopAndWaitController burst_transport_` member, and the whole
> `src/protocol/burst_transport.hpp` + `tests/test_burst_transport.cpp` (+ CMake). Wired
> `applyAdaptiveRateFeedback` into the unified `onToneBurstAck` branch so rate adaptation survives.
> Removed the 4 in-process `SimulatedChannel` file/binary-send tests from `test_protocol.cpp` (they
> can't carry the modem burst path; file transfer is gated on the GUI/OTASim path). KEPT `arq_`,
> `encodeBurstLight`/BURST_HEADER, `burst_transport_rx_`, `flushBurstBuffer`, `transmitFrameBatch`,
> tone-burst ack, and `onAcceptedOFDMDataSync` (made unconditional). **FOLLOW-UPS:** (1) `use_burst_transport_`
> bool is now always-true — collapse to a constant / inline its gates; (2) orphaned TX members
> (`burst_resend_frames_`, `burst_inflight_frames_`/`_is_pad_`, `burst_file_payload_`,
> `burst_rx_group_frames_`, etc.) are now unused — sweep them. **(2) DONE 2026-12-11** (L6 slice 1: the last four,
> `burst_rx_ever_receiving_` / `burst_rx_group_seq_` / `burst_rx_group_open_` / `burst_rx_group_frames_`).

> **Supersedes R1 (reversed).** The Transport Merge unifies the 3 SR-ARQ-over-OFDM transports
> (interactive SR-ARQ / SR-on-burst / burst-file) onto ONE path: the unified `arq_` selective-repeat
> window, where "burst" is just TX framing (`encodeBurstLight` + BURST_HEADER descriptor) + RX group
> assembly that `arq_` drives. The separate `BurstStopAndWaitController burst_transport_` becomes a
> SECOND, redundant way to form/sequence/ack a group → delete it so there is exactly ONE group-gen path.

- **What:** the legacy OFDM-wideband file/group transport built on `BurstStopAndWaitController
  burst_transport_` — a separate group seq space, group-level stop-and-wait, GROUP_ACK/GROUP_NACK
  control frames, and its own TX group-formation (`formAndSendBurstGroup` z=81 / `formAndSendBurstGroupSR`).
- **Why dead:** the unified `arq_` path (`sendNextFileChunk`/`sendNextFragment` → `flushBurstBuffer` →
  `transmitFrameBatch` → `encodeBurstLight`, RX `onBurstGroupReceived` unified branch → `processArqFrame`
  → `endGroupReceiveAndAck` → tone-burst ack) does the same bursting+interleaving with ONE seq space,
  one ack, one retransmit window. Half-duplex stop-and-wait + coalesced `[holes]+[new]` resends live in
  `arq_` now (`retransmitInFlightUnacked` + `prepareUnifiedBurstWindow`). Validated CRC-clean AWGN
  (R1/2,R3/4) + Good@15 (R1/2,R2/3); multi-seed proof = `/tmp/unified_multiseed.sh` (gate for the flip).
- **Scope (delete, VERIFY file:line first — connection.cpp/.hpp unless noted):**
  - TX group-formation: `startBurstFileTransfer()`, `formAndSendBurstGroup()`, `formAndSendBurstGroupSR()`.
  - RX: `onBurstGroupReceivedSR()`; the LEGACY (`!kUnifiedSeqEnabled()`) branch of `onBurstGroupReceived()`
    (the `interleaved`/`all_ok`/fast-NACK-control-frame block at ~2540–2682) — KEEP the unified branch.
  - The `BurstStopAndWaitController burst_transport_` member + `use_burst_transport_` member/default + all
    its callback wiring (`setTransmitGroup`/`setSendGroupAck`/`setGroupDelivered`/`setTransferDone`/
    `setFormAndSendGroup`/`setAckTimeoutMs`/`startTransfer`/`onGroupAck`/`onGroupNack`/`onGroupReceived`/
    `rxExpectedGroupSeq`/`groupsAcked`/`ackTimeoutMs`/`tick`) in connection.cpp.
  - The `!use_burst_transport_` / `use_burst_transport_` route forks (incl. `startFileTransferNow`
    `&& !kUnifiedSeqEnabled()` branch at ~1755, and the GROUP_ACK/GROUP_NACK handlers ~3158–3182, ~3298).
  - GROUP_ACK / GROUP_NACK control frames (`ControlFrame::makeGroupNack`/`makeGroupAck`) IF no other caller.
  - `src/protocol/burst_transport.hpp` (the header-only `BurstStopAndWaitController` class) once unreferenced.
  - The `kUnifiedSeqEnabled()` / `kInteractiveToneAckEnabled()` env gates themselves (make unconditional)
    + the 3 env reads (`connection.cpp:34`, `modem_engine.cpp:537`, `streaming_burst_interleave.cpp:195`).
- **⚠ KEEP (do not over-cut — anti-footgun):**
  - **`SelectiveRepeatARQ arq_` stays** — the unified keeper; also still serves MC-DPSK data, OFDM_NARROW
    data, and ALL control ACKs. This is NOT "remove SR-ARQ".
  - **`encodeBurstLight` + BURST_HEADER descriptor** (self-describing group_size/cw/mod/rate/z) — the ONE
    group TX framing. **`burst_transport_rx_`** (modem RX group collector) + `flushBurstBuffer` +
    `transmitFrameBatch` + `onBurstGroupReceived` **unified branch** + tone-burst ack — all stay.
  - **`onAcceptedOFDMDataSync()` rescue-disarm is LOAD-BEARING for the unified path** (verified 2026-06-06:
    bravo log line 452 "Accepted OFDM DATA sync … disarming CONNECT_ACK rescue (burst transport)"). It is
    gated `if (use_burst_transport_)` (connection.cpp:3300). When `use_burst_transport_` is deleted, make
    this disarm **UNCONDITIONAL** — do NOT delete it. Without it the responder keeps blasting an 8.3 s
    CONNECT_ACK rescue INTO the initiator's in-flight burst (half-duplex collision → group-0 ACK latency).
  - The responder handshake-confirm rides `Connection::onFrameReceived` (connection.cpp:3049, "received
    first valid frame from initiator"), NOT the legacy `onBurstGroupReceived` branches — so deleting those
    branches does not lose it. Keep `onFrameReceived` on the RX path (re-verify on the post-delete gate).
  - Burst is itself selective-repeat — SACK/`frame_mask`/resend-failed-only semantics are shared; don't
    rip them out.
- **Blocker:** unified must be the DEFAULT (gate flip) and pass the multi-seed proof first. Sequence:
  (1) prove `/tmp/unified_multiseed.sh` green → (2) make unified unconditional → (3) delete legacy above
  → re-gate. Doing the delete before (1) is the "single-cell pass ≠ proof" trap.
- **Design:** `docs/TRANSPORT_MERGE_DESIGN_2026_06_06.md`.

### R2. Operator chat-message (free-text) feature — `RESCINDED / RESTORED 2026-08-04`
- **What:** interactive operator free-text messaging remains a supported application path.
  The GUI compose row, exact TX lifecycle reporting, fragmentation/reassembly regressions,
  and faithful `gui_qso_scenario.sh --message-only` automation were restored on 2026-08-04.
  `ProtocolEngine::sendMessage` / `sendMessages` and the message callbacks are KEEP, not
  removal targets; the TNC also depends on the shared non-file payload machinery.
- **Why the 2026-05-30 removal decision was reversed:** long-LDPC bulk framing made the old
  chat UX unattractive, but that did not make short application messages dead. Low-throughput
  profiles that are impractical for a file can still carry a useful message, and the protocol
  must fragment longer text safely instead of deleting the use case. The restored design
  serializes message/binary/file logical operations and keeps the GUI compose limit at 255
  bytes, so message integrity no longer depends on fitting one LDPC/frame geometry.
- **Historical action (2026-06-02, commits `95982c0` + `b3835a9`):** the old chat tests were
  removed while R2 was considered dead. That history remains valid, but it is no longer a
  forward plan. Current message/turn/geometry coverage is documented in the 2026-08-04
  CHANGELOG entry and `tests/test_protocol.cpp` / `tests/test_connection_adaptive.cpp`.
- **⚠ KEEP:** application-message APIs and callbacks, text and binary fragmentation/
  reassembly, message TX status, GUI/TNC wiring, and the separate file-transfer path. A future
  cleanup may consolidate shared fragment code only with byte-exact text/binary/file and
  half-duplex turn regressions in place; it must not revive this removal item.

### R3a. Differential on the OFDM band — `DONE` (selection + RX demod/control code removal); TX-modulator differential is the remaining follow-up
- **What:** retire differential modulation from the **wideband OFDM_CHIRP** band. SNR ≥ 10
  (AWGN/Good/Moderate) → coherent QPSK; Poor → MC-DPSK.
- **Why:** mode selection routes SNR<10 / Poor → MC-DPSK (differential, its real home) and SNR≥10 →
  OFDM. Coherent beats differential across the OFDM band — GUI clean-rate **81% Good@10 / 89-90%
  Moderate@14 (2 seeds) vs differential 32%**, `max_iters` flat 1–6 as fading sped up. Full rationale:
  `docs/OFDM_COHERENT_ONLY_DECISION_2026_05_31.md`.
- **DONE (commit `4c72a51`, thread A2):** the *selection* of differential on OFDM_CHIRP is removed —
  `recommendDataMode` OFDM default DQPSK→QPSK, D8PSK rungs deleted, Poor routes to MC-DPSK
  (`kOFDMEntryFloorPoorDb` unreachable), OFDM_CHIRP ladder rung mod→QPSK, policy tests updated. The
  bug-causing coherent-vs-differential *ambiguity* on OFDM_CHIRP is GONE (no path forks on it).
- **✅ DONE — RX demod/control code removed (2026-05-31, commits `9b20d91` + `469ee8b` + `19f3df8`):**
  the disable-narrow-then-remove plan executed in full.
  1. ✅ **Disabled** OFDM_NARROW (`d490524`, dropped from `ModeCapabilities::ALL`) so no OFDM path is DQPSK.
  2. ✅ **Made differential impossible:** `isSupportedChirpModulation` rejects DBPSK/DQPSK/D8PSK and
     `configure()` falls back to QPSK (was DQPSK) → `config.modulation` for any OFDM waveform is never
     differential → `is_differential` provably false on every demod/channel-est path.
  3. ✅ **Removed** the now-dead differential demod/control: the DBPSK/DQPSK/D8PSK demap cases + DD phase
     tracking + `demodulateD8PSKTwoPass`/`demodulateDQPSKTwoPass` + callerless `computeFadingIndex`
     (`ofdm_symbol_demap.cpp`); the `is_differential` MMSE early-return (`channel_equalizer_equalize.cpp`);
     all `is_differential` branches in `updateChannelEstimate` (`channel_equalizer_pilot.cpp`); the LTS
     check + `dbpsk_prev_equalized`/`differential_prev_erased_` clear sites (`ofdm_stream_processor.cpp`);
     the differential members (`demodulator_impl.hpp`/`ofdm_demodulator_setup.cpp`); and the
     `profileForDataMode(DQPSK)→DQPSK` control switch + `coherent_ofdm_control_profile_enabled_` flag.
     **KEPT** carrier-LDPC, the coherent `dd_qam16` tracker, MC-DPSK, the `Modulation` enum, and
     `soft_demap`'s differential inline helpers.
- **✅ DONE — TX + RX-LTS differential removed (2026-05-31, commits `65b27b6` + `2f3c2ce`):** the OFDM
  **TX** differential encoder (`modulator.cpp`, DBPSK/DQPSK/D8PSK branches + `dbpsk_prev_symbols`) was
  deleted (the only caller passes `config_.modulation`, never differential; MC-DPSK uses its own
  modulator). The RX twin — the dead `lts_carrier_phases` / `lts_phase_offset` / `phase_advance` DQPSK
  reference computation in `estimateChannelFromLTS` (write-only after A3) — was deleted too. The OFDM
  TX+RX path is now differential-free end-to-end.
- **✅ DONE 2026-11-10 — OFDM_NARROW returned as COHERENT** (CHANGELOG 2026-11-10 narrowband entry;
  floors re-measured with `measure_ack_fer --waveform narrow`). Original note kept below.
- **(was) ▶ LATER — revamp OFDM_NARROW as COHERENT** (reuses the coherent OFDM machinery with a narrowband
  config; no differential code needed). **⚠ real PHY re-validation, NOT a config flip:** narrowband
  ~17 dB / 500 Hz is where differential's no-phase-reference robustness is the point, so coherent narrow
  may land at a HIGHER SNR floor (fewer carriers to track phase across). Don't assume it reaches the
  differential floor.
- **✅ DONE 2026-12-05 — the protocol layer's differential-OFDM window and padding residue:**
  `isHighThroughputOFDMMode`, `isSpeculativeHighRateOFDM`, `shouldPadHighRateFadingBurst`,
  `shouldPadBurstGroup`, `ofdmWindowSize`'s differential tail and `near_awgn_ofdm` parameter,
  `ofdmWindowSizeForChannel`, `kHighThroughputOFDMWindowFrames`, `shouldPadPartialOFDMBurst` /
  `isFinalDataFrame` and the `flushBurstBuffer` partial-burst padding (`connection_arq.cpp`). Still on
  the protocol side, NOT proven dead: `wideOFDMControlModulationForData`'s DQPSK branch
  (`connection_internal.hpp`) - the connection reset pairs `negotiated_mode_ = OFDM_CHIRP` with
  `data_modulation_ = DQPSK` (`connection.cpp`), so a control-airtime estimate taken before a session's
  data mode is applied would read it (not traced to a caller either way); and the forced-profile path
  (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT).
- **⚠ KEEP regardless:** MC-DPSK differential (`multi_carrier_dpsk.hpp`); the `Modulation` enum
  `DQPSK/DBPSK/D8PSK`; the **COHERENT** DD tracker `dd_qam16_*` (`channel_equalizer_equalize.cpp:646`) - KEEP lifted
  2026-12-04: measured (it lost frames to the pilots alone on AWGN) and deleted, see CHANGELOG;
  `isNearAwgnOFDM` (`recommendCWCountForChannel`); `kBurstGroupFrames` (the encoder's default group
  size); `makeOFDMBurstPadPayload` / `kOFDMBurstPadCallsign` (the silent-singleton descriptor pad).

### R4. Adaptive 100 ms short data re-anchor (§16.2/§16.4 superseded) — `DONE` (gui/modem subsystem)
- **DONE 2026-05-31:** deleted the whole gui/modem short-reanchor subsystem (−379 lines, 14 files):
  the search path (`streaming_sync_acquisition`), `SyncController::planWarmSearch` short-lead params,
  the encoder light/short preamble branch + `adaptive_short_data_preamble_`, the decoder member, the
  engine `syncAdaptiveShortDataPreamble`/`setAdaptivePreamblePeerFading`/members, app.cpp call, the 3
  waveform virtuals (`generateShortDataPreamble`/`detectShortDataSync`/`getShortDataPreambleSamples`)
  + ofdm impls + `shortReanchorSync`/`getShortReanchorChirpConfig`/members, `ultra_tnc.cpp`'s mirror,
  and the `adaptive_reanchor_policy.hpp` file. Build clean; ctest red-set byte-identical to baseline.
- **⚠ FOLLOW-UP (separate subsystem, NOT done):** `connection.cpp` still has
  `connection_policy::shouldUseWideOFDMShortReanchor` driving ARQ SACK/continuation-reanchor TIMING
  (`connection.cpp:4238`). It is independent of the deleted preamble machinery (still builds), but
  since the modem no longer EMITS a short re-anchor preamble, its airtime budget may now be stale —
  review whether `continuation_reanchor_ms` should go to 0 post-warm-handoff. Load-bearing ARQ timing;
  needs its own analysis + GUI gate, NOT a mechanical delete.

### R4-historical. (original scope, now done — kept for reference)
- **What:** the adaptive short-chirp re-anchor group-boundary strategy (the "§16.2 short re-anchor
  that broke frame-stride timing").
- **Why dead:** mutually exclusive with the warm-sync hand-off, which is now the PRODUCTION DEFAULT
  (§16.8, flag removed 2026-05-31, commit `5535fd2`). `ModemEngine::syncAdaptiveShortDataPreamble`
  (`modem_mode.cpp`) now FORCES `enable = false` unconditionally — warm-handoff owns the group
  boundary via the descriptor chirp + warm-light path — so `adaptive_short_data_preamble_` is always
  false and the entire short-reanchor search/preamble path is unreachable.
- **Scope (delete, VERIFY file:line first):** `adaptive_reanchor_policy::shouldUseShortReanchor` +
  `shortReanchorChirpDurationMs` (if no other live caller); the `adaptive_short_data_preamble_` /
  `adaptive_short_reanchor_active_` / `adaptive_preamble_peer_fading_` members + `setAdaptiveShort
  DataPreamble` / `setAdaptivePreamblePeerFading` plumbing (encoder + decoder); the
  `use_short_reanchor_search` / `detectShortDataSync` / `getShortDataPreambleSamples` /
  `short_reanchor_lead_samples` paths in `streaming_sync_acquisition.cpp` + the waveform; the
  now-dead-store `shouldUseShortReanchor` call in `modem_mode.cpp` (replace with `bool enable=false`).
- **⚠ KEEP (do not over-cut):** the FULL chirp+LTS preamble (`generatePreamble`); the warm-handoff
  LIGHT group-start preamble; the BURST_HEADER descriptor chirp anchor — these REPLACE the short
  re-anchor, they are not part of the deletion.
- **Blocker:** none — warm-handoff is default + GUI-proven. Mechanical dead-path removal.
- **Status:** QUEUED. Gate on ctest byte-identical + GUI floor/Good@12.

---

### R12. Retired rate-control experiments + the dead predictive-climb predictor — `DONE 2026-11-24` (`rungPredictedSustainable` and its two knobs went 2026-08-01; the goodput controller, `ULTRA_TRUST_LADDER_PICK`, `ULTRA_RUNG_DWELL_MS` + `rx_auth_last_change_*` + `kCatastrophicDwellBypassCraters`, and `ULTRA_ADAPTIVE_RTO` + `updateRTO(adaptive_floor)` on 2026-11-24; `snapRungIndexUpToEnabled`, the only live helper in goodput_rate_controller.hpp, moved to waveform_selection.hpp)

Six knob-guarded experiments whose target code is gone or whose result is closed. All
default-off; none is reachable on the v0.5.1 default path.

**Scope (delete):**
- `rungPredictedSustainable()` (`waveform_selection.hpp`) and its two anchor-selection knobs
  `ULTRA_RUNG_CLASS_ANCHOR` / `ULTRA_FER_FLOOR_ANCHOR`. Its ONLY production caller was the
  RX-authority predictive climb, retired 2026-08-01; the sole remaining references are in
  `tests/test_rx_authority.cpp`. Delete those tests with it.
- `goodput_rate_controller.hpp` + `tests/test_goodput_rate_controller.cpp` +
  `ULTRA_GOODPUT_RATE` and its block in `updateRxAuthorityCommand`. Superseded by
  `ULTRA_LATENT_RATE`, which shipped the same thesis (value estimate for EVERY rung,
  stateless argmax, stability in the estimator) and measured +14.5% p=0.022 against this
  one's +8.0% n=3 wash.
- `ULTRA_TRUST_LADDER_PICK` block. Superseded: its hypothesis WON but the latent controller
  is the better expression of it.
- `ULTRA_RUNG_DWELL_MS` block + `rx_auth_last_change_*` members. FALSIFIED on the rig
  (−13.8%, 1/4 positive); its premise was reverse causation.
- `ULTRA_ADAPTIVE_RTO` + the `adaptive_floor` parameter on `updateRTO`. Hypothesis RETRACTED:
  the adaptive floor moves the RTO 0-20%, not 7.5x, because measured srtt (~11-14 s) already
  sits at the configured value.
- `ULTRA_CONNECT_ACK_RESCUE_DEFER` block. **Removed 2026-08-03.** Its proactive full-ACK
  timer was falsified (3/3 handshake deadlocks vs ~1-in-20); authoritative confirmation plus
  cache-only reactive duplicate-CONNECT replay now closes the underlying defect without a knob.

**KEEP — the anti-footgun list. Do NOT over-cut:**
- `snapRungIndexDownToEnabled` and every call site. F145 is a REAL 50 s deadlock (commit
  `63358e6`): disabled anchor rows are HOLES and raw index arithmetic walks into them.
- ~~`kMeasuredFerFloor` / `rungFerFloorDb`~~ — **DELETED 2026-12-04** (no production caller; the
  values are kept in the CHANGELOG entry of that date). The reason to keep it lapsed: the latent
  controller works on every class WITHOUT a per-class table (common-mode absorption,
  `latent_rate_controller.hpp`), the EVM/mutual-information selector's thresholds are class-free by
  measurement, and the table was measured on the old 4-codeword LDPC frame at LONG CP, a PHY that no
  longer exists (data frames are one turbo codeword).
- `rungClassAnchorDb` — it has a SECOND caller in `connection.cpp` beyond the deleted knob.
- `updateRTO` itself and the RFC6298 estimator: only the `adaptive_floor` parameter goes.
- Keep the CONNECT_ACK half-open incident record. The defect is code-closed by the 2026-08-03
  authoritative-confirmation and cross-mode reactive replay design, but its fresh IONOS
  end-to-end validation is still pending.

**Blocker:** none. All six are unreachable on the default path.

**Explicitly NOT in scope:** the legacy SNR-anchor ladder and its corrective stack. That is
the `ULTRA_LATENT_RATE=0` escape hatch, deliberately retained for 0.5.1 so the default flip
has a fallback; it carries the last `kOfdmLegacyAnchorScaleOffsetDb` reference and dies in
0.5.2 after field exposure.

### R13. DATA-turn grant machinery, once the handover is fixed — `CLOSED 2026-12-06: nothing left to delete` (was UNBLOCKED 2026-12-06, BLOCKED 2026-08-06; written BEFORE the fix, deliberately)

**OUTCOME 2026-12-06 (re-derived against the light turn tokens, code and tests at 4388e0b5).**
- **Grant-retransmit scaffolding: already gone.** The only one ever built, `ULTRA_TURNOVER_REPEAT`
  (knob, timer, counter, three arm sites, tick hook, test), was reverted in full by d6580c7e
  (2026-08-06). No TURNOVER is retransmitted on a timer anywhere (`makeTurnover` call sites:
  `maybeYieldDataTurn`, the B2F first-turn yield in `Connection::tick`, and the two
  `handleTurnRequest` branches).
- **The reactive re-grant in `handleTurnRequest` ("reasserting TURNOVER"): KEEP, not redundant.**
  The light turn tokens (8772a16c) change only the preamble a turn token rides (light on wideband
  OFDM for a TURNOVER answering a decoded TURN_REQUEST and a first-try request; full anchor for
  retries, the B2F first turn, 500 Hz and MC-DPSK). They make a TURNOVER shorter on the air (0.21 vs
  1.41 s), not unloseable: a TURNOVER is one unacknowledged frame, and a fade can still take it on
  every waveform. With the timer gone, the re-grant is the ONE recovery path for a lost grant (this
  entry's own rule: "keep exactly one"). Deleting it does not fall back to an equivalent: the request
  would reach the orphaned-turn branch, whose tie-break (`we_want_turn && is_initiator_` keeps the
  claim) overturns the yield whenever the yielding initiator still has data (a fair-budget yield),
  so the responder is refused and the initiator later re-takes the turn through its own yield bound
  (`yielded_turn_wait_ms_`); that branch also restarts the yield clock. The 8772a16c diff itself added
  the light-token call INTO this branch, i.e. the token design relies on it.
- **Piggybacked grant:** never built, so its scope (the `makeTurnover` emit on the common path,
  re-deriving `turn_request_retransmit_ms_`) does not apply.
- **What would settle how often the re-grant fires** (not whether to keep it): the replay corpus
  cannot (its 32 bundles are one-way file transfers: zero `RX TURN_REQUEST` / `RX TURNOVER` lines), and
  no unit test drives a lost TURNOVER. A contended-turn TNC run (`tools/tnc_scenario.py`
  bulk_then_short / idle_turns on ITU Good and Moderate at 5-15 dB, 10+ seeds) counting
  `reasserting TURNOVER` lines and whether each is followed by the requester's `RX TURNOVER`, plus the
  IONOS contended-handover baseline below re-run with the tokens. A unit test pinning the branch
  (yield, drop the TURNOVER, deliver a TURN_REQUEST, expect one TURNOVER and the requester taking the
  turn) would keep it from being deleted as "redundant" again.

**UPDATE 2026-12-06 (KNOWN_BUGS triage).** BUG-TURNOVER-GRANT-LOST-IN-REQUESTER-ECHO is FIXED, but in a third shape: light turn tokens, unconditional on wideband (8772a16c, 2026-11-30; `modem_engine.cpp`). That is neither of the two shapes below. Re-derive the debris against that mechanism before deleting anything: does the reactive re-grant in `handleTurnRequest` still carry a loss the tokens do not, and is there any grant-retransmit scaffolding left? The KEEP list below still stands. The IONOS contended-handover baseline was never re-run with the tokens.

**Why this exists now.** BUG-TURNOVER-GRANT-LOST-IN-REQUESTER-ECHO will be fixed in one of two
shapes, and BOTH leave debris. Filing the demolition plan before writing the fix so the
interim scaffolding cannot quietly become permanent — the failure mode is N default-off knobs
and two mechanisms doing one job.

**Measured baseline the fix must beat** (IONOS n=8, 2026-08-06): 121 grants transmitted / 7
decoded; handover 41–176 s; direction needing no handover 8/8 delivered vs 6/8 for the
direction requiring one. Keep this table until the replacement is proven against it.

**Scope (delete) — IF the interim "grant retransmit timer" ships first:**
- the whole retransmit scaffolding (timer field, retry counter, its max-retries constant) and
  its default-off knob, the MOMENT the piggyback version below lands. Two mechanisms granting
  the turn is strictly worse than either alone.
- the reactive re-grant in `handleTurnRequest()` (`connection_handlers.cpp` ~1007-1018,
  "RX TURN_REQUEST … reasserting TURNOVER"): with a sender-side timer OR a piggybacked grant,
  re-granting on a repeated request is a second recovery path for the same loss. Keep exactly
  one.

**Scope (delete) — IF/WHEN the grant is piggybacked on the last DATA frame:**
- the dedicated grant transmission on the *common* path (ISS yields while it still has a final
  frame to stamp), i.e. the `makeTurnover()` emit inside `maybeYieldDataTurn()` for that case.
- any grant-retransmit machinery from the interim step (see above).
- whichever request-retry slack becomes unnecessary once grants stop being independently
  loseable — re-derive `turn_request_retransmit_ms_` at that point rather than assuming.

**KEEP — the anti-footgun. Do NOT delete `TURNOVER` as a frame type or its handler.**
- `ControlFrame::makeTurnover()` / `handleTurnover()` must survive: there is a real case with
  **no data frame to piggyback on** — the ISS yielding when it has nothing queued (see
  `only_unstarted_file_waiting` in `maybeYieldDataTurn`) and the initiator's proactive
  post-connect yield (~1.5 s after CONNECT, the half-duplex INTERACTIVE/TNC path). A
  piggyback-only design would strand both.
- ~~`Flags::TURN_REQUEST` on the SACK~~ — **the piggyback died with the SACK control frame
  (deleted 2026-12-10, L6).** Evidence: `SelectiveRepeatARQ::sendSack` returned on its tone-burst
  branch before the line that set the bit, and every production station (GUI, TNC) installs the
  tone transmitter, so no SACK frame and no piggybacked request had reached the air since tone ACKs
  became the data-ACK transport; the "measures fine" above dated from the SACK-frame era.
  Production asks for the turn with the standalone light `TURN_REQUEST` (2026-12-08: 3.9 s retry).
  KEEP the receive-side handling of `TURN_REQUEST` on an ACK frame (`Connection`'s ACK case,
  `connection_arq.cpp`) until the control-ACK path is retyped. **Step-6 wire candidate, not now:**
  a turn-request bit on the tone ACK payload would save the standalone `TURN_REQUEST` exchange in
  the common case; measure it against turn time before committing to it.
- `PHYSICAL_BURST_END` and `FINAL` keep their current distinct meanings (physical burst
  envelope vs logical transfer boundary). A grant bit is a THIRD meaning — do not overload
  either of them to save a bit.

**Blocker.** The mechanism is not yet isolated: on-air collision vs the requester's receiver
discarding audio while it catches up (`LOAD-SHED … fell behind live`, and it decodes its own
TURN_REQUEST in 60–76% of transmissions). If the cause is receiver-side, NEITHER fix above
helps and this entry's scope changes entirely. Settle that first (contended scenario,
`ULTRA_WARM_TURNAROUND_OFF=1` vs default, interleaved).

**UPDATE 2026-08-06 — the interim fix EXISTS and MEASURED NET-NEGATIVE.** `ULTRA_TURNOVER_REPEAT`
(`7432650`) is implemented, unit-tested and default-OFF. Its A/B improved every mechanism
metric (handover 43.5→19.1 s, landed 3/3 vs 2/3, 4× fewer requests) but **reduced completed
return transfers 2/3 → 1/3**, because re-asserts land after the peer has taken the turn and
interfere with its data (`grants_rx=3` observed). See KNOWN_BUGS for the full table.

So this scope entry is now LIVE, not hypothetical:
- If the repeat is not repaired (energy-gated stop condition) within a couple of sessions,
  **delete it** — knob, timer, counter, the three arm sites and the tick hook. A default-off
  knob that measured net-negative is exactly the dead path this list exists to prevent.
- If it IS repaired and ships, it still gets deleted when a piggybacked grant supersedes it,
  per the scope above.

**Status:** `QUEUED` — either repair with an energy-gated stop condition, or delete. Do not
leave it sitting default-off indefinitely.

---

### R14. Superseded LLR-noise patches, after the measured-noise model is rig-validated — `QUEUED 2026-11-08`

**Why.** `ULTRA_LLR_MEASURED_NV` (default ON, `measured_llr_noise.hpp` + end of `equalize()`)
measures the total post-equalization error and floors the LLR σ² at it, with a Student-t tail
weight learned from the data. Several earlier patches attacked the same over-confidence with
per-modulation heuristics and are now either redundant or subsumed.

**Scope (delete):**
- DONE 2026-12-04: `ULTRA_LLR_NOISE_EMP_FLOOR` (single-symbol hard-decision floor; measured net-negative
  2026-06-12) and its block in `channel_equalizer_equalize.cpp`.

**Scope (re-evaluate, delete only on a measured null):** `relativeFadeNoiseInflation`
(QPSK/QAM8), `softGrayZoneNoiseInflation` (QAM16+), `CE_MARGIN_8PSK/QAM16`,
`CARRIER_ADAPTIVE_K` magnitude-variance inflation in `ofdm_symbol_demap.cpp` — each is a
per-modulation special case the measured model may make redundant. Remove one at a time with
an A/B; the measured floor is a max() so removing an inflation can only lower σ² toward the
measured truth.
- DONE 2026-12-04 (measure_ack_fer burst groups, 5 seeds x 48 groups per point, 13 points): the
  gray-zone and relative-fade inflations deleted, eps_H applied to every constellation (equal or
  better on every fading point, identical on AWGN); `CARRIER_ADAPTIVE_K` kept but on the EXCESS
  |eq| variance only (minus the radial noise nv/2 and the constellation's ring spread): it had cost
  ~1 dB at low SNR (QPSK R1/2 AWGN 1 dB 96.5 -> 59.0 % FER). Deleting it outright won AWGN but lost
  16QAM fading (Good 18 21.7 -> 25.9 %); the excess form won both.
- KEPT (measured): the per-modulation CE margins - removing them was mixed (16QAM Good 20 better,
  8PSK Good 16 / Moderate 18 worse). They are the last per-modulation LLR constants; a principled
  replacement needs its own A/B.

**KEEP (anti-footgun):** the eps_H Wiener estimate-error term (k = `kHerrLlrK` 1.0; its knob
`ULTRA_HERR_LLR_K` was deleted 2026-12-04, the term stays) and the
erasure flags — they are per-CARRIER evidence the frame-wide measured model cannot see; the
DD-EVM accumulators (`evm_dd_accum_` …) — they feed the radio-agnostic EVM SNR meter, not LLRs.

### R15. Chirp-anchor workaround machinery — `DONE 2026-12-04` (operator decision: remove the rig-A/B baselines; `ULTRA_BURST_ACQ`, the anchor-skip schedule and its knobs, `BURST_FLAG_NEXT_LIGHT_ANCHOR` emission + RX stash, the K-gated fast escalation, the chirp-mode resend/refill/switch anchor forcing in `Connection::flushBurstBuffer` deleted. KEPT beyond the list below: the receive-side chirp group-start search for a handshake-less receiver (`ultra prx`; the GUI's `--monitor-ofdm` flag until 2026-12-07), now the process flag `sync::chirpGroupAcquisition()`; `detectFullAnchorFallback` still to re-evaluate)

**Why.** `ULTRA_BURST_ACQ=structure` finds every connected group start by its known LTS→pilot
structure (χ, Gamma law, 1 false lock/hour), so the per-group chirp — and the layers built to
skip, shrink, announce and re-force it — become redundant. Measured in the sim (CHANGELOG
2026-11-08); the real-radio part (ALC/AGC settle with no chirp, CFO drift) is the blocker.

**Scope (delete after the rig A/B, one commit, both ends):** the #69 anchor-skip schedule
(`ULTRA_ANCHOR_SKIP_K`, `burst_anchor_ordinal_`, `BURST_FLAG_NEXT_LIGHT_ANCHOR` emission + RX
stash, `ULTRA_ANCHOR_SKIP_CLEAN_STREAK`, the K-gated §16.4 fast escalation),
`ULTRA_ANCHOR_SKIP_KEEP_STREAK_ON_SWITCH`, the short-anchor descriptor
(`ULTRA_SHORT_ANCHOR_DESCRIPTOR_MS`, `ULTRA_REACTIVE_SHORT_CHIRP`, `short_anchor_chirp_sync_`),
the per-repair / per-switch full-anchor forcing in `connection.cpp`; then re-evaluate
`detectFullAnchorFallback` (the light-LTS fallback inside the chirp window) once structure is
the only group-start detector; then the `chirp` arm of `ULTRA_BURST_ACQ` itself.

**KEEP (anti-footgun):** `ChirpSync` and every handshake chirp (cold acquisition, ±50 Hz CFO,
wide/narrow dual-listen, MC-DPSK's only sync); the RTO-resend full anchor (no ACK evidence ⇒
cold re-anchor); the LTS pair and the group-start marker (LTS1 negated); the Schmidl-Cox
correlation primitive (warm LTS); `CFOTracker` + the CFO feedback loop; the anchored-burst
backstop; the `BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR` mode-hop demotion contract (F164).

### R16. The Hilbert CFO pre-corrector — `DONE 2026-12-04` (operator decision: remove the rig-A/B baselines; `FrameDemodulator`, `ULTRA_CFO_PRECORRECT`, the pre-correction plumbing at every decode site deleted; `CFOTracker::ingestPilotCfo(measured, current, clamp)` / `combinePilotCFO(measured, reference, clamp)`)

**Why.** `FrameDemodulator::applyCFOPreCorrection` builds an analytic signal with a 65-tap
full-band Hilbert FIR (image down to −1.7 dB at 140 Hz, 32-sample delay) and is now inert by
default (`ULTRA_CFO_PRECORRECT=1` opts back in); the demod's complex NCO applies CFO exactly
(harness: 13.5 % → 4.2 % FER at a true 7.3 Hz, = the 0 Hz baseline).

**Scope (delete after the rig A/B):** `applyCFOPreCorrection` and the `ULTRA_CFO_PRECORRECT`
knob, `preCorrectionCfo()` / `resetPreCorrection()` and the `pre_correction` argument plumbing at
the six decode sites (`decode_cfo` then always = the sync/burst CFO).

**KEEP:** the demodulator's `toBaseband` NCO and `setFrequencyOffsetWithPhase` phase reference;
`CFOTracker::ingestPilotResidual` (with pre-correction 0 it is the absolute-CFO feedback); the
MC-DPSK correlator CFO term (`corr_cfo_hz_`); `HilbertTransform` itself (detectors use it).

### R17. The single-tone tone-burst ACK — `DONE 2026-12-04` (operator decision; only the `ULTRA_TONE_ACK_DIVERSITY` knob was deleted: the single-subband branches are LIVE for the 500 Hz band plan, `toneDiversityFor(Narrowband) == false`, so the scope below is obsolete)

**Why.** `ULTRA_TONE_ACK_DIVERSITY=0` restores the single-subband ACK, kept only so a rig can A/B
the two-subband ACK's real-PA behaviour (6 dB PAPR at the same PEP; IMD3 lands out of band by
construction). The simulator gates (1000-trial staircase sweep; GUI batch) favour diversity on
every fading channel; it costs ~3.5-4 dB on AWGN, below every wideband operating point.

**Scope (delete after the rig A/B):** the `ULTRA_TONE_ACK_DIVERSITY` knob
(`toneAckDiversityEnabled`), the `diversity == false` branches in `ToneBurstEncoder::encodeDibits`
and the detector's band loop (bands becomes the constant 2), the `combine` factor's 1.0 arm in
`ToneBurstAckMonitor::idealCostasPeak`, and the `diversity` arms of `tools/measure_ack_staircase`.

**KEEP:** `kToneFreqHz` (subband A), `kToneFreqHzDiversity` + its derivation test, the
square-law combiner, the carrier-offset prior and the prefix-sum sweep (both independent of
diversity), `kSymbolMsWeakSNR` (the staircase's 200 ms floor rung in `kStaircaseSymbolMs`; the note said "detector-level tests only" until 2026-12-11).

### R18. The 2026-07 latent-anchor set — `DONE 2026-12-04` (operator decision: remove the rig-A/B baselines; the July `switch`, slope, seed branch, `ULTRA_LATENT_ANCHORS` and `setLatentMeasuredAnchorsForTesting` deleted; the July ranking test deleted, ConnectionAdaptive's bootstrap reference seeds like production)

**Why.** `latentThetaForRung`'s default table (4 rungs measured on the 4-CW harness, 5 derived at
5 dB per QPSK code rate), `kLatentSlopePerDbJuly2026` and the theta(pick) seed are superseded by
the 2026-11-08 measurement; they stay the default only because the measured set over-commits on
Moderate (GUI −5.8 %) and no rig A/B exists yet.

**Scope (after both):** the July `switch`, the slope constant and the default branch of
`latentSeedXForRung`; the `ULTRA_LATENT_ANCHORS` knob and `setLatentMeasuredAnchorsForTesting`;
`test_ranking_matches_measured_ordering` (July ordering).

**KEEP:** the measured table and its tests, the anchor-consistent seed, the all-dead fallback,
`tools/latent_anchor_sweep.py` / `latent_anchor_fit.py` and the sweep CSV.

**2026-11-09:** BUG-LATENT-CLASS-SPACING is mitigated within `ULTRA_FAST` (R19); the remaining
blocker is the rig A/B.

### R19. The `ULTRA_FAST` umbrella — `DONE 2026-12-04` (operator decision; `include/ultra/fast_profile.hpp` and its seven call sites deleted, member defaults unconditional; ConnectionAdaptive and BurstStaleGeometry now pin the two member knobs their contracts need - `ULTRA_BURST_ACQ=chirp;ULTRA_DATA_FEC=ldpc` - until R15 and the LDPC data-frame baseline go, BUG-TEST-GAP-FAST-DEFAULT; both went 2026-12-04, see R23)

**Why.** `include/ultra/fast_profile.hpp` exists only to make the rig A/B one switch on both
stations. The defaults were flipped ahead of the A/B on 2026-11-09 (operator decision: no deployed
stations, rig weeks away); `ULTRA_FAST=0` is now the baseline arm. Once the A/B passes, the
baseline arm and the umbrella are noise.

**Scope (after the A/B):** make the member defaults unconditional (`ULTRA_BURST_ACQ` structure,
`ULTRA_LATENT_ANCHORS` measured, `ULTRA_DATA_FEC` turbo, `ULTRA_RATE_EVM` climb, AWGN OFDM entry
floor 6 dB `kOFDMEntryFloorAwgnMeasuredDb`); delete `fastProfileEnabled()` and its five call sites
and the ctest `ENVIRONMENT` pins of ConnectionAdaptive (`ULTRA_FAST=0`) and BurstStaleGeometry
(`ULTRA_BURST_ACQ=chirp;ULTRA_DATA_FEC=ldpc`) — rewrite those suites' pre-flip contracts against
the new defaults first (BUG-TEST-GAP-FAST-DEFAULT); then proceed with R15 and R18.

**KEEP:** every member knob as an explicit opt-out (rollback and per-component A/B), the
`ULTRA_RATE_EVM=1` FULL mode while BUG-EVM-FULL-CHASES-WINDOW is open (an experiment, not a
default), `measure_ack_fer --frame-log`. (Superseded 2026-12-04: the member knobs and FULL went with
the operator decision that defaults are the only path - see "DONE 2026-12-04 — the A/B switches of
12 default-on features" below.)

### R21. The receive operating-level AGC (`ULTRA_RX_AGC`) — `DONE 2026-11-11`

> **DONE 2026-11-11 (local commit).** Both knobs deleted on the user's go-ahead ("we can remove the old
> agc"), without waiting for the rig session below: the `--rx-gain-db` sweep (-40, 0, +10 dB) is the
> evidence that nothing downstream needs a normalized level. (Numbered R20 when queued, which collided
> with the `huntForCodeword` entry below.)

**Why.** A default-off, amplify-only AGC in `StreamingDecoder::feedAudio` that raised a quiet input
toward the simulator's operating level (0.176 RMS) "so the absolute gates work". Since
BUG-RX-ABSOLUTE-LEVEL (2026-11-10) no receive gate reads the level (INV-RX-LEVEL-001), proven by the
`--rx-gain-db` sweep, so there is nothing left for it to compensate, and its own constants (target
0.176, engage ratio 3, activity 0.030, max gain 6) are exactly the kind of hand-set levels the fix
removed.
**Scope.** The `kRxAgc` block in `streaming_decoder.cpp::feedAudio` (`agc_level_est_`, `agc_gain_`,
`agc_log_counter_` members), the map row and any `ULTRA_RX_AGC` docs; and the
`ULTRA_BURST_ERASURE_ABSOLUTE` A/B knob (forces the old fixed 0.015 erasure gate, `kBurstErasureAbsolute`
in `streaming_burst_interleave.cpp`). Delete after one rig session
at the station's normal level and one deliberately ~25 dB quieter, both completing.
**KEEP.** The receive path itself and the activity log (`audio_activity_`); `RxGainChannelModel`
(the simulator's level control is how the invariant is tested).

### R25. The fading index's Moderate / Poor classes — `DONE 2026-12-06` (the Poor class; the Moderate class stays, reached through the coherence verdict)

> **DONE 2026-12-06.** Deleted: `kFadingModerateMax`, `ChannelClassification::POOR`,
> `kOFDMEntryFloorPoorDb` and its two routing guards in `waveform_selection.hpp` (wideband and the
> 500 Hz pick's "narrowband index can still flag Poor" guard: the 500 Hz CONNECT index reads ITU Poor
> 0.54-0.56, sd 0.06-0.08, 0-25 dB - it never reached 1.10), `kPoorHFDesignDopplerHz`, the POOR cases
> of `connection_policy_selection.hpp`, `kFadingCenterGood` / `kFadingCenterModerate` (kFadingGoodMax is
> now the literal 0.76 with its meaning), the GUI's Poor labels (`app.cpp` `fadingToQuality` now
> uses `fadingLabel(fadingIndexClassInput(x))`, so a log never labels a raw reading Moderate), and the
> tests that pinned Poor.

**Why dead.** Since `connection_policy::fadingIndexClassInput` (2026-12-06,
BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB), the fading index alone classes AWGN or fading (Good).
Moderate comes only from the coherence verdict's representative index (0.85), and no production
input reaches the Poor class (>= `kFadingModerateMax` 1.10). Both current estimators read Good,
Moderate and Poor alike.
**Scope (after the GUI proof of the class change):**
- the Poor branches: `kFadingModerateMax`, `ChannelClassification::POOR`, `kOFDMEntryFloorPoorDb`
  and its routing in `waveform_selection.hpp` (`fading_index >= kFadingModerateMax` -> MC-DPSK, two
  sites), `kPoorHFDesignDopplerHz` and its branch in `designDopplerForFadingIndex`;
- `kFadingCenterGood` / `kFadingCenterModerate`: keep only the boundary that separates the two
  coherence representatives;
- the fading-label strings and tests that name Poor.

**KEEP:** `kFadingAwgnMax`, the AWGN axis the index does resolve. The Moderate column of the ladders,
reached through the coherence verdict. `kRepresentativeGoodFadingIndex` /
`kRepresentativeModerateFadingIndex`. The numeric `fading_index_` consumers (window and file-block
sizing, Tc derivation), which read the raw value.

### R26. PING / PONG, the PROBING state and the receiver's PING verdict — `DONE 2026-12-10`; follow-ups `QUEUED`

> **DONE 2026-12-10 (branch ping-removal).** A call opens with its CONNECT. Deleted: `ConnectionState::PROBING`
> (value 1 stays unused: logs and the replay bundle maker read the numbers), the PING tick / timeouts /
> `onPongReceived` / `cancelOutboundProbe`, `ModemEngine::transmitPing` / `transmitPong` /
> `transmitChirpProbe` / `notePingHeard` / `fastHandshakeForFirstConnect` / the PING observer and callbacks,
> `ProtocolEngine` PING API, the decoder's PING verdict (`preparePingWindow` -> `prepareLockWindow`,
> `decidePingAtWindow`, `evaluatePingDecision`, `emitPingFrame`, `tryEmitPingByChirpLock`,
> `emitPingAfterFailedDecode`, `pingWindowSamples` and the early release in `streaming_sync_acquisition.cpp`,
> `connect_frame_plausible_`, `own_ping_keyed_`, `bare_chirp_expected_`, `last_handshake_signature_z_`),
> `frame_policy` PING items (`evaluatePingFrame`, `PingFrameDecision`, `payloadAbsenceProvenBeforeDecode`,
> `pingVerdictBeforeDecodeAllowed`, `medianSubSlotRms`, the PING constants), `DecodeResult::is_ping` and the
> `ping_*` diagnostics, `v2::PingFrame` and `FrameType::PING/PONG` (0x01/0x02 reserved), `StationAction::PongSent`,
> the monitor's PING event (GUI rows, `MONITOR PING`, console), `ultra ptx ping`, `tools/ping_verdict_bench`,
> `lowsnr_floor --fast-policy`; tests `PingDetector` (and its on-air captures `tests/fixtures/ota_ping/*`),
> `ConnectionPongCarrierSenseCallback`, `CloseGracePingBench` (a CONNECT carries its CRC and destination:
> the peer's DISCONNECT cannot pass for one), `PingGapSpectral`'s end-to-end PING part and the
> StreamingMCDPSK PING verdict delays. Renamed: `encodePing` -> `encodeChirpPreamble` (the AWGN calibration
> reference), `answer_probes` -> `answer_calls`, `PingGapNoise` -> `LockGapReading`.
>
> **KEEP:** `ping_gap_spectral.hpp` and `readLockGap` - the connected MC-DPSK decoder's OFDM-anchor test
> (`connectedLockIsOfdmAnchor`) runs on them; `chirpSignatureReal` (the connected MC-DPSK burst test);
> `setNoiseFloorSource` / `noise_floor_history_` (the gap reading's per-bin noise, item 8); the
> close-grace idle receiver (now hears CONNECTs, INV-CLOSE-GRACE-CALL-001); the 16-FSK handshake retry
> and its combining.

**Follow-ups (QUEUED):**
- **R26a. The FAST handshake frame's receive half and the reply mirror** (INV-HANDSHAKE-FAST-001 (2),
  (3)): no station sends a fast first CONNECT any more (the choice read the PONG). Scope:
  `mc_handshake_fast_stage_` / `mc_handshake_fast_frame_` and the fixed-CONNECT wait's fast stage
  (`streaming_mcdpsk_decode.cpp` `peekMcDpskFirstCodeword`, `decodeFastHandshakeStage`),
  `DecodeResult::handshake_fast`, `ModemEngine::armHandshakeFrameEncoding`'s fast mirror and `peer_handshake_fast_`, the encoder's fast
  arm, `test_fast_handshake.cpp`. KEEP: the M-FSK handshake frame (16-FSK retry) and its combiner.
  Blocker: none (wire break unreleased); prove with the replay corpus (no fast frames in it after re-record).
- **R26b. Rename and prune the gap reading:** `ping_gap_spectral.hpp` -> a lock-gap module; drop the
  outputs only the PING verdict read (`gap_is_noise`, `gap_is_noise_first_contact`, `informative`,
  `first_contact_threshold`, items 4/5/7 of INV-PING-SPECTRAL-001) and keep `ofdm_anchor`,
  `training_visible`, the excision, the broadband guard and item 8. Prove with `PingGapSpectral`'s
  anchor half and the corpus.

### R27. The SNR offset zoo (slice 3e of the one channel SNR, INV-SNR-SCALE-001) — **DONE 2026-12-11** (slice 3e; CHANGELOG "One channel SNR, slice 3e")

**What went (grep-verified, behaviour-neutral):** `connectSelectionSnrDb` (three overloads) with
`kConnectSnrFadeBasisDb`, the affine basis (`kConnectAffine*`, `connectAffineCorrectionDb`),
`dialEquivalentSnrDb`, `boundByPhysicalEvidenceDb`, `kPhysicalEntryCapMarginDb`, `kDataAidedAwgnToleranceDb`;
`ConnectSnrPool::physicalMeanDb` / `ConnectSnrReading::physical_db` and the physical-stats feed
(`Connection` / `ProtocolEngine::setPhysicalChannelStats`, `physical_channel_*`, the binding's call;
trace kind `PhysicalStats` = 42 reserved) and `setChannelQuality`'s `physical_db`; the old ladder
(`selectLadderRung` x2, `selectLadderRungPaprCorrected`, `mcDpskLadderRung`, `ofdmEntryFloorFor`,
`kOFDMEntryFloor*`, `ofdmEntryFloorAwgnDb` / `GoodDb`, `kOFDMFollowFloor*`, `ofdmFollowFloorShiftDb`, the
Moderate static_assert); `recommendWaveformAndRate`, `ModemEngine::recommendWaveformAndRate`,
`WaveformRecommendation`; the PAPR correction (`ULTRA_PAPR_SNR_CORRECTION`, `paprSnrCorrectionEnabled`,
`TxLevelModel` + `tx_level_model.hpp`, `StationCore::setTxPeakLimited` / `noteTransmitted`,
`Connection::txPaprOffsetDb` / `setTxPaprOffsetDb`, `ProtocolEngine::setTxPaprOffsetDb`, trace kind
`QueryTxPaprOffset` = 68 and config key `TxPaprOffsetDb` = 14 reserved); the reading map
(`channelSnrDb(SnrReading)`, `tx_level::readingBelowChannelDb`, both `kMcDpskReadingBelowChannelDb`);
`Connection::decisionSnrDb` / `wireSnrDb` / `rateSelectionSnrDataAided` / `measured_snr_data_aided_`,
`decisionSnrFromWire`, `isNearAwgnOFDM` (`recommendCWCountForChannel` reads no SNR: the AWGN class walks
at the Good design Doppler, Tc 4230 ms, which every baseline frame fits - pinned on all 270 waveform x
modulation x rate x AWGN-fading cases by CTest `ConnectionPolicy`; no call site passed a Doppler), and the
unused `classifyChannel` / `ChannelClassification`; the display leftovers (`selectOperatorSNRDisplay`,
`OperatorSNRDisplay`, `isOperatorPhysicalSNRSource`, `snrSourceDisplayLabel` and their four tests,
`widgets/controls.*` and `widgets/status.*`, `ultra::ModemStats` with `current_snr_db`).

**Deliberately left:** `ModemEngine::getStats()`'s live SNR overlay and `LoopbackStats`' routed SNR fields
(logs and `SNRSourceRouting` read them; out of this slice's brief), the PROBE_ACK `ChannelReport::snr_db`
(wire layout), `rateSelectionSnrDb` (logs and `notifyDataModeChanged`'s value), `SnrReading::physical_db`
(the binding's SNR-feed log), `ModemEngine::physicalSnrStats` (CTest readout of the decoder ring, which
SNR-SANITY still uses), the crest table `tx_level::ofdmBelowHandshakeDb` and the rung catalog's
`tx_crest_below_handshake_db` (a measured record, CTest `TxLevelModel`; no pick reads it).

**Before (the queue entry):**

**Why dead:** since 2026-12-11 the connect pick, `negotiateMode` and the follow's up-crossing read the
pooled channel SNR (`ChannelSnrPool`), each OFDM rung judged at its own data span's measured level.
The chain that converted an MC-DPSK reading into an OFDM judgment - a fading basis, a physical
saturation bound, one PAPR offset for every rung, the follow's own floors on a second scale - has no
pick left to serve once the staircase and the displays move.

**Scope (after 3c/3d, each grep-verified):** `connection_policy::connectSelectionSnrDb` (three overloads)
and `kConnectSnrFadeBasisDb`; `selectLadderRungPaprCorrected`; `selectLadderRung` / `ofdmEntryFloorFor` /
`ofdmEntryFloorAwgnDb` / `ofdmEntryFloorGoodDb` / `kOFDMEntryFloor*` (the judged-scale floors);
`kOFDMFollowFloorAwgnDb` / `kOFDMFollowFloorGoodDb` / `ofdmFollowFloorShiftDb`; `Connection::txPaprOffsetDb`,
`setTxPaprOffsetDb`, `QueryTxPaprOffset` (trace) and `TxLevelModel`'s offset path if nothing else reads it;
`SessionPick`'s old fields (gone already); `ConnectSnrPool::physicalMeanDb` and `ConnectSnrReading::physical_db`
if no consumer remains; `recommendWaveformAndRate(float, float)` and `ModemEngine::recommendWaveformAndRate`
once the GUI's recommendation reads the channel SNR; `tx_level::readingBelowChannelDb` /
`kMcDpskReadingBelowChannelDb` / `channelSnrDb(reading)` (INV-SNR-READING-001's reading-level map) once
no consumer converts a reading.
Left by 3d (2026-12-11; no front end reads them): `gui::selectOperatorSNRDisplay`, `OperatorSNRDisplay`,
`isOperatorPhysicalSNRSource`, `snrSourceDisplayLabel` and their tests in `test_snr_source_routing.cpp`
(their one caller is `widgets/controls.cpp`, a ControlPanel the App never renders - with `widgets/status.cpp`'s
StatusPanel and `ultra::ModemStats::current_snr_db`, which only they read: delete the two widgets with
them); `ModemEngine::getStats()`'s live SNR overlay and `LoopbackStats`' routed SNR fields if no log reads
them; the dead PROBE_ACK `ChannelReport::snr_db` (frame_v2, no caller); `Connection::wireSnrDb` /
`decisionSnrDb` (the old-scale data-aided dB mean: the wire moved to `wireChannelSnrDb`; its decision
consumers - `recommendCWCountForChannel`'s SNR input, eight call sites - move to the channel SNR first).

**KEEP (anti-footgun):** the DECODING SNRs (MC-DPSK data-aided, OFDM EVM / per-carrier, the MIESM selector):
they decide the rung within a waveform and stay on it. `ULTRA_OFDM_FLOOR_AWGN_DB` / `_GOOD_DB` stay (now
the dial floors, `ofdmChannelFloorDb`; a real radio's distortion moves the OFDM waterfall). The span level
tables (`snr_scale.hpp`) and CTests `SnrTruth` / `SnrTruthOfdm`. The connect pool's fading clustering
(`clusteredFadingIndex`, `effectiveCount`): the class input still comes from it.
**Operator decision 2026-12-11: DELETE `ULTRA_PAPR_SNR_CORRECTION`** (asked before deleting it) (on the 2026-12-04 KEEP list as a
bench switch: "wrong on a bench whose noise tracks the signal level (IONOS)"). The one-scale pick assumes
a noise floor that does not follow the transmitter, as on the air; a bench whose noise tracks the signal
reads every span at one SNR, so its channel SNR differs across waveforms by the span levels. The switch
no longer reaches any pick (2026-12-11); whether that bench needs an equivalent is the operator's call.

### R31. `fec::SoftCombineBuffer` and its wiring — `QUEUED` (2026-12-12, after INV-OFDM-HARQ-001)

**Why dead:** its one user, the turbo data frame's whole-frame chase (`chaseCombineTurboFrame`, keyed on
the header a failed decode read), never combined a compact OFDM frame (0 recoveries in ~3000 GUI logs and
in the replay corpus, BUG-OFDM-HARQ-NEVER-COMBINES) and was deleted 2026-12-12: failed compact frames go to
`DataFrameCombiner`. No session sends a v2-layout DATA frame (a session DATA frame that does not fit the
compact layout is refused since 2026-12-04), so nothing can reach a v2 chase either.

**Scope:** `src/fec/soft_combine.{hpp,cpp}` and `tests/test_soft_combine.cpp` (CTest `SoftCombine`); the
wiring `Connection::setSoftCombiningHARQ` / `softCombineBuffer` / `soft_combine_harq_`,
`ProtocolEngine::setSoftCombiningHARQ` / `softCombineBuffer`, engine-trace ConfigKey `SoftCombiningHarq`
(reserve its number), `ModemEngine::setSoftCombineBuffer` / `soft_combine_buffer_` (+ dual-listen's
`applyStoredDecoderSettings` line), `StreamingDecoder::setSoftCombineBuffer` / `harq_buffer_` /
`req_harq_buffer_`, the calls in `app.cpp`, `ultra_tnc.cpp` (`configureModem`), `monitor_station.cpp`,
`replay_runner.cpp`, the chase-combining case of `test_turbo_data_frame.cpp` and the buffers in
`test_reset_feed_race.cpp`, `test_ultra_gui_ota_client.cpp`'s source-text pins; `ULTRA_HARQ_DEBUG_*`
(MAP §6). Connection / ProtocolEngine are win's boundary files: ping first.

**KEEP:** `DataFrameCombiner` (`gui/modem/data_frame_combiner`) - the combining for BOTH waveforms;
`CodewordStatus::harq_attempts` (the combiner fills it); the handshake 16-FSK combiner
(INV-HANDSHAKE-COMBINE-001).

### R30. The nearby-sync retry (`recoverFrameAtNearbySync`) — **DONE 2026-12-12** (Layer 5 slice 6b)

**Why dead:** a connected OFDM frame that failed was demodulated twice more, 8 samples either side of its
lock, and accepted on a first codeword without its CRC. Over ~2000 scratch GUI logs of 2026-12 it ran ~500
times and recovered nothing ("Multi-candidate sync recovery: SUCCESS" never logged); the replay corpus
never reached it (INV-RX-HYPOTHESIS-001's ledger). The OFDM cyclic prefix (96 samples wideband) already
absorbs a lock 8 samples off, and the frame-structure and warm-LTS detectors place the lock on the LTS pair.

**Deleted:** `StreamingDecoder::recoverFrameAtNearbySync` and `recordSyncRecoveryStats`, the ten
`DecoderStats::sync_recovery_*` counters (read by nothing), `kMinSyncRecoveryCorrelation` /
`allowSyncRecovery` and its CTest case (`StreamingFramePolicy`), the ledger family `NearbySync`.

**KEEP:** `retryBurstMarkerFrameTiming` (the marked group head re-sliced at its timing slope: ~1270 hits in
the same logs, the group decodes there) and `recoverFrameAtCfoStep` (INV-CFO-007), the retries beside it.

### R29. `ultra_tnc --ofdm-config` / `ofdm_config` (`OFDMConfigPreset`) — `QUEUED` (2026-12-11, Layer 9 slice 2)

**Why dead:** parsed, stored, read by nothing. Since 2026-12-02 (StationCore) the TNC sets no OFDM
config of its own; before that `createOFDMConfig` ignored it too ("the NVIS preset shares the same
geometry"). Every session runs the geometry the protocol negotiates. Since 2026-12-11 setting it logs
a warning (`inertOptionWarnings`).

**Scope:** `Config::ofdm_config` / `ofdm_config_set` and `OFDMConfigPreset` (`tools/ultra_tnc_config.hpp`),
both parsers' branches and the help line (`tools/ultra_tnc_config.cpp`), the `using OFDMConfigPreset` in
`tools/ultra_tnc.cpp`, its line in `tools/ultra_tnc.conf.example`, `test_applyConfigKey_ofdm_config` and
the ofdm_config case of `test_inert_option_ofdm_config_warns` (`tests/test_ultra_tnc_config.cpp`).

**KEEP:** a config file that still says `ofdm_config = ...` must keep loading: an unknown key fails the
whole file (`applyConfigKey` -> `loadConfigFile` false -> the TNC does not start, and a mail client that
launched it sees no TNC). Either accept and ignore the key (with the warning) for a release, or remove
it only with a release note. `ModemConfig` / `presets::*` are not this.

## Dead code — audit-confirmed (verify no test-tool dependency, then cut)

Sourced from `MODEM_INFRASTRUCTURE_MAP.md §7` (file:line authoritative there):

- **QUEUED 2026-12-10 (with L7's RateController). The rate selector's switch-anchor pricing, never
  true.** `Connection::latentRateCandidateGeometryFor(mod, rate, force_full_group_start)`
  (`connection_arq.cpp:1128`): only `rateSwitchCarriesAnchor` sets the flag (`connection_rate.cpp:369`),
  it is true only on OFDM_NARROW, and the 500 Hz branch clears it before returning, so the wideband
  terms that price it (`force_full_group_start ? kWideOFDMFullAnchorExtraMs : 0u`, the
  `+= kWideOFDMFullAnchorExtraMs`) never run and `candidate_full_anchor` (`connection_rate.cpp:353`) is
  always false - its one reader is a log field (`:740`). Found by win dev's L7 read (2026-12-10), checked
  by hand. **Scope:** the parameter, the two wideband terms, `candidate_full_anchor` and its log field.
  **KEEP:** `rateSwitchCarriesAnchor` itself (the 500 Hz send path reads it, `connection_arq.cpp:1445`:
  a switch to QPSK R1/4-R2/3 keeps the chirp anchor) and the send-side `force_full_group_start`
  (`:1446`, `:1721`), which is live.

- **R24 — DONE 2026-12-05. Test-only protocol API left by the protocol dead-helper sweep** (CHANGELOG
  2026-12-05). Each test moved onto the entry production uses, then the API went:
  - `Connection::setMessageSentCallback` / `on_message_sent_` and its 10 call sites: the 7
    `test_connection_adaptive.cpp` cases read the message's terminal outcome from
    `setMessageTxStatusCallback` (DELIVERED = true, FAILED = false; test helper
    `recordTerminalOutcome`), every assertion kept.
  - `Connection::sendMessages` + `ProtocolEngine::sendMessages`: the empty-request case checks
    `sendMessage("")` and `sendBinary({})`; the reentrant-abort case sends two `sendMessage`s (the
    second queues behind the first, as in production). The batch-only atomic-rejection check went
    with the batch.
  - `Connection::setForcedFrameCodewords` + `ProtocolEngine::setForcedFrameCodewords`: the 255-byte
    tiny-capacity Protocol case asks for one codeword in its CONNECT (`ConnectionConfig::forced_cw_count`,
    the field the setter wrote; since 2026-12-05 it runs on `ULTRA_FRAME_CW=1`); the case that pinned
    the setter's own runtime guard was deleted.
  - `SelectiveRepeatARQ::sendData` (both overloads): the 61 call sites call
    `sendDataWithFlags(data, v2::Flags::NONE)`, what the wrapper did.
  - `v2::ControlFrame::makeProbe` / `makeKeepalive`: the sample frames are `makeTurnRequest` /
    `makeTurnover`, which production sends.
  - `v2::decodeSingleCodeword`: FrameV2 and ControlFrameWhitening decode with the receiver's codec
    (`gui::withControlUnwhitening(CodecFactory::create(LDPC, R1/4))`, StreamingDecoder's
    `frame_decoder_.codec_`), cut to `getBytesPerCodeword`.
  - With them (protocol leftovers): `Connection::setMCDPSKConfig` + `ProtocolEngine::setMCDPSKConfig`
    and the sps-512 STANDARD branch of `rungForMCDPSKConfig` (every rung is sps 1024),
    `wideOFDMControlModulationForData` (OFDM control frames are QPSK R1/4 on the air; now the constant
    `kWideOFDMControlModulation`), and the dead 16-frame cap in `configureArqForCurrentDataMode`
    (a `static_assert` at `ofdmWindowSize`).
  **KEEP:** `FrameType::PROBE` / `KEEPALIVE` / every wire value; `sendDataWithFlags` /
  `sendDataWithTypeAndFlags` / `sendFixedData*`; `setMessageTxStatusCallback`; `encodeFrameWithLDPC`;
  `ConnectionConfig::forced_cw_count` and the responder's honoring of CONNECT `data_frame_cw_count`
  (wire; `forced_cw_count` itself went 2026-12-05 - no production writer, see "third round" below -
  the responder's honoring stays); `LadderRungId::STANDARD` (wire value, `ULTRA_FORCE_MCDPSK_RUNG=STANDARD`).

- **R3 — DONE 2026-12-04.** The test-only Schmidl-Cox chain is deleted: TX `generatePreamble`,
  `createSchmidlCoxSTS`, `g_logged_tx_pilots` (and `generateProbe`, earlier the same day); RX
  `OFDMDemodulator::process()`, `searchForSync` (`ofdm_sync_adapter.cpp`), `getLastSyncOffset`, and
  the `ofdm_sync.cpp` helpers `measureCorrelation`, `measureSchmidlCoxCorrelation`,
  `measureAnalyticCorrelation`, `toAnalytic`, `hasMinimumEnergy`, `detectSync`, `estimateCoarseCFO`,
  `refineLTSTiming`, with the state, constants and `ModemConfig::sync_threshold` only they read.
  CTests SyncDetection, WavLoopback and Throughput (`tools/test_throughput.cpp`) deleted; OFDM, Layers
  and ComprehensiveModem ported to `generateTrainingSymbols` + `processPresynced` (CHANGELOG
  2026-12-04). The old KEEP ("S-C correlation primitives reused by warm-LTS") was wrong: the warm-LTS
  detector (`OFDMChirpWaveform::detectDataSync`) computes its own lag-one-symbol correlation and never
  called the demodulator's private `Impl`. **KEEP:** `Impl::estimateCFOFromTraining` (`ofdm_sync.cpp`;
  `processPresynced` calls it when no CFO was set) and the warm-LTS detector's own S-C-style metric.
  Original entry: **R3. Schmidl-Cox TX preamble generators** — `modulator.cpp`
  `generatePreamble():505`, `createSchmidlCoxSTS():348`, `g_logged_tx_pilots:124`.
- **R4 — DONE 2026-12-04** (`CodecType` is `LDPC` only: LDPC_5G, CONVOLUTIONAL, TURBO, POLAR,
  REED_SOLOMON and their factory registry rows deleted, CTest CodecFactory updated; the wire enums
  stay reserved by decision). Original entry: **R4. Reserved enum stubs** —
  `CodecType::{LDPC_5G,CONVOLUTIONAL,TURBO,POLAR}`; waveform `OTFS_EQ/OTFS_RAW/MFSK`; FrameType
  `DATA_START/CONT/END` (or finish the file-segment impl). Unreachable in production. Mind
  wire-compat (reserved values): `WaveformMode` and `FrameType` values are NOT deleted.
- **R5 — OBSOLETE 2026-11-29: 32QAM and 64QAM are live rungs now; keep the mappers.** Dead constellation mappers — QAM32/64/256 in `modulator.cpp:85` (`mapBits`):
  no auto rung reaches them. Confirm no forced-mod test path first.
- **R6 — OBSOLETE 2026-12-04: the carrier-LDPC interleaver is LIVE.** It is negotiated in every
  CONNECT_ACK whose two stations carry PHY_MASK_V1 (`Connection::setPhyMaskV1Negotiated`, wired for the
  GUI and the TNC in `modem_protocol_binding.hpp`, BUG-TNC-PHY-MASK-NOT-WIRED) and spreads each codeword
  across the carriers on every OFDM data frame, turbo included. Not a removal candidate.
- **R20 — DONE 2026-11-24.** `OFDMDemodulator::Impl::huntForCodeword` (`ofdm_sync.cpp`, declared in
  `demodulator_impl.hpp`) — no callers (2026-11-10). It recognizes a frame only by the RAW magic
  `55 4C`, so it would also miss whitened OFDM control frames (INV-FRAME-WHITEN-001) if revived.
  **KEEP** the LDPC hunt's sibling `robustDecodeSingleCW` (`streaming_ofdm_decode.cpp`, live).
- **R9 — DONE 2026-11-29.** (deleted: its only use was `reset()`) `src/gui/adaptive_mode.cpp` legacy SNR-threshold controller — the old
  `>48 dB → QAM64 R5/6` ladder (`:28-40`). NOT the production auto path (`recommendDataMode` /
  `selectCoherentOFDM` is), and it is the last live picker of `CodeRate::R5_6` after R5/6 was
  retired from the real ladder (2026-06-17). KEEP-check: confirm no GUI control still calls it
  before deleting; the `R5_6` enum value itself stays (valid LDPC rate + forcible probe).
- **R10 — DONE 2026-11-25.** The authority is permanent (`ULTRA_RX_RATE_AUTHORITY` removed); deleted:
  `applyAdaptiveRateFeedback` (the EMA/climb/crest walk), `maybeApplyRxRateCommand` and its receiver
  emitter `updateRxRateCommandFromGroup` (the relative command; its bits were always overwritten by the
  absolute word), `maybeTroughAmnesty` + `trough_episode_*`, `maybeCollapseEscape` (inert under the
  authority since 2026-11-12 - the KEEP note below predates that), `noteQam16Demoted` + the QAM16 climb
  streak/cooldown state, nine env knobs (map 9f), CTest Psk8Climb; ConnectionAdaptive now runs the
  production authority (it pinned the authority OFF, so its 900+ checks exercised the legacy walk).
  KEPT: `executeEscapeDrop`/`maybeEscapeStuckFrame`, retx pacing, entry-time selection, all MC-DPSK and
  narrowband rate code, `ULTRA_RX_RATE_CMD` (still gates the WAITING-REBASE voice - untangle separately),
  `RateController` (the stuck-frame escape's one-rung step only) - itself deleted the same day for the
  pure `moreRobustOfdmCodeRate` (waveform_selection.hpp), with `ULTRA_RATE_CLIMB_STREAK`,
  `ULTRA_PROMOTE_EMA_CARRY` and CTest RateController. Original entry:
- **R10 (original). Sender-side mid-transfer rate drivers (superseded by RX-AUTHORITY)** — logged
  2026-07-05, deletion HARD-GATED on `ULTRA_RX_RATE_AUTHORITY` graduating default-ON
  (multi-seed faithful gate + rig campaign). Once the receiver commands the rung per group
  ACK, these `connection.cpp` senders-side drivers are dead weight (already inert under the
  knob): the `applyAdaptiveRateFeedback` EMA walk + `RateController` mid-transfer use
  (entry-time use STAYS), `qam16_clean_streak_`/`qam16ClimbStreak` climb hop, the dense-branch
  demote/crest walks (`qam16_bad_streak_`, `qam16_r34_clean_streak_`, the QAM8 upward step),
  `noteQam16Demoted` re-climb cooldowns, trough amnesty (`maybeTroughAmnesty` +
  `trough_episode_*`), `maybeApplyRxRateCommand` (the relative RX-RATE-CMD Phase 2 command —
  superseded by the absolute command), ssthresh/`noteRungFailed` mid-transfer arm.
  **KEEP (anti-footgun):** the ack-SILENCE safety rails — `executeEscapeDrop`,
  `maybeCollapseEscape`, `maybeEscapeStuckFrame` (the receiver cannot command through a
  blackout, these are the sender's only self-rescue); retx pacing; entry-time
  `selectCoherentOFDM`/`selectLadderRung`; the whole MC-DPSK/narrow rate machinery (RX-AUTHORITY
  is wideband-coherent-only); `RateController` itself if entry/fallback still consults it.

- **R14 — DONE 2026-11-25. The legacy SNR-anchor authority ladder.** `updateRxAuthorityCommand`'s
  tail after the latent selector (reachable only with `ULTRA_LATENT_RATE=0`, default-on since
  2026-08-01): the two-crater rule, climb dwell, per-rung crater penalties, EMA hold, dense fast demote,
  EVM demote (+ confident form), goodput-graded crater; the fade-averaged verdict-SNR ring and sticky
  fading class that fed only it; `setBurstEvmObservation` (its group EVM was read only by the EVM
  demote); six env knobs; ten RxAuthority cases. KEPT: the latent selector, the startup probe, the
  clean-streak (burst-ceiling evidence), the predictive gamma ring, `rx_auth_clean_streak_`.
  Follow-up done the same day: `calibrationAnchorDbFor`, `rungClassAnchorDb`, `maxValidatedCoherentRate`
  and `qam16R34Enabled` (`ULTRA_QAM16_R34`) had no production caller and are deleted.
  `selectCoherentOFDM`, `classifyFading` and the EVM floor helpers stay (connect-time selection, the
  dead-rung veto). (2026-12-04: the EVM floor helpers `evmUsableFloorDbForRung` /
  `highestRungSupportedByEvm` / `kEvmDemoteHoldMarginDb` had no production caller after all - the
  dead-rung veto is `EvmRateSelector`'s own - and are deleted.)
- **R13 — DONE 2026-11-24.** `Impl::interpolateChannel()` + its N×N phasor tables (found 2026-07-28; `buildInterpolationPhasors`, both tables and the four scratch buffers deleted; `interp_table` / `buildInterpTable` kept) — an earlier
  DFT-channel-interpolation attempt that is **declared and defined but called from nowhere**.
  **Scope:** `demodulator_impl.hpp:415` (decl), `channel_equalizer_pilot.cpp:1204` (defn),
  `buildInterpolationPhasors()` `demodulator_impl.hpp:371` / `ofdm_demodulator_setup.cpp:70,193`,
  the members `interp_idft_phasors` / `interp_dft_phasors` (`demodulator_impl.hpp:53-54`, two
  N×N complex tables built unconditionally at setup for a function nobody calls) and the three
  scratch buffers `interp_h_full_scratch` / `interp_h_cir_scratch` / `interp_h_clean_scratch`
  (`:49-51`) plus `interp_pilot_logical_pos_scratch` (`:52`). It is also **wrong** where it is
  not dead: it IDFTs over the LOGICAL carrier index, which warps the delay axis because the
  carriers skip DC; it seeds the transform with linear interpolation (injecting the error the
  transform is supposed to remove); and it hardcodes `L = 5` taps. The correct delay-domain
  reconstruction now lives in `src/ofdm/delay_domain_interpolator.hpp` (closed form, physical
  carrier index, no FFT — see CHANGELOG 2026-07-28).
  **KEEP (anti-footgun):** `interp_table` / `buildInterpTable()` / the `InterpInfo` struct are
  the LIVE linear-interpolation table used every symbol in `updateChannelEstimate` — do NOT cut
  those with the phasors. Same for `all_carrier_fft_indices` and `is_pilot_logical`.

- **2026-11-29 cleanup leftovers:** DONE 2026-11-29 — the burst-group callback's always-false
  `bool interleaved` argument removed; `isBurstInterleavedOFDMMode` / `shouldPadBurstInterleaveGroup` /
  `kBurstInterleaveGroupFrames` renamed `isBurstGroupedOFDMMode` / `shouldPadBurstGroup` /
  `kBurstGroupFrames`; `Connection::burst_interleave_off_` (and the unread `burst_resend_frames_` /
  `burst_inflight_frames_` / `burst_inflight_is_pad_`) deleted; `use_burst_transport_` inlined as
  true (R1b); `tests/bench_fade_interleave.cpp` (no CMake target) deleted; the stale
  `setActiveLDPCBlockSize` comment fixed (the setter was already gone). STILL TO DO:
  `adaptive_rate_enabled_` (test seam only; ~23 tests use `disableAdaptiveRate()`).

## DONE 2026-12-04 — `ULTRA_ITERATIVE_CHEST` (added 2026-07-29)

**Done** (operator decision: remove the rig-A/B baselines; it was also broken on today's frames - it
re-encoded the rebuilt v2 bytes as the reference symbols while a session's data frames go out in the
compact layout, so the reference never matched the air). Deleted: `src/ofdm/iterative_chest.hpp`, the
five `IWaveform` virtuals and their `OFDMChirpWaveform` / `OFDMDemodulator` counterparts,
`OFDMChirpWaveform::remodulateDataCarrierSymbols`, `DecodeResult::data_aided_air_bytes`, the decoder's
arm/origin/ingest block and group-end resets, `ingestDataAidedGrid`, `rereferenceCarriedHistoryPhase`,
every `da_*` member and `data_aided_enabled_`. **Scope note - the two-sided Wiener smoothing
(`prefillWienerPilots`, 2026-12-03) post-dates this list and reads `wiener_symbol_base_` (its time
axis) and `wiener_history_flat_` (its guard); the seed reads `wiener_carry_armed_`.** All three were
constants on every knob-off write path (0 / false / false: `processPresynced` set the base to 0 on any
pass without the knob, `wiener_history_flat_` was written only by `setDataAidedFeedbackEnabled(true)`,
the carry only by `armChannelHistoryCarry` AND the knob), so they were FOLDED to those constants, not
kept: the Wiener time axis is the frame-relative data-symbol index (LTS at -1), the history is stored
sloped and de-sloped by the frequency stage, and it resets every frame - what the knob-off path always
did. KEPT for the smoothing: `resetWienerPilotHistory`, `addWienerPilotObservation` (with its
one-observation-per-(carrier, symbol) replacement), `seedWienerPilotHistoryFromCurrentChannel`, the
per-frame reset in `processPresynced`. The KEEP list below held: `usedAnyPerturbation()` stays;
`signedBinForLogicalCarrier()` stays and now computes the frequency stage's de-slope bin in
`estimateWienerChannel` (its open-coded twin, identical arithmetic); the round trip stays (CTest
`IterativeChestRemod`, 144 cases + the negative control), its re-modulation now a test-local helper
(`modulate()` + `getLastDataCarrierSymbolsForTesting()`); the knob case and the "inert until enabled"
case went. `ULTRA_GENIE_DATA_AIDED` / the genie TX capture stay (a diagnostic oracle of
`measure_ack_fer` / `peak_control_measure`, not part of the estimator).

Was: not decided-dead; logged here so the decision point is not lost.

**Scope if it loses its A/B** (it is default-OFF and unproven for reliability — see
BUG-GUI-GATE-EARLY-EXIT-FLAKE): `src/ofdm/iterative_chest.hpp`; the `da_*` /
`wiener_symbol_base_` / `wiener_history_flat_` / `wiener_carry_armed_` members and their
guards; `ingestDataAidedGrid`; `rereferenceCarriedHistoryPhase`;
`OFDMChirpWaveform::remodulateDataCarrierSymbols` / `ingestDataAidedFrame`; the five
`IWaveform` virtuals; `DecodeResult::data_aided_air_bytes`; the arm/origin/ingest block in
`streaming_burst_interleave.cpp`.

**KEEP even then (anti-footgun):**
- `CodewordStatus::usedAnyPerturbation()` — a general "these bits are certainly what was
  transmitted" predicate; the existing false-positive block already relies on the same fact.
- `signedBinForLogicalCarrier()` — trivial, and it de-duplicates a bin-signing expression
  that is otherwise open-coded in three places.
- The `test_iterative_chest_remod.cpp` ROUND-TRIP itself. It pins
  `encode → decode → re-encode → re-modulate == X` across the whole family, which is a
  standing guard on the TX/RX mapping agreement (interleavers, PRBS pad, CarrierLDPC
  eligibility, pilot rotation) — valuable regardless of whether the estimator lever ships.
  Only the last two knob-specific cases would go.

## DONE 2026-12-04 — waveform follow by agreement, `ULTRA_WAVEFORM_FOLLOW=1` (added 2026-11-11)

**Done** (operator decision: remove the rig-A/B baselines): `waveformFollowSetting()` became the boolean `waveformFollowEnabled()` (`0` off, anything else dual-listen), `waveformFollowDualListen()` / `waveform_follow_dual_listen_` / `dualListenActive()` folded into `waveformFollowActive()`; the receiver's probation (`CrossingProbation::Side::Receiver`, `beginReceiver`, the revert countdown), `noteRxOfdmBurstAfterCrossing`, `upCrossingRevertMs`, `followReceiverSilenceMs` / `followSilentRoundMs`, `rx_follow_silence_ms_` and the agreement tail of `tickWaveformFollow` deleted; `endCrossingProbe()` lost its `held` flag (only the sender has a probation). Four agreement-only WaveformFollow tests deleted, the rest run under dual-listen. The KEEP list below held.

Superseded by dual-listen (`=2`, the default since 2026-11-11): the receiver hears both waveforms and
follows what arrives, so the receiver-side crossing by agreement is only an A/B arm. Remove it once a
rig A/B confirms dual-listen.

**Scope:** the receiver applying its own crossing on the tick after its command
(`tickWaveformFollow`'s `rx_crossing_apply_pending_` apply), the receiver's probation and revert
window (`crossing_probe_rx_side_`, `crossing_probe_revert_ms_`, `upCrossingRevertMs`,
`noteRxOfdmBurstAfterCrossing`), the receiver silence crossing (`followReceiverSilenceMs`, the silence
branch of `tickWaveformFollow`), and the `waveformFollowSetting() == 1` value.

**KEEP (anti-footgun):** the session rung word and `applyWaveformCrossing` (both modes use them);
the receiver's commands (`upCrossingWordForAck`, the empty-groups command); the sender's obedience,
silence rule, patience and probation (`maybeObeyCrossingCommand`, `maybeCrossDownOnCollapse`,
`maybeAbandonCrossingOnTimeout`); the stale-evidence reset, the one-burst gate, the MODE_CHANGE
supersede; `RxDecoderPair` and everything in modem_dual_listen.cpp.

## DONE 2026-12-04 — the A/B switches of 12 default-on features (defaults are the only path)

Operator decision (2026-12-04): the shipped default is the only code path. Deleted (13 knobs), each
feature now unconditional, zero behaviour change under the defaults (replay corpus IDENTICAL):
- `ULTRA_WIENER_SMOOTHING` - two-sided Wiener interpolation always; the causal history cap
  (`kWienerMaxHistoryPerCarrier` 6), `wienerSmoothingEnabled`, `setWienerSmoothingForTesting` gone.
- `ULTRA_WIENER_DOPPLER_EST` - the per-frame Doppler prior always; `wienerDopplerEstimateEnabled`,
  `setWienerDopplerEstimateForTesting` gone.
- `ULTRA_HERR_LLR_K` - the eps_H term always, k the named constant `kHerrLlrK` = 1.0.
- `ULTRA_LLR_MEASURED_NV` - the measured total-error LLR noise always.
- `ULTRA_MCDPSK_DATA_COMBINE` - `McDpskDataCombiner::enabled` gone.
- `ULTRA_NARROW_CHIRPLESS`, `ULTRA_NARROW_DESC_SKIP` - `sync::narrowStructureAcquisitionEnabled` /
  `narrowDescriptorSkipEnabled` gone (their documentation stays in `sync/acquisition_mode.hpp`).
- `ULTRA_NARROW_PEAK_CONTROL` - `peak_control::narrowbandEnabled` gone; `ULTRA_PEAK_CONTROL` covers both.
- `ULTRA_NARROW_RATE_ADAPT`, `ULTRA_NARROW_RUNG_CAP` - `narrowRateAdaptationEnabled`,
  `narrowRungCapOverride` gone; `ofdmRateLadderActive` is every OFDM mode.
- `ULTRA_RATE_EVM` - the climb only: `EvmRateMode`, the mode getters and test overrides, the FULL
  branch, `EvmRateSelector::expectedTimeToDeliver`, `best()`'s time-to-finish objective and
  `RungGeometry::frame_airtime_s` gone (BUG-EVM-FULL-CHASES-WINDOW closed with it).
- `ULTRA_WAVEFORM_FOLLOW` - dual-listen follow always: `waveformFollowEnabled`,
  `waveform_follow_enabled_`, `ModemEngine::dual_listen_enabled_` gone.
- `ULTRA_FAST_HANDSHAKE` - auto only: `handshake_mfsk::fastHandshakeMode` (0 off / 2 always) gone.

Tests: WienerSmoothing rewritten to check the default path decodes (its on/off EVM comparisons had no
off arm left); EvmRateSelector lost the FULL-only time-to-finish case; WaveformFollow lost the knob-off
case and its 32 knob pins; DualListenEngine lost the single-decoder control arm; FastHandshake no
longer sets the knob. No tool, gate script or CTest `ENVIRONMENT` set any of them.

**KEEP (anti-footgun):** `ULTRA_PEAK_CONTROL` (a bench switch: a bench whose noise tracks the signal,
and the EvmRateSelector / PeakControl tests' off arm), `ULTRA_CHEST_NOISE_SCALE` (default OFF; it
documents a real 3.01 dB scale inconsistency measured as a wash - deleting it is a separate decision;
deleted later the same day, see the next section),
`ULTRA_MCDPSK_WINDOW_CAP` (a diagnostic window cap, a no-op unset; FORCE/DIAG like `ULTRA_FORCE_*`),
`EvmRateSelector::best()` (hold-must-pay's lower-rung pick), the documentation blocks of the deleted
switches (kept in `wiener_smoothing.hpp`, `acquisition_mode.hpp`, `handshake_mfsk.hpp`).

## DONE 2026-12-04 — the last PHY A/B / experiment switches (pilot spacing, chest noise scale)

Operator decision (2026-12-04): the shipped default is the only code path. Deleted, zero behaviour
change under the defaults (replay corpus IDENTICAL):
- `ULTRA_R12_PILOT_SPACING`, `ULTRA_R23_PILOT_SPACING`, `ULTRA_R34_PILOT_SPACING` - the per-rate grid of
  `ofdm_link_adaptation::recommendedPilotSpacing` is the only one (sp8 at coherent R1/2-R3/4, sp5 at
  32/64QAM R3/4 and R1/4-R1/3); the `envSpacing` lambda (no other caller) gone. The grid is part of the
  air format, so the override was a lockstep A/B lever only.
- `ULTRA_CHEST_NOISE_SCALE` - the default-off experiment that doubled the decode-path LTS noise;
  `chestNoiseScaleFixEnabled` gone, `noise_variance = lts_noise_var` the only assignment. The 3.01 dB
  decode-path scale stays documented as a fact (assignment site in `channel_equalizer_lts.cpp`, I1 in
  `noise_variance_contract.hpp`, whose register file:line were refreshed), bounded on the LLRs by the
  always-on measured total-error noise floor (`measured_llr_noise.hpp`).

No test, tool, gate script or CTest `ENVIRONMENT` set any of them; no test pinned them.

Scan of every remaining `getenv("ULTRA_...")` in src/ and include/ (CHANGELOG 2026-12-04 has the
table): no A/B / experiment switch of a feature is left. What remains is operator/rig settings, bench
switches, forced-mode/diagnostic overrides, simulator knobs and logging/diagnostic switches.

**KEEP (anti-footgun):** the bench switches `ULTRA_PEAK_CONTROL`, `ULTRA_PAPR_SNR_CORRECTION`,
`ULTRA_RX_BLANKER`, `ULTRA_SOFTWARE_ALC`; the rig-dependent calibrations `ULTRA_OFDM_FLOOR_AWGN_DB` /
`ULTRA_OFDM_FLOOR_GOOD_DB` (a real radio's distortion moves the OFDM waterfall) and `ULTRA_ALC_LOW_DB`
/ `ULTRA_ALC_CLIP_CF_DB`; the forced pins (`ULTRA_FORCE_*`, `ULTRA_LOCK_RATE`, `ULTRA_FRAME_CW`,
`ULTRA_MAX_OFDM_RATE`, `ULTRA_MAX_BURST_AIRTIME_MS`, `ULTRA_MCDPSK_WINDOW_CAP`); the 3.01 dB
documentation (do not "fix" the scale without a measurement: it is a behaviour change); the per-rate
switch in `recommendedPilotSpacing` (it is not one constant: R1/4-R1/3 and 32/64QAM R3/4 are sp5).

## DONE 2026-12-05 — dead core functions (cppcheck whole-program, verified by hand)

`cppcheck --project=build/compile_commands.json --enable=unusedFunction -i tests -i thirdparty -i build`
(tests do not count as callers) flagged 429 functions; 162 of them in this pass's scope (src/gui/modem,
src/psk, src/sync, src/waveform, src/fec, src/dsp, src/ofdm, include/ultra; src/protocol and the
equalizer/demodulator files under concurrent edit excluded). Each was grep-verified across src/,
include/, tools/ and tests/. Deleted: 126 functions (82 flagged + 44 transitive or in a never-compiled
header), zero behaviour change (replay corpus IDENTICAL, CTest green):
- include/ultra (8): `Interleaver::getPermutation/getRows/getCols`; `setLogStationTag` (+ the never-set
  `g_log_station_tag` and its log-prefix branch); `ofdm_link_adaptation::minSamplesForCWCount`,
  `recommendedBurstGroupSize` (returned 8 on every path), `calculateMaxDataRate` (the legacy Modem API's
  last free function, 0.9 overhead guess); `setPhyDiagnosticsLogPath` (+ `g_phy_diag_log_path`: the
  `ULTRA_PHY_DIAG_LOG` env var is the only switch).
- src/dsp (1): `ImpulseBlanker::envelope`.
- src/fec (13): `LDPCDecoder::Impl::checkParity`; `CodecFactory`'s registry / name API, which served the
  reserved codecs deleted in R4 - `createByName`, `nameToType`, `getAllCodecs`, `getAvailableCodecs`,
  `getCodecInfo`, `isImplemented`, `typeToName`, `getDefaultType`, `getDefaultName`, the free
  `createDefaultCodec`, the registry and its `toLower` helper, struct `CodecInfo`. `CodecFactory::create`
  stays (StreamingDecoder's codec).
- src/gui/modem (64): `ModemEngine::setConfig` (+ the never-read `chirp_sync_` it and the constructor
  built), `getLogPrefix`, `getMCDPSKConfig`, `getFilterConfig`, `isFilterEnabled`, `setDataCallback`
  (+ `DataCallback`, `data_callback_` and its never-taken call in `notifyFrameParsed`),
  `setTurnaroundDelay`/`getTurnaroundDelay`, `setUseConnectedWaveformOnce`,
  `setLastRxWaveform`/`getLastRxWaveform`, `isHandshakeComplete`, `getMCDPSKThroughput`,
  `setMCDPSKCarriers` (ModemEngine, StreamingDecoder and StreamingEncoder); `FrameQueue` (7),
  `DetectedFrame::valid`, `RxFrameState::clear` - the acquisition-thread queue of a design never built
  (`modem_types.hpp`); `waveform_state.hpp` (`WaveformState`, 23 functions, never included anywhere);
  StreamingDecoder `getCarrierMask`, `getCarrierLdpcInterleaver`, `getMode`, `resetDetectedBandwidth`,
  `burstMinBlockSamplesForTesting`, `burstErasureSoftBitsForTesting`, `getLastSyncQualityDb` (+ the
  write-only `last_snr_`), `hasIdleNoiseSNREstimate`, `getIdleNoiseSNREstimate`,
  `toneBurstAckCandidatesRejected`; StreamingEncoder `getMode`, `getOFDMConfig`, `getCarrierMask`,
  `getCarrierLdpcInterleaver`, `getBurstDescriptorEnabled`, `getLastPaprReductionMeasurement`.
- src/psk (12): MC-DPSK modulator `getChirpSync`; demodulator `isFrameReady`, `setCFOWithPhase`,
  `getLastChirpCorrelation` (+ `last_chirp_corr_`), `setExpectedDataBytes`; presets `level5`, `level6`,
  `level7`, `level9`, `level10`, `level11_ultra`, `level12_ultra`.
- src/sync (17): `CFOTracker::revokeWarm` (`applyBurstDecodeOutcome` revokes); the legacy single-chirp
  `ChirpSync` API - `detect` (+ `computeCorrelation`), `detectRobust` (only `detectCFOTolerant` called
  it), `detectCFOTolerant`, `estimateCFO`, `detectWithCFO`, `getTemplate`, `getUpTemplate`,
  `getDownTemplate`, `computeTemplateCorrelation` ("kept for reference, not used"),
  `estimateCFOInternal`, `computeComplexCorrelation`, `generateChirpPhase` (`detectDualChirp` and its
  FFT template search are the only chirp detector); `frame_arrival_policy::phaseAfterSuccessfulFrame` /
  `phaseAfterSyncMiss` (superseded by `SyncController::derivePhase`, pinned by CTest
  SyncControllerPhase); `SyncController::ackListenSuppressDataSync`.
- src/waveform (10): `ToneBurstEncoder::currentPhase`, `ToneBurstAckMonitor::totalSamplesFed`,
  `costasDibits`, `rungCmdCrcSpanRequired` (the span knobs it combined are gone; the span is permanent);
  `WaveformFactory::getAvailableModes`, `isSupported`, `getModeName`, `getMinSNR` (OFDM_CHIRP "20 dB"),
  `getMaxThroughput`, `recommendMCDPSKCarriers` - SNR-only tables superseded by waveform_selection.
- src/ofdm (1): `DopplerCoherenceEstimator::refLagSeconds`.

Tests trimmed with them (cases that pinned only the deleted code): CodecFactory's registry/lookup case
and the createByName / createDefaultCodec checks; OFDMLinkAdaptation's rate-estimate case and the
burst-group checks; StreamingBufferPolicy's `test_warm_sync_phase_transitions`; the four
`rungCmdCrcSpanRequired` EXPECTs; WaveformPolicy's factory case now checks `create()` (production modes
built, reserved modes nullptr) instead of the deleted listing API.

**KEEP (flagged, kept — 80):**
- Live callers cppcheck missed (14; GUI app, TNC tool): `logLevelName`, `setLogConsoleFallback`,
  `ModemEngine::setFilterConfig`, `generateTestTone`, `transmitTestPattern`, `getDecoderStats`,
  `isSynchronousMode`, `setStatusCallback`, `channelRms`, `channelQuietThreshold`, `setOwnVoxKeying`,
  `getMCDPSKCarriers`, `injectSignalFromFile`, `StationCore::install`.
- Virtual / interface (3): `IWaveform::hasEvmSnrEstimate`, `getEvmSnrDbEstimate`, `getCarrierMask` and
  their `OFDMChirpWaveform` overrides (no caller through the interface either: a follow-up decision).
- Test seams - accessors and `*ForTesting` hooks onto live state (44): 26 on StreamingDecoder
  (`expectsFullOFDMAnchorForTesting`, the anchored-backstop trio, `applyPendingConfigForTesting`,
  `samplesInBuffer`, `bufferCapacitySamples`, `hasBurstDescriptor`, `lastBurstDescriptor`,
  `stateForTesting`, `getLastCFO`, `warmCFOCertifiedForTesting`, `toneBurstAcksDetected`, ...),
  `ModemEngine::peerCfoHzForTesting`/`peerCfoKnownForTesting`,
  `StreamingEncoder::lastFrameWasHandshakeFast`, the MC-DPSK noise-bin / temporal-fading getters (5),
  `CFOTracker::sessionReferenceCfoHz`/`chirpReadingCount`, `ChirpSync::lastNoiseFloorCorrelation`,
  `ToneBurstAckMonitor::lastNoiseRatioFloor`/`suppressedAttempts`,
  `ToneBurstDetector::costasCorrelationAtOffset`/`decodeAligned`, `ImpulseBlanker::guardSamples`,
  `SoftCombineBuffer::setTTL`, `OFDMModulator::bitsPerSymbol`.
- Test oracles of live models / geometry (9): `effective_snr::readingAtTrueSnrDb`,
  `peak_control::predictEvmAcrossRungsDb` (inverse of the live `thresholdOnFramesOfRungDb`),
  `normalizedPowerAutocorr` / `measureFrequencySelectivity` / `selectivityConfident` (single-run forms
  of the live segmented statistics), `ofdm_pilots::patternPeriod` / `logicalForFftIndex` (CTest
  OFDMCarrierOrdering), `hasFourCycle` (the LDPC code-property check), `ScoTracker::endGroup` (the
  tests' fold; same body as `beginGroup`).
- Unsure - generic, test-only (9), candidates for a decision: the DSP primitives `dsp::fromDb`,
  `FIRFilter::highpass`, `BiquadFilter::notch` (BiquadFilter as a whole has no production user),
  `NCO::mix`, `dsp::normalize`, `dsp::applyWindow` (CTest DSPPrimitives); `evaluatePingRMS` (a
  test-only wrapper of `evaluatePingFrame`); `mc_dpsk_presets::robust_low` / `robust` (test fixtures,
  profiles of the live 8-carrier family).
- Would strand a reference in an excluded file (1): `ofdm::stillFrameMaxMotion` - the static_assert
  message in `src/protocol/connection_policy.hpp` names it; delete with the next protocol pass.
  **DONE 2026-12-05:** it had no caller at all (not even a test); deleted, the static_assert keeps its
  check with a message that no longer names it.

**KEEP (anti-footgun):** `CodecFactory::create` and `CodecType::LDPC`; `ChirpSync::detectDualChirp`,
`detectDualChirpWithEarlierRecovery`, `detectChirpTemplate*`, `computeComplexTemplateCorrelation` and
the template members (every chirp acquisition); `mc_dpsk_presets::level8` (the encoder/decoder default
MC-DPSK config); `frame_arrival_policy`'s warm-sync constants (`derivePhase` reads them);
`ofdm_link_adaptation::minSamplesForCWCountExplicit` (the frame-airtime query). Left in place although
now constant (removing them rewrites expressions, not lines): the MC-DPSK demodulator's
`cfo_initial_phase_` and `expected_data_bytes_` (both always 0), `ModemEngine::last_rx_waveform_`
(never written before this change either: always MC_DPSK in the handshake TX branch).

## DONE 2026-12-05 — last sweep: gui/tnc/sim/tools/diagnostics dead functions, generic DSP, the core follow-ups

The same cppcheck run, everything outside the modem core and src/protocol: 187 flags in src/gui (not
modem), src/tnc, src/ptt, src/diagnostics, src/ota_channel_core, src/ota_simulator_service,
src/replay, src/sim, src/audio and tools/. Each was grep-verified across src/, include/, tools/ and
tests/. 110 are live: cppcheck missed the GUI app, the TNC tool, ota_simulator and a virtual override
(`currentFrequencyHz`). Deleted: 87 functions, zero behaviour change (replay corpus IDENTICAL, CTest
green). This resolves the previous section's "Virtual / interface", "Unsure" (except
`evaluatePingRMS`, kept below) and "Left in place although now constant" items.
- src/diagnostics (16): `DiagnosticsRecorder::isRunning`, `sessionId`, `diagnosticsDir`,
  `currentJournalPath`, `currentSummaryPath`; `EventBuffer::capacity`; `Pcm16Ring::capacitySamples`,
  `sampleRate`, `samplesWritten`; `AudioRing::rxDroppedSamples`. Also the never-enabled TX-audio
  recording (`setTxAudioRecordingEnabled` had no caller): `isTxAudioRecordingEnabled`,
  `tx_audio_enabled_`, `recordTx` and its SDL output-callback call, `AudioRing::pushTx` /
  `snapshotTx` / `txDroppedSamples` / the TX ring (57.6 MB allocated and zeroed per session, never
  written), `ReportOptions::include_tx_audio`, `BundleBuildInput::tx_audio`. The manifest keeps its
  tx keys as literals.
- src/gui, not modem (25): `AudioEngine` `hasInputDevice`, `isLoopbackEnabled`,
  `getInputCaptureMode`, `setLoopbackSNR`/`getLoopbackSNR`, `resetNoiseSeed`, `isPlaying`,
  `getSampleRate`, `getOutputLevel`, `setInputGain`/`getInputGain`, `getOutputGain`; loopback mode,
  whose only setter calls passed `false`: `setLoopbackEnabled`, `addChannelNoise`,
  `loopback_enabled_`, `loopback_snr_db_`, `noise_seed_`. Also `input_gain_` (always 1.0, folded),
  and the write-only `output_level_` and `playing_`. `SerialPttController::portName`/`baudRate`;
  `FileBrowser::setFilter` (+ `filter_` and its filter block), `close`, `isVisible`;
  `SettingsWindow::wasJustClosed` (+ `just_closed_`), `close`; `WaterfallWidget::getMinFreq`,
  `getMaxFreq`, `getMinDB`, `getMaxDB`.
- src/ota_channel_core (10): `SimulatedChannel::getTxCFO`, `txBurstNormalizationEnabled`;
  `SnrProfileChannelModel::profile`;
  `FrequencyShiftChannelModel::cfoHz` (+ `cfo_hz_`), `RxGainChannelModel::gainDb` (+ `gain_db_`),
  `RxBandpassChannelModel::lowHz`/`highHz` (+ `low_hz_`, `high_hz_`), `WattersonChannel::actualCFO`,
  `fadingAlphaForDiagnostics` (+ `fading_alpha_`, its legacy AR coefficient; no RNG draw),
  `RngRoot::masterSeed`.
- src/ota_simulator_service (2): `WavWriter::sampleCount`, `UdpAudioPlane::host` (+ the write-only
  `host_`). src/tnc (1): free `stateToString(State)`.
  src/ptt (1): `pttModeName`. src/replay (1): `modeLabel`.
- tools/sim/cli_enums.hpp (7): `requireCodeRate`, `requireModulation`, `requireWaveformMode`,
  `requireChannelType`, `waveformChoices`, `channelChoices`, the CLI's `parseChannelType`
  (+ `AllowAwgn`, the global `ChannelType` alias, the `ota_channel_core/models.hpp` include).
- include/ultra/dsp.hpp + src/dsp/filters.cpp (16), generic primitives tested only by themselves
  (CTest DSPPrimitives): `BiquadFilter` (8), `FIRFilter::highpass`, `NCO::mix` (2),
  `dsp::normalize`, `applyWindow`, `createWindow` (+ `Window`), `toDb`, `fromDb`.
- Modem core (8 + 3 members): `IWaveform::hasEvmSnrEstimate`, `getEvmSnrDbEstimate`,
  `getCarrierMask` + the `OFDMChirpWaveform` overrides (no caller, on the interface or the concrete
  type), then `OFDMDemodulator::hasEvmSnr`/`getEvmSnrDb` (the EVM selector consumes `takeEvmSnr`).
  Folded and deleted: `ModemEngine::last_rx_waveform_` (the handshake TX branch names MC_DPSK);
  the MC-DPSK demodulator's `cfo_initial_phase_` (`corr_origin_phase_ = 0.0`) and
  `expected_data_bytes_` (its `> 0` branch was never taken).

**KEEP (flagged or found, kept by judgment):**
- Test seams onto live state (5): `ChannelBusyDetector::observeRms` (drives the live state machine
  with a known RMS), `timeSinceQuiet` (the class itself deleted 2026-12-06); `Pcm16Ring::samplesDropped` (test-only after this sweep);
  `TNCSession::getMyCall`; `TNCBridge::attachEventSink` (the tests' event-sink injection).
- Simulator API reached only by tests (19), kept under the simulator rule (reachable from tests):
  `WattersonChannel::fadingTap1/2ForDiagnostics`, `fadingSigmaHzForDiagnostics`,
  `fadingSosOscillatorCountForDiagnostics`, `stepFadingForDiagnostics`, `multipathDelaySamples`;
  `ClockOffsetChannelModel::ppm`, `initialLatencySamples`, `slips`; `TxPaAlcChannelModel::alcGain`;
  `SessionContext::pendingAudioBlocks`, `rngStream`, `rngChildSeed`, `captureState`, `eventLog`;
  `SessionManager::closeSession`; `OrderedAudioQueue::readWindow`; `RngStream::normal` (the RNG's
  determinism test).
- Test fixtures of live code (5): `sim/awgn.hpp` (`addAWGN` and its helpers - test-only now that
  the GUI loopback is gone; test_ofdm, test_waveform_loopback, test_comprehensive_modem use it to
  test the live modem), `phy::measurePaprDb` (measures the live PAPR reduction in its test),
  `dsp::rms` / `dsp::peak` (test_ofdm checks the live modulator's output level with them),
  `evaluatePingRMS` (a wrapper of the live `evaluatePingFrame`).
- Interface method reached only by tests (1): `IPttDriver::currentFrequencyHz` and its CAT / Hamlib
  overrides (the GUI reads `radioFrequencyState`); kept as interface.
- Live with constant arguments, fold candidates (2): `AudioEngine::setOutputGain` (every call passes
  1.0f, so `output_gain_` is 1.0) - **DONE 2026-12-05**, folded (the output callback writes the queued
  sample; setter and member deleted); `FileBrowser::setTitle` (called with its default) stays.
- Excluded file (1): `ofdm::stillFrameMaxMotion` - **DONE 2026-12-05**, deleted (no caller at all).
- Missed by cppcheck (1): `StreamingDecoder::isRunning` (a same-named `TNCServer::isRunning` hid it) -
  **DONE 2026-12-05**, deleted.

## DONE 2026-12-05 — third round: pilot CFO tracker, ConnectFrame DISCONNECT receive path, GROUP_ACK/NACK, test-only protocol seams

From the findings of the previous passes (the CFO-flow / protocol-spec doc pass and R24). Behaviour-
neutral except where marked (replay corpus IDENTICAL, CTest green):
- The per-symbol pilot CFO tracker (disabled since 2026-02-09 by `constexpr bool
  enable_pilot_cfo_tracking = false` in `updateChannelEstimate`, `channel_equalizer_pilot.cpp`), and
  what only it used: `OFDMDemodulator::Impl::freq_offset_filtered` (written in five places, read only
  by the tracker), `symbols_since_sync`, `pilot_phase_correction` (write-only), the constants
  `FREQ_OFFSET_ALPHA`, `CFO_ACQUISITION_SYMBOLS`, `MAX_CFO_HZ` (`demodulator_constants.hpp`).
- `src/sim/hf_channel.hpp`: aliases of `ota_channel_core` models, included by nothing, in no CMake list.
- The ConnectFrame-form DISCONNECT receive path: `Connection::handleDisconnectFrame` and its fallback
  in `onFrameReceived`, DISCONNECT in `v2::isConnectFrame`, `ProtocolEngine`'s 44-byte legacy
  DISCONNECT framing (unreachable anyway: `parseHeader` checks a DISCONNECT header as a 20-byte
  control frame). No sender since bc102c4e.
- GROUP_ACK / GROUP_NACK: the `FrameType` entries (0x26 / 0x27 now reserved comments),
  `isControlFrame` membership, `ControlFrame::makeGroupAck`, `getGroupAckSeq` / `getGroupAckQuality`
  / `getGroupNackSeq`, `ModemEngine`'s full-anchor turn-token classification of both, and the
  never-read `Connection::pending_ack_quality_q_`. The whitening test and the frame test's
  "no mode in the payload" check now use the production SACK (a `makeNack` frame retyped to ACK).
- `ConnectionConfig::forced_cw_count` (no production writer: GUI and TNC use the default config) and
  its plumbing: the CONNECT `cw_count` argument (now always 0 = AUTO), the forced branch of the five
  rate-change / probe CW picks, `receiverRateCommandCandidateCWCount`'s override parameter. Its tests
  moved: the tiny-geometry message test runs on `ULTRA_FRAME_CW=1`; the startup-probe "forced long
  frame" case is deleted (no production path builds that geometry now).
- The MC-DPSK DBPSK `sps >= 2048` ACK-timeout floors in `configureArqForCurrentDataMode` and their
  constant `kMCDPSKRobustLowAckTimeoutFloorMs` (every rung is sps 1024; no rung is DBPSK).
- Test-only: `Connection::robustControlModulationForTest` (moved into test_waveform_follow's access
  struct), `Connection::getForcedFrameCodewords` / `ProtocolEngine::getForcedFrameCodewords` (the test
  reads the negotiated CW from the data-mode callback).
- Not deletions: `narrowOFDMArqWindowFrames` is capped at `kToneBurstAckWindowCapFrames` (a forced
  1-codeword 500 Hz frame made it 32, past the 16-bit tone-ACK mask; behaviour change on that forced
  path only), with a static_assert over every frame size; `OFDMChirpWaveform::estimatedCFO` picks its
  source by `has_last_cfo_` instead of `|last_cfo_| > 0.1` (no value changed on the corpus or CTest).

**KEEP (anti-footgun):** the CPE correction and the CPE trajectory (`cpe_lts_reference`,
`cpe_trajectory`, `cpe_cfo.hpp`: the frame CFO measurement); `prev_pilot_phases` /
`prev_pilot_logical_indices` (the temporal noise comparison); the DISCONNECT wire value 0x15 and the
20-byte ControlFrame DISCONNECT path (`handleDisconnect`); `ConnectFrame::makeConnect`'s CW argument
and the responder's honouring of a nonzero CONNECT `cw_count` (`commitConnectEntryMode`, which the operator's
accept of a parked call runs too since 2026-12-07; `pending_forced_cw_count_` went with manual accept's own copy
of the pick, BUG-MANUAL-ACCEPT-DIVERGED); the two `ULTRA_FRAME_CW` sites (responder `commitConnectEntryMode`,
initiator `handleConnectAck`; the third, in the old `acceptCall`, went with it); `Connection::lastGroupQuality` / `last_group_quality_` (the GUI reads it).
Not touched, found on the way: `updateChannelEstimate`'s pilot-residual SNR block behind
`kPilotSNRFadingLimit = 0.0f` (`fading_index < 0` is never true; DELETED 2026-12-05, 55 lines);
`startupProbeHasSufficientPayload`'s
M<4 guard (without the forced CW, QPSK R2/3 frames are at most 8 codewords and the burst budget
is >= 5 frames at the default base airtime ceiling; reachable only with a shorter configured ceiling).

## DONE 2026-12-05 — the light-LTS scan of unknown positions and its 12-reject escalation

BUG-WARM-HANDOFF-LIGHT-SEARCH-GRINDS (CHANGELOG 2026-12-05). A connected light pass runs only on the due
warm cadence window (`frame_arrival_policy::cadenceWindowDue`); `SyncController::acquireSearchWindow`
arms the group-start search for any other light pass. Deleted with it: the §16.4 light-reject
escalation in `SyncController::detectConnectedLightSync` (12 rejects -> `expect_full_ofdm_anchor_`),
`signal_policy::kConnectedOFDMReanchorEscalateStreak`, and `detectConnectedLightSync`'s `mode` argument.
Replay corpus: 28 of 30 bundles identical, 2 decode more.

**KEEP (anti-footgun):** the warm descriptor hand-off (`keepDescriptorWarmHandoff`) and its narrow
window - every hand-off in the corpus found or position-gated its group head there; the WARM position
gate (`acceptLightSyncCandidate`); `sync_reject_streak_` and the relax / rescue streak thresholds
(`kConnectedOFDMLightSync{Relax,Rescue}{Streak,Floor}`: `detectFullAnchorFallback` still accumulates
and reads the streak); `LIGHT_SEARCH_SIZE` (the wide-window reference the narrow window's thresholds
are scaled from). Not evaluated: `seedArrivalAfterDelay` (`ModemEngine` seeds a prediction after this
station's own OFDM transmission; a prediction ahead of the cursor now arms the group-start search
instead of opening a light window there, so the seed may have no effect left - the replay never
transmits, so the corpus cannot show it; decide on a GUI A/B before deleting it).

## DONE 2026-12-06 — write-only / never-applied state from the KNOWN_BUGS triage

CHANGELOG 2026-12-06 "Dead state from the KNOWN_BUGS triage". Replay corpus base 4388e0b5 vs the
change: 32 of 32 bundles IDENTICAL.
- `ConnectionConfig::connect_timeout_ms`: no reader (CONNECT retries use `connectRetryIntervalMs`); no
  settings.ini key and no TNC command ever parsed it (two test assignments went with it).
- `ModemEngine::rx_filter_`: built in `rebuildFilters` and reset, never applied. The RX path has no band
  filter; the 50-2950 Hz in-band SNR is a noise-referencing convention.
- The SR-ARQ ACK repeat: `ack_repeat_count_` was 1 on every path (MC-DPSK and 500 Hz
  `kCarrierSenseAckRepeatCount = 1`, wideband `kWideOFDMAckRepeatCount = 1`, no settings/TNC/env path),
  so the repeat queue never held a job. Deleted: the count, its setter/getter, `kCarrierSenseAckRepeatCount`,
  the queue (`AckRepeatJob`, tick loop, scheduling and coalescing in `sendSack`, `clearPendingAckRepeats`,
  stats `ack_repeat_jobs_coalesced/_dropped`), the peer-burst guard, `ackRepeatDelayForCopy` /
  `ackRepeatDelayWithHalfDuplexGuard` / `ackRepeatTailGuardMs` / `ackRepeatJitterMs` /
  `kAckRepeatMaxJitterMs`, the timeouts' ACK-copy parameter (`computeWideOFDMAckTimeoutMs`,
  `computeMCDPSKAckTimeoutMs`: copies x ack_ms -> ack_ms), the always-zero repeat tail in the data-turn
  ACK guard (now `dataTurnAckGuardMs()`), the write-only `last_sack_base_`, five SR-ARQ unit tests and
  the CTest `MCDPSKAckTurnaround` that set or read only the count.
- The burst channel observation: `burst_obs_fading_`, `_coh_score_`, `_coh_valid_`, `_doppler_hz_` were
  written and never read; `burst_obs_snr_db_` (reading + `kOfdmLegacyAnchorScaleOffsetDb` 8.70) was read
  only as `< 0` = "never fed", and a fed value is always > 0 (the LTS estimator reports only above a
  per-carrier S/N of 1: > +0.26 dB wideband, > -7.24 dB at 500 Hz). Now `noteBurstChannelMeasured()` /
  `burst_channel_measured_`; the offset constant is deleted.

**KEEP (anti-footgun):** the sender's duplicate-ACK suppression (`arq_policy::ackDedupWindowMs`,
`SelectiveRepeatARQ::setAckDedupBasisMs`, `shouldSuppressDuplicateAck`) - it was sized from the repeat
delay and still runs on every ACK; the DISCONNECT ACK's proactive repeats (`CloseState::ack_repeat_count`,
`disconnectAckMaxProactiveRepeats`) - a different, live mechanism; `tx_filter_` and `FilterConfig`; the
"no rung before the channel is measured" gate in `updateRxAuthorityCommand`.

## DONE 2026-12-07 — GUI developer monitor flags

CHANGELOG 2026-12-07 "Monitor mode front ends". `ultra_gui --monitor-ofdm`, `--monitor-ofdm-narrow`,
`--monitor-mcdpsk`, `--monitor-mod MOD` (2026-11-10 developer tools: join one fixed mode without a
handshake via `joinConnectedSession`, switch to chirp group acquisition, log every decoded frame) were
superseded by Monitor mode (`ultra_gui --monitor`: every station, every waveform, followed from its
handshake; docs/MONITOR_MODE_DESIGN_2026_12_07.md). Checked before deleting: no KEEP list here names them
(R15 named "the GUI monitor" only as a user of the chirp acquisition), no tool script (`tools/*.sh`,
`tools/*.py`) and no CTest passes them. Deleted: the four flags (`main_gui.cpp`), `App::Options::
monitor_mode / monitor_rate / monitor_modulation`, the join + acquisition switch in `App::App`, and the
frame-logging `after_rx_data` hook.

**KEEP (anti-footgun):** `--monitor-audio` / `--monitor-device` (hear the simulated channel on a sound
card - nothing to do with Monitor mode); `sync::preferChirpAcquisitionWithoutHandshake` /
`sync::chirpGroupAcquisition` (`ultra prx`'s default receivers, `main.cpp:960`; BurstStaleGeometry);
`ModemEngine::joinConnectedSession` (`ultra ptx` / `prx` receivers, `main.cpp:213,307,426`).

## Deprecate (divergent, not yet removed)

_(none currently — R7 done, see Completed removals)_

## Doc-only stale (not a code deletion)

- ~~**R8. SC-DPSK**~~ — **DONE 2026-12-04**, and it was not doc-only: `src/psk/dpsk.hpp` (1169 lines,
  `DPSKModulator`/`DPSKDemodulator`, Barker-13 preamble, `dpsk_presets`) was still compiled in through
  `modem_engine.hpp`; its only use was `ModemEngine::dpsk_config_` (`dpsk_presets::medium()`), read by
  two log lines that printed the unused single-carrier settings as the MC-DPSK mode. Header, member and
  CLAUDE.md row deleted; the log lines print the MC-DPSK config and the data modulation.

---

## Completed removals (record / momentum)


| Done | What | Commit |
|------|------|--------|
| 2026-05-30 | `decode_bench` tool + `DecodeBenchReplay` CTest + 6 replay fixtures | `bdee556` |
| 2026-05-30 | `agents/` autonomous system + Mac↔Pi5 hardware-cable rig + CI adaptation | `833725d` |
| 2026-05-30 | `cli_simulator` + `test_waveform_simple` + `SimulatedStation` (~14k lines) | `207a0af` |
| 2026-06-02 | **R7** `ultra_tnc` in-process AWGN: `applyAwgn`, `rng_`, `inject_channel*` config + `--inject-channel`/`--no-inject-channel` flags. OTASim is now the TNC's only channel (covered by the re-enabled `UltraTncSimAudio` 8 KB file test). | _pending_ |
| (earlier) | OFDM_COX as a selectable mode (enum `0x00` now reserved; S-C primitive kept) | — |
| 2026-11-11 | **R21** `ULTRA_RX_AGC` (receive level normalizer in `feedAudio` + its three members) and the `ULTRA_BURST_ERASURE_ABSOLUTE` A/B arm (legacy fixed 0.015 erasure gate) | _local_ |
| 2026-11-11 | Unused `ultra::AGC` class (`include/ultra/dsp.hpp`, `src/dsp/filters.cpp`) and its `DSPPrimitives` test | _local_ |
| 2026-11-23 | Dead OTASim scripted-scenario leftovers of the 2026-05-30 removal: 7 CTests behind `ULTRA_RUN_SLOW_SCENARIO_TESTS` (their `ota_simulator run` path no longer existed), 9 `tests/fixtures/ota_simulator/*.json` + `clips/peer_ping.*`, `tools/ota_simulator/scenario.*` + `session_log.*`. KEEP: `ota_simulator serve`/`gen`, `clip_gen.*`, `tests/fixtures/ota_ping/*` (real-radio PING captures, CTest PingDetector). Replaced by `tools/tnc_scenario.py` (CTest TncScenario*). | this change |
| 2026-11-23 | TNCSession's in-process two-engine integration case (`TwoSessionsSameEnginePairBothSucceed`, disabled since 2026-05-30) and `Connection::pending_tx_fragment_types_` (binary blocks ride DATA frames now; DATA_START/CONT/END stay RX-only) | this change |
| 2026-12-04 | **R23** The LDPC OFDM data-frame baseline (`ULTRA_DATA_FEC=ldpc`): the LDPC data-frame encode/decode arms, the channel interleaver, the per-codeword LDPC HARQ in `decodeFixedFrame` (+ `ULTRA_HARQ_SHADOW_FRESH`), `CoherentRung::turbo_only`, the LDPC EVM table, `WaveformPolicyLdpc` and the last ctest `ENVIRONMENT` pins. KEEP: the LDPC fixed frame for MC-DPSK CONNECT / 16-FSK handshake, control frames, descriptor, carrier-LDPC interleaver (see R23) | this change |
| 2026-12-04 | The dead LDPC Z=81 lifting plumbing of the protocol/modem layers: every `lifting_z`/`data_lifting_z` parameter and `== 81` branch (frame_v2 frame sizing/encode/decode, `ofdm_frame::*`, `connection_policy` airtime/timeout formulas and `ldpcCodewordBits`, `minSamplesForCWCount*`, `robustDecodeSingleCW`), `getBytesPerCodewordZ` (now `ldpcInfoBytesPerCodeword`) and `getFixedFramePayloadCapacityZ`, `SelectiveRepeatARQ::setFixedFrameGeometry`/`setFixedFrameLiftingZ`/`getFixedFrameLiftingZ`, the HARQ key's `lifting_z`, `TrafficProfile::ldpc_lifting_z`, and the Z=81-only tests. Nothing produced Z=81 (every source was the constant 27). **KEEP:** the codec's lift (`LDPCEncoder/LDPCDecoder(rate, lifting_size)`, `ldpc_802_11n::expand(rate, Zp)`, `hasFourCycle`) and CTest `LongLiftLDPC` (also the Z=27 girth/round-trip regression); `MultiblockLDPC` (Z=27 only); BURST_HEADER byte 5 = 27 (air bytes). | this change |
| 2026-12-04 | The single OFDM file block route and the variable-codeword (> 16 CW) OFDM DATA frame on both ends (operator simplification: files always go in burst groups). TX: `shouldUseSingleOFDMFileBlock` / `kOFDMFileBlockPayloadLimit` and its branch in `Connection::startFileTransferNow`, `FileTransferController::getSingleBlockPayload` / `buildSingleBlockPayload`, `SelectiveRepeatARQ::sendVariableDataWithFlags`, the encoder's `tx_data[12] > kMaxFixedFrameCodewords` LDPC branch. RX: `FileTransferController::processFileBlock` + `FILE_BLOCK_FIXED_OVERHEAD`, the raw CW0 "variable" peek branch, the partial-header wait after `decodeFrame`, `decodeFrame`'s sequential decode of a header past 16 CW (rejected now). Also `PhysicalDataRoundTiming::variable_frames`. **KEEP:** `PayloadType::FILE_BLOCK` 0x03 as a reserved value; the CW0 peek's fixed-count branch and `decodeFrame` Step 3 for 2..16-CW LDPC frames (multi-CW control frames); `DataFrame::makeData` / `sendDataWithTypeAndFlags` / `info_codewords` / DATA_REPAIR (MC-DPSK); `encodeFrameWithLDPC`; the CONNECT 2-CW LDPC fixed frame, 16-FSK handshake, descriptor | this change |
| 2026-12-04 | The codeword-level repair path of the MC-DPSK v2 DATA codeword chain, on both ends (operator simplification; its last producers were gone: callsign hashes are never 0 since INV-ADDR-HASH-001, and `ultra ptx -w mcdpsk` without `-m` now sends at the default session rung). TX: the encoder's `DATA_REPAIR` branch, `SelectiveRepeatARQ::sendDataRepair` + `computeRepairGuardMs` + `suppressFullRetransmitForRepair` ("suppressed while DATA_REPAIR in flight"), `TXSlot::info_codewords` and its four repair fields, `v2::DataRepairFrame`, `encodeInfoCodewordsWithLDPC`, the NACK's codeword-bitmap branch. RX: `maybeSendCwNack` / `sendCwNack`, `handlePartialFrame` / `handleDataRepairFrame` / `tryCompletePartialRXSlot` / `clearPartialRXSlot` / `onPartialFrame` and the `RXSlot` partial fields + `PARTIAL_RX_TTL_MS`, `v2::PartialFrameCodewords`, `Connection` / `ProtocolEngine::onMCDPSKPartialFrame` (no caller), `DecodeResult::has_partial_codewords` / `partial_codewords` and every `deliver_partial*`, the MC-DPSK decoder's multi-codeword v2 DATA decode (CW0 header of a DATA chain, sequential codewords, repair merge) and its non-compact burst continuation (`continueMCDPSKBurst`'s v2 half, `can_continue_mc_dpsk`, `mc_burst_pending_*`, `mc_burst_compact_`), the ten repair/partial `ARQStats` counters, the `DATA_REPAIR` cases of `parseHeader` / `ProtocolEngine::processRxBuffer` / the traffic profile. The compact encoders now REFUSE (empty encode) a session DATA frame that does not fit and MC-DPSK DATA outside a session. Supersedes the `info_codewords` / DATA_REPAIR KEEP entries of the rows above. **KEEP:** FrameType 0x34 RESERVED (never renumber; `isDataFrame` = 0x30..0x33); `NackPayload` (the ACK's SACK bitmap) and frame-level NACK/SACK; the tone ACK bitmap; MC-DPSK and OFDM compact DATA; 1-codeword control frames and the MC-DPSK v2 path's control/handshake decode (`tryFixedConnectFrame`, the FAST and 16-FSK handshake frames, `retryMcDpskFirstFrameConstellation`); the OFDM v2 layout (pad frames, sessionless `ultra ptx` / `measure_ack_fer` DATA); `mcdpsk_data_combiner`; `SoftCombineBuffer`; `DataFrame` / `splitIntoCodewords` / `encodeFrameWithLDPC` (compact source bytes, control frames); `decodeFrame` Step 3 (no producer found, a separate candidate) | this change |
| 2026-12-04 | The A/B switches of 12 default-on features (13 knobs: `ULTRA_WIENER_SMOOTHING`, `ULTRA_WIENER_DOPPLER_EST`, `ULTRA_HERR_LLR_K`, `ULTRA_LLR_MEASURED_NV`, `ULTRA_MCDPSK_DATA_COMBINE`, `ULTRA_NARROW_CHIRPLESS`, `ULTRA_NARROW_DESC_SKIP`, `ULTRA_NARROW_PEAK_CONTROL`, `ULTRA_NARROW_RATE_ADAPT`, `ULTRA_NARROW_RUNG_CAP`, `ULTRA_RATE_EVM` incl. FULL, `ULTRA_WAVEFORM_FOLLOW`, `ULTRA_FAST_HANDSHAKE`) and the helpers only their other arms reached; see the DONE section above. **KEEP:** `ULTRA_PEAK_CONTROL`, `ULTRA_CHEST_NOISE_SCALE`, `ULTRA_MCDPSK_WINDOW_CAP`, `EvmRateSelector::best()` | this change |
| 2026-12-04 | The last PHY A/B / experiment switches: `ULTRA_R12_PILOT_SPACING`, `ULTRA_R23_PILOT_SPACING`, `ULTRA_R34_PILOT_SPACING` (+ `envSpacing`) and `ULTRA_CHEST_NOISE_SCALE` (+ `chestNoiseScaleFixEnabled`); see the DONE section above. **KEEP:** the bench switches, rig calibrations and forced/diagnostic overrides listed there; the 3.01 dB documentation (I1) | this change |
| 2026-12-04 | `StopAndWaitARQ` (`src/protocol/arq.{hpp,cpp}`, alias `ARQController`), the `IARQController` interface, `createARQController` / `ARQMode` / `arqModeToString` (`src/protocol/arq_interface.{hpp,cpp}`) and CTest `StopWaitARQ` (`test_stop_wait_arq.cpp`). `Connection` holds `SelectiveRepeatARQ` by value; the factory and the interface had no caller outside tests (`test_stop_wait_arq`, one `test_selective_repeat` case, now a direct construction). **KEEP:** `SelectiveRepeatARQ` (frame-level NACK/SACK, the tone ACK bitmap) - now a concrete class with its callback types; `ARQConfig` / `ARQStats` moved into `selective_repeat_arq.hpp` unchanged. | this change |
| 2026-12-05 | 126 dead core functions (cppcheck whole-program, verified by hand) in src/gui/modem, src/psk, src/sync, src/waveform, src/fec, src/dsp, src/ofdm, include/ultra: the legacy single-chirp `ChirpSync` API, `waveform_state.hpp`, `FrameQueue`, `ModemEngine::setConfig`, `CodecFactory`'s registry, `WaveformFactory`'s tables, 7 MC-DPSK presets - see the DONE 2026-12-05 section | this change |
| 2026-12-04 | The multi-codeword OFDM LDPC decode: `decodeFrame` Step 3 (sequential 2..16-codeword LDPC frames), Step 1's `probed_fixed_cw_count` hand-off, the raw CW0 LDPC peek at the session rate in `decodeCurrentFrame` ("OFDM fixed CW0") and the small-frame recovery's 2..3-codeword re-slice ("smallframe-exact"). No OFDM sender emits a multi-codeword LDPC frame (control frames: 20 bytes = 1 R1/4 codeword; everything else: one turbo codeword) and `parseHeader` reads every control type as 1 codeword, so only a non-control LDPC header could reach it. Replay corpus IDENTICAL. Supersedes the Step 3 / CW0-peek KEEP entries of the rows above. **KEEP:** the R1/4 control fast path and Step 1's 1-CW control decode (and its decoded-but-invalid-header return, `codewords_ok = 1`), the LLR pre-empt + escalation to the session's fixed frame, the turbo decode with its chase combining and lone-rate retries, Step 2b salvage, the small-frame 1-CW retry (both at R1/4; their session-rate second tries were deleted 2026-12-11, B10); the MC-DPSK CW0 peek and `tryFixedConnectFrame`; `encodeFrameWithLDPC`. The TX candidates once listed here (`ConnectFrame::makeDisconnect`, the OFDM encoder's ConnectFrame `total_cw` patch) went 2026-12-04, bc102c4e. | this change |
| 2026-12-04 | The protocol layer's dead helpers and tables (transitive sweep of `src/protocol/`, CHANGELOG 2026-12-04): `waveform_selection.hpp` - `kCoherentLadder` (QPSK-only; `kCoherentLadderPsk8Exp` renamed `kWideCoherentLadder`), the 8 dB `kOFDMEntryFloorAwgnDb`/`GoodDb` (literal in the floor row), `kAnyFadingIndex`, `kNoRateSnrDb`, `forcedDataModulationFromEnvironment`, `EnvironmentForcedDataProfile::modulation_present`/`code_rate_present`, `evmUsableFloorDbForRung` / `kEvmDemoteHoldMarginDb` / `highestRungSupportedByEvm`, `kMeasuredFerFloor` / `rungFerFloorDb` (R12 KEEP lifted, values in the CHANGELOG), `rungSpectralEfficiency` / `goodputBreakEvenDeliveredFraction`, `previousOFDMRateDescriptor` / `nextOFDMRateDescriptorToward`; `connection_policy.hpp` - `postProcessedTxDurationMs`, `kNarrowOFDMBurstFrames`, `kFixedFrameCodewords`, `kOFDMBurstAckBatchFrames`, `kResponderHandshakeFailSafeMs`, the four affine-fit "golden" constants, `isHighThroughputOFDM`, `isBurstGroupedOFDMMode`, `wideOFDMSlidingSackDelayMs`; `traffic_profile.hpp` and `file_stream_header.hpp` (whole headers, CTest TrafficProfile); `descriptor_window_anchor::reconstructBase`; `frame_v2` - `ladderRungIdToString`, `MAX_CODEWORDS` / `HEADER_CW_PAYLOAD_SIZE` / `DATA_CW_PAYLOAD_SIZE` / `MAX_PAYLOAD_V2`, `FIXED_FRAME_CODEWORDS`, `getVariableFramePayloadCapacity`, `identifyCodeword` / `CodewordInfo` / `CodewordType` / `isHeaderCodeword` / `isDataCodeword` / `getDataCodewordIndex`, `decodeCodewordsWithLDPC`, `CodewordStatus::getNackBitmap` / `countFailures` / `getExpectedCodewords` / `mergeCodeword` / `initForFrame`, `NackPayload::countFailed`, `ChannelReport::getConditionName`, `PHYMaskHeader::validate`. Replay corpus IDENTICAL. **KEEP:** `kWideCoherentLadder` / `kNarrowCoherentLadder` and every live reader (`selectCoherentOFDM`, `selectNarrowCoherentOFDM`, `selectOFDMCodeRate`, `classifyFading`, `coherentRungLocallyEnabled`, `snapRungIndex*ToEnabled`); the `kOFDMCodeRateDescriptors` R5_6 row (a forced R5/6 session reads it: `ofdmWindowSize`, `recommendCWCount`, `estimateWideOFDMRawBps`); `kConnectAffineDialEquivDb` and the clamp; `narrowOFDMBurstFrames`; `FrameFlags::MORE_DATA` and every wire value; `DATA_CW_MARKER` / `DATA_CW_HEADER_SIZE` / `splitIntoCodewords` (the v2 codeword chain on the air). Left (test-only, needs test migration): R24. | this change |
| 2026-12-05 | The differential-OFDM window and padding residue of the protocol layer (R3a follow-up): `connection_policy.hpp` - `isHighThroughputOFDMMode`, `isSpeculativeHighRateOFDM`, `shouldPadHighRateFadingBurst`, `shouldPadBurstGroup`, `kHighThroughputOFDMWindowFrames`, `ofdmWindowSizeForChannel`, `ofdmWindowSize`'s DQPSK/D8PSK tail and its `near_awgn_ofdm` parameter (and `ofdmAckBatchSize`'s ignored one); `connection_arq.cpp` - `shouldPadPartialOFDMBurst`, `isFinalDataFrame` and the `flushBurstBuffer` block that padded a partial burst to a multiple of `kBurstGroupFrames` with ULPAD frames. All tested DQPSK/D8PSK, which no automatic OFDM session runs; every coherent (mod, rate) keeps its window. Replay corpus IDENTICAL. **KEEP:** `ofdmWindowSize(mod, rate)` (the coherent rule), `kCoherentWideOFDMWindowFrames` / `kWideOFDMWindowFrames` / `kToneBurstAckWindowCapFrames`, `isNearAwgnOFDM`, `kBurstGroupFrames`, `makeOFDMBurstPadPayload` and the silent-singleton pad, `wideOFDMControlModulationForData` (its DQPSK branch is not proven dead: the reset state is OFDM_CHIRP + DQPSK). | this change |
| 2026-12-05 | **R24** The test-only protocol API: `Connection::setMessageSentCallback` (+ `on_message_sent_`, 10 call sites), `Connection`/`ProtocolEngine::sendMessages`, `setForcedFrameCodewords`, `setMCDPSKConfig`, `SelectiveRepeatARQ::sendData` (2 overloads), `v2::ControlFrame::makeProbe` / `makeKeepalive`, `v2::decodeSingleCodeword`; the sps-512 branch of `rungForMCDPSKConfig`, `wideOFDMControlModulationForData` (constant `kWideOFDMControlModulation`), the dead tone-ACK window cap. Tests moved to the production entries (see R24). Replay corpus IDENTICAL. | this change |
| 2026-12-06 | Two diagnostic probes: `ULTRA_TNC_ACCUM_PROBE` (ended a production TNC process with `std::_Exit(0)` at its first burst flush; the flush log stays as `ULTRA_TNC_FLUSH_LOG`) and `ULTRA_BURST_RMS_DIAG` with the sync ring's noise-floor EMA it logged (`SyncRingBuffer::noise_floor_`, absolute 0.0005 / 0.001 clamps, run on every search hop; `CORR_NOISE_THRESHOLD`, `acquireSearchWindow`'s `corr_noise_threshold`, `chirpSyncQualityDb`'s unused noise argument). **KEEP:** the relative erasure gate and its logs (erased: the `energy lost` warning; kept: the physical diagnostics); `ULTRA_TNC_FLUSH_LOG`; `ULTRA_TXLAT_DIAG` (TX latency on a rig); the genie oracles (`measure_ack_fer --genie-true-h`, `peak_control_measure`). | 71473709 |
| 2026-12-10 | L7 slice 3, dead rate-control state (docs/L7_RATE_CONTROL_DESIGN.md §1): `updateRxAuthorityCommand`'s `quality` and `full_crater` parameters (never read) and `delivered_fraction` (it reached `k` only with an unknown group size, where `k` feeds only the LATENT-RATE log line, which now prints `all_ok ? M : 0` there); `Connection::consecutive_escape_drops_` (incremented by each escape drop and reset on ACK progress and at QSO boundaries, never read - its comment said it bounded a collapse episode) and the test accessors and checks that pinned the counter. Engine-trace fixtures replay record for record. **KEEP:** `goodput_last_verdict_` / `_valid_` (they time the group: `group_s`); the onBurstGroupReceived `quality` argument (it sets `last_group_quality_`); the escape drop itself (the sender's safety net until the receiver-side observation is proven, design Q2). | this change |
| 2026-12-10 | The control-frame data-ACK plane (ARCHITECTURE_PLAN L6 (b)): `SelectiveRepeatARQ`'s SACK-frame branch of `sendSack` and its `Flags::TURN_REQUEST` piggyback (`setTurnRequestCallback`, `Connection::noteTurnRequestOnAckIfNeeded` / `shouldRequestDataTurnOnAck` / `turnRequestAckEmbeddedRetransmitMs`), the tail-gap frame NACK (`maybeSendTailGapNack`, `sendFrameNack`) and the NACK frame receive path (`handleNackFrame`, Connection's NACK case), the hole fast retransmit and hole probe (`maybeFastRetransmitBaseHole`, six `TXSlot` fields, the tick's probe/cooldown, `RetransmitCause::FAST_HOLE` / `HOLE_PROBE`, stats `retransmissions_fast_hole` / `retransmissions_hole_probe` / `hole_events`, policy `isAlignedBaseHoleAck` / `holeProbe*` / `fastRetransmitCooldownMs` / `shouldFastRetransmitHole` / `shouldSendImmediateFrameNackForGap`), ACK batching (`ARQConfig::ack_batch_size`, `setAckBatchSize`, `clampAckBatchSize`, `effectiveAckBatchThreshold`, `connection_policy::ofdmAckBatchSize`, `setAckBatchThroughMoreFrag`), the frame SACK timers (`setSackDelayShort`, `setSackDelaySlidesOnData`, `setImmediateOutOfOrderSackEnabled`, `sackDelayForFrame` / `sackTimerForFrame`, `wideOFDMSackTailDelayMs`) and the ready flag `setToneBurstSackTransportReady`. No production station sent a SACK frame: GUI and TNC always install the tone transmitter. Then (L6 (c)) `handleAckFrame`, `decodeSackBitmap` and the ARQ's control-frame ACK input (replaced by the typed `AckReport`). **KEEP:** the SACK semantics (cumulative base + bitmap, the tone ACK), `handleAck(AckReport)`, `ARQConfig::sack_delay_ms` / `setSackDelay` (the ACK-timeout models price it; timing waits for the airtime module), `setToneBurstPartialSackDelayMs`, `RetransmitCause::NACK` (the in-flight hole resend, `retransmitInFlightUnacked`), `ControlFrame::makeNack` and the NACK frame type (frame-codec tests), the receive-side TURN_REQUEST-on-ACK handling. The engine trace keeps the batch size's u32 as a reserved field (recorded fixtures replay unchanged). | this change |
| 2026-12-06 | The energy CCA: `ChannelBusyDetector` (`src/audio/channel_busy_detector.{hpp,cpp}`, `ratiometricHfCarrierSenseConfig`, ~580 lines), its test `ChannelBusyDetector`, `ULTRA_CARRIER_SENSE_DEBUG`, `ModemEngine::channel_busy_detector_` / `carrierSenseActiveForTx` / `channelBusyByEnergyForTx` / `channelRms` / `channelQuietThreshold`. Beside the spectral block test it decided nothing (`channelIdleForTx` was the AND of both, and the spectral test is the more sensitive); its two own jobs (the group-boundary tone ACK, the VOX release time) moved to the spectral sensor's single-frame test. **KEEP:** `SpectralCarrierSense` (the only carrier sense), `channelIdleForTx` / `channelBusyForTx` / the new `channelActiveForTx`, the protocol's busy query and every hold bound on it (MODE_CHANGE one retry interval, in-QSO DATA 40 s). | this change |
| 2026-12-11 | Receiver orchestration dead code (ARCHITECTURE_PLAN Layer 5, slice 1; CHANGELOG 2026-12-11): **B10** the session-rate one-codeword LDPC salvage after a failed OFDM fixed-frame decode (`decodeFrame` Step 2b's second call and `recoverOfdmSmallControlFrame`'s `trySmallFrame(ctx.rate)`: no OFDM sender has emitted a one-codeword LDPC frame at a rate other than R1/4 since R23, and each such frame rebuilt `robustDecodeSingleCW`'s cached LDPC matrix twice on the decode thread); the never-read `DecodeResult` failure-attribution copies (`cw_decoded`, `cw_unsatisfied_checks`, `cw_llr_abs_*`, `cw_used_perturbation`, `cw_harq_attempts`; reader deleted with `ULTRA_FAILURE_ATTRIBUTION`, 3dfc3fd0); `StreamingDecoder::waveform_factory_` / `feed_iter_` / `sync_gap_error_samples_`; `ModemEngine::rx_decode_mutex_` / `rx_decode_cv_` / `rx_blanker_enabled_`; nine unused `rx_constants`. Replay corpus IDENTICAL. **KEEP:** the R1/4 control salvage and the small-frame 1-CW retry at R1/4 (the KEEP entries of R23 and the 2026-12-04 multi-codeword row mean these), `robustDecodeSingleCW`, `cw_iterations` (the burst group's quality), `ModemEngine::setBurstTransportRxEnabled` / `burst_transport_rx_enabled_` (CTest ResetFeedRaceListener drives the setter) and the decoder's `setBurstTransportRxEnabled` (CTest OfdmCompactFrame turns it off), `getLastFadingComponents`, the journal fields. Still a candidate (same class as B10, not deleted: a KEEP entry names Step 1): `decodeFrame` Step 1's probe at the session rate when that rate is not R1/4 (`probeOfdmFirstCodeword`). | this change |
| 2026-12-11 | Link dead code (ARCHITECTURE_PLAN Layer 6, slice 1; CHANGELOG 2026-12-11): `Connection::burst_rx_ever_receiving_` / `burst_rx_group_seq_` / `burst_rx_group_open_` / `burst_rx_group_frames_` (never referenced; R1 follow-up (2)), the write-only `ARQStats::sacks_sent` / `stale_acks_ignored` / `sack_trigger_threshold` / `sack_trigger_out_of_order` / `sack_trigger_timer` (+ `InWindowAckPlan::out_of_order`, which fed only them), the uncalled `mcDpskWindowSizeForTiming(uint32_t)` overload. **KEEP:** `sack_trigger_out_of_window` (a SelectiveRepeat test reads it), the timing overload `mcDpskWindowSizeForTiming(const MCDPSKFrameTiming&)` and `ULTRA_MCDPSK_WINDOW_CAP`, the RTT estimator (a candidate, not proven dead: it can move a configured timeout below 12 s). | this change |
| 2026-12-11 | Sync and acquisition dead code (ARCHITECTURE_PLAN Layer 2, slice 1; CHANGELOG 2026-12-11): `signal_policy::kMinBurstContinuationLLR` (no reader; DECISION_CONSTANTS_REGISTER listed it dead); `frame_arrival_policy::SuccessfulFrameUpdate::had_previous_prediction` and `SyncController::last_frame_arrival_error_valid_` (written, never read); `SyncController::detectFullAnchorFallback`'s never-read `search_start` / `min_search` parameters with `SearchWindowResult::search_start` and `StreamingDecoder::SyncSearchAttempt::search_start` (filled only to be passed there); two local 9600-sample backtrack copies (now `SyncController::kSearchBacktrackSamples`); unused `<cstring>` / `<cstdlib>` includes; stale PING/PONG, differential-OFDM and deleted-path comments in `src/sync/` and `streaming_sync_acquisition.cpp`. Replay corpus IDENTICAL, TX golden identical. **KEEP:** every KEEP entry naming sync code (`detectDualChirp*`, `detectChirpTemplateFFT` and the chirp templates, the `frame_arrival_policy` warm constants, `lastNoiseFloorCorrelation`, `sessionReferenceCfoHz` / `chirpReadingCount`, `ScoTracker::endGroup`, `sync_reject_streak_`, the relax/rescue thresholds, `LIGHT_SEARCH_SIZE`, `seedArrivalAfterDelay`, `detectFullAnchorFallback`, `CFOTracker`); `DualChirpResult::gap_error_samples` (read by `src/waveform` to fill `SyncResult::gap_error_samples`, Layer 3's), `SuccessfulFrameUpdate::within_tight_window` (CTest StreamingBufferPolicy), `last_frame_arrival_error_samples_` (the arrival DEBUG log). | this change |
| 2026-12-11 | **Layer 3 slice 1 (PHY waveforms, dead code):** `IWaveform::getName/getFrequencyOffset/hasData` + overrides, `WaveformFactory::create(mode, config)` / `createMCDPSK(int)`, `OFDMChirpWaveform` null guards + `last_snr_`, coherent-only dead arms (pilot-less count, `grid_mod`, `coherentPublicFadingUsesLTS`, DBPSK/DQPSK demap labels, 256QAM mapper/points/demap/constants), `Impl::rx_buffer`, `last_freq_selectivity`, `last_lts_cfo_gain`, `llr_sign_flip`, the `alpha` EMA arm, `LDPC_BLOCK_SIZE`, `TIMING_ALPHA`, `PHASE_INTERPOLATION_THRESHOLD`, `absoluteFftWindowStart`, unused tone-ACK constants/accessors (MAP §7 5o). KEEP lists respected; `CE_MARGIN_QAM256` stays. | this change |
| 2026-12-11 | **Layer 3 slice 2 (PHY waveforms, names and comments):** `DopplerCoherenceEstimator::configure(float)` (its body was `reset()`; callers call `reset()`), two commented-out code lines in `ofdm_stream_processor.cpp`; the rest of the slice is renames (MAP §7 5n). | this change |
| 2026-12-11 | FEC and framing dead API (ARCHITECTURE_PLAN Layer 4, slice 2; CHANGELOG 2026-12-11): `ControlFrame::makeConnect` / `makeConnectAck` / `makeConnectAckByHash` / `makeConnectNakByHash` (no caller: every handshake frame is a `ConnectFrame`); `CodewordStatus::llr_abs_mean/min/p10/p50/p90` (written by `decodeFixedFrame` and `turboFrameStatusShell`, read by nothing since Layer 5 slice 1) and the shell's per-block |LLR| summaries (its `air_soft` parameter with them); `LDPCDecoder::decode(ByteSpan)`, `LDPCEncoder::getRate`, `LDPCDecoder::getRate`; the one-argument `ldpc_802_11n::expand(CodeRate)`; `FrameInterleaver::tables_initialized_` (never read); `SUBBLOCK_SIZE` / `BLOCK_COLS` (both LDPC files); `fec::turbo::whitening` / `infoBits` made file-local. TX golden bit-exact, replay corpus IDENTICAL. **KEEP:** `expand(rate, Zp)` (the lift's KEEP entry); `decodeFixedFrame`'s per-codeword |LLR| log line (mean/p10/p50/p90); `splitmix64Next` (tools/sc_narrow_bench); `LDPCCodec::getRate` (the `ICodec` interface, CTest CodecFactory). Test-only, kept until their tests move: `ControlFrame::makeConnectNak` (DualListenEngine), `decodeTurboFixedFrame`, `ChannelReport` / `PHYMaskHeader`, the `Interleaver` class, `FrameInterleaver::interleaveSoft` and the count-less 4-CW overloads with their cache, `NackPayload::isFailed`, `SoftCombineBuffer::setTTL`. | this change |
| 2026-12-11 | The two hand copies of the CONNECT byte patch (ARCHITECTURE_PLAN Layer 4, slice 4; CHANGELOG 2026-12-11 "One CONNECT wire image"): the in-place re-stamp of v2 header byte 12 + both CRCs in `StreamingEncoder::encodeFrameBytes`'s MC-DPSK CONNECT branch and the body of `handshake_mfsk::wireBytes`, replaced by one builder, `v2::connectWireImage(bytes, codewords)`; `encodeFrameBytes`' input copy (it existed for the patch). TX golden IDENTICAL, replay corpus IDENTICAL. **KEEP:** `handshake_mfsk::wireBytes` (the one-codeword wrapper: the decoder's retry recognition and CTest MfskJointCombining call it). | this change |
| 2026-12-11 | Radio interface dead code (ARCHITECTURE_PLAN Layer 1, slice 2; CHANGELOG 2026-12-11; MAP §7 5r): `SpectralCarrierSense::learnedBins`, `AudioEngine::getRxBufferSize`, `ModemEngine::getConnectWaveform` (R28's open item), `Resampler::reset`, `phy::kOfdmPaprReductionReferenceThresholdDb`, the write-only `PaprReductionMeasurement::post_rms` / `rms_takeback_gain`, `src/sim/channel_calibration.hpp` (unused `ultra::sim` aliases of the `ota_channel_core` reference constants; CTest NoiseFloorCalibration now reads `ota_channel_core::kModemReferencePower`), the stale `test_tx_burst_normalization.cpp` entry in `tests/CMakeLists.txt`. TX golden IDENTICAL, replay corpus IDENTICAL. **KEEP:** the F1-F7 keys and `generateTestTone` / `transmitTestPattern` / `injectSignalFromFile` (KEEP entries; operator-visible); the PAPR-reduction path and its settings (`StreamingEncoder::setPaprReductionEnabled`, the GUI checkbox, `settings.ini` `papr_reduction`, `ultra_tnc --papr-reduction`): it clips the F2/F3 test pattern, so removing it changes that audio; `OtaAudioBackend::getRxBufferSize` (CTest UltraGuiOtaClient); `ModemEngine::setConnectWaveform` / `connect_waveform_` (the not-connected waveform pick); `src/sim/awgn.hpp` (KEEP entry). | this change |
| 2026-12-11 | **Layer 3 slice 3 (PHY waveforms, one source for the duplicated tables; CHANGELOG 2026-12-11):** the receiver's copies of the transmitter's constellations - `demapQAM32`'s `I_LEVELS` / `I_GRAY` / `Q_LEVELS` / `Q_GRAY`, `psk8MaxLogDistanceDeltas`' 8PSK label table and point formula, `demod_constants::QPSK_SCALE` / `QAM16_THRESHOLD` / `QAM32_SCALE` / `QAM64_D2` / `QAM64_D4` (the thresholds now derived from `ofdm_constellation`'s scales); `OFDMDemodulator::Impl::generateSequences`' and the modulator's Zadoff-Chu loops (one `ofdm_pilots::ltsSequence`); `kToneFreqHzDiversity`'s literals; `tools/null_decode_test`'s `qam16_map` mirror. Bit identity 76,012,881 cases, TX golden IDENTICAL, replay corpus IDENTICAL. **KEEP:** `bitsPerCarrier` (differs from `getBitsPerSymbol` off the OFDM band, B8), `rectGeometry` (`dd_evm_model.hpp`) and `constellationRelativeRingVariance` (`ofdm_symbol_demap.cpp`) (decision geometry, the ConstellationSpec work), the test oracles `test_ofdm.cpp` / `test_dd_evm_model.cpp` (independent on purpose). | this change |

## R11 (2026-07-07): wideOFDM short-reanchor charge machinery — `DONE 2026-12-04`
- **Done:** the scope below deleted (`ULTRA_SHORT_REANCHOR_CHIRP_MS` with it); every airtime/timeout formula keeps its shape with the always-zero continuation term gone. The parameter sat in the middle of `wideOFDMBurstAirtimeMs` and `wideOFDMBurstFrameBudget`, so every call was rewritten by position with an assert that the dropped argument was the reanchor value (no `data_lifting_z` shifted). The ARQ setup's never-taken `adaptive_short_reanchor` branches (SACK hold, slides-on-data, out-of-order SACK, repeat guard, the repeat-covered timeout) went too.
- **Scope:** `shouldUseWideOFDMShortReanchor` (now constant false), `wideOFDMShortReanchorChirpDurationMs`, `kWideOFDMShortReanchor*Ms` constants, the `reanchor_ms` parameters threaded through `wideOFDMBurstAirtimeMs`/`wideOFDMSackDelayMs` + 5 connection.cpp call sites + test_connection_policy reanchor rows. The encoder feature was removed in May (R4); the charge was a phantom that mis-priced every airtime budget (GROUP_SIZE_LEVER brief §1).
- **KEEP:** the airtime FORMULAS themselves (budget/timeout derivations are live); `#69 anchor` streak machinery (unrelated); warm-handoff (the thing that superseded it).

## R12 — tools/snr_meter_validation.sh + orphaned ofdm_snr_probe (REMOVED 2026-07-10)

**What:** the shell-based SNR meter validation probe. External review (finding
2) proved it FALSE-PASSING: its `ofdm_snr_probe` CMake target had been deleted
(a stale orphaned binary lingered in build/), the script parsed the stale
binary's columns incorrectly, dropped every row, and treated the empty summary
as PASS (exit 0). Its header also asserted the pre-recalibration
"+9.642 dB" expectation — wrong since the 2026-07-07 estimator fix.

**Scope:** tools/snr_meter_validation.sh (deleted), build/ofdm_snr_probe
(untracked artifact, removed). No CMake changes needed (target was already
gone).

**Superseded by:** tests/test_ofdm_snr_calibration.cpp (OFDMSnrCalibration
CTest) — hard assertions, AWGN ±1.5 dB + colored-noise + 16-seed fading
ensemble sections; plus MCDPSKSnrCalibration and
ChannelIdleNoiseSNRCalibration (since 2026-12-10 NoiseFloorCalibration, INV-NOISE-FLOOR-001).

**KEEP (anti-footgun):** the CTest calibration suite and
`docs/PERFORMANCE_HISTORY.md` records — this removal is the SCRIPT only.

## R13 — `fable_analysis/` audit folder (REMOVED 2026-08-03)

**Scope (deleted).** All 17 tracked files in `fable_analysis/`: the June 2026 Fable-audit
record (`00_EXECUTIVE_SUMMARY` … `08_STALE_DOCS_AND_BUGS_REGISTER`), the July follow-up
`09_WHY_STUCK_AT_2000_2026_07_01.md`, `NEXT_SESSION_BRIEF.md`, `README.md`, and the five
`data_phase*.tsv` sweep files.

**Why dead.** It was a point-in-time campaign workspace, not durable documentation. Its own
kickoff brief routed future sessions to branch `wip/live-ladder-unvalidated`, which **no
longer exists** — so the brief could not be acted on. Its central subject (the 16QAM wall and
the "stuck at 2000" question) has since been superseded twice: the 16QAM rungs were MEASURED
on fading and are now all default-DISABLED, and the throughput ceiling it was reasoning about
turned out to rest on a raw-rate error corrected 2026-08-02 (pilots counted as payload).

**KEEP — do NOT treat as also-deleted:**
- The finding in `02_LLR_CALIBRATION` §4.4 was RESCUED first, as
  `BUG-QAM16-MMSE-SLICER-BIAS` in `docs/KNOWN_BUGS.md`. It documents a 16QAM MMSE
  slicer-bias defect that exists nowhere else. Do not delete that bug entry.
- `docs/LLR_NOTCH_CALIBRATION_2026_07_06.md` cites `fable_analysis/02` as its source for the
  same defect. That citation is now a dangling path; the content lives in KNOWN_BUGS.
- `docs/CHANGELOG.md` cites `fable_analysis/02`, `/07`, `/09` and the `data_phase2b_epsH_*.tsv`
  files as evidence in ~9 places. Those are HISTORICAL entries and were deliberately left
  unedited — the paths resolve in git history (`git show <rev>:fable_analysis/...`).

**Recovery.** Nothing is lost. The folder is in git history up to `a65d50b`; restore any file
with `git show a65d50b:fable_analysis/<file>`.

### R28. The connect-waveform setter and getter (Layer 8 slice 3) — **DONE 2026-12-11**

**What went:** `Connection::connect_waveform_` (always MC-DPSK), `Connection` / `ProtocolEngine::
getConnectWaveform` / `setInitialConnectWaveform` (no host caller), engine-trace config key
`InitialConnectWaveform` = 11 (reserved). **KEEP:** the clear - CallSetup's `ConnectWaveform` action and
the connect-waveform callback (it puts the modem's connect waveform back to MC-DPSK at each call; the
replay and the monitor apply it as `StationAction::ConnectWaveform`), and `applyConnectionStateToModem`'s
reset on DISCONNECTED. `ModemEngine::getConnectWaveform` (no reader) went 2026-12-11 (Layer 1 slice 2);
`ModemEngine::setConnectWaveform` / `connect_waveform_` stay (`transmit()` picks the waveform from it
when not connected).

### R22. `ModemEngine::isTurnaroundActive` / `getTurnaroundRemaining` — `DONE 2026-12-04`

**Scope:** the two methods in `src/gui/modem/modem_carrier_sense.cpp` and their declarations in
`modem_engine.hpp`. Nothing calls them: the reply wait they suggest is now INV-TX-RELEASE-001
(`peerTxReleaseRemainingMs`, the lead-in in `postProcessTx`).

**KEEP:** `turnaround_delay_ms_` (it seeds the decoder's expected-arrival offset in `modem_engine.cpp`)
and `last_rx_complete_time_` (read by `peerTxReleaseRemainingMs`).

### R23. The LDPC OFDM data-frame baseline (`ULTRA_DATA_FEC=ldpc`) — `DONE 2026-12-04`

Operator decision (2026-12-04: remove the rig-A/B baselines). Turbo data frames were the default since
2026-11-09; turbo is now the only OFDM data-frame code.

**Deleted:** `v2::DataFrameFec` / `ofdmDataFrameFec()` (`ULTRA_DATA_FEC`) and `ofdmCompactDataFrameEnabled()`
(the compact layout is unconditional inside a session; `ofdmSessionPayloadCapacity` is the compact
capacity); the LDPC arm of the OFDM data-frame encode (`StreamingEncoder::encodeFrameBytes`) and of
`loneDataFrameRate`; in `StreamingDecoder::decodeFrame` the per-codeword LDPC data-frame decode, its
CW0-peek HARQ key (`buildHarqKey`), the LDPC CW0-header CW-count discovery and the LDPC re-encode for the
data-aided estimator; the channel interleaver everywhere (`ChannelInterleaver` class, encoder and decoder
`use_channel_interleave_`, `FrameDecoder::interleaver_` and its six rebuild sites,
`StreamingEncoder::updateInterleaver`, `Encoder/DecoderConfig::use_channel_interleave` and
`use_frame_interleave`, the encoder's `channel_interleaver_`); `encodeFixedFrame` / `decodeFixedFrame`'s
channel-interleave and HARQ parameters and their 2-arg/bool overloads; the per-codeword HARQ machinery in
`decodeFixedFrame` (fresh-only rescue, all-fresh counterfactual, `ULTRA_HARQ_SHADOW_FRESH`, the shadow
decoder cache and HARQ debug copy in `frame_v2.cpp`), the `harq_*` counters of `DecoderProfile`, the
per-group `[HARQ] keys` log line and `SingleCWCallSite::Cw0Peek` (its callers were the LDPC CW0 peeks); `SoftCombineBuffer::Key::channel_interleave`; `CoherentRung::turbo_only`
and `coherentRungUsableWithDataFec`; `evmDecodeThresholdLdpcDb` (the turbo table is
`evmDecodeThresholdDb`); `ldpcInfoBytesPerCodeword` (BUG-R13-FRAME-SIZE-VS-CODEC); CTest
`WaveformPolicyLdpc` and the `ULTRA_DATA_FEC=ldpc` pins of ConnectionAdaptive and BurstStaleGeometry
(their contracts rewritten for turbo frames, BUG-TEST-GAP-FAST-DEFAULT closed); the LDPC-only HARQ case
of FrameV2.

**KEEP (anti-footgun):** `encodeFixedFrame` / `decodeFixedFrame` themselves (N LDPC codewords + the
FrameInterleaver: the MC-DPSK CONNECT family and the 16-FSK handshake frame), the FrameInterleaver, the
1-CW LDPC control frame, its R1/4 fast path and the control salvage (`robustDecodeSingleCW`; at R1/4 - the session-rate salvage went 2026-12-11, B10), the burst
descriptor (and its known-bit decode), the sequential multi-CW LDPC path of `decodeFrame` (multi-CW
control frames; the variable-CW large OFDM block was deleted later on 2026-12-04, see Completed
removals), the carrier-LDPC interleaver (PHY_MASK_V1: it applies
to turbo frames too), DATA_REPAIR, MC-DPSK frames, `SoftCombineBuffer` (the turbo frame's whole-frame
chase) and `CodewordStatus::harq_attempts` (turbo fills it), `ULTRA_HARQ_DEBUG_*` (read by
`soft_combine.cpp`), the v2 data-frame layout (pad frames and a frame that does not fit the compact one).

