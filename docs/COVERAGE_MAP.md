# Coverage Map: Critical Modem Blocks

Last updated: 2026-04-30. Rows re-checked against the code 2026-12-05: files, tests and paths
deleted or split since are corrected or marked in place (the cable rig, `cli_simulator`,
`agents/`, the legacy frame builder, single-carrier DPSK, `StopAndWaitARQ`, the multi-codeword
OFDM LDPC data frame, the codec registry).

## Purpose

This map turns `docs/PROJECT_GOALS.md`, `docs/QUALITY_STRATEGY.md`, and the
current `docs/QUALITY_AUDIT.md` into module-specific coverage expectations.
Use it to choose tests for modem-critical work. It is not a replacement for the
quality strategy, the audit baseline, or the local gate.

The project goal is reliability-first HF file transfer: no silent corruption,
bounded and diagnosable retries, robust sync across AWGN/Good/Moderate/Poor
profiles, and hardware evidence that distinguishes PHY loss, audio level
problems, false sync, ACK loss, scheduling backlog, decode CPU pressure, and ARQ
bugs.

## Why Global 100% Coverage Is Not The Goal

Global line coverage is a trend signal, not the primary release gate. A global
100% target can reward superficial tests over GUI, glue, dead, or reserved paths
while still missing critical modem behavior such as false sync rejection, stale
ACK handling, LDPC failure paths, low-LLR decisions, or burst-tail loss.

For this codebase, release confidence comes from meaningful Tier 0/Tier 1
behavior coverage, seeded regressions, simulator gates, coverage deltas on the
critical scope, and hardware or replay evidence when the change touches hardware
reality.

## Priority Order

1. Payload integrity and no silent corruption: CRC/header validation, LDPC,
   frame and burst interleaving, fixed-frame recovery, and file reassembly.
2. Sync, CFO, and demodulation decisions: chirp/LTS/light sync and frame-structure acquisition,
   the CFO tracker (feedback, certificate, session reference, CFO step), LLR quality gates, OFDM
   equalization, and MC-DPSK per-frame CFO/reset behavior.
3. ARQ and control reliability: 1-CW control frames, ACK/SACK/NACK behavior,
   stale/future sequence rejection, timeout policy, and retransmission bounds.
4. Streaming TX/RX pipeline: continuous-audio buffering, candidate selection,
   mode-specific frame sizing, false-lock advancement, and decode state.
5. Channel and hardware evidence: seeded channel matrix, hardware harness
   calibration behavior, audio-level diagnostics, and replayable logs/captures.

Priority labels in the tables mean: P0 should be covered first when touched, P1
is high-value hardening for active modem paths, and P2 is supporting coverage
that keeps gates and runtime evidence trustworthy.

## Tier 0 Map

Tier 0 modules can corrupt payloads, lose frames, collapse throughput, or make
hardware tests misleading. Tests for these areas should be deterministic where
possible and should exercise failure behavior, not only happy paths.

| Area | Required Behavior Coverage | Existing Test Signals | Missing Or Weak Tests | Priority |
|------|----------------------------|-----------------------|-----------------------|----------|
| `src/fec/` LDPC and turbo codecs, codec factory | Enforce 648-bit codeword contract, rate-specific payload sizes, LLR sign convention, decode success/failure reporting, invalid/truncated/non-codeword-aligned input rejection. The OFDM DATA frame is ONE turbo codeword (cw x 648 air bits) since 2026-12-04; LDPC carries control frames and the MC-DPSK CONNECT family. `CodecFactory::create` (LDPC only; the registry / name lookup was deleted 2026-12-05). | `CodecFactory`, `MultiblockLDPC`, `TurboCodec`, `ComprehensiveModem` | More edge cases for rate changes, extreme/near-zero LLRs, decoder iteration policy, and hardware-derived weak-block regressions. | P0 |
| `src/fec/` frame and carrier-LDPC interleavers | Prove reversible mapping, exact length preservation, deterministic ordering, partial/failure handling. The frame interleaver serves the MC-DPSK CONNECT family's fixed 2-codeword frame; no cross-frame burst interleaver exists (`BurstInterleaver` retired 2026-11-29). | `Interleaver`, `FrameV2`, `WaveformLoopback` | Failure-locality checks for the fixed CONNECT frame. | P0 |
| `src/dsp/` primitives and FFT helpers | Keep filter, FFT, Hilbert, NCO, and resampler outputs finite and deterministic; preserve reset behavior; avoid phase/frequency drift; and use Hilbert-style CFO simulation where tests inject CFO. | `DSPPrimitives`, `FFT`, `Layers`, `ComprehensiveModem` | More FFT/resampler edge cases, Hilbert analytic-signal checks under short buffers, and numeric-stability tests for unusual sample windows. | P1 |
| `src/protocol/frame_v2.*`, `ofdm_data_frame.*`, `mcdpsk_frame.*` | Reject bad magic/CRC/header sizes, preserve callsign hashes and sanitized callsigns, distinguish control vs data frames, keep 1-CW 20-byte control frames, the fixed CONNECT frame and the session's compact DATA frames (seeded CRC), and never accept malformed payloads as valid data. (The legacy frame builder and its `LegacyFrameBuilder` CTest were deleted 2026-05-08; the NACK-bitmap codeword repair 2026-12-04.) | `FrameV2`, `Protocol`, `ControlFrameWhitening` | More false-positive paths, callsign-hash collision expectations, and reserved-mode capability checks. | P0 |
| `src/sync/` chirp and timing acquisition, CFO tracker | Complex chirp correlation, dual-chirp CFO gap math (`ChirpSync::detectDualChirp`, the only chirp detector), the acquisition range (`cfo_acquisition.hpp`), corrected training start position, timing-offset tolerance, noise/silence false-lock rejection, narrow/wide chirp discrimination, and the `CFOTracker` rules (drift clamp, chirp median, revoke to the session reference, CFO step). | `WaveformLoopback`, `StreamingSignalPolicy`, `FrameStructureDetector`, `ChirpCfar`, `StreamingFramePolicy` | Direct false-lock tests under noise-only and leading-silence inputs, known CFO offsets, narrowband edge cases, and replay fixtures for marginal real captures. | P1 |
| `src/ofdm/` modulation, demodulation, equalization, and link adaptation | OFDM carrier geometry consistency, finite LLR output, pilot/CPE tracking behavior, LTS residual CFO refinement (uncertified prior only), coherent soft demap (OFDM carries no DQPSK/D8PSK since 2026-05-31), sane SNR/fading estimates, and no stale CFO reuse. | `Layers`, `OFDM`, `OFDMLinkAdaptation`, `WaveformLoopback`, `ComprehensiveModem`, `StreamingSignalPolicy`, `LtsCfoUpdate` | Branch coverage for `channel_equalizer_{baseband,lts,pilot,equalize}.cpp` and `ofdm_stream_processor.cpp` (the 2026-05-08 split of `channel_equalizer.cpp` / `demodulator.cpp`), two-stage CFO work tracked by `BUG-CFO-001`, fading-index edge cases, and absolute phase/CFO stress fixtures. | P1 |
| `src/psk/` MC-DPSK (the single-carrier `dpsk.hpp` was deleted 2026-12-04, R8) | Reset demodulator state for every frame, apply frame CFO before decode, keep MC-DPSK separate from OFDM interleaving/light preamble behavior, and verify low-SNR operation on the timing-derived 1-3 window. | `StreamingMCDPSK`, `ComprehensiveModem`, `WaveformPolicy`, `MCDPSKSnrCalibration`, `MCDPSKFrame` | Direct vector tests for differential decisions, reset/CFO carryover, and low-SNR false-positive rejection. | P1 |
| `src/waveform/` wrappers and factory | Preserve `IWaveform` call order assumptions, clear CFO on reset, expose training positions, produce finite soft bits, select only production-supported modes, and reject reserved/unsupported modes. | `WaveformLoopback`, `WaveformPolicy`, `OFDMLinkAdaptation` | Wrapper error paths, reset-after-sync cases, reserved enum behavior, and light-preamble edge cases. | P1 |
| `src/protocol/selective_repeat_arq.*` (the only ARQ; StopAndWaitARQ deleted 2026-12-04) | Window clamping, ACK/SACK decoding, stale/future ACK rejection, duplicate ACK suppression, RTT/RTO policy, timeout retransmit, fast-hole handling, sequence wraparound, RX reordering, and zero-capacity refusal. | `SelectiveRepeatARQ`, `SelectiveRepeatPolicy` | More loss-pattern edge cases, long wraparound sessions, mixed ACK/SACK loss, and retransmission storm bounds under seeded drops. | P0 |
| `src/protocol/file_transfer.*` | Reassemble out-of-order chunks, preserve final compressed chunk markers, reject unauthenticated oversized metadata, avoid unsafe duplicate names, and prove received bytes match original bytes. | `FileTransferController`, `Protocol` | Malformed metadata/error paths, large-file seeded transfer integrity, and replay tests from file-transfer failures. (DATA_START/DATA_END are not emitted: every file is FILE_START + FILE_DATA; a receiver only accepts a bare binary block from an older sender in them.) | P0 |
| `src/gui/modem/streaming_encoder.*` and the StreamingDecoder (`streaming_decoder.*`, `streaming_sync_acquisition.cpp`, `streaming_decode_metrics.cpp`, `streaming_ofdm_decode.cpp`, `streaming_burst_interleave.cpp`, `streaming_mcdpsk_decode.cpp`) | Continuous single-decoder audio stream, bounded ring buffer, mode-specific sample sizing, 1-CW control-first peek, one-turbo-codeword OFDM data decode (the multi-codeword OFDM LDPC decode was deleted 2026-12-04), burst group accumulation, false-lock advancement, LLR/LTS/CFO gates, and correct sample consumption. | `StreamingConfig`, `StreamingBufferPolicy`, `StreamingDecodePolicy`, `StreamingFramePolicy`, `StreamingSignalPolicy`, `StreamingMCDPSK`, `BurstStaleGeometry`, `DualListenEngine`, `CliLoopback`; behaviour-neutral refactors: `tools/replay_corpus.sh` (`ultra_replay`) | Decode state-machine extraction, candidate selection around burst/data escalation, 1-CW control retry policy, ACK-loss traces, and hardware-derived false-lock regressions. | P1 |
| OTASim channel models (`src/ota_channel_core/`, `ota_channel_core` library) used by the GUI gate | Deterministic seeded AWGN/Good/Moderate/Poor profiles, accurate SNR/fading knobs, dial CFO / CFO profile / clock offset / PA models, no clipping by default, and reproducible loss classes for diagnostics. (Was `src/sim/hf_channel.hpp` driven by `cli_simulator`; `cli_simulator` was retired 2026-05-30 and the header, by then only aliases of `ota_channel_core`'s models that nothing included, was deleted 2026-12-05.) | `ChannelCoreModels`, `ComprehensiveModem`, the GUI gate `tools/gui_qso_scenario.sh` | Direct channel-statistics tests and profile fixtures that catch accidental changes to release-gate channels. | P2 |

## Tier 1 Map

Tier 1 modules break real usage when wrong even if the core math is correct.
Prefer state-machine and two-station tests over chasing line coverage in
large, coupled runtime files.

| Area | Required Behavior Coverage | Existing Test Signals | Missing Or Weak Tests | Priority |
|------|----------------------------|-----------------------|-----------------------|----------|
| `src/protocol/connection*.cpp` and handlers | PING/PONG/CONNECT/MODE_CHANGE/DATA/DISCONNECT transitions, waveform capability negotiation, forced-profile commit (`committedModulationFor`), wide/narrow timing, ACK repeat policy, SACK delay, timeout floors/ceilings, waveform follow, and safe fallback under fading. | `ConnectionPolicy`, `ConnectionAdaptive`, `Protocol`, the GUI gate `tools/gui_qso_scenario.sh`, `tools/tnc_scenario.py` (`TncScenario*`) | Direct transition tests for remaining `connection*.cpp` branches, rare CONNECT-leg retry race from `BUG-CTRL-001`, and stale disconnect/data ACK separation. | P1 |
| `src/protocol/protocol_engine.*` (`src/modem/modem.cpp` was deleted 2026-05-08 with the legacy `ultra::Modem` API) | Route frames to the correct protocol state, keep sequence/payload integrity across encode/decode, surface errors without silent delivery, and maintain mode boundaries. | `Protocol`, `FrameV2`, the GUI gate | More negative-path state tests and replay fixtures for protocol errors observed during full transfers. | P2 |
| Two-station full-protocol gate: `tools/gui_qso_scenario.sh` (two real `ultra_gui -sim` stations over `ota_simulator serve`) and `tools/tnc_scenario.py` (two `ultra_tnc`). Replaced `tools/cli_simulator.cpp`, retired 2026-05-30 (a divergent PHY wrapper, CPU-paced). | Connected-mode configuration, selected rate/profile, retries, delivery result (`summary.env`: `RESULT`, `FILE_CRC_OK_COUNT`, `GOODPUT_BPS`), and useful logs for diagnosing failure class. | `TncScenario*`, `UltraTncSimAudio`, `UltraGuiOtaClient`, `OtasimServeSmoke` (CTest); the GUI gate is run by hand, multi-seed | Seeded matrix coverage at the alpha-gate sizes and logs structured enough for automated classification. | P1 |
| `src/gui/modem/modem_engine.*`, `modem_rx.*`, `modem_mode.*` | Thread-safe RX/TX state, mode switching, hardware-safe timing, decode-thread lifecycle, telemetry integrity, and no unsynchronized access to shared runtime state. | `StreamingConfig`, policy tests, CTest integration coverage | Direct state tests after extracting pure logic, race/backlog tests, and hardware log replay around mode switches and ACK tail behavior. | P2 |
| `src/gui/audio_engine.*` and the analog-path tools | Preserve device selection, sample-rate assumptions, calibrated RMS/peak interpretation, and clear distinction between clipping, silence, and modem decode failure. | `AudioBasic`; `tools/measure_analog_path.py` when a hardware-facing question needs it (the Mac↔Pi5 cable rig and its hardware smoke scripts were retired 2026-05-30) | Automated offline checks for captured audio levels and replay fixtures from on-air captures (`ultra prx`, `ultra_replay`). | P2 |

## Evidence Expectations

For any future Tier 0/Tier 1 task, report:

- the rows above that the change touches;
- the specific behavior expectation covered;
- the exact test or replay command and result;
- whether coverage changed for the touched critical files;
- any missing tests that remain as residual risk.

Use `ctest --test-dir build --output-on-failure -j4` and
`./tests/regression_matrix.sh --quick` as maintained software gates, and
`tools/gui_qso_scenario.sh` for any PHY/ARQ/throughput/fade claim (CLAUDE.md). A behaviour-neutral
refactor is checked with `tools/replay_corpus.sh` (before/after IDENTICAL). (`agents/run_local_gate.sh`
and the hardware smoke were retired 2026-05-30 with `agents/` and the cable rig.)
