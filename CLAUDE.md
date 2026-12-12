# ProjectUltra - HF Sound Modem

## FRESH SESSION? START HERE

**If this is a new/fresh session, do this FIRST before any work:**

1. `cat docs/AI_COLLABORATION.md` — **MANDATORY** — how to work with Codex (the other AI), brief format, verification gates
2. `cat docs/PROJECT_GOALS.md` — mission, priorities, throughput/reliability targets, task filter
3. `cat docs/KNOWN_BUGS.md` — active bugs you must not re-discover
4. `git log --oneline -10` — recent commits
5. `cat docs/STATUS.md` — now / next / done; the refactor plan is `docs/ARCHITECTURE_PLAN.md` (feature freeze, Mac = receiver side, Windows = call side)

**Before modifying ANY code:** read `docs/AI_COLLABORATION.md`, `docs/PROJECT_GOALS.md`, and `docs/INVARIANTS.md` (critical rules — violating them causes subtle bugs).

**Gate before claiming done:** `cmake --build build -j4 && ctest --test-dir build --output-on-failure -j4`; for any PHY/ARQ/throughput/fade claim, the faithful gate `tools/gui_qso_scenario.sh` (see Testing below). (The autonomous `agents/` task-runner + the Mac↔Pi5 hardware-cable rig were retired 2026-05-30 — superseded by OTASim/the GUI sim path.)

**This project has durable documentation files.** They exist because context was lost repeatedly, causing rework. USE THEM.

---

## ADAPTIVITY — design every subsystem for the whole family (read this always)

This is ~6 months of AI iteration. The recurring, expensive failure mode is a
subsystem built/tuned for **ONE modulation, ONE channel, or ONE SNR** and then
other cases bolted on with `if (mod == X)` special-cases — instead of being
**derived from first principles** (constellation geometry, per-carrier SNR,
coherence time/bandwidth) so it is correct for the whole family by construction.

The canonical case is the decision-directed (DD) channel tracker — literally
named `dd_qam16_*`, built for 16QAM, 8PSK bolted on, and it silently corrupted the
8PSK channel estimate on fading (BUG-8PSK-001). The naming was the tell. (Measured 2026-12-04 against
the two-sided Wiener pilot interpolation, it no longer earned its place anywhere and was deleted, 3d681d3b.)

**Rule:** every non-trivial change must be **modulation- and channel-adaptive by
design**. Each constant must be either genuinely geometry/probability-independent
(e.g. a noise chi-sq radius `−ln(0.05)`, posterior odds `ln(9)`) or computed from
the modulation/channel parameters in scope. Smell-tests that mean STOP and
generalize: a `kQam16*`/`*_8psk` constant on a shared path; `if (mod==X) … else …`
with no general formula; a threshold that "works" only at one SNR/channel; a gate
with a single reference and no independent cross-check. Tracked sweep + register:
`docs/ADAPTIVITY_AUDIT_2026_05_29.md`. This is the production form of the
runtime-config-derivation refactor (env knobs → code-derived adaptive PHY).

---

## CRITICAL RULES (Never Violate)

**Test gates** (cli_simulator + test_waveform_simple were RETIRED 2026-05-30 — they
diverged from the production ModemEngine PHY wrapper and kept producing misleading
results; see docs/CHANGELOG.md):
- `tools/gui_qso_scenario.sh` — **PRIMARY full-protocol + faithful fade/throughput gate.**
  Two real `ultra_gui -sim` instances over a live `ota_simulator serve` channel:
  CONNECT → MODE_CHANGE → ALPHA→BRAVO file transfer → DISCONNECT, real-time.
  `tools/gui_qso_scenario.sh --channel good --snr-db 20 --seed 42 --expect-rate R3/4 --file-kb 21 --out /tmp/X`
  → reads `summary.env` (`RESULT=PASS`, `FILE_CRC_OK_COUNT`, `GOODPUT_BPS`). Run in background.
- `ctest --test-dir build --output-on-failure -j4` — unit/regression gate (the real PHY,
  not a divergent harness); `tests/regression_matrix.sh` wraps it.
- `measure_ack_fer` — ACK/FER measurement (drives the real StreamingEncoder/Decoder).
- **ALWAYS `| tee /tmp/...log`** — runs take minutes; full output needed for debugging.

**MC-DPSK invariants:**
- ALWAYS start every MC-DPSK frame from fresh demodulator state: `MCDPSKWaveform::process()` calls
  `setChirpDetected(cfo)` (GOT_CHIRP, sample buffer cleared; `processGotChirp` restarts the CFO
  correlator and re-seeds the differential reference). (`rxDecodeDPSK()` / `mc_dpsk_demodulator_->reset()`
  were replaced by StreamingDecoder 2026-01-28, 939f2bee.)
- ALWAYS set the frame's CFO before each demod (`waveform_->setFrequencyOffset(decode_cfo)` -> `setCFO`,
  `StreamingDecoder::decodeCurrentFrame`) to reset CFO accumulation between frames
- CFO from chirp detection is TRUSTED over training-based CFO estimation

**OFDM CFO invariants (full detail: `docs/CFO_CORRECTION_FLOW.md`):**
- Chirp CFO is coarse — on multipath a dominant-path switch between the up and down chirp
  gives a PHANTOM of about delay_spread/(2×10 samples/Hz) (~2.4 Hz on ITU Moderate), bounded by
  `sync::chirpPhantomBoundHz` from the chirp's own autocorrelation (INV-CFO-PHANTOM-001: 4.9 Hz
  wideband, 1.40 / 0.69 Hz on the 500 Hz OFDM / MC-DPSK chirps)
- LTS residual CFO corrects an UNCERTIFIED prior (fresh chirp / revoked) when significant
  (|r| > t₍ₙ₋₁₎(3σ)·σ_r, `src/ofdm/lts_cfo_update.hpp`) and consistent with a phantom inside the
  prior's support given the reading's errors (|r| − t·√(σ_r² + σ_D²) ≤ B, the chirp's phantom bound
  over delays ≤ CP = 4.9 Hz wideband, 2.3 Hz at 500 Hz, INV-CFO-PHANTOM-001; σ_D = 0.5 Hz the design
  channel's Doppler; never a hard |r| bound,
  BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA); a CERTIFIED prior is never corrected.
  Never gate it on |CFO| magnitude or channel flatness (the 2026-11-08 BUG-LTS-CFO-SEED-GATE)
- After demodulation, corrected CFO propagates back to cached `last_cfo_`
- A certified CFO moves without a chirp only on a CRC pass: a frame that fails at it, whose own LTS
  reading the prior cannot explain, is demodulated once more at that reading, and only its CRC adopts the
  step (`lts_cfo::stepHypothesisHz`, INV-CFO-007; a 4 Hz step killed every 500 Hz session until 2026-12-05)
- A connected OFDM frame that fails its CRC leaves the tracker as its pilot feedback found it
  (`undoFailedFrameCfoWalk`, the lone-frame form of a 0/N group's rollback): at low SNR the LTS
  correction that moved it is mostly noise, and kept it was the next frame's prior (BUG-FAILED-FRAME-CFO-LATCH)
- A burst that proves nothing never resets the CFO to 0 Hz: without a certificate the tracker
  restores the handshake's dual-chirp CFO (session reference, INV-CFO-006). 0 Hz on a 7 Hz link is
  beyond the LTS correction's phantom bound (4.9 Hz wideband, 2.3 Hz at 500 Hz) and killed the link (BUG-CFO-REVOKE-TO-ZERO)
- "CFO measured" is a flag, never `|cfo| > ε`: a peer at 0 Hz is measured (BUG-PEER-CFO-ZERO-SENTINEL —
  the gates' fixed 7.3 Hz dial hid a 0 Hz session getting no CFO reference). Run CFO A/Bs at 0 Hz too
- NEVER remove the feedback in `ofdm_chirp_waveform.cpp:process()` or the StreamingDecoder's (`cfo_tracker_.ingestPilotCfo` in `streaming_ofdm_decode.cpp` and `streaming_burst_interleave.cpp`) — without it, wrong chirp CFO re-injects every frame → progressive phase drift → CW failures
- Soundcard clock drift: burst members are sliced at stride + the session drift model (`sync/sco_tracker.hpp`, INV-SCO-001); NEVER re-slice a member from its own LTS timing estimate (§14.25: lost ~50 % of bursts on fading)

**Testing invariants:**
- SINGLE ModemEngine instance for the entire audio stream (continuous RX)
- Receive buffer: the decoder's sync ring holds 50 s at 48 kHz (`SyncRingBuffer::kDefaultBufferSamples` = 2400000).
  (`ModemEngine::MAX_PENDING_SAMPLES`, "20 s", was never read and was deleted 2026-12-10.)
- `ultra_gui` feeds RX audio from its render loop, so that loop must never wait on the display: no
  vsync, self-paced at ~60 Hz (BUG-GUI-DISPLAY-SLEEP-STALL, fixed 2026-11-09 — with vsync, a sleeping
  display froze the receiver). The gate script still holds `caffeinate -dimsu -w $$`
  against system sleep; a run whose logs stop after one `feed: audio` line means something blocks that loop
- DEFAULT gate: `ctest --test-dir build --output-on-failure -j4`
- `tools/gui_qso_scenario.sh` is the faithful full-protocol + fade/throughput gate (two real `ultra_gui -sim` stations over `ota_simulator serve`, real-time). It REPLACED `cli_simulator` (retired 2026-05-30), which was CPU-paced AND used a divergent PHY wrapper (SimulatedStation) — both made it unfaithful. ALL fade/throughput/full-protocol claims go through the GUI gate.

---

## TWO/THREE OPERATING MODES — CRITICAL ARCHITECTURE

The modem has distinct operating modes selected by SNR/channel. **Never mix their machinery.**

### Mode 1: MC-DPSK (below wide-OFDM floor, or heavy fading)
- Constellation changes during the session (2026-11-11, INV-MCDPSK-RATE-001; the only path since its switch `ULTRA_MCDPSK_RATE_ADAPT` was frozen 2026-11-29, 8fe92b8f):
  the receiver commands 16-FSK/16-FSK-F/DQPSK in each tone ACK (rung words 13/14/15; 16-FSK-F = 16-FSK
  with half-length compact frames, DBPSK's rate, the middle rung since 2026-11-23), the sender switches
  between bursts (and drops a rung on a retransmission timeout), the receiver re-demodulates a failed
  first frame at the other rungs. Up-steps need margin: the receiver re-decodes a first frame with 4x
  the noise (6.02 dB).
- 16-FSK (2026-11-22, `Modulation::MFSK16`, `MultiCarrierDPSKConfig::mfsk_tones`): the bottom rung and
  the connect pick's `ROBUST_LOW`. One of 16 tones per symbol time (4 bits), continuous phase at the
  chirp's amplitude - CONSTANT ENVELOPE: on a peak-limited transmitter the 8-carrier DPSK payload
  averages ~6-9 dB below its peak, 16-FSK carries the full PEP; noncoherent, ~4 dB below DBPSK at the
  same code rate and the same AVERAGE power (`tools/lowsnr_floor` before 2026-12-06 measured on that scale;
  on the peak-limited TX it runs at, `lowsnr_floor` now reads 16-FSK R1/4 20/20 at -12 dB where clipped
  DBPSK R1/4 needs -6). The handshake uses it too: a CONNECT retry (and the answer to
  an M-FSK CONNECT) is one R1/2 codeword over 16-FSK, the same 162-symbol span as the DBPSK CONNECT
  (`gui/modem/handshake_mfsk.hpp`); the receiver tries the span both ways.
- DATA frames in a session are compact (2026-11-11, INV-MCDPSK-FRAME-001; the only path since its switch `ULTRA_MCDPSK_COMPACT_FRAME` was frozen 2026-11-29, 8fe92b8f):
  one turbo codeword of the session's codewords x 648 bits, 4-byte header, CRC seeded from the two
  callsign hashes; fixed length, so a failed frame no longer ends the burst. Control frames stay v2.
- The CONNECT opens the call (2026-12-10; PING/PONG and `ConnectionState::PROBING` removed,
  BUG-PING-ANSWERED-BY-ANY-STATION: a bare chirp carried no address, so every idle station answered every
  PING). The first CONNECT is the robust 2-codeword DBPSK frame, keyed after listen-before-talk
  (INV-CONNECT-LBT-001); retries are the 16-FSK frame, jittered, `connect_retries` 6. The fast first CONNECT
  (one R1/2 codeword, INV-HANDSHAKE-FAST-001) read the PONG and is no longer sent; receivers still try it
  (REMOVAL_BACKLOG R26a). A close grace ends on a CONNECT addressed to the station (INV-CLOSE-GRACE-CALL-001).
- Multi-Carrier DPSK + chirp sync. ARQ selective-repeat with a **timing-derived window (1–3, capped by `kMcDpskMaxWindow`)** via `mcDpskWindowSizeForTiming` (not fixed window=1). DATA frames are compact (see above); the variable-codeword v2 DATA chain was deleted 2026-12-04. Control frames 20 B encoded as-is (no patching). Interleaving: NONE. Preamble: ALWAYS full chirp (no light sync). Key: `decodeMCDPSKFrame()` in `streaming_mcdpsk_decode.cpp`.

### Mode 2: OFDM (wideband; entry floors on the channel SNR (dial): AWGN 0.5, fading 0.5, Moderate 11.5 dB, measured 2026-12-11 on the peak-limited TX (Moderate derived, not measured); ITU Poor reads as Good and enters OFDM)
- OFDM + chirp sync (Schmidl-Cox removed as a mode, and its demodulator code with it, R3 2026-12-04; the warm-LTS detector `OFDMChirpWaveform::detectDataSync` computes its own S-C-style LTS-pair correlation). ARQ selective-repeat: **window 16 (`kCoherentWideOFDMWindowFrames`) at coherent rates ≥R2/3, else 8 (`kWideOFDMWindowFrames`)** (`connection_policy::ofdmWindowSize`; the differential DQPSK/D8PSK window branch was deleted 2026-12-05). Fixed-CW data frames (cw x 648 air bits), 1-CW LDPC control (fast ACK). Preamble: light (LTS only) for data after handshake; since 2026-11-09 group starts carry NO chirp (the only mode since 2026-12-04, R15) — the receiver finds each burst descriptor by frame-structure detection (chirp only at connect, the first groups and an RTO resend) — and data frames are ONE turbo codeword, the only OFDM data-frame code (the LDPC data frame - N LDPC codewords, frame + channel interleaved - and `ULTRA_DATA_FEC` were deleted 2026-12-04). Since 2026-11-12 a session's data frames
  use the compact layout (`protocol/ofdm_data_frame.hpp`, INV-OFDM-FRAME-001: an 8-byte header with the
  frame's index and count in its burst, CRC seeded from the callsign hashes, 11 more payload bytes per
  frame); a decoded member's position gives a group whose descriptor was lost its N and end time. A
  connected receiver decodes every acquired descriptor and retries a failed one with its 82
  protocol-fixed bits pinned (INV-DESC-KNOWN-001). Key: `StreamingDecoder::decodeFrame()` (`streaming_ofdm_decode.cpp`) -> `ofdm_frame::decodeStatus` (turbo).

### Mode 3: OFDM_NARROW (narrowband chirp 1250-1750 Hz, 500 Hz channel) — coherent since 2026-11-10
- Disabled 2026-05-31 with differential OFDM; RETURNED 2026-11-10 as **coherent** OFDM (QPSK) on
  FFT=2048, 21 carriers (1265.6-1757.8 Hz), the geometry applied inside ModemEngine
  (`applyOfdmGeometryFor`) for GUI, TNC and CLI alike. Negotiated only when asked for (forced
  waveform, or the responder heard a narrowband chirp); automatic sessions never pick it. The GUI's
  main-screen Bandwidth selector ("2.8 kHz / 500 Hz", `App::applyBandwidthSelection`, 2026-12-03) and
  the TNC's `BW500` are the operator's way in; the answering station follows the chirp it hears.
- Same burst transport as wideband (descriptor + light LTS members). Since 2026-12-03 warm 500 Hz
  bursts go WITHOUT the 1.2 s chirp anchor too (the only path since 2026-12-04, `ULTRA_NARROW_CHIRPLESS` deleted): the
  receiver finds the group start with the wideband's chi structure detector on the 500 Hz grid; the
  chirp stays at connect, on resends / switches (searched on the chirp when the descriptor announces
  it) and after unclean groups. GUI A/B +14 % (4020 -> 4570 bps over 11 cases, all up).
  Since 2026-12-03 a burst is TWO 8-codeword frames (16 codewords, as the 4 x 4 before;
  `kNarrowOFDMFrameCodewords`, `narrowOFDMBurstFrames(cw)`: one longer turbo codeword per frame,
  lower FER on AWGN/Good/Moderate-8PSK), and a lone data frame always leaves padded to a two-frame
  group (a warm receiver ignored lone full-anchor frames, BUG-NARROW-SINGLETON-RESEND-UNANSWERED).
  Each key-down carries one burst (16 / cw frames, `narrowOFDMBurstFrames`, **2**); the selective-repeat
  window is two bursts (`narrowOFDMArqWindowFrames`, **4**) so a round's holes ride the next burst with
  new frames; timing from `narrowOFDMFrameTiming(mod, rate, cw)` incl. the
  2.2 s anchor + descriptor (ACK timeout ~19-21 s). Tone ACKs use the narrowband band plan
  (1375-1600 Hz, no diversity). The narrowband handshake (MC-DPSK) is 4 orthogonal carriers
  1289-1711 Hz, 1024-sample symbols. Per-carrier SNR is 7.5 dB above wideband at the same in-band
  SNR (the modulator keeps the per-symbol power across geometries since 2026-11-10), but a 500 Hz
  channel fades FLAT (no frequency diversity). 500 ms anchor sweeps. Measured
  (GUI, 4 KB): 8PSK R2/3 430 bps at AWGN 20 and Good 20, 390 at Moderate 20; QPSK R3/4 340 bps behind
  a 500 Hz IF filter (`gui_qso_scenario.sh --rx-filter 1250-1750`). Rate: the connect pick from
  `kNarrowCoherentLadder` (QPSK R1/2 8, R2/3 12, R3/4 15, 8PSK R2/3 17 dB; one column for every
  channel class), then CLIMB-ONLY adaptation (on since 2026-12-03; the only path since 2026-12-04, when
  `ULTRA_NARROW_RATE_ADAPT` and the cap override `ULTRA_NARROW_RUNG_CAP` were deleted): the receiver climbs on its decoded frames' EVM up to 8PSK R2/3 while the channel fades, and to
  the dense rungs (16QAM-64QAM, frames of the 8PSK frame's airtime) while its frame EVMs hold within ~0.5 dB
  over three groups (`EvmRateSelector::steadyChannel`, `narrowRungCap(steady)`, 2026-12-03: AWGN 10-20
  +24-40 %, ~1090 bps steady state at 32QAM R2/3; fading cases unchanged); it commands a lower rung only
  when the incumbent is dead (`flatFadingRungCommand`). A steady receiver says so on its ACK and the
  sender then drops the 1.07 s descriptor too (negotiated; the only path since 2026-12-04, `ULTRA_NARROW_DESC_SKIP` deleted) - a lower 500 Hz rung loses as many frames on a
  flat fade, on slower frames. The connect reading is WRONG behind a 500 Hz IF filter (phase readings
  cap at ~10-14 dB, the power-ratio reading runs ~6.5 dB high; BUG-NARROW-CONNECT-PICK-SCATTER): the
  climb rescues a low pick. The latent controller uses its 500 Hz link model there (`LatentLinkGeometry`).
  The floor (2026-12-04): a 500 Hz session now carries data at AWGN -3..0 dB (it connected there and then
  died): until the EVM window decides, a climb goes only to what the measured frames rate reliable; a
  descriptor decoded late protects its group from the search's load-shed; a switch to QPSK R1/4-R2/3 keeps
  the chirp anchor (`rateSwitchCarriesAnchor`).

### Mode Selection Flow
1. Connection starts in MC-DPSK for CONNECT/CONNECT_ACK (wideband or narrowband chirp).
2. Dual-listen detects chirp type → sets BandwidthMode (WIDE/NARROW).
3. After CONNECT_ACK, SNR measured, mode negotiated on the link's CHANNEL SNR (INV-SNR-SCALE-001: each decoded frame's SNR on the dial scale, pooled in `ChannelSnrPool`; `selectLadderRungOnChannel`, each OFDM rung judged at its own data span's level, `recommendDataModeOnChannel` - no reading conversion and no PAPR correction exist since 2026-12-11, R27): below the class floor (`ofdmChannelFloorDb`: AWGN 0.5 / fading 0.5 / Moderate 11.5 dB on the dial; the follow's up-crossing uses the same floors on the acknowledged burst's channel SNR) stay MC-DPSK, at or above → OFDM_CHIRP; narrowband → OFDM_NARROW. The fading index cannot tell ITU Poor from Good (it reads ~0.5-0.65), so a Poor 15 dB channel runs OFDM QPSK R1/2 (GUI 2026-11-13: 5/5 seeds, ~390 bps, the same with an 8 dB Good floor). Nor Good from Moderate: since 2026-12-06 the index classes AWGN or fading only, and Moderate comes from the Doppler-coherence verdict alone (INV-FADING-CLASS-001; one faded 16-FSK CONNECT reading 0.99 had held a Good 5 dB session on MC-DPSK).
4. Waveform follow (2026-11-11, INV-FOLLOW-001, dual-listen; always on since 2026-12-04, when crossing by agreement and then the `ULTRA_WAVEFORM_FOLLOW` switch were deleted): a connected wideband session
   then crosses between MC-DPSK and OFDM_CHIRP as the channel moves: the receiver commands the crossing in
   its tone ACK (session rung word 1..12 OFDM, 13..15 MC-DPSK 16-FSK/16-FSK-F/DQPSK), see docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md.
   Dual-listen (the default, INV-DUAL-LISTEN-001): the receiver runs a second decoder on the other waveform
   and follows whatever arrives; only the sender switches (docs/DUAL_LISTEN_DESIGN_2026_11_11.md). GUI
   2026-11-12 at HEAD vs follow off (same build, 38 runs): 1-2.5-min 0 dB outages ~3-4 % slower (it
   crosses at the 60 s patience and comes back on a one-burst pick; follow-off resumes its pre-dip rung),
   QSB even, clean channels even; step-up 3.5x faster and outages past the ARQ horizon survive -
   what follow-off cannot do. Compare on an interleaved dip-length sweep: a fixed dip profile aligns
   follow-off's resend with the return in every seed.
   Crossings rest on evidence: the sender crosses down only at a round's timeout with the peer unheard
   for two rounds; the receiver crosses up only on a reading from the acknowledged burst that carries
   a physical SNR.
5. `enterConnected()` → `configureArqForCurrentDataMode()` sets ARQ window per mode: MC-DPSK timing-derived 1–3, OFDM_NARROW two bursts (4 at the default 8-codeword frame; a burst is 2), wideband OFDM 16 at coherent rates ≥R2/3, else 8. (`BurstStopAndWaitController` was removed 2026-06-06 and `StopAndWaitARQ` 2026-12-04: `SelectiveRepeatARQ` is the only ARQ.)
6. StreamingEncoder/Decoder check `mode_`; `isOFDMMode()` unifies the OFDM family.

### NEVER MIX THESE:
- MC-DPSK frames through OFDM encoder (corrupts control frames)
- OFDM interleaving on MC-DPSK data
- Light preamble with MC-DPSK
- OFDM's large SR window (8/16) on MC-DPSK — MC-DPSK uses its own timing-derived 1–3 window, not OFDM's window rule (`ofdmWindowSize`)

---

## Performance floors (current summary)

Floors are **in-band SNR (3 kHz noise BW)**. Full table, methodology, and history:
`docs/PERFORMANCE_HISTORY.md`. Live state: `docs/KNOWN_BUGS.md`, `docs/CHANGELOG.md`.

| Mode | Channel | In-band floor | Notes |
|------|---------|---------------|-------|
| MC-DPSK 16-FSK R1/4 | AWGN | **-12 dB** (gate, `--tx-model hardware`) | GUI 2026-11-22, 1 KB, 7.3 Hz: -12 dB PASS (604 s, 200 ms tone ACK), -10 dB PASS 6/6 seeds (~20 bps), -8 PASS; handshake via the M-FSK CONNECT retry. Before: no connection below ~-3 dB on a peak-limited TX |
| MC-DPSK 16-FSK R1/4 | Good | **-8 dB** | GUI 2026-11-22: -8 dB PASS 2/2 seeds (700-800 s, 10 bps), -6 PASS |
| MC-DPSK DBPSK R1/4 | AWGN | **-6 dB** (sim TX model) | GUI gate 2026-11-11, 1 seed, `--tx-model sim` (average-level): 451 s for 1 KB; ITU Good -3 dB. On a peak-limited TX (`hardware`, default since 2026-11-21) the DBPSK payload rides ~5.4 dB under the channel: the CONNECT failed at -4 dB (2026-11-22) |
| OFDM_CHIRP QPSK | AWGN | **~3 dB** | GUI gate 2026-11-13, 5 seeds (realistic CFO 7.3 Hz): a true 3 dB runs QPSK R1/2 at 550 bps (2 KB in 57-60 s); a true 1 dB stays MC-DPSK DQPSK (90 bps). Entry floor 2.5 dB (chase-combined resends). Was "10 dB" (warm-sync LTS FER) |
| OFDM_CHIRP QPSK | Good | **~5 dB** | GUI gate 2026-11-13, 5 seeds: a true 5 dB runs QPSK R1/2 at ~600 bps (8 KB in 100-168 s); entry floor 5 dB from the 2026-11-12 A/B at a true 1-5 dB. At a true 0-1 dB OFDM and MC-DPSK carry about the same and runs spread 245-664 s for 2 KB (BUG-FOLLOW-CLIMB-NO-HYSTERESIS, closed): judge 0-1 dB fading on many seeds per arm, never on pairs. Was "15 dB" (unbacked) |
| OFDM_CHIRP R1/2 | AWGN / Good | **14 dB** | 1-seed locator |
| OFDM_NARROW (500 Hz) | AWGN | **-3 dB** | GUI 2026-12-04, 500 Hz IF filter, 2 KB, 1 seed: -3 dB PASS 60 bps, 0 dB PASS 150-160 bps (both FAIL before the 500 Hz floor fixes) |

Single-seed entries are floor *locators*, not statistical floors. Higher rates
(R2/3, R3/4, QPSK, 8PSK) are not re-measured at the new floor — see history doc.

**Auto rate ladder:** the CONNECT-time pick is `recommendDataModeOnChannel()` (`recommendDataModeBy`, each rung judged at its data span's channel SNR) over the ladder tables in
`src/protocol/waveform_selection.hpp` - `kWideCoherentLadder` (wideband, `selectCoherentOFDM`;
`selectOFDMCodeRate()` is just its rate) and `kNarrowCoherentLadder` (500 Hz), both built from the
rung catalog (`src/protocol/rung_catalog.hpp`, INV-RUNG-001: every per-rung number, anchors included,
in one record per rung, since 2026-12-10); in a session the
RECEIVER chooses the rung (`Connection::updateRxAuthorityCommand`, `connection_rate.cpp`: latent
controller + EVM/mutual-information selector), reading the ladder only for which rungs are enabled.
Wideband entry floors are
in `src/protocol/waveform_selection.hpp` (`kOfdmChannelFloor*Db`, `ofdmChannelFloorDb`, on the channel SNR: AWGN 0.5 and
fading 0.5 from the 2026-12-11 forced OFDM / MC-DPSK crossovers on the dial; Moderate 11.5, derived, not measured — no Poor
class since 2026-12-06, R25; `ULTRA_OFDM_FLOOR_AWGN_DB` / `_GOOD_DB` override them on a rig. The judged-scale floors
(AWGN 0.5 / Good 2.0 / Moderate 14 after a 2.9 dB PAPR correction) and the follow's own floors were deleted 2026-12-11, R27;
the old 10/12/14/18 table is obsolete).
Boundary tests: `tests/test_waveform_policy.cpp`, `tests/test_connection_policy.cpp`
— don't duplicate the threshold table elsewhere.

**Conventions / durable facts:**
- SNR: all operator-facing knobs, idle meter, OFDM LTS/pilot meter, and rate
  selector use receiver in-band SNR (3 kHz). Rate selection accepts
  IDLE_IN_BAND, OFDM_BROADBAND, and MCDPSK_IN_BAND (`acceptsRateSelectionSNR`);
  the PRIMARY connect-time input is the data-aided MCDPSK_IN_BAND estimator
  (with the OFDM_BROADBAND wire readings, the only sources `ConnectSnrPool::addReading` admits to the
  entry pick). Every estimator has a
  calibration CTest (NoiseFloorCalibration - the idle SNR's noise, INV-NOISE-FLOOR-001 - MCDPSKSnrCalibration,
  OFDMSnrCalibration); the OFDM estimator was recalibrated 2026-07-07 and no consumer
  adds an offset to it: the old-scale `kOfdmLegacyAnchorScaleOffsetDb` (8.70 dB) rode only the
  burst channel observation, whose value nothing read, and was deleted 2026-12-06 (the binding
  now only tells the receiver the OFDM channel has been measured, `noteBurstChannelMeasured`;
  docs/SNR_CALIBRATION_HANDOFF_2026_07_08.md §3).
- AWGN calibration: `SimulatedChannel` AWGN sized from the MC-DPSK chirp preamble's
  (`StreamingEncoder::encodeChirpPreamble()`, `encodePing()` until 2026-12-10) in-band RMS
  `0.3048` — a NOISE-REFERENCING CONVENTION defined over the 50-2950 Hz band, **not** a filter
  in the RX signal path: the RX path has no band filter (the never-applied `rx_filter_` was
  deleted 2026-12-06); only the TX bandpass is applied, when the operator enables it (`ModemEngine::postProcessTx`, INV-TX-FILTER-001). OTASim dial offset: `gui_qso_scenario.sh
  --cfo-hz D` (ALPHA hears −D, BRAVO +D: each radio's own dial, ALPHA +D/2, BRAVO −D/2, since 2026-12-07) via the streaming `FrequencyShiftChannelModel`
  (4097-tap Hilbert pair, chunk-invariant); `WattersonChannel::applyCFO` is block-wise (FFT per
  call) and is NOT used by OTASim. The GUI gate ran with 0 Hz CFO on every link until 2026-11-08.
  A channel that moves: `--snr-profile T:DB,...` (2026-11-11; the signal follows a piecewise-linear dB
  curve over a fixed noise floor, both directions, t = 0 at the first transmitted sample).
  Soundcard clock offset: `--clock-ppm P` (BRAVO's clock P ppm fast; `ClockOffsetChannelModel`,
  windowed-sinc time scaling, chunk-invariant). Until 2026-11-09 both simulated stations shared
  one sample clock.
  Real-station TX levels: `--tx-model hardware` - THE DEFAULT since 2026-11-21 (`--tx-model sim`, the
  old default, normalizes every burst to the same AVERAGE level: no real radio does that, and with
  peak control on it scores the clip's distortion with none of its power gain; gate results before
  2026-11-21 are `sim` unless they say otherwise; under `hardware` the burst PEAK sits 0.7 dB above
  `--snr-db` on the PEP-over-noise-in-3-kHz scale) - (every burst at the same PEAK like the hardware
  path, so OFDM data rides ~1 dB below the MC-DPSK CONNECT — 3-4 dB until 2026-11-10, when the
  unscrambled BURST_HEADER symbol set every burst's peak, INV-FRAME-WHITEN-001) and the radio's
  ALC/PA `--tx-pa SPEC` (`TxPaAlcChannelModel`). The connect-time pick reads the channel SNR, each
  OFDM rung at its own data span's level under the TX peak (INV-SNR-SCALE-001, `phy/core/snr_scale.hpp`);
  no PAPR correction exists (INV-SNR-PAPR-001 and `ULTRA_PAPR_SNR_CORRECTION` were retired and deleted
  2026-12-11, R27). Before blaming a waveform's PAPR, record the TX (`--record`) and find which
  symbol sets the burst's peak.
- Carrier sense (listen-before-talk, `ModemEngine::channelIdleForTx`): one sensor in every mode since
  2026-12-06, `SpectralCarrierSense` (INV-CS-SPECTRAL-001: per-bin CFAR plus a whole-band sum of each
  bin's power over its floor, thresholds from the noise law; hears tone ACKs to ~-10 dB, 16-FSK to -8,
  chirps to -6, OFDM to -4 - a bin alone finds flat OFDM only from ~+9). Its single-frame test
  (`channelActiveForTx`, ~0.1 s release; OFDM from ~-1 dB) holds a group-boundary tone ACK and times the
  peer's VOX release.
  The energy CCA (busy from ~+5 dB, OFDM sessions only) was merged into it and deleted the same day;
  until then MC-DPSK sessions had no carrier sense.
- Per-symbol pilot tracking in `channel_equalizer_pilot.cpp`: LS pilot H per symbol into the Wiener
  interpolation, and a per-symbol common-phase (CPE) correction whose trajectory is the frame's CFO
  measurement (`cpe_cfo.hpp`; the per-symbol residual-CFO tracker, disabled since 2026-02, was deleted
  2026-12-05). Pilot grid sp8 (sp5 at R1/4-R1/3 and 32/64QAM R3/4). The Wiener time
  interpolation is TWO-SIDED since 2026-12-03 (the only path since 2026-12-04, `ULTRA_WIENER_SMOOTHING` deleted): every pilot of a
  frame enters the history before its symbols are equalized (`prefillWienerPilots`), so cells are
  interpolated between pilots, not predicted past the last one (GUI wideband fading +17 %, ITU Poor
  15 dB +35-63 %; 500 Hz Moderate 16QAM FER 42 -> 22 %). Its correlation priors (2026-12-03,
  BUG-WIENER-PRIOR-TOO-NARROW): robust 2 ms / 1 Hz (ITU Poor), 1 ms on a frame whose LTS reads flat or
  Good, 0.1 Hz / 1 ms on a confident Good verdict - a two-path channel tau apart needs a uniform prior
  ~sqrt(3) tau wide (wideband Poor 15 dB 46 -> 88 decoded frames of 100). Each frame's TIME prior comes
  from its own pilots (the only path since 2026-12-04, `ULTRA_WIENER_DOPPLER_EST` deleted): the real part of their complex lag-1
  correlation inverted through Jakes, x2, in [0.1, 1] Hz - a still 500 Hz channel (pilots 373 ms apart)
  keeps its averaging (AWGN 20 64QAM again, 710 -> 800 bps).
- **Recommendation:** OFDM_CHIRP (coherent; the OFDM band has no DQPSK); rate auto - the connect
  pick from `kWideCoherentLadder`, then the receiver's rung commands.
- **OFDM_COX:** REMOVED — enum value `0x00` is reserved (`wire/v2_frame.hpp:38` "0x00
  reserved, never reuse"); it was a Schmidl-Cox experiment never auto-selected and is **not
  selectable**. Its code (S-C preamble generator, `OFDMDemodulator::process()` search, the
  `ofdm_sync.cpp` correlation helpers) was deleted 2026-12-04 (R3): warm-LTS sync never used it,
  `OFDMChirpWaveform::detectDataSync` runs its own S-C-style LTS-pair correlation. **OTFS/MFSK:** reserved enum/wire values only — no
  production implementation; do not advertise or negotiate. `ModeCapabilities::ALL` =
  MC_DPSK/OFDM_CHIRP/OFDM_NARROW (a capability bitmap, not the auto ladder; OFDM_COX is NOT in it).
- FFT: PocketFFT vendored in `thirdparty/pocketfft/` (header-only, BSD-3, no runtime dep).

---

## Important Rules

- **Operate under the multi-perspective stack at all times.** Every technical
  answer, design decision, code review, and Codex brief must be written from the
  *combined and mandatory* standpoint of:

  1. **PHY theorist** (primary) — PhD-level HF modem researcher: channel coding,
     OFDM/MC-DPSK theory, ARQ, channel estimation under fading, calibrated LLRs
     under a documented noise model, per-carrier SNR with documented reference,
     explicit channel-reciprocity assumptions, information-theoretic limits.
  2. **Real-time DSP systems engineer** (mandatory secondary) — fixed/floating
     numerics, FFT/PLL/AGC/equalizer pipelines, buffer management, multi-threaded
     audio paths, lifecycle/state-machine correctness, resource cleanup across
     session boundaries, profiling and hot-path discipline.
  3. **Veteran HF operator** (mandatory tertiary) — ALC/audio gain staging on real
     radios, antenna mismatch, QSB/QRM, multipath QSO behavior, tolerable vs
     unacceptable failures in a shift, defaults/UX at 2 AM in a noisy shack.
  4. **First-principles physics escape hatch** — when the three disagree, fall back
     to physics/information-theory and let the model arbitrate.

  **Hard physical constraints (category-error guards — check EVERY
  design/throughput/timing claim against these; violating one means impossible on a
  real radio, not merely suboptimal):**
  - **Half-duplex:** one channel, one frequency; no TX+RX at once. The sender must
    stop transmitting (T/R turnaround) and go to RX to hear the ACK — you CANNOT
    pipeline data across the ACK gap like full-duplex TCP. The ACK gap is the other
    station's turn, not reclaimable sender airtime. Efficiency comes from fewer
    turnarounds (longer bursts, coalesced ACKs) and lower per-turnaround overhead
    (~15-30 ms T/R, lean ACK), NOT continuous transmission.
  - **PA duty cycle / thermal:** a real PA (esp. 100 W finals) can't key down
    continuously — it derates. The rig must catch air between transmissions; data
    modes are duty-bounded. Any throughput depending on ~100% duty / near-continuous
    key-down is a HARDWARE-IMPOSSIBLE CHEAT — reject it. State the duty ceiling and
    keep mandatory cooling/turnaround gaps.
  - **Information-theoretic ceiling:** cannot exceed Shannon capacity for the SNR,
    nor a rung's raw bit-rate (modulation_bits × baud × code_rate × data_carriers).
    A claim above the rung ceiling or capacity is a BUG — state the ceiling before
    optimizing toward it.
  - **Time-varying channel → stale CSI:** Doppler sets coherence TIME (how long an
    estimate/burst stays valid); delay spread sets coherence BANDWIDTH (pilot
    spacing, CP length). You always equalize with a past estimate.
  - **Fading loss is irreducible:** deep nulls destroy frames regardless of estimator
    quality → ARQ is mandatory; "zero retx on fading" is unphysical. Diversity/FEC/
    interleaving reduce it; nothing eliminates it.
  - **No shared timebase:** the two rigs' sample clocks are not locked (ppm drift)
    and carry dial CFO/drift — never assume perfect timing or frequency lock.

  All three mandatory perspectives apply to *every* non-trivial change. Heuristic /
  "tweak the threshold" patches are tolerated only as **labeled prototypes**; the
  principled equivalent (justified under all three lenses) must replace them before
  merge. This is NOT license to thrash — every change still passes the proof gate
  (multi-seed, whole-matrix, no regression, faithful clock); losers get reverted.

- **Codex under the same stack.** Every brief (`/tmp/<topic>_findings.md` +
  `/tmp/codex_<topic>_prompt.txt`) and `codex review --uncommitted` must restate the
  four-tier stack verbatim at the top (every round including resumes) and instruct
  Codex to reject heuristic patches lacking a principled justification under all
  three mandatory lenses. Run reasoning summaries visible
  (`-c model_reasoning_summary="detailed"`).

- **Nothing is assumed correct.** Do not assume any existing code, comment, doc,
  constant, default, prior "fix", or test expectation is correct from any
  perspective. ~6 months of AI iteration has stale comments, compensating band-aids,
  and silent breakage (Watterson was amplitude-only for months; a "no 4-cycles"
  comment was false; the LLR σ² was pinned). Follow the evidence to the real root
  cause and fix THAT, not a symptom. Treat comments/docs/constants as claims to
  verify. Still passes the proof gate — fearless analysis, *proven* changes.

- **Default workflow: Claude leads implementation; Codex is the independent reviewer
  + parallel runner — NOT the primary author of judgment-heavy fixes.** When Claude
  has full context on a precise PHY/DSP/protocol/channel-est/ARQ change, Claude
  implements it directly and verifies on the multi-seed GUI itself. Use Codex for
  (1) independent review of Claude's diff (under the four-tier stack — this satisfies
  the mandated PHY/control-plane counter-check via review, not authorship) and
  (2) well-scoped long-running parallel work. Claude always independently verifies on
  the multi-seed GUI before anything counts.

- **No guessing.** If you don't know, say "I don't know" or "I need to verify X."
  Read the code, run the test, or ask. Short, direct answers — length is not quality.

- **Never name competing products** (use "industry leaders" / "commercial HF
  modems" / "existing systems").

- **MANDATORY: document ALL fixes/changes in `docs/CHANGELOG.md`** (what broke, what
  changed, how fixed, test verification). Track bugs in `docs/KNOWN_BUGS.md` with a
  unique ID (BUG-XXX); move them to `docs/KNOWN_BUGS_FIXED.md` (newest at the top) when fixed.
  CHANGELOG entries before 2026-11 are in `docs/archive/CHANGELOG_2026_01_TO_08.md`. Read `docs/INVARIANTS.md`
  before changing critical code. Follow `docs/QUALITY_STRATEGY.md` for Tier 0/1
  changes (no fake coverage).

- **MANDATORY: keep `docs/MODEM_INFRASTRUCTURE_MAP.md` LIVE.** It is the single
  authoritative, file:line-verified map of every modem stage / env-knob / waveform,
  classified 🟢 ACTIVE / 🟡 EXPERIMENTAL / 🟠 LEGACY-FORCED / 🔴 DEAD — and it is THE
  reference for the alpha-release code cleanup (decide nothing about deletion without
  it). Whenever you add/remove/rename a stage, flip an env-knob default, change a
  classification, kill a dead path, or land a new env knob, **update the map in the
  SAME change** (file:line accurate), plus its §7 cleanup register and §8 stale-doc
  list. A wrong 🟢/🔴 here causes a wrong deletion later, so an out-of-date map is a
  bug. If you ever find the map disagrees with the code, fix the MAP first, then
  proceed. When you fix a stale fact, also correct CLAUDE.md / MEMORY.md to match.

- **MANDATORY: log decided-dead code in `docs/REMOVAL_BACKLOG.md`** (the demolition
  list). The moment a model/feature/experiment is decided-dead (superseded, failed,
  abandoned), add it there with **scope** (what to delete) and **KEEP** (the anti-footgun
  — what must NOT be over-cut). The map's §7 covers all cleanup (incl. consolidate/rename);
  REMOVAL_BACKLOG is the focused *deletion* tracker. Burst transport is THE OFDM-wideband
  file method — the legacy windowed-file routing + `ULTRA_BURST_TRANSPORT` opt-out are
  gone (opt-out removed 2026-06-02, `use_burst_transport_` inlined 2026-11-29; R1/R1b), but **burst is itself selective-repeat** and `SelectiveRepeatARQ`
  still serves MC-DPSK/narrow/control — never frame this as "remove SR-ARQ".

- **Local quality gate before committing critical code:**
  `cmake --build build -j4 && ctest --test-dir build --output-on-failure -j4 && ./tests/regression_matrix.sh --quick && ./scripts/coverage_report.sh`

---

## SIMULATOR FIDELITY — Non-Negotiable

The GUI sim path (`gui_qso_scenario.sh`), OTASim, and the channel models exist to
test the modem **AS IF WE WERE A RADIO**. Every change must survive: *"would a real
radio behave this way?"* (The retired `cli_simulator` was the cautionary tale — a
divergent harness that drifted from the production PHY and produced misleading passes.)
When fidelity breaks, every protocol fix ships with a hidden "works in simulator,
unvalidated on hardware" caveat.

1. **Review two layers:** code-level (implementation that doesn't reflect HF physics
   — fixed turnaround delays, magic timing constants, immediate-fire without carrier
   sense, hardcoded noise thresholds) AND simulator-fidelity (where the simulator
   diverges — push-vs-pull audio, missing ALC/AGC/PA modeling, channel-model gaps,
   modem-time vs wall-clock state machines).
2. **Before every architectural change**, ask "is this how a real radio does it?"
   Reject *"the simulator does it differently because it's a simulator."* That's the
   failure mode.
3. **Re-review fidelity when** a new module is added (channel/audio/state machine),
   hardware reveals unpredicted behavior, a fix ships with a simulator-artifact
   caveat, or before any major simulator audio-chain refactor.
4. **Real-radio reference points (verify, don't invent):** soundcard pull-based
   callbacks on the hardware clock with bounded ~50-200 ms buffers; T/R relay 5-30 ms
   (IC-7300 ~15, FT-891 ~20); HF channel models per ITU-R F.1487 / CCIR 549; Hamlib
   CAT latency 100-500 ms; AGC settling, ALC peak compression, PA saturation are real
   physics to model, not idealize away.
5. **A test that passes in simulator but fails on hardware = simulator bug.** Fix the
   simulator, not the test. Document any fidelity gap the simulator can't yet model.
6. **The receiver reads no absolute level (INV-RX-LEVEL-001).** A station hears its peer at
   whatever level its operator set (AF gain, USB audio level, sound-card gain); until
   2026-11-10 every simulated station heard its peer at exactly the peer's TX level, which hid
   fixed-level receive gates in nine places (a -30 dB input connected and moved no data; -40 dB never
   connected, BUG-RX-ABSOLUTE-LEVEL). Every receive decision is a ratio or relative to measured
   noise; the only absolute test is digital silence. Any receive-path change passes
   `gui_qso_scenario.sh --rx-gain-db G` at -40, 0 and +10 dB.
7. **Every simulated station is a half-duplex radio** (2026-11-11): OTASim blanks a station's receive
   while its own transmitter is keyed - read from its transmitted audio: 150 ms lead-in before the
   first non-zero sample, 50 ms tail + 20 ms T/R recovery after the last (`--full-duplex` turns it
   off for A/B). From 2026-05-30 until then a keyed GUI station still heard its peer - a sender could
   act on an ACK sent into its own burst, which no rig can do.
8. **VOX-keyed radios** (2026-11-30): `--vox ATTACK_MS:HANG_MS` on both gate scripts (OTASim
   `--lobby-vox-attack-ms/--lobby-vox-hang-ms`). The first ATTACK_MS of a transmission after silence
   never reaches the air, and the transmitter stays keyed (receive deaf) HANG_MS after its last audio.
   Until then every station keyed instantly and released ~70 ms after its audio, which hid that every
   reply landed inside a VOX radio's hang (500 ms VOX: file transfers failed). The stations are told
   the VOX delay (`--vox-delay-ms`) unless `--vox-unannounced` (the pre-fix A/B arm); INV-TX-RELEASE-001.
9. **Every sender->receiver pair is its own path** (2026-12-07): OTASim gives each pair its own fading
   realisation, dial offset (dial(i) - dial(j), `--lobby-dial-hz`) and clock offset; a receiver adds its
   noise floor once. Until then CFO, clock and fading were per RECEIVER (exact for two stations only): a
   third station heard both ends at one offset through one fade. `gui_qso_scenario.sh --monitor-listener`
   adds a listen-only third station (`tools/monitor_qso_gate.sh` scores the monitor on it); two-station
   runs hear bit for bit what they heard before (CTest `SessionPaths`).

---

## Essential Documentation

**Priority 1 (read first):** `docs/PROJECT_GOALS.md` · `docs/QUALITY_STRATEGY.md` · `docs/QUALITY_AUDIT.md` · `docs/KNOWN_BUGS.md` · `docs/INVARIANTS.md` · `docs/ALPHA_RELEASE_GATE.md` · `docs/CHANGELOG.md` · `docs/MODEM_INFRASTRUCTURE_MAP.md` (**live** stage/knob/waveform map — current valid infra; keep it current per the MANDATORY rule above) · `docs/REMOVAL_BACKLOG.md` (the demolition list — decided-dead code/features/experiments slated for deletion)

**Priority 2 (per subsystem):** `docs/CFO_CORRECTION_FLOW.md` (**CRITICAL** — 4-stage CFO, fading fix, feedback loop) · `docs/PROTOCOL_V2.md` · `docs/GUI_ARCHITECTURE.md` · `docs/AUDIO_SYSTEM.md` · `docs/CONFIGURATION_SYSTEM.md` · `docs/BUILD_SYSTEM.md` · `docs/ADAPTIVITY_AUDIT_2026_05_29.md` (subsystem adaptivity register)

**Priority 2.5 (measured truth — read before theorising):** `docs/FADING_ANCHOR_MEASUREMENT_2026_07_26.md` — per-rung FER on ITU Good (= MPG). **(Its "3000 bps is a channel limit" verdict is SUPERSEDED for the current PHY:** `docs/LATENT_ANCHOR_MEASUREMENT_2026_11_08.md` measures 16QAM R2/3 at ~3.3 kbps (frame model) @24 dB Good after the measured-noise LLRs + CFO fixes, and the GUI gate reached 2660 bps @AWGN20 / 2154 mean @Good20 with `ULTRA_LATENT_ANCHORS=measured` (the only anchor set since 2026-12-04, 64ec7c9d, knob deleted) — the rate controller, not the channel, was the gate.) Also: 8PSK R3/4's demanded fading validation was RUN and FAILED (38.9% FER @24 dB — keep it disabled), and 16QAM R2/3's Good anchor of 20.0 measures **51.4% FER** — that one wrong anchor is the mechanism behind the crater/churn behaviour. Reproduce: `tools/sweep_fading_anchors.sh`.

**Priority 2.5 (rate selection truth, 2026-11-09):** `docs/EVM_RATE_SELECTION_2026_11_08.md` — a burst frame
decodes iff its decision-directed EVM SNR clears a per-rung threshold that is the SAME on ITU Good and Moderate
(0.1-0.3 dB); channel-SNR thresholds differ 2-4 dB between classes. Rate logic that needs a channel class is in the
wrong domain. The speed stack (structure acquisition, measured anchors, turbo, EVM climb, measured
entry floors) is the only path since 2026-12-04: the `ULTRA_FAST` umbrella and its `=0` baseline were
deleted (R19, operator decision to drop the rig-A/B baselines).

**Priority 2.5 (decision constants, 2026-12-11):** `docs/DECISION_CONSTANTS_REGISTER.md` — every number that
turns a measurement into a decision, tagged CERT / derived / decoding-scale / policy / suspect / hand-set / fitted,
with the re-measurement order. Read it before trusting or tuning a threshold; update its row when you change one.

**Priority 2.5 (hardware truth):** `docs/ANALOG_CHAIN_VERIFIED_2026_07_26.md` — the Pi5→IONOS→Mac
analog chain MEASURED CLEAN (tilt 0.7 dB, SNDR 30.7 dB = 0.36 dB at dial 20, PAPR 9.7 dB normal).
**Read this before blaming hardware for an SNR shortfall** — it exists because 5.3 dB was once
attributed to hardware by subtraction, wrongly. Re-runnable via `tools/measure_analog_path.py`.

**Priority 3 (reference):** `docs/ADDING_NEW_WAVEFORM.md` · `docs/GIT_WORKFLOW.md` · `docs/PERFORMANCE_HISTORY.md` (floor/calibration archive) · `docs/README.md`

---

## Quick Reference

```bash
# Build
mkdir build && cd build && cmake .. && make -j4

# GUI
./ultra_gui            # normal
./ultra_gui -sim       # developer mode with virtual station
./ultra_gui -sim -rec  # with audio recording

# CLI
./ultra ptx connect -s MYCALL -d THEIRCALL | aplay -f FLOAT_LE -r 48000  # CONNECT
./ultra ptx "Hello" -s MYCALL -d THEIRCALL -m 16qam -r r3_4 -o msg.wav  # DATA as a session sends it
./ultra prx recording.wav          # decode every frame: MC-DPSK + every OFDM rung + the monitor station (a session's OFDM DATA), any WAV rate
# ptx/prx run ModemEngine (joinConnectedSession), the GUI's modem path; CTest CliLoopback
```

| Tool | Purpose | Example |
|------|---------|---------|
| `tools/gui_qso_scenario.sh` | **PRIMARY** full protocol + **faithful fade/throughput gate** (two real GUI stations) | `tools/gui_qso_scenario.sh --channel good --snr-db 20 --seed 42 --file-kb 21 --out /tmp/X` |
| `measure_ack_fer` | ACK/FER measurement (real StreamingEncoder/Decoder) | `./build/measure_ack_fer ...` |
| `tests/regression_matrix.sh` | CTest wrapper | `./tests/regression_matrix.sh --quick` |
| `tools/measure_analog_path.py` | **Measure the ANALOG path** (band tilt / distortion / SNDR) — settles hardware-vs-software SNR questions with data instead of subtraction | `tools/measure_analog_path.py generate --peak 0.38` then `... analyze --rx cap.f32 --sim-snr-db 40` |

---

## Architecture Overview

```
src/gui/modem/   ModemEngine — TX/RX audio processing
src/ofdm/        OFDM modulator/demodulator/equalizer
src/psk/         Multi-carrier DPSK (the single-carrier module was deleted 2026-12-04, 9201193b)
src/fec/         LDPC encoder/decoder
src/protocol/    Protocol v2 (CONNECT/DATA/DISCONNECT), waveform selection
src/sync/        ChirpSync, CFO/SCO trackers, SyncController
src/waveform/    IWaveform interface + implementations
tools/           gui_qso_scenario.sh (faithful gate), measure_ack_fer, ota_simulator
```
Key files: `src/sync/chirp_sync.hpp` (dual-chirp detect + CFO), `src/gui/modem/modem_rx_decode.cpp` (RX decode), `src/psk/multi_carrier_dpsk.hpp` (MC-DPSK), `src/ofdm/channel_equalizer_pilot.cpp` + `channel_equalizer_equalize.cpp` (pilot tracking + Wiener interpolation + equalization; the DD tracker was deleted 2026-12-04, 3d681d3b).

## Key Specifications

**CORRECTED 2026-07-29** — the old table listed "Standard = FFT 512 / 30 carriers" as
though it were the shipped wideband geometry. It is not. Both GUI construction sites
(`modem_engine.cpp:26`, `app.cpp:435`) use `presets::balanced()`, which inherits the
**1024 / 59** defaults (`types.hpp:302-303`). The `OFDMChirpWaveform` default constructor (reached via
`WaveformFactory::create(OFDM_CHIRP)` when `StreamingDecoder::setMode` switches into OFDM, before
ModemEngine's session config arrives through `setConnectedOFDMMode`) builds `presets::balanced()` too
since 2026-12-05; until then it was a 512/30 geometry no session ran. Both presets are coherent QPSK
(they said DQPSK until 2026-12-05; the waveform ran QPSK). Pinned by CTest `OFDMCarrierOrdering`.

| Parameter | Wideband (production) | Narrowband (OFDM_NARROW) |
|-----------|----------------------|--------------------------|
| Sample rate | 48 kHz | 48 kHz |
| Center freq | 1500 Hz | 1500 Hz |
| FFT size | **1024** | 2048 |
| Carriers | **59** | 21 |
| Carrier spacing | 46.875 Hz | 23.4375 Hz |
| Occupied band | 140.625 – 2906.25 Hz | 1265.625 – 1757.8125 Hz |
| Occupied FFT bins | 1–30, 995–1023 | 1–11, 2038–2047 |
| Max throughput | ~5.1 kbps GUI gate (32QAM R2/3, AWGN 20-25 dB, 2026-11-10; raw 7.1 kbps) | ~950 bps GUI gate (24 KB, AWGN 20, 32QAM R2/3, 2026-12-03; ~1090 steady state) |

**Carrier ordering contract** (`src/ofdm/pilot_pattern.hpp`, CTest `OFDMCarrierOrdering`):
carriers run `k = -floor(Nc/2) … +ceil(Nc/2)` **skipping k = 0** (DC is never occupied);
`fft_idx = (k + fft_size) % fft_size`, so LOGICAL index is monotonic in frequency but FFT
BIN NUMBER is not; `f = center_freq + k·fs/fft_size` via `carrierFrequencyHz()`. Odd carrier
count means one more carrier above DC than below (29/30), so the band is **not** centred on
1500 Hz — its midpoint is half a bin above.

## Waveform Summary

| Mode | Sync | In-band floor | Max bps | CFO | Fading |
|------|------|---------------|---------|-----|--------|
| MC-DPSK | dual chirp | -12 dB AWGN (16-FSK R1/4) | ~90 (DQPSK, GUI) | ±100 Hz (`sync/cfo_acquisition.hpp`; a step beyond 4.8 Hz followed, INV-CFO-007) | Good |
| OFDM_NARROW | NB chirp + LTS (chirpless warm bursts) | -3 dB AWGN | ~950 (32QAM R2/3) | ±50 Hz (500 Hz IF filter) | Good (R1/4) |
| OFDM_CHIRP R1/4 | dual chirp at connect, structure-acquired descriptors, warm LTS data | ~3 dB AWGN / ~5 dB Good (GUI 2026-11-13) | 5.1 k (32QAM R2/3) | ±100 Hz | Good, Moderate, Poor at 15 dB |

(OFDM_COX removed — enum `0x00` reserved; was Schmidl-Cox, never auto-selected; its S-C code was deleted 2026-12-04, R3.)

Selection (connect pick, then the waveform follow): below the class floor (AWGN 0.5 / fading 0.5 / Moderate 11.5 dB on the channel SNR, `ofdmChannelFloorDb`) → MC-DPSK; at or above → OFDM_CHIRP; ITU Poor is classified Good (the fading index cannot separate them) and runs OFDM at 15 dB; OFDM_NARROW for narrowband-detected paths. OFDM_COX removed (enum 0x00 reserved); OTFS/MFSK reserved only.

## Known Limitations
1. OFDM_COX removed from the protocol enum (0x00 reserved); its Schmidl-Cox code was deleted 2026-12-04 (R3).
2. ITU Poor (2 ms delay, 1 Hz Doppler): no class of its own - the fading index reads it as Good. At 15 dB OFDM QPSK R1/2 holds (GUI 2026-11-13, 10/10 runs, 390-400 bps median); Poor below 15 dB is not measured. (Was "OFDM fails on Poor - use MC-DPSK", from before the current PHY.)
3. MC-DPSK floor in-band -12 dB AWGN / -8 dB ITU Good on 16-FSK R1/4 (GUI gate, peak-limited TX, 2026-11-22; see the floors table). ITU Good below -8 is not measured.
4. File transfer: DATA_START/DATA_END not fully implemented.

## Protocol v2 Flow
CONNECT/CONNECT_ACK (DPSK; PING/PONG removed 2026-12-10) → MODE_CHANGE/ACK (SNR-negotiated) → DATA/ACK (negotiated waveform) → DISCONNECT/ACK. Full frame formats: `docs/PROTOCOL_V2.md`.

---

## Development Workflow

**Before:** read `docs/PROJECT_GOALS.md` (align with mission), `docs/INVARIANTS.md` (subsystem you touch), `docs/KNOWN_BUGS.md` (related issues).

**After:** run `ctest --test-dir build --output-on-failure -j4` for unit/regression, and
`tools/gui_qso_scenario.sh ... 2>&1 | tee /tmp/test_output.log` (the faithful gate) for any
fade/throughput/full-protocol claim; update `docs/CHANGELOG.md` (fix), `docs/KNOWN_BUGS.md`
(new bug), `docs/MODEM_INFRASTRUCTURE_MAP.md` if you touched any stage/env-knob/waveform/
classification (MANDATORY — keep the map live), and `docs/QUALITY_AUDIT.md` if state changed materially.

**Commit message:** imperative summary line; what + why bullets; `Fixes: BUG-XXX` when applicable.
