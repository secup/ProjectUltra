# Performance & Calibration History (archive)

Moved out of `CLAUDE.md` on 2026-05-29 to keep the project instructions lean.
This file is a **measurement log / archaeology** — point of truth for *current*
floors is the compact table in `CLAUDE.md` plus the live docs it references
(`docs/KNOWN_BUGS.md`, `docs/CHANGELOG.md`, `docs/ACK_FRAME_FER_BASELINE_2026_05_20.md`,
`docs/WARM_SYNC_LTS_VERIFICATION_2026_05_20.md`). Single-seed and pre-audit
entries are floor *locators*, not statistical floors.

> **Note 2026-12-05:** the tools and paths these entries name are mostly gone - `cli_simulator`
> and `DecodeBenchReplay` (2026-05-30), the `OTASimulatorTwoEndpointMCDPSKLowSNR` fixture, the
> differential OFDM modes and their two-pass demap (OFDM is coherent-only since 2026-05-31), the
> Mac↔Pi5 rig (2026-05-30). `selectOFDMCodeRate()` is no longer where rates are "locked": it is the
> rate half of the CONNECT-time pick (`selectCoherentOFDM` over `kWideCoherentLadder`); in a
> session the receiver commands the rung. The numbers stay as dated history of the PHY they
> measured; current floors are in CLAUDE.md.

---

## Benchmark: main a51a65ee against v0.6.4.5-pre-alpha (GUI gate, 2026-12-04)

Same gate script (`tools/gui_qso_scenario.sh`, peak-limited TX, 7.3 Hz CFO off by default), one seed per
cell unless noted; wideband 16 KB, 500 Hz 8 KB behind a 1250-1750 Hz IF filter. Goodput bps
(CONNECTED -> transfer end), connect = auto-connect -> CONNECTED.

| Cell | v0.6.4.5 | a51a65ee | ACK timeouts |
|------|----------|----------|--------------|
| Wideband AWGN 3 | 110 | **670** | 166 -> 8 |
| Wideband AWGN 10 / 20 | 1830 / 3560 | 1900 / 3770 | 0 |
| Wideband Good 5 (seeds 42 / 43 / 44) | 150 / 180 / FAIL (no file in 1500 s) | 110 / **740** / **390** | 110 / 71 / 20 -> 17 / 0 / 36 (seed 42: the session crossed to MC-DPSK after an early fade) |
| Wideband Good 10 / 20 | 970 / 2260 | **1330** / 2220 | 0 |
| Wideband Moderate 15 / 20 | 1280 / 2020 | **1620 / 2240** | 0 |
| Wideband Poor 15 | 270 | **1140** | 36 -> 0 |
| 500 Hz AWGN 15 / 20 | 360 / 390 | **700 / 790** | 0 |
| 500 Hz Good 15 | 240 | **480** | 14 -> 0 |
| 500 Hz Moderate 20 | 330 | 350 | 0 -> 4 |

Wideband connect 17.0 -> 14.5 s wherever the PING arrives clear of the noise (AWGN 20, Good 20,
Moderate 15/20, Poor 15); 500 Hz connect 25 s unchanged. What moved it (CHANGELOG 2026-12-03/04):
two-sided Wiener smoothing, the ITU-matched robust priors with per-frame delay and Doppler priors, the
500 Hz steady-channel dense rungs and descriptor-less bursts (with within-frame steadiness), chirp-less
500 Hz bursts, the climb tail-hold fix, the in-band PING silence test.

## Ladder rework — confirmed efficient rungs (2026-05-30, IN PROGRESS)

Re-establishing the auto rate ladder under the **NEW architecture: burst transport default
+ long LDPC (Z=81, n=1944)**. The old entry floors (10/12/14/18 dB) and per-rate floors
**predate** this and need re-measurement on `gui_qso_scenario.sh` (the trusted gate). This
table accumulates `(channel, in-band SNR) → the rung that is both *covered* and *most
efficient*` — densest modulation/rate whose resend+timeout rate stays low (best goodput),
not merely "decodable".

| Channel | In-band SNR | Efficient rung | Confidence | Notes |
|---------|-------------|----------------|------------|-------|
| AWGN | 20 dB | **QPSK (coherent 4PSK) R3/4** | covered = sure; most-efficient = observed | lowest resends at this SNR; multi-seed lock pending |
| Good fading | 20 dB | **QPSK (coherent 4PSK) R3/4** | covered = sure; most-efficient = observed | same as AWGN @20 — fading absorbed at this SNR; multi-seed lock pending |

**Path decision (2026-05-30):** committing to the **COHERENT** OFDM data path (coherent
QPSK / QAM8 / QAM16 with pilot+LTS channel estimation) — not differential DPSK — as the
efficient family going forward. Floor probes use coherent mods (`ULTRA_FORCE_DATA_MOD=QPSK`).

### ⚠ KEY FINDING (2026-05-31): the burst-group **acquisition** floor is HIGHER than the PHY floor

Forced low-SNR floor probes (`ULTRA_FORCE_WAVEFORM=OFDM_CHIRP ULTRA_FORCE_DATA_MOD=… R1_4`,
seed 42, 10 KB, `gui_qso_scenario.sh`) on **DQPSK R1/4**:

| Channel | SNR | **Burst** (default) | **Legacy SR-ARQ** (`ULTRA_BURST_TRANSPORT=0`) |
|---------|-----|---------------------|----------------------------------------------|
| AWGN | 10 dB | **FAIL** — group never acquired (BRAVO 4 CW = handshake only; cursor frozen 480/10240; max-retries) | **PASS** — file CRC-OK, 210 bps, 50 retx, **776 data CW OK / 12 fail (~1.5% FER)** |
| Good | 10 dB | FAIL (acquisition) | not yet run |

**What this means:**
- The PHY *decodes* DQPSK R1/4 fine at 10 dB AWGN (776 CW, ~1.5% FER — matches the documented
  "10 dB AWGN" floor, which was a **known-position FER** measurement, *not* end-to-end).
- **Burst transport can't ACQUIRE at SNR 10.** Legacy acquires **per-frame** (every frame
  self-syncs; grinds through with retries); burst acquires **per-group** (one group-start anchor
  for 6 frames) and that single anchor isn't robust at low SNR — one miss loses the whole group.
- → **Making burst the default RAISED the low-SNR reach floor.** Burst is the high-SNR efficiency
  play; it currently sacrifices the low-SNR reach legacy still has. This **vindicates keeping the
  legacy fallback** (REMOVAL_BACKLOG R1 stays BLOCKED — removing it would have lost AWGN@10).
- **Coherent QPSK R1/4 at Good@10 also fails** (acquisition + no-channel-estimate-at-low-SNR);
  differential is the right low-SNR mod, but the *transport acquisition* is the wall, not the mod.

**Fix targets (next):** harden burst group-start acquisition at low SNR (repeated/stronger group
anchors, or per-frame re-anchor *inside* the group so a missed anchor isn't fatal); OR auto-fall
back to legacy/per-frame acquisition below an SNR threshold. Tooling added this session:
`ULTRA_FORCE_WAVEFORM` (pin the negotiated waveform below its auto entry-SNR) + a harness
watchdog fix (don't false-abort forced-rung probes).

**Next to fill in:** legacy floor sweep (where does per-frame acquisition give out — 8/6 dB AWGN?);
multi-seed lock of the SNR-20 coherent rungs; the SNR *boundaries* where coherent QPSK R3/4 steps
down R1/2 → R1/4; whether QAM8/QAM16 wins **above** 20 dB; Moderate / Poor. Folds into
`selectOFDMCodeRate()` + the `connection_policy.hpp` entry floors once locked.

---

## Hardware Mac↔Pi5 rig — calibration run logs (2026-04-29)

Calibrated raw captures:
- `/tmp/ultra_audio_path_20260429_220218/pi_to_mac_capture.wav`
- `/tmp/ultra_audio_path_20260429_220218/mac_to_pi_capture.wav`

Post-calibration modem sweep:
- Good injected, 1 KB, R1/2, SNR 20/15/12: pass, `0` retx (`/tmp/ultra_hw_20260429_220250`, `_220341`, `_220445`)
- Moderate injected, 1 KB, R1/2, SNR 20/15/12: pass with `4/7/8` retx (`_220538`, `_220717`, `_220828`)
- Moderate injected, 1 KB, R1/4, SNR 15/12: pass with `8/8` retx (`_221117`, `_221240`)
- Good injected, 5 KB, R1/2, SNR 15: pass with `13` timeout retx (`_221423`)

Post ACK/control robustness patch:
- AWGN 1 KB R1/2 SNR15: pass 0 retx (`_222350`); Good 1 KB R1/2 SNR15: pass 0 retx (`_222920`)
- Moderate 1 KB R1/2 SNR15: pass 0 retx (`_223017`); Moderate 1 KB R1/4 SNR15: pass 0 retx (`_223253`)
- Moderate 1 KB R1/2 SNR12: pass 7 retx (`_223113`); Moderate 1 KB R1/4 SNR12: pass 5 retx (`_223754`)
- Good 5 KB R1/2 SNR15: pass 4 retx (`_223926`)

Corrected two-sided Pi/Mac rebuild:
- Good 1 KB R1/2 SNR15: pass 0 retx (`_224520`); Moderate 1 KB R1/2 SNR15: pass 0 retx (`_224612`)
- Good 5 KB R1/2 SNR15: pass 4 timeout retx (`_224658`); BRAVO failed the original seq32-35 burst (`CW[0..3]: FAIL`) and decoded the retransmissions → data-side loss, not ACK/control loss.

Final ACK/control + burst/data-acquisition:
- AWGN 1 KB R1/2 SNR15: pass 0 retx (`_230135`); Good 5 KB R1/2 SNR15: pass 0 retx (`_225150`)
- Moderate 5 KB R1/2 SNR15: pass 0 retx (`_225916`); Moderate 1 KB R1/2 SNR12: pass 0 retx (`_225822`)

Interpretation of the 2026-04-29 robustness work:
- ACK/control decode healthy in AWGN, Good SNR15, Moderate SNR15, SNR12 Moderate canary: cumulative ACKs repeat when profile ACK diversity is on, and the 1-CW control LLR gate admits real fading ACKs down to `|LLR|_avg ≈ 1.5`.
- The 5 KB Good residual was a burst-interleaver RX bug, not LDPC weakness: a physical block at `RMS=0.0390` was below the old hard `0.0400` gate, aborting the whole 4-frame group. Decoder now demodulates weak blocks down to `0.015` and only inserts zero-LLR erasures below that.
- The SNR12 Moderate tail retry was a data-acquisition gate issue: real tail DATA can arrive at `corr ≈ 0.52-0.56`, `|LLR|_avg ≈ 1.7`. Connected DQPSK data sync + 4-CW escalation now admit those while false-lock/near-zero gates still reject noise.

---

## Floor table (post-2026-05-20 warm-sync LTS) — full version

| Mode | Channel | In-band SNR floor | Confidence |
|------|---------|-----|---------------------|
| MC-DPSK R1/4 | AWGN | **5 dB** | 3/3 seeds cli_simulator + OTASim fixture `OTASimulatorTwoEndpointMCDPSKLowSNR` |
| MC-DPSK R1/4 | Moderate fading | 19.6 | pre-audit, not re-measured |
| OFDM_CHIRP R1/4 | AWGN | **10 dB** | warm-sync LTS FER: 4.875% @10 (n=800), 0.167% @12 (n=600), 0% @14-20 |
| OFDM_CHIRP R1/4 | Good fading | **15 dB** | historical: 3/3 seeds cli_simulator + DecodeBenchReplay fixture — **both retired**; re-establish on `gui_qso_scenario.sh` during the ladder rework |
| OFDM_CHIRP R1/4 | Moderate fading | **15 dB** | 1-seed OTASim (Mod ≈ Good at this rate — FEC absorbs the difference) |
| OFDM_CHIRP R1/2 | AWGN | **14 dB** | 1-seed OTASim (boundary, ~40 retx but ARQ recovers) |
| OFDM_CHIRP R1/2 | Good fading | **14 dB** | 1-seed OTASim |
| OFDM_CHIRP R1/2 | Moderate fading | **18-22 dB** (unrefined) | 1-seed OTASim — 22 passes, 18 fails; 19/20/21 bisect pending |
| OFDM_NARROW R1/4 | AWGN / Good | 17.6 / 17.6 | pre-audit |

### What these floors measure (read before quoting)

The QSO floor and the raw-frame floor are separately documented. The
`cli_simulator`/OTASim floor measures a full session: PING/PONG/CONNECT with
**full chirp+LTS preamble**, then post-handshake data with **light preamble
(LTS-only)** and selective-repeat ARQ. The `warm_sync_light` FER harness measures
the raw connected-mode light frame after a full OFDM chirp+LTS anchor seeded warm
timing state.

`docs/ACK_FRAME_FER_BASELINE_2026_05_20.md` (24 cells × 600 frames AWGN, isolated):
- 4-CW data, **light preamble**: 100% FER @8/10/12, 31% @14, ~0% @≥16
- 1-CW ACK, **light preamble**: 100% FER @8/10/12, 29% @14, ~0% @≥16
- 1-CW ACK, **full chirp+LTS preamble**: 0.3% @12, 3.8% @10, 68% @8

Cold light-preamble frames were 100% FER at 8/10/12 dB because the LTS-only
detector searched a 200 ms window at 0.52 acceptance. In the connected warm-sync
regime the RX first decodes a full chirp+LTS anchor, then narrows the expected LTS
window by frame-arrival timing and lowers the threshold by the matching
false-positive window reduction. Verified raw connected ACK light FER: 4.875% @10,
0.167% @12, 0% @14-20 dB (`docs/WARM_SYNC_LTS_VERIFICATION_2026_05_20.md`).

Sweep methodology (2026-05-19): `cli_simulator --ota-host 127.0.0.1:50051
--ota-alpha-token admin_tok --ota-bravo-token bravo_tok` against the OTASim
server, walking SNR down to a `TEST FAILED` cell.

### Floor moves from the 2026-05-19 audit + 2026-05-20 warm-sync LTS work

- MC-DPSK R1/4 AWGN: 18 → **5 dB**; OFDM R1/4 AWGN: 18 → **10 dB**
- OFDM R1/4 Good: 18 → **15 dB** (was locked in DecodeBenchReplay — now retired, re-establish on GUI gate); Moderate: 24.6 → **15 dB** (1-seed)
- OFDM R1/2 AWGN: 24.6 → **14 dB** (1-seed); Good: 24.6 → **14 dB** (1-seed); Moderate: 24.6 → **18-22 dB** (1-seed, unrefined)

Verification (2026-05-19): `ctest` 86/86 PASS; multi-seed cli_simulator 9/9 PASS
at MC-DPSK SNR=5, OFDM R1/4 SNR=12 AWGN, OFDM R1/4 SNR=15 Good; single-seed OTASim
sweep located 7 cells. Verification (2026-05-20): `warm_sync_light` ACK FER SNR
10/12/14/16/18/20 AWGN in `docs/data/warm_sync_lts_verification_2026_05_20.csv`;
cli_simulator AWGN matrix SNR 10/12/14 seeds 42/43/44 all pass.

---

## Historical / pre-audit QSO measurements (valid at the SNRs listed, not re-verified at new floor)

Legacy `--snr` knob ≈ in-band +10 dB (e.g. legacy 15 ≈ in-band 24.6).

- Continuous-AWGN v2 QSO (DQPSK R1/4 auto): in-band +29.6/+24.6/+19.6/+14.6/+9.6/+6.6/+4.6 pass; +1.6 fails. Refinement: +3.6 passes, +2.6 fails.
- MC-DPSK: 100% at in-band ≈19.6 with moderate fading.
- OFDM_CHIRP DQPSK R1/4 AWGN: 100% at ≈24.6/29.6, 0 retx.
- OFDM_CHIRP DQPSK R1/4 Good ≈24.6: 100% (0 retx); ≈19.6: 30/30 seeds (avg 1.5 retx).
- OFDM_CHIRP DQPSK R1/4 Moderate ≈24.6: 5/5 seeds (avg 1.4 retx).
- OFDM_CHIRP DQPSK R1/2 AWGN: 100% at ≈24.6/29.6, 0 retx.
- OFDM_CHIRP DQPSK R1/2 Good ≈24.6: 100% 5/5 seeds; Moderate ≈24.6: 5/5 seeds (avg 2.4 retx).
- OFDM_CHIRP DQPSK R2/3 AWGN: 100% at ≈29.6; Good ≈29.6: 30/30 seeds 0 retx; Good ≈24.6: 10/10 (avg 1.5 retx).
- OFDM_CHIRP QPSK R1/2 AWGN: 100% at ≈29.6; Good ≈29.6: avg 95% frame success, 30-seed, all delivered via ARQ.
- OFDM_CHIRP QPSK R2/3 AWGN: 100% at ≈29.6; Good: 5/5 seeds (2 had retx).
- OFDM_CHIRP DQPSK R3/4 AWGN: 100% at ≈29.6, 10/10 seeds; Good: NOT RECOMMENDED (23 retx / 5 seeds — AWGN only).
- OFDM_NARROW DQPSK R1/4 AWGN ≈17.6: 100% 0 retx; Good ≈17.6: 100% data, 93% ACK, all delivered via ARQ.

(2026-05-27+ one-way burst transport on Good@20 R3/4 QPSK measured ~1820 bps clean,
57% of the R3/4 ceiling; 8PSK is the promotion lever toward 3000 — see
`docs/KNOWN_BUGS.md` BUG-8PSK-001 and the warm-handoff memory notes.)

---

## Temporal fading measurement (2026-02-03)

- `getFadingIndex()` combines freq_cv (multipath) + temporal_cv (Doppler spread).
- temporal_cv = per-carrier magnitude variance over ~40+ symbols (~0.4 s).
- Good (0.1 Hz Doppler): temporal_cv ~0.03-0.30; Moderate (0.5 Hz): ~0.40-0.55.
- Trailing-silence bug fixed: `demodulateSoft()` was demodulating ~9 trailing silence symbols (131 vs 122 valid) → temporal_cv=0.27 on AWGN; now energy-thresholded (20% of reference).
- Calibrated combined fading index: AWGN ~0.04 / Good ~0.62 / Moderate ~0.90 / Poor ~0.82.
- `isFading()` thresholds 0.4 → 0.75 codebase-wide. Waveform-selection: AWGN <0.15, Good <0.75, Moderate <1.10.
- OFDM-internal fading thresholds (LLR scaling, two-pass) use a separate pilot-variance `last_fading_index` (~0.15-0.50), NOT this combined index.

## Fading channel notes (2026-03-15) — most folded into INVARIANTS / CFO_CORRECTION_FLOW

- LLR scaling `(1 + 10×fading²)` applied when OFDM `fading_index > 0.15` to prevent overconfident wrong bits.
- DQPSK two-pass DISABLED; D8PSK two-pass threshold 0.30 (uses pilot-variance `last_fading_index`, not `computeFadingIndex()` which returns 0 after sync). NOTE: see SPEC_BUGS audit — DQPSK two-pass is dead despite flag/docs.
- Light-sync confidence threshold 0.8 (raised from 0.5) to reject marginal fading syncs.
- CFO drift limited to ±1 Hz/frame when connected; CFO feedback loop + LTS residual CFO (>0.3 Hz) per `docs/CFO_CORRECTION_FLOW.md`.
- CPE correction for differential modes (DQPSK/D8PSK): per-symbol common-phase tracking from pilots, clamped ±15°. Good fading R2/3 SNR15 100% CW (10/10 seeds); Moderate R1/4 avg 1.4 retx, R1/2 avg 2.4 retx (5/5 seeds).

## Pending improvements (2026-02-03, dated — verify before acting)

- CFO pre-correction for LTS sync: light-preamble LTS detection still happens BEFORE CFO correction in StreamingDecoder; pre-correcting audio samples there would improve LTS detection on fading+CFO (O(N) complex multiply/sample).
- Per-symbol pilot tracking: IMPLEMENTED/active in `channel_equalizer.cpp` — per-data-symbol LS pilot H update, alpha-smoothed (0.8 for differential), residual CFO + timing recovery from pilot phase slope; pilots every ~10 carriers.
