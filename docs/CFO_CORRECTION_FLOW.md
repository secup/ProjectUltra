# CFO Correction Flow - Complete Reference

This document describes the complete CFO (Carrier Frequency Offset) correction flow: the chirp
coarse estimate, the CFO tracker (`sync::CFOTracker`) that owns the cached value, the LTS residual
correction, the frame-level CPE measurement, CFO step acquisition, and the feedback loop.

**Last checked against the code:** 2026-12-05 (after the 2026-12-04/05 deletions: the Hilbert
pre-corrector R16, Schmidl-Cox R3, the decision-directed tracker, the single-chirp `ChirpSync`
API, `cli_simulator`). Code references are by function / class name; the OFDM decode file
`streaming_ofdm_decode.cpp` is being decomposed, so its line numbers move.

**Status (dated 2026-02-12):** "Working and verified (100% CW on AWGN, 100% CW on good fading,
~83% on moderate)" - measured on the retired `cli_simulator` with differential OFDM. The current
proof is the GUI gate with a dial offset (`--cfo-hz`, `--cfo-profile`, `--cfo-step`) and the CTests
listed under "Tests" below.

---

## Overview

CFO correction runs in these stages:
1. **Chirp-based coarse estimation** — dual chirp (`ChirpSync::detectDualChirp`) at the handshake,
   on every chirp-carrying group start (connect, RTO resend, after an unclean group) and on MC-DPSK
   frames. Acquisition range +-100 Hz wideband, +-50 Hz narrowband (`sync/cfo_acquisition.hpp`,
   INV-CFO-008).
2. **CFO tracker** (`StreamingDecoder::cfo_tracker_`, `sync::CFOTracker`) — the single owner of the
   cached CFO every frame starts from: chirp arbitration (drift clamp, chirp-median session
   reference, CFO step acquisition INV-CFO-007), certification and revocation by decode outcomes.
3. **LTS residual correction** — per OFDM frame, only when the prior is UNCERTIFIED
   (`src/ofdm/lts_cfo_update.hpp`).
4. **Per-symbol CPE** — the common-phase correction derotates the channel estimate per data
   symbol (phase only; there is no per-symbol pilot CFO tracker: disabled 2026-02-09, deleted
   2026-12-05), and the CPE trajectory gives
   a frame-level CFO measurement (`src/ofdm/cpe_cfo.hpp`) used to certify control frames.

Plus a **feedback loop**: after each OFDM frame the demodulator's CFO is stored back into the
tracker (`CFOTracker::ingestPilotCfo`), so the next frame starts from the corrected value.

```
                    HANDSHAKE / CHIRP GROUP START          CONNECTED MODE (per OFDM frame)
                    ─────────────────────────────          ───────────────────────────────

 Chirp Detection ──→ coarse CFO ──→ CFOTracker       ──→ LTS residual fix ──→ CPE per symbol
 (up/down gap)       (±100 Hz)     (cfo_tracker_)        (uncertified prior    (phase only;
                                     ↑    ↑               only, |r|-tσ ≤ B)     frame CPE slope)
                                     │    └─ certify / revoke by decode outcome      │
                                     └──────── ingestPilotCfo (feedback) ────────────┘
```

---

## The Fading Channel Problem (Fixed 2026-02-03)

### What went wrong

On fading channels, multipath distorts the chirp waveform. The up-chirp and down-chirp correlation peaks shift by different amounts due to frequency-selective fading. This causes a **false CFO estimate** (e.g., -1.4 Hz when actual CFO is 0 Hz).

Before the fix, this wrong CFO was:
1. Stored as `last_cfo_` in StreamingDecoder during handshake (now the `CFOTracker`, see below)
2. Re-injected into every subsequent frame via `waveform_->setFrequencyOffset(sync_cfo_)`
3. Never corrected — the feedback loop didn't exist

### Evidence

- **BRAVO** (seed 43): Got CFO ≈ 0.0 Hz from chirp → **100% decode success**
- **ALPHA** (seed 42): Got CFO ≈ -1.4 Hz from chirp → **ALL failures on ALPHA**
- Same fading parameters, same SNR — the ONLY difference was the chirp CFO error

### Impact of wrong CFO

A 1.4 Hz error with 1280-sample symbols at 48 kHz (the 2026-02 geometry; the production symbol is
now FFT 1024 + CP 96 = 1120 samples, 23.3 ms: 11.8° per symbol) causes:
- Phase drift per symbol: `2π × 1.4 × 1280 / 48000 ≈ 0.234 rad ≈ 13.4°`
- After 10 data symbols: **134° total drift**
- After 25 data symbols (full frame): **335° total drift**
- DQPSK decision boundary: 45° → fails after ~3 symbols of accumulation (OFDM carried DQPSK
  then; it is coherent-only since 2026-05-31, where the CPE correction absorbs a slowly growing
  common phase but a wrong CFO still costs EVM and LLR reliability)

### The fix (three parts, 2026-02-03; current locations)

1. **LTS residual CFO estimation** (`OFDMDemodulator::Impl::estimateChannelFromLTS`, `src/ofdm/channel_equalizer_lts.cpp`; `channel_equalizer.cpp` was split 2026-05-08): Compare H estimates from 2 LTS training symbols. Phase rotation across all carriers = residual CFO. Since 2026-11-08 applied only to an uncertified prior (Stage 2).
2. **CFO feedback loop** (`OFDMChirpWaveform::process` + `CFOTracker::ingestPilotCfo` at every OFDM decode site of the StreamingDecoder): After demodulation, propagate the corrected CFO back to the cached value.
3. **Re-process training** with corrected CFO for accurate channel estimate.

---

## Detailed Code Flow

### Stage 1: Chirp-Based Coarse CFO

**When:** PING/PONG and CONNECT handshake, every MC-DPSK frame, and connected OFDM group starts
that carry a chirp (connect, RTO resend, the descriptor after an unclean group; warm group starts
carry none since 2026-11-09, see "Structure acquisition" below)

**File:** `src/sync/chirp_sync.hpp` — `ChirpSync::detectDualChirp` (and its wrapper
`detectDualChirpWithEarlierRecovery`). The legacy single-chirp API (`detect`, `detectRobust` /
`detectCFOTolerant`, `estimateCFO`, `detectWithCFO`) was deleted 2026-12-05 (CHANGELOG "126 dead
core functions"); the dual chirp is the only chirp CFO estimator.

```
Up-chirp (300→2700 Hz, 500 ms) detected at position up_pos
Down-chirp (2700→300 Hz, 500 ms, after a 100 ms gap) detected at position down_pos

expected_gap = chirp_len + gap_samples    (24000 + 4800 = 28800 samples)
actual_gap = down_pos - up_pos
gap_error = actual_gap - expected_gap

CFO = gap_error / (2 × cfo_to_samples)
where cfo_to_samples = sample_rate / chirp_rate = 48000 / 4800 = 10 samples/Hz
```

**Why dual chirp works:** Up-chirp peak shifts LEFT by CFO×10 samples. Down-chirp peak shifts RIGHT by CFO×10 samples. The gap changes by 2×CFO×10.

**Range (INV-CFO-008):** a reading beyond `cfoAcquisitionRangeHzForChirp(f_start, f_end)` is
rejected: +-100 Hz (`kCfoAcquisitionRangeHz`) for the wideband chirp, +-50 Hz
(`kNarrowbandCfoAcquisitionRangeHz`) for a chirp sweeping <= 500 Hz. The same range is used by the
PING's chirp signature, the tone ACK's no-prior search and the MC-DPSK training refinement's clamp
(`sync/cfo_acquisition.hpp`; never a second literal).

**Accuracy:** sub-0.1 Hz on a single path (time-bandwidth 1200). On multipath the estimate can
carry a PHANTOM: when the dominant path differs between the up- and down-chirp (0.6 s apart), one
peak moves by about the delay spread τ, i.e. an error of about τ/(2κ) Hz (κ = 10 samples/Hz):
2.4 Hz for ITU Moderate's 1 ms; on ITU Poor (two equal paths 2 ms apart) a switch is ~96 samples,
4.8 Hz. Where the two paths' main lobes overlap the peak lands outside them, so the bound is computed
from the chirp's own autocorrelation, ONE function for every consumer (`sync::chirpPhantomBoundHz`,
INV-CFO-PHANTOM-001), each stating its channel: the tracker the 2 ms ITU Poor design delay - 4.9 Hz
wideband, 1.40 Hz for the 500 Hz OFDM chirp (500 Hz in 500 ms), 0.69 Hz for the narrowband MC-DPSK
handshake chirp (500 Hz in 1 s) (`StreamingDecoder::chirpPhantomBoundHz`); the LTS stage's prior
every delay its CP decodes - B = 4.9 Hz wideband, 2.3 Hz on the 500 Hz OFDM grid (CP 192)
(`lts_cfo::uncertifiedPriorSigmaHz(B)` / `phantomBoundHz`; the LTS stage tests a residual against it
with the reading's own errors, Stage 2 below). (Until 2026-12-12: τ/(2κ) 4.8 / 1.0 / 0.5 Hz and
CP/(2κ) 4.8 / 2.0 Hz.)

**Acceptance (2026-11-08, INV-CFO-005):** a low-correlation chirp is clamped only to a MEASURED
tracked value (`CFOTracker::established()`); a fresh tracker accepts it. The connected search
window starts κ·100 Hz = 1000 samples before the post-frame floor (INV-CHIRP-003,
`SyncController::kChirpCfoPeakLeadSamples`): a positive CFO moves the up-chirp peak EARLIER than
the chirp's first sample. The full arbitration (drift clamp, chirp median, CFO step) is in
"The CFO Tracker" below.

**No pre-shift (2026-11-08, INV-CFO-004):** the decoder does not pre-shift OFDM frames; the
demodulator's NCO applies the full CFO, and its LTS-corrected estimate is the frame's total CFO
(`CFOTracker::ingestPilotCfo`). The Hilbert pre-corrector (`FrameDemodulator`) and its
`ULTRA_CFO_PRECORRECT` knob were deleted 2026-12-04 (R16). MC-DPSK removes the CFO inside its
per-carrier correlator (`demodulateOneSymbol`, continuous across the frame and burst continuations).

**Storage path** (`StreamingDecoder::searchForSync`, `src/gui/modem/streaming_sync_acquisition.cpp`):
```
ChirpSync::detectDualChirp() → result.cfo_hz   (via OFDMChirpWaveform / MCDPSKWaveform::detectSync)
  → cfo_tracker_.noteTrustedChirp(cfo, corr)     (votes in the session median if corr >= 0.85)
  → cfo_tracker_.seedFromChirp(...)              (idle / cold / MC-DPSK / narrow)
     or seedFromChirpConnectedAnchor(...)        (connected full OFDM anchor)
  → sync_cfo_ = accepted value; cfo_tracker_.store(sync_cfo_)
     (storeProvisional below CORR_DETECT_THRESHOLD on an unestablished tracker,
      BUG-WEAK-CHIRP-ESTABLISHES-CFO)
  → decode: waveform_->setFrequencyOffset(decode_cfo)
  → OFDMChirpWaveform::process() → demodulator_->setFrequencyOffsetWithPhase(cfo, phase)
  → OFDMDemodulator::Impl: freq_offset_hz = cfo, cfo_preset = true
```

**Structure acquisition (2026-11-08; the only connected group-start search since 2026-12-04,
R15 deleted `ULTRA_BURST_ACQ`).** Connected group starts carry no chirp, so there is no chirp CFO
for them. The structure lock (`OFDMChirpWaveform::detectFrameStructure`) reports the TRACKED CFO
(`cfo_tracker_.tracked()`) as its CFO and uses it as the detector's known CFO (the χ statistic
tolerates a ±3 Hz unknown residual, test `FrameStructureDetector` §4); a connected full anchor
keeps the warm value (`seedFromChirpConnectedAnchor`), and Stage 2 below refines it per frame
exactly as after a warm chirp lock.

**The burst's own CFO when the tracker holds no measurement (2026-11-12,
BUG-STRUCTURE-ACQ-DROPS-CFO).** Both preamble-less detectors also measure the CFO of the burst
they lock: structure acquisition from the LTS1->LTS2 rotation in the frequency domain (the χ
statistic is blind to it; unambiguous to ±fs/(2 L) = ±21.4 Hz), the warm light-LTS sync
(`OFDMChirpWaveform::detectDataSync`, its own S-C-style LTS-pair correlation; the Schmidl-Cox mode
and its code were deleted 2026-12-04, R3) from the rotation of the pair (marker removed; within
±fs/(4 L) = ±10.7 Hz of the value it searched at). They report it as `SyncResult::measured_cfo_hz`
beside `cfo_hz` (the known value). `searchForSync` uses it as the Stage-1 estimate only when
`CFOTracker::established()` is false - a cold decoder, a receiver that joined without a handshake
(`ultra prx`, monitors) - exactly as the chirp under INV-CFO-005; a burst that then fails revokes it
(INV-CFO-006). A session's receiver always holds the handshake's CFO, so its path is unchanged.
Before: a cold decoder searched and demodulated at the default 0 Hz, and the LTS stage below may
not correct more than its phantom bound (`measure_ack_fer --cfo-hz 7.3`, cold per frame:
0/10 -> 9/10, the same as at 0 Hz; `ultra prx` with structure acquisition on a 12 kHz recording at
18 dB: 0/4 -> 4/4 at +7.3 and -15 Hz). Beyond ±21.4 Hz the structure measurement aliases: a
handshake-less receiver keeps chirp acquisition (`sync::preferChirpAcquisitionWithoutHandshake()`,
a process flag since R15).

### The CFO Tracker (`sync::CFOTracker`, `src/sync/cfo_tracker.hpp/.cpp`)

The tracker replaced the decoder's `last_cfo_` (refactor §7 C-CFO-1). The chirp, LTS and CPE
stages are ESTIMATORS; the tracker owns the cached value and its arbitration. State:
- `tracked()` — the CFO the next frame starts from (read as the known CFO at acquisition);
- `established()` — the value came from a measurement since the last `reset()` (a flag, never
  `|CFO| > ε`: a true 0 Hz is established too);
- `pilotSeeded()` — CERTIFIED: a decoded outcome proved the value since the last reset/revoke (the
  name is historical; feeding a residual never certifies);
- the certified snapshot, the session reference and the session's chirp readings (newest five).

**Chirp arbitration** (`seedFromChirp`, `seedFromChirpConnectedAnchor`):
- **Drift clamp** (`signal_policy::limitConnectedCFODrift`, `kMaxSyncCFODriftHz` = 1 Hz): a chirp
  more than 1 Hz from the reference is replaced by the reference when the tracker is established
  AND (the chirp's correlation is below `kChirpTrustCorr` = 0.85, at every stage including the
  PING, OR the link is connected). An unestablished tracker accepts every chirp (INV-CFO-005).
- **Clamp reference** (`clampReference`, INV-CFO-006 amended 2026-11-25): certified → the tracked
  value; uncertified with at least three chirp readings → their MEDIAN; otherwise the tracked value.
- **Connected full anchor** (`signal_policy::connectedAnchorCFOSeed`, BUG-ANCHOR-CFO-KILL): once
  certified, a connected OFDM re-anchor is a timing event; the warm value is kept and the chirp's
  CFO discarded. Before the first certificate the cold rules above apply.
- **CFO step (INV-CFO-007, 2026-12-01):** a reading beyond the phantom bound of the reference is a
  false peak or a real change of the link's frequency, never a phantom. An idle receiver takes it;
  a connected one holds it ONE reading (`pending_step_cfo_`) and, when the next reading is also
  beyond the bound and agrees with it within 2 × the bound, adopts it as the measurement AND the
  session reference, dropping the old certificate and readings (`confirmStepLocked` /
  `adoptStepLocked`). A connected MC-DPSK frame that fails at the held value is re-demodulated
  once at its own chirp's reading whenever the tracker did not take that reading (clamped inside
  the bound, held beyond it; `sync_cfo_step_hypothesis_hz_`, `mcDpskCfoStepHypothesisHz`); a CRC
  pass proves the step at once (`adoptCrcProvenCfoStep` → `CFOTracker::adoptDecodedStep`). Compact
  first frame (`decodeMcDpskCompactFirstFrame`, each rung once per frame), control frame
  (`decodeMcDpskFrameAtOtherRung` header search, adopted when `decodeFrame` passes), burst
  continuation (`retryMcDpskContinuationAtCfoStep`, from the saved
  `MultiCarrierDPSKDemodulator::ContinuationState`). Until 2026-12-06 only beyond the bound and only
  the first frame (BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND: a 4 Hz step at AWGN 1 dB cost DQPSK
  frames and +50-80 % transfer time).
- **CFO step without a chirp (OFDM, 2026-12-05, BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION):** a
  connected OFDM frame that FAILS its CRC while its own LTS pair reads a CFO its prior cannot
  explain is demodulated once more at that CFO; a CRC pass adopts the step
  (`adoptDecodedStep`, logged `CFO step proven by the CRC: ...`). The hypothesis is Stage 2's
  reading where Stage 2 did not apply it (`lts_cfo::stepHypothesisHz`, below). Sites: the
  control-first frame / burst descriptor (`retryControlFirstAtCfoStep`; the step is adopted before
  `certifyControlFrameCfo` stores and may certify the frame's value), each burst member
  (`retryBurstMemberAtCfoStep`: the member's soft bits, pre-decode and metrics become the decoded
  demodulation's) and a lone frame (`recoverFrameAtCfoStep`, after the sync recovery). Not a burst's
  group-start frame (decoded at group end; the next member proves the step). Once per frame; a
  decoded frame never asks; a failed retry changes nothing (logged `CFO-step hypothesis: ... no
  step`). Why: a certified prior is never corrected, the chirp rule needs chirps, and a warm 500 Hz
  burst has none - after a 4 Hz step (17 % of the 23.4 Hz carrier spacing) every frame failed while
  its LTS read +4 Hz at 25-40 sigma.
- **The pilots' reading as the hypothesis (lone OFDM data frame, 2026-12-08,
  BUG-FAILED-FRAME-CFO-LATCH):** when the LTS pair offers no step, a failed lone data frame's
  common-phase slope (Stage 3's CPE trajectory, `cpe_cfo.hpp`) - significant (t over K - 1) and as
  fine as the LTS pair (`cpe_cfo::certifies`) - gives prior + slope (`frameCpeCfoHypothesisHz`). The
  re-demodulation holds Stage 2 (`setCfoPriorCertified(true)` for that pass only): the coarser LTS
  pair would move the value straight back. Only its CRC adopts the step. Why: a data frame's feedback
  stores the LTS-corrected CFO without the slope (`feedBackOfdmPilotCfo`; the control path adds it,
  `certifyControlFrameCfo`), so one 3.5-sigma LTS pair moved a chirp-confirmed 7.30 Hz to 3.42 Hz
  while the pilots read +4.22 +- 0.23 Hz over it, and the resends failed at the 5.30 Hz it left (TNC
  AWGN 3 dB: 66 s of resends lost).
- **A failed lone frame's walk is undone (2026-12-08, BUG-FAILED-FRAME-CFO-LATCH):** a frame's pilot
  feedback (`feedBackOfdmPilotCfo`) runs before its CRC verdict. When a connected OFDM frame then fails
  (after its retries), the tracker's value and established flag return to what its first feedback found
  (`noteFrameCfoWalkStart` / `undoFailedFrameCfoWalk`, `CFOTracker::restoreWalk`), as a 0/N burst group
  rolls back (`applyBurstDecodeOutcome`); a decoded frame keeps its walk. Why: at low SNR on AWGN/Good an
  LTS correction that passes the significance test is mostly noise (9 of 9 moved the CFO 2-6 Hz away from
  the truth in the TNC logs) and, kept, it was the next frame's prior (-6.80 -> -10.80 Hz on a -7.3 Hz
  link over two failed frames).
- **Sender side of a step:** an ACK carries no chirp. A CRC-proven tone ACK decoded beyond the
  tracked value's bound re-centres the following ACK searches on its offset
  (`StreamingDecoder::tone_ack_offset_hz_`); an armed ACK window that expired undetected widens the
  next search to the whole acquisition range (`ToneBurstAckMonitor::consecutiveExpiredWindows`).
  The ACK's offset is not stored in the tracker (half a Goertzel bin is coarser than the bound).

**Session reference (INV-CFO-006).** At connect the engine seeds the handshake frame's own
dual-chirp CFO (`ModemEngine::setKnownCFO` → `StreamingDecoder::setKnownCFO` → `store` +
`setSessionReference`), gated on the flag `peer_cfo_known_` (BUG-PEER-CFO-ZERO-SENTINEL). Every
later chirp at the trust correlation votes (`noteTrustedChirp`); the reference is the median of
the newest five (an even count drops the oldest). Structure and warm-LTS syncs do not vote.

**Certification and revocation by decode outcome:**
- a burst group delivered whole → `applyBurstDecodeOutcome` certifies the tracked value;
- a partial group → rolls back to the last certified value (none: back to the session reference);
- a 0/N group, an unproven geometry or a hard abort (`applyBurstDecodeOutcome(0, N)`,
  `reconcileUncertainBurstEnd`) → the certified snapshot if one exists, else the session reference,
  else (no reference) the 0 Hz default, unestablished;
- a decoded connected OFDM control frame certifies only when its CPE measurement is precise
  enough (`cpe_cfo::certifies` and `cpe_cfo::confirms`, invariant 10 below), via `certifyWarm()`.

### Stage 2: LTS Residual CFO Correction (Per Frame)

**When:** Every OFDM frame, during `OFDMDemodulator::processPresynced()` →
`OFDMDemodulator::Impl::estimateChannelFromLTS()`

**File:** `src/ofdm/channel_equalizer_lts.cpp` (in `estimateChannelFromLTS()`); the decision is
`src/ofdm/lts_cfo_update.hpp`. The prior's state reaches the demodulator per frame:
`StreamingDecoder::processWaveformForCodewords` → `OFDMChirpWaveform::setCfoPriorCertified(
cfo_tracker_.pilotSeeded())` → `OFDMDemodulator::setCfoPriorSigmaHz` (0 = certified, else
`lts_cfo::uncertifiedPriorSigmaHz` of this waveform's chirp's phantom bound over delays <= its CP).

**How it works (rewritten 2026-11-08):**
1. Two LTS training symbols are processed through `toBaseband()` (with the current CFO)
2. For each data carrier, H[sym0] and H[sym1] are LS channel estimates
3. Unit phase steps `unit(H[sym1] × conj(H[sym0]))` are summed: S over n carriers;
   coherence c = |S|/n, pair evidence χ = |S|²/n (~Exp(1) on noise)
4. Residual r = arg(S) / (2π T_symbol); standard error σ_r = sqrt((1 − c⁴)/(2 n c²)) / (2π T)
   (circular mean of wrapped-normal phase steps); computed when n > 10 carriers
5. Decision (`src/ofdm/lts_cfo_update.hpp`, `frameCorrection`):
   - **certified prior** (CFOTracker certified by a decoded outcome since the last reset/revoke)
     → no correction; the frame keeps the certified CFO, the CPE correction and the per-frame
     feedback carry drift;
   - **uncertified prior** (fresh dual chirp, session reference, or revoked/rolled back) → correct
     by K·r iff χ ≥ ln 1000 and |r| > t·σ_r, t = t(n−1, 3σ) (two-sided false-correction
     probability 0.27 %); K = P/(P+R), P = (B/√3)² — the CP-bounded dual-chirp multipath
     phantom, uniform on ±B, B = sync::chirpPhantomBoundHz(chirp, CP): σ 2.83 Hz for MEDIUM CP 96
     and κ = 10 samples/Hz — so
     K ≈ 0.95–0.999;
   - **beyond the phantom bound** (2026-12-05, BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA): refused when
     |r| − t·√(σ_r² + σ_D²) > B, i.e. no phantom inside the prior's support explains r given the
     reading's errors: the LTS noise σ_r and the channel's own frequency over the pair, scale σ_D =
     0.5 Hz (the design channel ITU Poor, Doppler spread 1 Hz = 2σ_D; `kDesignDopplerSigmaHz`),
     which σ_r does not see on a flat fade (common to every carrier). Same t as the significance
     test; a phantom exactly at B is refused on 0.135 % of frames (≤ ~2.3 % on a flat Rayleigh
     fade, whose frequency has heavier tails). B = 4.9 Hz wideband (CP 96, κ 10: the 2 ms ITU Poor
     design delay), 2.3 Hz on the 500 Hz OFDM grid (CP 192, κ 48): wideband limit 6.5-7.3 Hz at coh
     0.99-0.85, 500 Hz ~4.1 Hz. Logged "NOT applied (beyond phantom bound; ... sigma= bound=)".
     Was a hard |r| < 5 Hz: on ITU Poor every dominant-path switch is the full 4.8 Hz, the
     measured r (σ_r 0.3-0.8 Hz) lands past 5 Hz on 25-40 % of those frames, and the frame was
     demodulated 4.8 Hz off. B is not taken from the frame's measured delay spread: one LTS
     snapshot of a two-path Rayleigh channel reads flat whenever one path holds > 3/4 of the power
     (measured: 59 of 124 ITU Poor 15 dB snapshots at the 0.11 ms ceiling), so such a bound would
     be the channel-flatness gate BUG-LTS-CFO-SEED-GATE forbids.
6. After a correction the training symbols are re-processed with the corrected CFO.
7. **CFO-step hypothesis** (2026-12-05, `lts_cfo::stepHypothesisHz`, INV-CFO-007): when the stage
   does NOT apply r - a certified prior, or a reading beyond an uncertified prior's support - and
   the reading is a real pair's (χ ≥ ln 1000), significant (|r| > t·σ_r) and beyond what the prior
   explains (|r| − t·√(σ_r² + σ_D²) > B, B = 0 certified / the chirp's phantom bound over delays ≤ CP uncertified), the demodulator
   records prior + r (`FrameMeasurement::lts_step_cfo_hz`, logged `- CFO-step hypothesis` on the
   `NOT applied` line). The decoder demodulates a frame that failed its CRC once more there; only a
   CRC pass moves the CFO (a false pair and a real step read alike; the CRC tells them apart).
   Thresholds: certified, t·√(σ_r² + σ_D²) ≈ 1.7 Hz wideband (47 carriers), ≈ 1.8-1.9 Hz at 500 Hz
   (16-18 carriers). A right certified prior on a Doppler-only flat channel offers one on ~0.06 % of
   frames (Gaussian σ_D, CTest `LtsCfoUpdate` §7).

**Why the old rule was replaced (2026-11-08, history).** The old rule applied r only when
`|chirp CFO| ≥ 0.75 Hz` or the across-carrier CV < 0.20. The decoder then pre-corrected every OFDM
frame (the since-deleted Hilbert pre-corrector) and passed 0 Hz to the demod, so the first branch
never fired; the second is false on every fading channel. On multipath, the dual-chirp estimate
reads CFO from the up/down peak POSITIONS, and when the dominant path differs between the two
chirps (0.6 s apart) one peak moves by the delay spread: a phantom of up to τ/(2κ) Hz (2.4 Hz for
ITU Moderate's 1 ms). That error was never corrected.
`measure_ack_fer` (production geometry, every frame chirp-seeded), ITU Moderate, 3 seeds × 48:

| rung | SNR | old rule | true CFO (genie) | new rule |
|---|---|---|---|---|
| QPSK R1/2 | 20 / 26 dB | 14.6 % / 17.4 % | 0.0 % / 0.0 % | 0.0 % / 0.0 % |
| 8PSK R2/3 | 20 / 26 dB | 43.1 % / 31.2 % | 29.2 % / 14.6 % | 30.6 % / 15.3 % |

Applying r UNCONDITIONALLY is wrong too: on AWGN the chirp is accurate to ≪ 0.1 Hz, and a 6 dB
LTS pair has σ_r ≈ 0.7 Hz — unconditional correction took AWGN QPSK R1/2 at 6 dB from 0 % to
36.5 % FER. The significance test keeps the accurate chirp there (residual cost: 1/96 frames at
6 and 10 dB in the harness, the 0.27 % false-correction tail on every-frame-uncertified trials).

### Stage 3: Per-Symbol Common Phase (CPE) — no pilot CFO tracker (DELETED 2026-12-05)

**When:** Every data symbol, in `OFDMDemodulator::Impl::updateChannelEstimate()`

**File:** `src/ofdm/channel_equalizer_pilot.cpp`

**What runs:**
1. **CPE correction:** the pilots' LS estimates against the current channel estimate give one
   common phase (channel-magnitude weighted); it rotates every carrier's H. It does NOT change
   `freq_offset_hz`.
2. **Frame CFO measurement** (`src/ofdm/cpe_cfo.hpp`, 2026-11-25): each symbol's pilot common
   phase against the frame's LTS snapshot (`cpe_lts_reference`), unwrapped into a trajectory
   (`cpe_trajectory`); its least-squares slope over the frame is the residual CFO with an empirical
   standard error (`cpe_cfo::fromTrajectory`; returned by `OFDMDemodulator::getFrameCfoMeasurement`).
   Used only by the control-frame certificate (invariant 10).

**The per-symbol pilot CFO tracker — DELETED 2026-12-05** (disabled since 2026-02-09, 4ee46fe5, by
`constexpr bool enable_pilot_cfo_tracking = false` in `updateChannelEstimate`): it compared each
symbol's pilot H with the previous symbol's and IIR-filtered the residual into `freq_offset_hz`
(`freq_offset_filtered`, `FREQ_OFFSET_ALPHA`, `CFO_ACQUISITION_SYMBOLS`, `MAX_CFO_HZ`,
`symbols_since_sync`, `pilot_phase_correction`, all deleted with it). It was disabled for all modes:
on fading the pilot phase changes corrupted it, and on coherent modes noise drove a progressive
`freq_offset_hz` drift (22-25° at SNR 100 on AWGN by symbol 10). Consequence: after the LTS stage
nothing in a frame changes `freq_offset_hz`, so the value fed back (Stage 4) is the prior plus any
LTS correction, and a CRC pass alone proves only that the error was inside the CPE capture (~2 Hz).

### Stage 4: CFO Feedback Loop (Per Frame)

**When:** After each OFDM frame is demodulated

**Files:**
- `src/waveform/ofdm_chirp_waveform.cpp` (`OFDMChirpWaveform::process()`)
- `src/sync/cfo_tracker.cpp` (`CFOTracker::ingestPilotCfo`), called at every OFDM decode site of
  the StreamingDecoder: `StreamingDecoder::decodeCurrentFrame` (classic frame, first frame of a
  burst group, sync-recovery retry, control-first frame) in `streaming_ofdm_decode.cpp`, and
  `tryDemodulateNextBurstFrame` / `lateJoinBurstAccumulation` in `streaming_burst_interleave.cpp`

**How it works:**
1. After `processPresynced()` completes, the demodulator holds the frame's CFO (prior + LTS
   correction)
2. Waveform reads it back: `cfo_hz_ = demodulator_->getFrequencyOffset()`
3. Also updates its `last_cfo_` (and sets `has_last_cfo_`) so `estimatedCFO()` returns the
   corrected value. `estimatedCFO()` returns `last_cfo_` once a sync or a frame has measured it,
   0 Hz included (the flag, never |CFO| > ε; before 2026-12-05 it tested `|last_cfo_| > 0.1`)
4. The decoder reads the frame's CFO with ONE rule on every OFDM path (INV-CFO-FRAME-001,
   `frame_cfo::read`, `src/ofdm/frame_cfo.hpp`; `StreamingDecoder::takeFrameCfo`): the CFO it was
   demodulated at (`estimatedCFO()`) plus its pilots' common-phase slope when the slope reads an
   error at the LTS stage's 3-sigma test, and `cfo_tracker_.ingestPilotCfo(value)` STORES it (the
   store is inside `ingestPilotCfo`, so no site can drop it). No clamp: the LTS stage bounded its
   correction by the prior's phantom support, the slope by its significance and unwrap tests.
   When: a lone frame before its verdict (undone on a failure, `undoFailedFrameCfoWalk`; settled
   on a pass, `settleDecodedFrameCfo`); a control frame on its CRC pass; a burst member after its
   pre-decode (a failed pre-decode moves nothing); a group head, a late join or a member without a
   pre-decode before its verdict (the group's outcome settles it, `applyBurstDecodeOutcome`). A
   DECODED frame whose reading certifies (`cpe_cfo::certifies` and `confirms`) certifies the value.
   Until 2026-12-12 only a first-peek control frame read its slope; every data frame stored the
   demodulation CFO clamped to `kMaxPilotCFODriftHz` = 2 Hz and a lone data frame never certified
   (ARCHITECTURE_PLAN B5)
5. The stored value becomes `sync_cfo_` / `burst_cfo_`, so the next frame of the group (and the
   next search) starts from it

```
Frame N processing:
  setFrequencyOffset(decode_cfo)         ←── tracker value (may be a chirp phantom)
  processPresynced()                     ←── LTS fixes an uncertified residual; CPE per symbol
  cfo_hz_ = demodulator->getFrequencyOffset()  ←── read back corrected value
  cfo_tracker_.ingestPilotCfo(frame_cfo::read(...))  ←── demod CFO + significant slope, stored

Frame N+1 processing:
  setFrequencyOffset(burst_cfo_ / sync_cfo_)   ←── now uses corrected value from frame N!
```

The feedback does NOT certify: residuals are ingested before any decode verdict exists (a burst
decodes at group end), so certification is owned by decode outcomes (see "The CFO Tracker").

**Why this matters:** Without the feedback loop, every frame gets the same wrong chirp CFO. With it, the first frame might have some errors, but all subsequent frames use the corrected value.

**MC-DPSK:** no pilot feedback (invariant 7). The MC-DPSK demodulator refines its own CFO from the
training sequence (clamped to `kCfoAcquisitionRangeHz`) and removes it in the correlator.

---

## Stage 5: CFO in the Simulators and Tests

`tools/cli_simulator.cpp` and its `--tx-cfo` injection were retired 2026-05-30 (207a0af1) with
`cli_simulator`. CFO stress testing now goes through:
- **The GUI gate** (`tools/gui_qso_scenario.sh`): `--cfo-hz HZ` (dial offset: ALPHA hears −HZ,
  BRAVO +HZ), `--cfo-profile T:HZ,...` (the offset over time, piecewise linear, phase-continuous),
  `--cfo-step T:HZ` (a step at T). OTASim applies it with the streaming
  `FrequencyShiftChannelModel` (`src/ota_channel_core/`, a 4097-tap Hilbert pair, chunk-invariant).
  Run sync/PHY A/Bs at a realistic offset (+7.3 / −23.5 Hz) AND at 0 Hz.
- **`measure_ack_fer --cfo-hz`** (the real StreamingEncoder/Decoder, per frame) and
  `tools/lowsnr_floor --cfo`.

### Internal pre/post correction dumps (removed)

The `toBaseband()` pre/post-CFO sample dump (`ULTRA_DUMP_CFO_PREFIX` / `ULTRA_DUMP_CFO_CALLS`) was
deleted 2026-12-04 (CHANGELOG). Its verification harness (`tests/verify_cfo_chain.sh`,
`tools/verify_cfo_chain_dump.py`) had already gone with `cli_simulator` (207a0af1). CFO handling is
exercised end to end by the GUI gate's `--cfo-hz` / `--cfo-profile`.

### Tests

`LtsCfoUpdate` (the LTS decision, the t threshold), `StreamingSignalPolicy` (drift clamp, pilot
combine, burst-outcome reconciliation, session reference / chirp median, CFO step),
`FrameStructureDetector` (CFO tolerance §4, the burst's own CFO §8), `DualListenEngine` (the
handshake seed, a 0 Hz CONNECT is a measurement), `MCDPSKSnrCalibration` (CFO invariance),
`StreamingFramePolicy` / `ToneBurstAckRoundTrip` (the acquisition range), `ChannelCoreModels`
(`checkCfoStep`).

---

## Drift Limiting (was "StreamingDecoder CFO Drift Limiting")

The 2026-02 version of this section quoted a `MAX_CFO_DRIFT_HZ = 1.0f` block in
`streaming_decoder.cpp` guarded by `abs(known_cfo) > 0.01f`. That code is gone: the clamp is
`signal_policy::limitConnectedCFODrift` (`kMaxSyncCFODriftHz` = 1 Hz), called by
`CFOTracker::seedFromChirp` / `seedFromChirpConnectedAnchor`, and "is there a reference" is the
`established()` FLAG, not a magnitude test (INV-CFO-005: the old `|known| > 0.01` test let a 0 Hz
default pose as a measurement in one direction and hid a true 0 Hz in the other). The rules are in
"The CFO Tracker" above.

**Purpose:** Multipath fading can cause chirp peak position errors that look like CFO changes. Real oscillator drift is slow (~0.1 Hz/minute). Anything faster than 1 Hz/frame is noise — inside the phantom bound. Beyond it, a repeated reading is a real step (INV-CFO-007).

**Note:** This drift limiting works WITH the feedback loop. After a decoded outcome certifies the CFO, the certified value is the baseline for drift limiting; before that, the median of the session's chirp readings is (once there are three).

---

## Per-Sample CFO Correction

**File:** `src/ofdm/channel_equalizer_baseband.cpp` (`OFDMDemodulator::Impl::toBaseband()`)

Every sample is corrected by a rotating phasor:

```cpp
phase_increment = -2π × freq_offset_hz / sample_rate;  // radians per sample

for (each sample i) {
    Complex osc = mixer.next();                    // Downconvert to baseband
    Complex mixed = samples[i] * conj(osc);        // Remove carrier

    if (|freq_offset_hz| > 0.01 Hz) {              // skipped below 0.01 Hz
        Complex correction(cos(freq_correction_phase),  // CFO correction phasor
                           sin(freq_correction_phase));
        mixed *= correction;                        // Apply correction
        freq_correction_phase += phase_increment;   // Accumulate phase
    }
}
```

**The mirror image (2026-12-12, BUG-OFDM-RX-MIRROR-IMAGE, INV-OFDM-MIRROR-001):** the input is REAL, so
the mixed-down signal also holds its negative-frequency half, 2 x (center + CFO) below the band. At 0 Hz
CFO it sits on bins orthogonal to the carriers; at any other CFO it is off the grid and leaks into every
carrier (lowest wideband carrier 21 dB on a 50 dB channel at 7 Hz). `toBaseband` records the phasor it
applies to each sample; `extractSymbol` -> `cancelMirrorImage` removes the image from the carrier bins
exactly (a linear solve, G and G K per CFO value).

**Key:** `freq_correction_phase` is continuous across symbols within a frame. It accumulates and wraps to [-π, π]. Between frames, it's reset by `setFrequencyOffsetWithPhase()` (`OFDMDemodulator`, `src/ofdm/ofdm_stream_processor.cpp`).

---

## Initial Phase Calculation

**File:** `src/waveform/ofdm_chirp_waveform.cpp` (in `OFDMChirpWaveform::process()`)

For connected-mode frames, the CFO correction must start at the correct accumulated phase:

```cpp
float initial_phase_rad = -2π × cfo_hz × training_start_sample / sample_rate;
demodulator_->setFrequencyOffsetWithPhase(cfo_hz_, initial_phase_rad);
```

`training_start_sample` is the absolute stream position when the decoder set one
(`setAbsoluteTrainingPosition`), else the position in the block.

**Why:** CFO is applied to the entire audio stream from sample 0. By the time we reach the current frame's training symbols, the CFO has already accumulated `training_start_sample` worth of phase. We must start correction from this accumulated phase, not from 0.

---

## Channel Estimate and CFO Interaction (was "DQPSK Reference and CFO Interaction")

The 2026-02 section described the per-carrier DQPSK reference `ref[i] = conj(H_est[i]) / |H_est[i]|`
in `estimateChannelFromLTS()`. Differential OFDM was removed 2026-05-31 (OFDM is coherent-only;
`ofdm_symbol_demap.cpp` keeps no differential reference state), so that reference no longer exists.

What still holds for the coherent channel estimate: if the LTS stage corrects the CFO AFTER
computing H_est, the training symbols are re-processed so H_est reflects the corrected CFO
(invariant 6). Without re-processing, H_est would carry a built-in phase mismatch with the data
symbols.

---

## Files Reference

| File | CFO Role |
|------|----------|
| `src/sync/chirp_sync.hpp` | Chirp generation, `ChirpSync::detectDualChirp` (the only chirp CFO estimator) |
| `src/sync/cfo_acquisition.hpp` | The acquisition range (+-100 Hz wideband, +-50 Hz narrowband), INV-CFO-008 |
| `src/sync/cfo_tracker.hpp/.cpp` | `CFOTracker`: tracked value, chirp arbitration, chirp median, CFO step, certification / revocation, `ingestPilotCfo` |
| `src/sync/cfo_policy.hpp` | `limitConnectedCFODrift`, `connectedAnchorCFOSeed`, `kChirpTrustCorr` (namespace `signal_policy`; `sync/signal_policy.hpp` includes it) |
| `src/ofdm/lts_cfo_update.hpp` | LTS frame-correction decision (significance test, MMSE gain, prior sigma) |
| `src/ofdm/cpe_cfo.hpp` | Frame CFO from the CPE trajectory; the certificate tests (`certifies`, `confirms`) |
| `src/ofdm/ofdm_stream_processor.cpp` | `OFDMDemodulator::setFrequencyOffset()`, `setFrequencyOffsetWithPhase()`, `setCfoPriorSigmaHz()`, `processPresynced()`, `getFrequencyOffset()`, `getFrameCfoMeasurement()` |
| `src/ofdm/channel_equalizer_baseband.cpp` | `toBaseband()` per-sample correction |
| `src/ofdm/channel_equalizer_lts.cpp` | `estimateChannelFromLTS()`: LTS residual estimation and correction |
| `src/ofdm/channel_equalizer_pilot.cpp` | `updateChannelEstimate()`: CPE correction, CPE trajectory (no pilot CFO tracker: deleted 2026-12-05) |
| `src/ofdm/demodulator_impl.hpp` | State: `freq_offset_hz`, `freq_correction_phase`, `cfo_preset` (was `chirp_cfo_estimated`), `cfo_prior_sigma_hz` |
| `src/ofdm/ofdm_sync.cpp` | `estimateCFOFromTraining()` (fallback in `processPresynced()` when no CFO was set; not reached from `OFDMChirpWaveform::process()`, which always sets one) |
| `src/waveform/ofdm_chirp_waveform.cpp` | `process()` CFO feedback and initial phase, `setCfoPriorCertified()`, the preamble-less detectors' `measured_cfo_hz` |
| `src/gui/modem/streaming_sync_acquisition.cpp` | `StreamingDecoder::searchForSync`: chirp seeding, the burst's own CFO on a cold tracker |
| `src/gui/modem/streaming_ofdm_decode.cpp`, `streaming_burst_interleave.cpp` | Feedback (`ingestPilotCfo`) at every OFDM decode site; burst outcomes (`applyBurstDecodeOutcome`, `reconcileUncertainBurstEnd`); the control-frame certificate |
| `src/gui/modem/streaming_mcdpsk_decode.cpp` | `decodeMcDpskCompactFirstFrame`: re-demodulation at the chirp's reading, `adoptDecodedStep` |
| `src/psk/` (`MultiCarrierDPSKDemodulator`; `multi_carrier_dpsk.hpp` is being split into themed headers) | MC-DPSK: CFO in the per-carrier correlator (`demodulateOneSymbol`), training refinement |
| `src/ota_channel_core/` | OTASim `FrequencyShiftChannelModel` (the gate's `--cfo-hz` / `--cfo-profile` / `--cfo-step`) |

Deleted rows: `src/ofdm/demodulator.cpp` and `src/ofdm/channel_equalizer.cpp` (both split
2026-05-08 into the files above); `tools/cli_simulator.cpp`, `tests/verify_cfo_chain.sh` and
`tools/verify_cfo_chain_dump.py` (retired with `cli_simulator`, 2026-05-30).

---

## Invariants (DO NOT VIOLATE)

1. **Chirp CFO > Training CFO** — Chirp uses 1+ second of signal vs ~100ms for training. Always prefer chirp when available.
2. **LTS can REFINE chirp CFO** — On fading channels, chirp can be wrong by 1-2 Hz (up to the 4.8 Hz phantom bound). LTS residual estimation corrects an UNCERTIFIED prior (Stage 2). This is NOT the same as "training CFO estimation" (which is unreliable).
3. **CFO must be set BEFORE process()** — `setFrequencyOffset()` → `process()`, never reversed.
4. **Feedback loop must update cached CFO** — After demodulation, `cfo_hz_` and `last_cfo_` in the waveform AND the tracked value in `CFOTracker` (`ingestPilotCfo`, which stores) must be updated with the corrected value.
5. **Drift limiting threshold: 1 Hz** — Reject chirp CFO measurements that differ by >1 Hz from the reference when connected (or at low correlation), when the tracker is established. Real oscillator drift is slow. Beyond the phantom bound a repeated reading is a CFO step (INV-CFO-007).
6. **Re-process training after CFO correction** — If LTS residual correction changes `freq_offset_hz`, the training symbols must be re-processed to get a clean channel estimate.
7. **Pilot-CFO feedback is OFDM-only** — Do not apply OFDM pilot-based CFO updates to MC-DPSK frames.
8. **A revoke without a certificate restores the handshake CFO, not 0 Hz** (INV-CFO-006) — the
   LTS can only correct an uncertified prior within its phantom bound (B = 4.9 Hz wideband plus
   the reading's t·√(σ_r² + σ_D²), ~6.5-7.3 Hz), so a 0 Hz default on a 7 Hz link is
   unrecoverable until a chirp re-anchors.
9. **Until a certificate, no chirp reading outranks another** (INV-CFO-006, amended 2026-11-25) —
   the session reference and the connected clamp's comparison value are the MEDIAN of the session's
   trusted dual-chirp readings (`CFOTracker::noteTrustedChirp`, newest five). Invariant 5's 1 Hz
   clamp defends a CERTIFIED value; applied to a single handshake reading it defended a 1.3 Hz
   phantom against every correct chirp (BUG-SESSION-CFO-SINGLE-CHIRP). The engine records a
   delivered frame's CFO before delivering it, so the handshake seed is the CONNECT / CONNECT_ACK's
   own reading (BUG-HANDSHAKE-CFO-SEED-STALE). "Measured" is a flag (`peer_cfo_known_`), never
   |CFO| > ε: a peer at 0 Hz is measured (BUG-PEER-CFO-ZERO-SENTINEL).
10. **A certificate is a measurement, not a CRC** (2026-11-25, BUG-CONTROL-CFO-CERT-PRECISION) — the
   per-symbol pilot CFO tracker is gone (deleted 2026-12-05), so a frame's CFO after the LTS stage is its prior, and CPE
   correction lets a short codeword decode ~2 Hz off. A decoded control frame's own CFO measurement
   is its common-phase slope (`src/ofdm/cpe_cfo.hpp`: pilots vs the frame's LTS snapshot); a
   significant reading corrects the certified value, and the frame certifies only when
   σ_cpe ≤ max(σ_LTS, 1 mHz) AND it confirms the value (the reading was applied, or lies inside 3σ;
   between 3σ and the small-sample t threshold it neither corrects nor confirms). Never use the CPE reading before the LDPC verdict: a false lock reads
   ±10 Hz with a significant-looking slope.
11. **One acquisition range per chirp** (INV-CFO-008) — every stage that searches for an offset it
   holds no estimate of uses `sync/cfo_acquisition.hpp` (+-100 Hz wideband, +-50 Hz narrowband).
12. **A reading beyond the phantom bound is never held forever** (INV-CFO-007) — two consecutive
   connected readings that agree within 2 × the bound move the tracked value and the session
   reference.
13. **A frame's own reading is asked of its CRC, never adopted on its own** (INV-CFO-007,
   2026-12-05/06) — a connected OFDM frame that failed at the tracked CFO is re-demodulated once at
   its LTS step hypothesis (Stage 2, item 7); a connected MC-DPSK frame at its chirp's reading when
   the tracker did not take it. Only a CRC pass there moves the CFO. Never apply the hypothesis to
   a frame that decoded, and never re-demodulate a frame twice at one rung.

---

## Common Failure Modes

| Symptom | Cause | Fix |
|---------|-------|-----|
| One station 100%, other all failures | Fading distorted chirp → wrong CFO on one direction | LTS residual correction (uncertified prior) + feedback loop |
| Progressive phase drift in constellation | Wrong CFO not corrected between frames | CFO feedback loop |
| After one unproven burst (descriptor lost) every frame decodes as noise, data syncs log `using CFO=0.0 Hz`, LTS logs `residual ... NOT applied (beyond phantom bound)` | The tracked CFO was revoked to the 0 Hz default (BUG-CFO-REVOKE-TO-ZERO) | Session reference (INV-CFO-006) |
| A fading session's OFDM never decodes (EVM ~4 dB at a true 15 dB) while every chirp logs `Full-anchor CFO sanity: chirp 7.30 Hz (corr=0.9x) rejected to measured 5.95 Hz` | One handshake chirp carried a multipath phantom and the clamp defended it (BUG-SESSION-CFO-SINGLE-CHIRP) | Chirp-median session reference (invariant 9) |
| Every chirp after a retune/clarifier change logs `CFO sanity: ... clamped` and all data is lost | The drift clamp latched the old value (on-air 2026-12-01: +73 → −18 Hz) | CFO step acquisition (INV-CFO-007): look for `CFO step: two consecutive chirps` |
| After a small step (a clarifier touch, rig drift) every OFDM frame fails while each LTS logs `residual CFO 4.0 Hz NOT applied (certified prior; ...)` and the CPE reads the same offset | A certified prior is never corrected and warm bursts carry no chirp (BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION, 500 Hz) | CRC-proven step from the frame's own LTS reading (INV-CFO-007): look for `CFO step proven by the CRC` / `CFO-step hypothesis: ... no step` |
| First frame fails, rest OK | LTS residual not applied | Check the `LTS residual CFO ... NOT applied (...)` reason (DEBUG log): `no pair evidence` (χ < ln 1000), `certified prior`, `beyond phantom bound`, or `within LTS noise` (not significant). (The 2026-02 row said "check threshold (0.3 Hz)"; that fixed threshold is gone.) |
| All frames fail equally | Systematic CFO error beyond the phantom bound (B + t·√(σ_r² + σ_D²): ~6.5-9 Hz wideband, ~4.1 Hz at 500 Hz) | Check chirp detection and the tracker's log (clamp / step / revoke). Do NOT widen the LTS correction range: B = CP/(2κ) is the phantom bound, the stage corrects phantoms, not acquisition errors |
| ~~CW[1]/CW[3] fail more than CW[0]/CW[2]~~ | ~~LLR imbalance in DQPSK demapper~~ | Obsolete: OFDM carries no DQPSK (coherent-only since 2026-05-31) and a data frame is one turbo codeword |

---

*Document created: 2026-01-26*
*Major update: 2026-02-03 — Added fading CFO correction, LTS residual estimation, feedback loop*
*Major update: 2026-02-12 — Added simulator TX CFO injection, internal pre/post dump hooks, and one-command verification harness (all three retired with `cli_simulator` / the dump removal)*
*Verified (2026-02, `cli_simulator`, differential OFDM): 100% CW on good fading (3/3 runs, 120/120 CWs), 100% on AWGN*
*Update 2026-12-05 — checked against the code: the CFO tracker, LTS uncertified-prior rule, CPE certificate, CFO step acquisition and acquisition range described; the deleted pre-corrector, Schmidl-Cox, single-chirp API, `cli_simulator` tooling and DQPSK reference marked; the disabled pilot CFO tracker stated as such*
*Update 2026-12-05 (later) — the pilot CFO tracker's code deleted; `OFDMChirpWaveform::estimatedCFO` picks its source by a has-measurement flag, not |CFO| > 0.1 Hz*
*Update 2026-12-05 (BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION) — a failed OFDM frame whose LTS reading its prior cannot explain is re-demodulated once at it; a CRC pass proves the CFO step (Stage 2 item 7, invariant 13)*
*Update 2026-12-05 (BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA) — the LTS stage's hard |r| < 5 Hz became |r| − t·√(σ_r² + σ_D²) ≤ B, B = CP/(2κ) of the waveform (4.8 Hz wideband, 2.0 Hz at 500 Hz); the 500 Hz OFDM chirp's tracker bound is 1.0 Hz (500 ms sweep), not 0.5 Hz*
