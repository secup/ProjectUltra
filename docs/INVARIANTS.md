# Critical Invariants

**Purpose:** Document ALL critical rules and invariants that MUST be maintained. Violating these will cause subtle bugs that are hard to debug. Read this before making changes.

**IMPORTANT:** If you change any of these invariants, you MUST:
1. Update this document
2. Add entry to CHANGELOG.md explaining why
3. Update all affected code paths
4. Run full regression tests

---

## Simulator Channel Invariants

### INV-SIM-AWGN-001: AWGN Is Continuous RX Noise

**Rule:** `SimulatedChannel` synthetic AWGN is added at RX time to every
returned sample when the channel is explicitly configured as `ChannelType::AWGN`.
Noise must not depend on whether a peer TX buffer has audio, silence, or no
samples. Do not add synthetic AWGN on both TX and RX.

**Reference:** AWGN standard deviation is computed from the fixed modem PING
reference measured from `StreamingEncoder::encodePing()` output: broadband RMS
`0.3180724`, then receiver-FIR in-band RMS `0.30482664`. Configured `snr_db` is
operator-facing in-band SNR: the generated broadband white-noise sigma is
increased by `1 / sqrt(in_band::noisePowerFraction())` (`ultra/in_band.hpp`) so the
50-2950 Hz in-band filter leaves the requested in-band noise power.

**Why:** Real HF receivers hear band noise continuously. A simulator that is
quiet between bursts lets sync, PING detection, SNR estimation, and decode
admission gates calibrate against impossible silence.

**Boundaries:**
- Watterson fading owns its own channel noise and must not receive an extra
  `SimulatedChannel` AWGN layer.
- The real-HF WAV noise overlay remains an independent additive RX overlay.
- No modem PHY threshold should be tuned against simulator silence floors.

**Location:** `src/ota_channel_core/ota_channel_core/channel.hpp` (`SimulatedChannel`; the reference
RMS constants in `models.hpp`). `tools/sim/simulated_station.hpp` was retired with `SimulatedStation`
on 2026-05-30 (207a0af1).

---

### INV-SIM-PATH-001: Every sender->receiver pair is its own path; a receiver adds its noise once (2026-12-07)

**Rule:** in an OTASim session, station j hears station i through the path `SessionConfig::pathConfig(i, j)`:
its own fading realisation (stream `channel:path:<i>><j>`), frequency offset dial(i) - dial(j), clock offset
clock(i) - clock(j), the sender's PA and the SNR profile; the receiver sums its paths and adds its noise floor ONCE,
then its IF filter and audio level. Dials and clocks are properties of a STATION (`--lobby-dial-hz`,
`--lobby-clock-ppm`); the per-receiver maps (`--lobby-rx-cfo-hz`, `--lobby-rx-clock-ppm`) remain as an offset on
every path into that receiver. A two-station session hears bit for bit what the single per-receiver chain gave it:
the noise rides the path of the first sender whose offsets match the configured peer's (stream
`channel:rx:<j>`, the old seed), and a path is created only when its sender first transmits non-zero audio.

**Why:** with per-receiver CFO, clock and fading (until 2026-12-07) a third station heard both ends of a QSO at one
offset through one fade: a monitor (docs/MONITOR_MODE_DESIGN_2026_12_07.md) could never be tested against two
transmitters at different dial errors fading independently - what every listener on the air hears. A noise per
path would raise a listener's floor by 10 log10(paths).

**Proof:** CTest `SessionPaths` (per-station maps == per-receiver maps bit for bit on AWGN+PA+level+clock, Good+dial,
Moderate+dial profile, Poor+IF+VOX+SNR profile; a listener changes nothing the two stations hear; the listener hears
each sender at its own offset, through independent fades (rho 0.17 vs 1.00 on one path), with one noise floor); the
old-vs-new `SessionContext` driver over the same four cases (24 of 24 receive streams identical).

**Location:** `src/ota_channel_core/ota_channel_core/session_config.hpp` (`pathConfig`, `noisePathSourceFor`),
`src/ota_channel_core/session_context.cpp` (`renderReceiveLocked`, `registerListener`),
`src/ota_channel_core/models.cpp` (`createPathChannelModel`, `createReceiverChannelModel`, `ChannelConfig::noise`).

---

## CFO (Carrier Frequency Offset) Invariants

### INV-CFO-001: Chirp CFO is Coarse — LTS Refines It

**Rule:** Chirp CFO is more accurate than training-based estimation on AWGN, but on fading channels it can be wrong by ±2 Hz. The LTS residual estimation in `estimateChannelFromLTS()` REFINES chirp CFO per frame. Per symbol only the CPE correction runs (phase only: the per-symbol pilot CFO tracker that once moved `freq_offset_hz` was disabled 2026-02-09 and deleted 2026-12-05); its trajectory measures the frame's residual CFO (`cpe_cfo.hpp`). The feedback loop propagates corrections back.

**Why:** Fading distorts chirp peaks → false CFO. LTS compares 2 known training symbols to measure the residual. The CPE correction removes per-symbol phase drift. Without this pipeline, a 1.4 Hz error causes 13°/symbol phase drift → DQPSK decode failures.

**Implementation (4 stages):**
```
1. Chirp coarse CFO → stored as last_cfo_ (±50 Hz range; on multipath a PHANTOM of about
   delay_spread / (2 kappa) Hz, kappa = 10 samples/Hz: ~2.4 Hz on ITU Moderate, 1 ms; bounded by
   sync::chirpPhantomBoundHz, INV-CFO-PHANTOM-001)
2. LTS residual fix → K·r when the CFO prior is UNCERTIFIED, |r| > t sigma_r (t = t(n-1, 3 sigma))
   and |r| - t sqrt(sigma_r^2 + sigma_D^2) <= B, B the prior's phantom bound (the chirp's bound
   over delays <= CP, INV-CFO-PHANTOM-001: 4.9 Hz wideband, 2.3 Hz at 500 Hz), sigma_D = 0.5 Hz the
   design channel's Doppler
   (src/ofdm/lts_cfo_update.hpp); a CERTIFIED prior is never corrected
3. Per-symbol CPE → derotates the channel estimate (phase only; freq_offset_hz is not changed)
4. Feedback loop → propagates corrected CFO back to waveform and StreamingDecoder
```

**2026-11-08 corollary (the bug this rule replaced):** never gate the LTS correction on the
MAGNITUDE of the prior CFO or on channel flatness. (Then the decoder pre-corrected every OFDM frame
and handed the demod 0 Hz, so a "|seed| ≥ 0.75 Hz" test was dead code; and a flatness test is false on
every fading channel — together they left a wrong chirp CFO uncorrected on fading (measured
Moderate QPSK R1/2 14.6 % FER vs 0.0 % with the true CFO). The decision depends only on the
prior's STATE (certified or not) and the measurement's own significance.

**2026-12-05 corollary (BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA):** never test the residual against the
phantom bound without the reading's errors. The bound B (CP / (2 kappa) until 2026-12-12; the chirp's
computed bound over delays <= CP since, INV-CFO-PHANTOM-001) is the SUPPORT of the
uncertified prior (uniform, sigma = B / sqrt 3 - the same model that gives K); on ITU Poor every
dominant-path switch is exactly B, so the measured r lands beyond B on half of those frames. The
reading carries the LTS noise sigma_r AND the channel's own frequency over the pair (scale sigma_D,
the design channel's Doppler: ITU Poor 1 Hz spread = 2 sigma_D), which sigma_r does not see on a
flat fade (500 Hz: r = 2.55 Hz at coh 1.00, sigma_r 0.07 Hz, for a 2.0 Hz error). The stage refuses
only |r| - t sqrt(sigma_r^2 + sigma_D^2) > B (t the significance test's own quantile). The bound
is the waveform's decodability bound (tau <= CP), never the frame's measured delay spread: one LTS
snapshot of a two-path Rayleigh channel reads flat on about half the frames (59 of 124 at ITU Poor
15 dB), so a measured bound is a channel-flatness gate. **Test:** CTest `LtsCfoUpdate` §6.

**See `docs/CFO_CORRECTION_FLOW.md` for full details.**

**Locations:**
- `src/sync/chirp_sync.hpp` (chirp detection)
- `src/ofdm/channel_equalizer_lts.cpp` (LTS residual), `channel_equalizer_pilot.cpp` (CPE
  correction and trajectory), `channel_equalizer_baseband.cpp` (toBaseband) - `channel_equalizer.cpp` was split on
  2026-05-08 (77065550)
- `src/waveform/ofdm_chirp_waveform.cpp` (feedback: `cfo_hz_ = corrected_cfo`, read from `demodulator_->getFrequencyOffset()`;
  `estimatedCFO()` returns `last_cfo_` when `has_last_cfo_` says a sync or a frame measured it, 0 Hz included)
- `src/gui/modem/streaming_ofdm_decode.cpp`, `streaming_burst_interleave.cpp` (feedback:
  `cfo_tracker_.ingestPilotCfo(...)`; the tracked CFO lives in `sync::CFOTracker`, it was `last_cfo_`)
- `src/ofdm/demodulator_impl.hpp` (`cfo_preset` flag, named `chirp_cfo_estimated` until 2026-12-11: any preset CFO sets it)

### INV-CFO-FRAME-001: every OFDM frame feeds the tracker one reading, by one rule (2026-12-12)
**Rule:** the CFO an OFDM frame feeds the session's tracker is `frame_cfo::read`
(`src/ofdm/frame_cfo.hpp`): the CFO it was demodulated at (the LTS stage's correction included) plus
its pilots' common-phase slope when the slope reads an error at the LTS stage's 3-sigma test
(`lts_cfo::significanceThreshold`, K - 2 dof). `StreamingDecoder::takeFrameCfo(decoded)` stores it
(`CFOTracker::ingestPilotCfo`: absolute, no clamp) and, for a frame that passed its CRC, certifies it
when the reading certifies (`cpe_cfo::certifies`: the slope at least as fine as the LTS pair;
`cpe_cfo::confirms`: applied, or inside the plain 3-sigma band). When each path takes it:
- a control frame on its first peek: on the CRC pass (`certifyControlFrameCfo`);
- a lone or connected frame: before its verdict (`feedBackOfdmPilotCfo`), then a failure restores
  the tracker (`undoFailedFrameCfoWalk`) and a pass - first try or any recovery - settles it at the
  decoding demodulation's reading (`settleDecodedFrameCfo`);
- a burst member: after its pre-decode; a failed pre-decode moves nothing;
- a group head, a late join, a member without a pre-decode: before the verdict; the group's outcome
  certifies or rolls back (`applyBurstDecodeOutcome`).
MC-DPSK has no pilot loop (the chirp CFO is trusted, INV-MCDPSK). A decoded frame's
`DecodeResult::cfo_hz` is the tracked value after its reading, on every path (the lone path reported
the value it was demodulated at until 2026-12-12); the engine keeps a peer frame's as the peer's CFO.

**Why:** until 2026-12-12 the same quantity had four rules. A first-peek control frame read its slope,
stored unclamped and certified; every data frame stored the demodulation CFO alone, clamped to 2 Hz
from a per-site reference; a lone data frame never certified; a control frame decoded through the lone
path's fast path or 1-codeword salvage got the data rule (the salvage kept the failed full-length
demodulation's walk). An uncertified prior 4 Hz off - a revoke to the handshake's dual chirp, whose
multipath phantom reaches 4.9 Hz wideband - left the tracker at prior + 2 after a frame that decoded
at the full correction, and a decoded data frame never refined a certified value (ARCHITECTURE_PLAN
B5; Layer 5 decode-path inventory 2026-12-12). A burst member's reading moved the next member's
demodulation CFO before its own pre-decode had a verdict; a lone frame's was undone on a failure.
The clamp also compounded: a frame demodulated twice (an escalation, a rung trial) moved 2 + 2 Hz;
an absolute store holds one reading per frame.

**Check:** a new OFDM decode path feeds the tracker only through `takeFrameCfo` (or the burst
member's call of it after the pre-decode); no site computes its own CFO from `estimatedCFO()` for the
tracker. CTest `StreamingSignalPolicy` (`test_pilot_cfo_update`: the reading, its certificate, the
unclamped idempotent store), `StreamingConfig` (`test_uncertified_lts_correction_reaches_the_tracker`:
an uncertified prior 4 Hz off, AWGN 10 dB, every decoded frame leaves the tracker at the link).

---

### INV-CFO-004: Never shift a frame with a truncated Hilbert; mix it (2026-11-08)

**Rule:** remove CFO with a complex mix inside the demodulator — the OFDM `toBaseband` NCO, the
MC-DPSK per-carrier correlator (`demodulateOneSymbol`, CFO term continuous across the frame and
every burst continuation) — never with a short FIR Hilbert pre-shift of a finite frame block.

**Why:** a 65-tap (OFDM) / 127-tap (MC-DPSK) full-band Hilbert is accurate only above ~3·fs/N
(2.2 / 1.1 kHz); below that each carrier keeps an image that the shift moves 2·CFO away, the
filter delay (32 / 63 samples) slides every symbol window, and the MC-DPSK version zeroed the CFO
after use so burst continuations got no correction at all. Invisible at 0 Hz (the shift is skipped).

**Corollary (2026-11-11):** the correlator's outputs are CFO-free but the samples are not, so any
model of the received samples rebuilt from those outputs (the MC-DPSK training-SNR fit,
`updateTrainingSNREstimate`) must re-apply the same continuous CFO phase. Without it the training
estimate read -2.4 dB at any SNR on a +7.3 Hz link (BUG-MCDPSK-TRAINING-SNR-CFO). CTest
`MCDPSKSnrCalibration` gates CFO invariance (0 / +7.3 / -23.5 Hz).

### INV-CFO-005: The chirp guard may only fall back to a MEASURED CFO (2026-11-08)

**Rule:** `limitConnectedCFODrift` clamps a chirp to the tracked value only when
`CFOTracker::established()` (the value came from a measurement since the last reset). An
unestablished tracker accepts the chirp; the first OFDM frame's LTS stage corrects a phantom.

**Why:** the default 0 Hz is not information. Falling back to it turned a correct 7.3 Hz chirp
into a 7.3 Hz error on 27/48 Good@20 frames — and looked correct for months because the simulator's
truth was 0 Hz. Never judge "established" from |CFO| > ε either (a true 0 Hz is established too).

**Same rule for the preamble-less detectors (2026-11-12):** structure acquisition and the light-LTS
sync report the burst's own CFO (`SyncResult::measured_cfo_hz`); with the tracker unestablished
`searchForSync` acquires on it, never on the 0 Hz default it searched at
(BUG-STRUCTURE-ACQ-DROPS-CFO). **Test:** `FrameStructureDetector` §8 (−15..+15 Hz, cold or
tracked, within 4σ).


### INV-CFO-006: A burst that proves nothing falls back to the session's measurement, never to 0 Hz (2026-11-10)

**Rule:** when the burst outcome revokes the tracked CFO and no delivered group has certified a
value yet, `CFOTracker` restores the SESSION REFERENCE — the handshake's dual-chirp CFO, set by
`StreamingDecoder::setKnownCFO` at connect — established but uncertified (cold, so the LTS still
corrects it within the phantom bound). Only a tracker with no session reference falls to the
0 Hz default. A certificate always takes precedence; `reset()` clears both.
**Why:** the old revoke-to-0 Hz turned the first unproven burst of a session (descriptor lost at
low SNR) into a permanent 7.3 Hz error: the LTS residual (7.29 Hz, chi 36) is rejected beyond
the phantom bound (then a hard 5 Hz; since 2026-12-05 4.8 Hz + t sqrt(sigma_r^2 + sigma_D^2) = 7.1 Hz at chi 36),
every later frame demodulated as noise (|LLR| ~0.1) and the link never
recovered (BUG-CFO-REVOKE-TO-ZERO). **Test:** `StreamingSignalPolicy`
(`test_burst_outcome_cfo_reconciliation`: all three revoke paths, certificate precedence,
reset, non-finite reference).
**Amended 2026-11-25 (BUG-SESSION-CFO-SINGLE-CHIRP, BUG-HANDSHAKE-CFO-SEED-STALE):** the session
reference is the MEDIAN of the session's dual-chirp readings at the trust correlation (the handshake
value plus every later chirp, the newest five; an even count drops the oldest), and while no
certificate exists the connected chirp clamp compares against that median once three readings exist.
One chirp reading outranks no other: on multipath any one may carry the phantom (ITU Good 1.3 Hz,
Moderate 2.4 Hz in ~1 of 3 handshakes), and the LTS cannot see 1.3 Hz on a fading frame (σ_r ~1 Hz).
Only a structure / warm-LTS sync does not vote (it reports the CFO it searched at). The engine saves
a delivered frame's CFO BEFORE delivering it, so the CONNECT / CONNECT_ACK that enters the session
seeds it with its own reading. Whether the peer's CFO is measured is a flag (`peer_cfo_known_`), never
a magnitude test: a peer at 0 Hz is measured (BUG-PEER-CFO-ZERO-SENTINEL — both seeding sites skipped
|CFO| <= 0.01 Hz, so a session between well-calibrated rigs had no reference at all).
**Amended 2026-12-11 (BUG-PEER-CFO-FROM-STRANGER-FRAME, ARCHITECTURE_PLAN H8):** only a frame of this
station's peer sets the peer's CFO, its call bandwidth, its handshake framing and the CONNECT retry
count (`ModemEngine::framePeerEvidence`, `modem_rx_decode.cpp`): addressed to this station (never a
broadcast or another station's frame), and inside a session sent by the session's peer (its address
from the CONNECTED action); a compact frame (no v2 header) carries the session pair's CRC. A station
with no callsign (a tool that hears every station) takes every frame, as `deliverFrame` does.
**Test:** `StreamingSignalPolicy` (phantom seed outvoted, single phantom chirp clamped, weak lock
ignored, certificate wins), `DualListenEngine` (seed is the handshake frame's own CFO; a 0 Hz CONNECT
is a measurement).

### INV-CHIRP-003: A chirp search must start kappa x CFO_max before the expected chirp

**Rule:** a connected chirp search window may begin its chirp's CFO peak lead before the post-frame
search floor: `sync::chirpCfoPeakLeadSamples` = κ × the chirp's acquisition range, κ = fs × duration /
sweep (wideband 10 × 100 Hz = 1000 samples, the 500 Hz OFDM chirp 48 × 50 Hz = 2400, the 500 Hz
MC-DPSK chirp 96 × 50 Hz = 4800), from the waveform the decoder syncs on
(`StreamingDecoder::chirpCfoPeakLeadSamples`, passed to `SyncController::acquireSearchWindow`).
LTS-type detectors on the same buffer skip that lead (`SearchWindowResult::pre_floor_lead_samples`).

**Why:** the up-chirp's correlation peak precedes the chirp start by κ·CFO for a positive CFO. A
chirp starting exactly at the floor (every FULL-anchored resend group, right after its
descriptor) was never found at +7.3 Hz: mistimed fallback, group lost, resend repeated. Until
2026-12-12 the lead was the wideband chirp's 1000 samples in every geometry, so the 500 Hz chirp
(κ = 48) lost its up peak above +21 Hz of a ±50 Hz range (ARCHITECTURE_PLAN B3).

**Test:** CTest `SyncControllerPhase` (`test_chirp_search_lead_follows_the_chirp`: the three leads, the
500 Hz OFDM preset's chirp, and a search at the floor starting the given lead before it).

---

### INV-CFO-PHANTOM-001: the dual-chirp CFO phantom bound is computed from the chirp itself, one function for every consumer (2026-12-12)
**Rule:** the multipath CFO phantom a dual chirp can read is bounded by `sync::chirpPhantomBoundHz(chirp,
max_delay)` (`src/sync/chirp_phantom.cpp`): the matched filter's output on a two-path channel is
R(l) + g e^{j phi} R(l - tau), R the production template's autocorrelation (edge ramps included); at
each delay tau the peak's spread over gain ratio g and phase phi (which a fade may change between the
up and the down chirp; the delay holds), worst over tau <= max_delay, over 2 kappa (kappa = fs x
duration / sweep). No correlation floor: the step logic judges every reading the detector reports (a
floor of 0.5 gives the same bound). Computed once per geometry and cached. Each consumer states its
channel: the chirp tracker (INV-CFO-007, `StreamingDecoder::chirpPhantomBoundHz`, the tone-ACK CFO
window) the 2 ms ITU Poor design delay - 4.9 Hz wideband, 1.40 Hz on the 500 Hz OFDM chirp, 0.69 Hz on
the 500 Hz MC-DPSK chirp; the LTS stage's uncertified prior (`lts_cfo::uncertifiedPriorSigmaHz(B)` =
B / sqrt 3) every delay its CP decodes - 4.9 Hz wideband (CP 96 = 2 ms), 2.3 Hz at 500 Hz (CP 192).

**Why:** until 2026-12-12 there were two closed forms: tau / (2 kappa) in the tracker (4.8 / 1.0 /
0.5 Hz) and CP / (2 kappa) in the LTS stage (4.8 / 2.0 Hz). Both take the peak to move by the delay
alone. Two paths whose main lobes (fs / sweep samples wide) overlap sum to a peak OUTSIDE the paths -
by up to ~0.6 of a lobe - and on the 500 Hz chirps the lobe (96 samples) is as wide as the design
delay: the tracker's 500 Hz bounds were 30-40 % tight (a phantom read as a possible CFO step). A
sinc-pulse model without the ramps over-bounds (5.4 / 1.8 / 0.9 Hz): only the production template's
own autocorrelation gives the right number. Found by reading (ARCHITECTURE_PLAN Layer 2 slice 5).

**Test:** CTest `ChirpPhantom`: the three production geometries (taken from the waveforms' own chirp
configs) against a numpy reference of the ramped chirps (4.90 / 1.40 / 0.69 Hz, +-1 sample / 2 kappa),
never below tau / (2 kappa), growing with the delay; the production detector
(`ChirpSync::detectDualChirp`) on noiseless two-path dual chirps at zero CFO, each chirp with its own
gain ratio and phase - no reading beyond the bound, and the worst reaches it (CTest
`ChirpPhantomDetector`, label slow: outside the sanitizer job). `LtsCfoUpdate` reads its
supports from the function.

### INV-CFO-007: Beyond the chirp's multipath phantom bound, a reading is a false peak or a real change - never held forever (2026-12-01)

**Rule:** a dual-chirp CFO reading is either within the multipath phantom bound of the truth
(`sync::chirpPhantomBoundHz` at the 2 ms design delay, INV-CFO-PHANTOM-001: 4.9 Hz for the
wideband chirp, 1.40 Hz for the 500 Hz OFDM chirp (500 ms), 0.69 Hz for the narrowband MC-DPSK
handshake chirp (1 s)) or a false peak (anywhere in +-100 Hz). The drift
clamp (`limitConnectedCFODrift`, INV-CFO-005/006) defends the tracked value against PHANTOMS, i.e.
inside the bound. A reading beyond it is not one: it is a false peak (random from frame to frame)
or a real change of the link's frequency (repeated on every frame: a receiver that retuned or
corrected its clock, an operator's clarifier, another transmitter). `CFOTracker`:
- an idle (unconnected) receiver takes such a reading (the last frame may have come from another
  station; a false pair broke the frame's timing anyway, so holding the CFO alone rescues nothing);
- a connected one holds it ONE reading; when the next reading is also beyond the bound and agrees
  with it within 2 x the bound, the link's frequency moved (CFO step): the new value becomes the
  measurement and the session reference, and the old certificate and readings are dropped;
- **a connected MC-DPSK frame that fails at the held value is demodulated once more at its own dual
  chirp's reading whenever the tracker did not take that reading** - the 1 Hz connected clamp
  replaced it inside the phantom bound, or the step rule holds it beyond (2026-12-06,
  BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND; before, only beyond the bound and only the compact first
  frame). A CRC pass proves the step at once (`adoptDecodedStep`). Sites: the compact first frame
  (once the slice holds the configured rung's whole frame, each rung once per frame), a control frame (its header searched at each rung once per frame,
  at the full-span stage after the compact decode failed too, the step adopted only when the frame
  then decodes), and every burst continuation frame (its
  burst's chirp reading, demodulated again from the continuation state it started from). The
  dual-listen listener runs the same code. MC-DPSK has no LTS stage, and on air its chirps lock
  below the 0.85 trust correlation, so without this no chirp ever moved a held value inside the
  bound (GUI AWGN 1 dB DQPSK, `--cfo-step 40:11.3`: +50-80 % transfer time, DQPSK frames lost and
  the rate controller dropped to 16-FSK-F). The training's own CFO reading is not a hypothesis:
  its RMS error is 1-2 Hz at AWGN 3 to -3 dB (scattered -3.6..17 Hz on ITU Good -3 dB) against a
  chirp reading accurate to < 0.1 Hz on every burst;
- **a connected OFDM frame needs no chirp (2026-12-05, BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION):** a
  frame that FAILS its CRC at the tracked CFO while its own LTS pair reads a CFO the prior cannot
  explain is demodulated once more at prior + r, and a CRC pass there proves the step
  (`adoptDecodedStep`). The hypothesis is `lts_cfo::stepHypothesisHz`: the pair is evidence of a
  real frame (chi >= ln 1000), r is significant (|r| > t sigma_r) and beyond the prior's
  explanation, |r| - t sqrt(sigma_r^2 + sigma_D^2) > B, with B = 0 for a CERTIFIED prior and the
  phantom support (INV-CFO-PHANTOM-001, over delays <= CP) for an uncertified one - i.e. exactly the readings the LTS stage
  did not apply. Once per frame and decode hypothesis (a lone frame that is not a control frame can
  pay a 1-codeword control retry before its data decode); a frame that decoded never asks. Sites: the control-first frame
  (the burst descriptor: `retryControlFirstAtCfoStep`), every burst member
  (`retryBurstMemberAtCfoStep`) and a lone frame (`recoverFrameAtCfoStep`); not a group-start
  data frame (decoded at group end - its group's next member proves the step). The same rule on
  every OFDM grid (500 Hz and wideband: no `if narrow`).
- **a lone OFDM data frame whose LTS pair offers no step asks its pilots (2026-12-08,
  BUG-FAILED-FRAME-CFO-LATCH):** the CFO it ran at plus its common-phase slope over its data symbols
  (`cpe_cfo.hpp`), when that slope is significant at the LTS stage's level (t over K - 1) and at
  least as fine as the LTS pair (`cpe_cfo::certifies`, the test a control frame's certificate
  passes), is its hypothesis (`StreamingDecoder::frameCpeCfoHypothesisHz`). The frame is demodulated
  once more there with the LTS stage HELD (the coarser pair would correct the finer reading straight
  back, `cfo_prior_held_for_redemod_`); a CRC pass adopts the step like the LTS one (logged `... its
  own pilot phase slope reading ...`). Not the control-first frame or burst members (their LTS-step
  sites are unchanged). Why: at low SNR the 2-symbol LTS pair (sigma ~1.3 Hz) neither reads nor
  steps a 2 Hz error that fails a QPSK R1/4 frame, while the frame's pilots read it to +-0.05 Hz
  (measure_ack_fer data4_full, AWGN 3 dB, 5.3 Hz held on a 7.3 Hz link: 3 -> 42 of 60 frames
  certified, 8 -> 45 uncertified; the right CFO held: 57 of 60, no re-demodulation).
- **the hypothesis is the frame's FINEST reading (2026-12-12, BUG-CFO-STEP-COARSE-READING-ADOPTED,
  `cfo_step::finest`, `src/ofdm/cfo_step_hypothesis.hpp`):** at every OFDM site (control-first frame,
  burst member, lone frame) the frame's two readings of its CFO error are weighed as one quantity.
  When its pilots' slope certifies (sigma_cpe <= sigma_lts) and agrees with the LTS pair's step within
  z sqrt(sigma_lts^2 + sigma_cpe^2 + sigma_D^2) (z = 3, sigma_D the design Doppler), the slope
  decides: significant, the frame is demodulated once more at it with the LTS stage held; not
  significant, there is no step (the frame ran at the right CFO and failed for another reason). A
  slope that disagrees - an alias (it is unwrapped symbol to symbol, so ambiguous modulo 1/T_sym:
  41.7 Hz wideband, 20.8 Hz at 500 Hz), a slope bent by ICI - leaves the pair's step. Only a lone
  frame asks its slope when the pair offers no step (bullet above). Why: a QPSK R1/4 frame decodes
  through ~2 Hz of error (the CPE correction follows it), so a frame that failed at a certified
  5.3 Hz on a 7.3 Hz link also decoded at its pair's 8.8-9.1 Hz reading, and the CRC-proven step put
  the session 1.5-1.8 Hz off the link (StreamingConfig, AWGN 3 dB, 40 channel seeds: all 5 pair
  adoptions > 0.5 Hz off, every slope adoption within 0.07 Hz; Linux CI drew such a realization).
  A slope is a measurement only when its unwrap holds (`cpe_cfo::fromTrajectory`,
  `kMaxExpectedSlips`): the trajectory is unwrapped symbol to symbol, so increments near +-pi or noisy
  increments (a fade) slip by 2 pi and bias the slope toward zero without showing in its regression
  sigma (500 Hz ITU Good 10 dB, a 4 Hz error = 1.17 rad per symbol: +1.1 and +2.7 Hz read on faded
  frames). With the fitted increment d and the increments' own scatter s_d, the frame's expected slip
  count (K - 1) P(|d + n| > pi) above 5 % makes the slope's sigma infinite - it then neither certifies
  a control frame nor overrules an LTS step.
- **a failed lone OFDM frame leaves the tracker as it found it (2026-12-08,
  BUG-FAILED-FRAME-CFO-LATCH):** a frame's pilot feedback (`feedBackOfdmPilotCfo`: its LTS-corrected
  CFO, clamped to a 2 Hz step) moves the tracker before its CRC is known. When a connected OFDM frame
  then fails - after every retry, the pilot-slope one included - the tracker's value and established
  flag return to the state before the frame's first feedback (`StreamingDecoder::noteFrameCfoWalkStart`
  / `undoFailedFrameCfoWalk`, `CFOTracker::restoreWalk`; certificate, session reference and chirp pool
  untouched - the feedback does not set them). The snapshot is keyed on the frame's sync position, so a
  CW0 peek and its escalated decode are one frame. A frame that decodes keeps its walk. The snapshot is
  taken for every OFDM frame, whichever demodulation then feeds the tracker, and a frame feeds ONE pilot
  reading: a later demodulation of it (a rung trial's fallback to the rung in use, the monitor ladder's
  rung) replaces the earlier one's (`refeedFramePilotCfo`; until 2026-12-12 a rung trial skipped the
  snapshot, so a frame that failed at both rungs kept its fallback's walk, and a same-grid fallback fed
  the same frame twice: BUG-RUNG-TRIAL-CFO-WALK-KEPT). The lone-frame
  analogue of a 0/N burst group's rollback (`CFOTracker::applyBurstDecodeOutcome`). Why: a failed frame
  proves nothing about the CFO, and at low SNR the LTS correction that moved it is mostly noise - in the
  TNC logs (true CFO known) 9 of 9 corrections that passed the significance test on AWGN 3 / Good 5 /
  Good 10 dB moved the CFO 2-6 Hz away from the truth (|z| 3-5.5), while on Moderate/Poor 581 read real
  chirp phantoms (rms z 1.0). Kept, the walk was the next frame's prior: a Good 5 dB station walked
  -6.80 -> -8.80 -> -10.80 Hz on two failed frames and 7 later frames were acquired off the link's -7.3 Hz.

**Why:** the drift clamp latched the first established CFO for good. Its trust test (correlation
>= 0.85) is a simulator-SNR threshold: on air chirps lock at 0.36-0.6 at -6 to +2 dB, so no real
chirp ever voted and every later reading more than 1 Hz away was replaced. On 20m (2026-12-01) a
web SDR's GPS clock correction moved the link from +73 to -18 Hz mid-test: 30 consecutive chirps at
corr ~0.5 read -13.7 +- 0.2 Hz, every one was clamped to +73.2 and all data was lost (16-FSK,
16-FSK-F) until the recording was cut after the step. A step repeats; a phantom or a false peak does
not: two false readings agreeing within 9.6 Hz over a +-100 Hz span happens ~5 % x p_false^2.
The chirp rule alone left a connected OFDM session latched inside the bound and wherever no chirp
comes: a certified prior is never corrected by the LTS stage (lts_cfo_update.hpp), a warm 500 Hz
burst carries no chirp (its group start is found by frame structure, which reports the CFO it
searched at), and a 4 Hz step there - 17 % of the 23.4 Hz carrier spacing, beyond the 500 Hz
chirp's 1.0 Hz bound - lost every frame while each frame's LTS read +4.0 Hz at 25-40 sigma: no CRC
was ever asked about the new CFO (GUI 500 Hz AWGN 10 dB, `--cfo-step 40:11.3`: 14 retransmission
timeouts, FAIL). The CRC is the only arbiter between a false pair and a step, so the frame that
failed is the one to ask.

**Sender side:** an ACK carries no chirp, so a sender learns the reverse link moved only from the
peer's next chirp frame - and its tone-ACK search sits on the tracked value (+-4.8 Hz, or one
hypothesis once certified). A CRC-proven ACK decoded beyond the tracked value's bound re-centres
the following ACK searches on its offset (+- one hypothesis step) until the tracker catches up,
and an armed ACK window that expired undetected widens the next search to the whole acquisition
range (`StreamingDecoder::tone_ack_offset_hz_`, `ToneBurstAckMonitor::consecutiveExpiredWindows`).
The ACK's offset is NOT stored in the tracker: its resolution is half a Goertzel bin (+-10 Hz at
25 ms), coarser than the phantom bound.

**Test:** `StreamingSignalPolicy` (CFO step), `ChannelCoreModels` (`checkCfoStep`: OTASim's
`--cfo-profile` / `--cfo-step`), `LtsCfoUpdate` §7 (the step hypothesis), `StreamingConfig`
(`test_certified_cfo_step_adopted_only_on_crc_pass`: a 500 Hz descriptor 4 Hz off a certified CFO
is re-decoded once and the step adopted; a re-decode that fails its CRC never moves the certified
value; a passing frame and a reading the prior explains never re-decode), `measure_ack_fer
--certified-cfo-hz`, `MCDPSKCfoStep` (a 4 Hz step on DQPSK bursts at -3 dB: decoded and adopted;
no re-decode without a step or when the chirp reading was taken; a silenced payload never moves the
held value), `tools/lowsnr_floor --held-cfo --burst`, the GUI gate `--cfo-step T:HZ`.

### INV-CFO-008: One acquisition range for every stage, per chirp (2026-12-01)

**Rule:** every stage that searches for or accepts a dial offset it holds no estimate of uses
`sync/cfo_acquisition.hpp`: the dual chirp's sanity bound (`ChirpSync::detectDualChirp`), the PING's
chirp signature (`streaming_frame_policy::chirpSignatureReal`, from `StreamingDecoder::
cfoAcquisitionRangeHz()`), the tone ACK's no-prior search (`kToneAckCfoAcquisitionHalfWidthHz`) and
the MC-DPSK training refinement's clamp. Wideband +-100 Hz; narrowband (a chirp sweeping <= 500 Hz)
+-50 Hz. Never a second literal.

**Why:** the stages disagreed (chirp +-100, PING / tone ACK / MC-DPSK +-50), so a link 73 Hz off (a
5.2 ppm web SDR clock on 20m; un-compensated rigs are +-4-10 ppm) was detected and then never
answered. Wideband: a TCXO rig against an un-compensated one is ~5-7 ppm, 70-100 Hz at 14 MHz, and
the chirp and the OFDM band shifted 100 Hz stay inside a 3 kHz passband but for their outermost
~100 Hz. Narrowband: a 500 Hz IF filter loses a tenth of the band at 50 Hz, and a wideband sweep's
fragment reads as a narrowband pair at 58.9 Hz (BUG-FALSE-NARROWBAND-LOCK). The wider tone-ACK search
stays on the conservative candidate floor (2.2): `ack_noise_h0` at +-100 Hz found no CRC-passing
noise decode at z >= 1.9 in 20.8 armed hours (25 ms) and 9.4 (100 ms).

**Test:** `StreamingFramePolicy` (73 Hz wideband PING, narrowband 50 Hz), `ToneBurstAckRoundTrip`
(`test_acquisition_range_offsets`: +-90 Hz at 25 and 100 ms; noise at +-100 Hz), the GUI gate
`--cfo-hz 90`.

### INV-MONITOR-CFO-001: A monitor's direction receiver keeps the session CFO of its own sender (2026-12-07)

**Rule:** in `MonitorStation`, each followed session's two direction receivers hear BOTH stations. When any
receiver decodes a CRC-valid frame from station S (`isolateSessionCfo`, called from `handleReport` on every report,
duplicates included): the receiver that hears S takes its current session CFO state as its checkpoint, and every
other followed receiver (the other direction; both, for a frame from a third station) is restored to its
checkpoint. The state is `ModemEngine::SessionCfoState`: each decoder slot's `sync::CFOTracker::State` (estimate,
certificate, session reference, chirp pool, pending step) and the peer CFO. A receiver's first checkpoint is taken
when the follower connects it. Audio no receiver decodes changes nothing.

**Why:** a station's receiver hears only its peer (it is deaf while it transmits), and every CFO rule assumes it:
the other end's chirps vote in the session reference and two agreeing ones step it (INV-CFO-007), its control
frames (v2, not address-seeded) decode and certify their CFO via the step hypothesis, every delivered frame moves
the peer CFO. On the mixed-audio gate (listener at its own dial: ALPHA -0.45 Hz, BRAVO -7.75 Hz) the receivers
carried the other station's offset: ALPHA's TURNOVER read +1.0 / -1.2 / -7.7 Hz and BRAVO's reply -9.4 / -4.7 Hz.
The checkpoint follows ANY receiver's decode of the sender, not only its own receiver's: on a half-duplex channel
the air just heard was that sender's, so what its receiver learned since (from the sender's frames it did not
decode) is its own sender's.

**Proof:** same recorded audio, pre-change binary vs this one (`tools/monitor_qso_gate.sh --score-only DIR --tag
T`), 18 two-way runs at `--cfo-hz 7.3`: frames read more than 1 Hz from their sender's true offset 17 of 136 ->
7 (mean error 0.55 -> 0.32 Hz; the 7 left: MC-DPSK frames, whose report carries the decode CFO, Moderate handshake
chirp phantoms, one faded LTS reading); frames +1 (TURN_REQUEST, Good 10 dB seed 46) and -1 (BRAVO's reply, seed
48: a burst descriptor of the other station, BUG-MONITOR-FOREIGN-DESCRIPTOR); 18 one-way runs identical. Replay corpus IDENTICAL (the monitor is the only
caller); corpus gate 264 DATA frames, 0 false (unchanged).

**Location:** `src/gui/modem/monitor_station.cpp` (`isolateSessionCfo`, the checkpoint at CONNECTED in
`applyCommands`), `src/gui/modem/modem_engine.{hpp,cpp}` (`SessionCfoState`, `sessionCfoState`,
`restoreSessionCfoState`), `src/sync/cfo_tracker.hpp` (`CFOTracker::State`, `state`, `restore`).

### INV-MONITOR-INTERCEPT-001: An intercepted file is offered only when its CRC32 matches; its name is never trusted (2026-12-07)

**Rule:** the monitor (`MonitorTraffic`) offers a file it heard - to view, to save, on a TNC line or a prx line -
only in the CRC OK state (`FileState::Verified` in the code): every byte of the transfer held (the station's own
completion rule, `FileTransferController::checkAndFinalizeReceive`), inflated when COMPRESSED to at most its
declared size, that size exactly, and its CRC32 (`protocol::fileCrc32`, the sender's function) equal to the one its
FILE_START carried. Anything else is reported as CRC FAIL (why) or incomplete (bytes heard / size, holes), never
as a file. CRC OK is integrity against the channel, never authentication: every place it is shown says so (the
Monitor window's tooltips, the View subtitle); no user-visible text calls a file "verified". Saving, naming,
bounds and display follow INV-OFFAIR-001 (the station's own code): the name off the air through
`sanitizeOffAirFileName`, prefixed `<UTC>_<FROM>-<TO>_`, written by `writeOffAirFile` (exclusive, 0644,
quarantined) in a directory the operator chose, on `MonitorFileSaver`'s thread (never the render loop or the TNC
tick); auto-saves (the window's checkbox, TNC MONITOR SAVE) within `kOffAirAutoSaveBytesPerHour`. Bounded: 16 MiB
- 1 per transfer (bytes past its declared size dropped), one staged transfer a direction (as at the station), 64
MiB held across transfers in progress (the least recently heard goes first).

**Why:** a listener hears frames, not the session: it misses frames its stations' ARQ repaired, it cannot ask
for a resend, and a frame that passed its own CRC can still sit at the wrong offset if the monitor's view of the
session is wrong. The sender's CRC32 over the whole file is the one end-to-end check both ends of the QSO agreed
on; a file that fails it is not the sender's file, however complete it looks. And anyone can compute a CRC32: a
match says the bytes are the ones transmitted, not who transmitted them.

**Proof:** CTest `MonitorTraffic` (CRC OK out of order and with resends; compressed, its air length unknown
until the last chunk; CRC fail; a corrupted stream; the bomb capped at its declared size; incomplete at session
end and at the next FILE_START, holes counted, a lost compressed tail a hole; the held-bytes bound; the empty
file; the shared sanitizer on hostile names; exclusive suffixes; strict UTF-8 text detection; the View's escape),
`OffAirFileFuzz` (30000 random frames: held bytes bounded, nothing past its declared size, summaries
display-safe; a bomb and a compressed overrun fail), `TncSession` / `TncConsole` (MONITOR SAVE, the FILE / SAVED /
SAVEFAIL lines), `TncScenarioMonitor` (`monitor_file`: a TNC monitor reports `complete crc=ok` and saves the
sender's exact bytes). GUI gate (`tools/monitor_qso_gate.sh`, a real text file via `gui_qso_scenario.sh
--file-path`, sha256 of the intercepted file against the sent one): see docs/CHANGELOG.md (2026-12-07, "Monitor
intercepts files").

**Location:** `src/gui/modem/monitor_traffic.{hpp,cpp}` (`fileFrame`, `fileStart`, `keepBytes`, `stageOnly`,
`compressedOverrun`, `updateComplete`, `verify`, `boundHeldBytes`, `closeDirection`),
`src/gui/modem/monitor_files.{hpp,cpp}` (`interceptedFileName`, `writeInterceptedFile` over `writeOffAirFile`,
`MonitorFileSaver`, `looksLikeText`, `textPreview`), `src/protocol/file_transfer.{hpp,cpp}` (`fileCrc32`).

---

### INV-OFFAIR-001: Whatever comes off the air is bounded, sanitized, quarantined, escaped - and never opened (2026-12-07)

**Rule:** anyone can transmit, and a callsign can be forged; the CRC32 a file carries is integrity, not
authenticity. So, for the station's receive (`FileTransferController`, the GUI and the TNC alike), the TNC's move
into its receive directory and the monitor's interception, ONE implementation (`src/protocol/off_air_file.hpp`):
- **Bounded.** A transfer is at most `kFileTransferMaxBytes` (16 MiB - 1, the 24-bit field); a compressed file
  inflates to at most its declared size (`Compression::decompress(data, declared)` stops at its cap) and must be
  exactly that size, CRC32 matching, to be kept; bytes at or
  past the declared size are dropped on arrival; chunks ahead of a gap at most the size + 256 KiB; staging before
  FILE_START 256 KiB. A receive holds about twice its declared size at most. A message / binary object is at most
  `kMaxObjectWireBytes` (2^24, prefix included: what OBJECT_RESUME's 24-bit offset addresses), on every end: the
  sender refuses a larger payload (`Connection::payloadFitsObject`), a station's reassembly discards an object that
  grows past it and drops its remaining fragments (the session goes on), the monitor drops it (2026-12-10,
  BUG-REASSEMBLY-UNBOUNDED).
- **Sanitized.** A name off the air reaches the file system only through `sanitizeOffAirFileName` (an ASCII
  allowlist `[A-Za-z0-9._ -]`, one `_` per other character - tabs, bidi, zero-width, C1, invalid UTF-8 included -,
  space and dot runs made one, the basename, no leading dot, dash or space, no trailing dot or space, Windows device
  names prefixed, 100 bytes).
- **Quarantined.** `writeOffAirFile` creates a NEW file (exclusive create, `_1`..`_1000`, never an overwrite),
  mode 0644 (never executable), marked as downloaded from an untrusted source (macOS `com.apple.quarantine`,
  Windows `Zone.Identifier` ZoneId=3); auto-saves keep to `kOffAirAutoSaveBytesPerHour` (64 MiB, ~20x HF's
  fastest rung).
- **Never opened.** Nothing in the program opens, runs or previews a received file except the Monitor window's
  View: plain text only (a file that is not strict UTF-8 text gets no View), escaped, lines cut. Executable and
  script types are flagged (`executableFileType`).
- **Escaped.** Every display, log and command-port line shows off-air text through `include/ultra/display_safe.hpp`
  (`displaySafe`, `displaySafeText`, `displaySafeCallsign`): C0, DEL, bytes that are not strict UTF-8 -> `\xNN`;
  C1, the format characters (bidi, zero-width, BOM, tags), U+2028/2029 -> `\uXXXX`; a callsign shown in the
  callsign alphabet (A-Z 0-9 / -) only. Choke points: the logger (`ultra::log`), `guiLog`, the GUI Message Log
  (`appendRxLogLineNow`), the parked caller's name (`Connection::callDisplayName`), the TNC session's `onModemNotice` / `onModemMonitor`, the console's `print`, `jsonEscape`.
  What goes on the wire, into the address hashes, to the protocol's message delivery and out of the TNC's data
  port is never changed.

**Why:** a received name decides where bytes land (`../`, `C:\`, `con.txt`, `.bashrc`); a declared size decides
what a receiver allocates (a deflate bomb is ~1000:1); a file someone double-clicks runs; a byte string printed to
a terminal drives it (ESC), forges a log or TNC line (CR / LF: `X\nCONNECTED ...` in a callsign), or lies about a
name (`invoice<RLO>txt.exe` shows as `invoiceexe.txt`). The operator's 2 AM view of the shack must not be steerable
by whoever keys up on the frequency.

**Proof:** CTest `OffAirSafety` (hostile names, display escapes, JSON, executable types, the writer's exclusive
create / suffix / mode bits / macOS quarantine xattr, the budget), `OffAirFileFuzz` (directed and 20000 random
payloads through `FileTransferController`, 30000 random frames through `MonitorTraffic`, deflate bombs at 20000
bytes and at 16 MiB - 1, corrupt deflate: no crash, held bytes bounded throughout, every file written under a safe
name inside the receive directory with the quarantine mark; not labelled slow, so CI's sanitizer job runs it), `FileTransferController`, `MonitorTraffic`, the GUI gate's
file transfer (CHANGELOG 2026-12-07).

**Location:** `include/ultra/display_safe.hpp`; `src/protocol/off_air_file.{hpp,cpp}`;
`src/protocol/file_transfer.cpp` (`processFileStart`, `processFileData`, `checkAndFinalizeReceive`);
`include/ultra/logging.hpp` (`log`); `src/gui/app.cpp` (`guiLog`, `appendRxLogLineNow`, the message, incoming-call,
connected and file-received sinks); `src/tnc/tnc_session.cpp`, `src/tnc/tnc_bridge.cpp` (`onMessageReceived`,
`onFileReceived`, the CONNECTED callsign), `src/tnc/tnc_monitor.cpp`; `tools/ultra_tnc.cpp` (`print`, the MONITOR
SAVE budget); `src/main.cpp` (prx); `src/diagnostics/redaction.cpp` (`jsonEscape`); the monitor
(INV-MONITOR-INTERCEPT-001).


---

### INV-FILE-START-ORDER-001: only an in-order FILE_START opens or switches a file receive (2026-12-08)

**Rule:** the sender runs one file transfer at a time, so a FILE_START in the ARQ's in-order delivery is the
sender's own statement that what it sent before is over. A receiver RECEIVING X that is delivered, in order, the
FILE_START of an unfinished Y != X reports X cancelled, records X finished (its late frames dropped, its START
never reopens) and opens Y; chunks of Y that arrived first stay staged for it. Decided by delivery order, never by
id order (ids wrap at 255). The same holds for an in-order payload the file layer does not own (a message's or
binary object's first fragment, or a single-frame one): the sender starts one only after its file stopped SENDING
with nothing in flight, so it ends a stale receive the same way (2026-12-10, BUG-MESSAGE-FRAGMENT-EATEN-BY-STALE-FILE);
and inside an object's reassembly a fragment is content even while a file is received. A FILE_START outside the in-order delivery - the below-window salvage
(`SelectiveRepeatARQ::salvageBelowWindowFileFrame`, flagged by `lastRxWasBelowWindowSalvage()`) - never opens or
switches a receive: it can only repeat the active transfer's START on a re-grid (BUG-ARQ-SEQ-COLLISION).

**Why:** the receiver used to ignore every FILE_START while RECEIVING. When the sender's single FILE_CANCEL was
lost, the next file's frames were all ACKed and dropped: the sender reported it sent, the receiver never got it
(BUG-FILE-LOST-CANCEL-DROPS-NEXT). FILE_CANCEL is now an early notice; correctness does not depend on it.

**Depends on - the sender's completion gate:** a transfer X that COMPLETES is never declared done while ARQ frames
are in flight (`FileTransferController::maybeCompleteSend`, `src/protocol/file_transfer.cpp:243`, the gate installed
at `src/protocol/connection.cpp:153`: `arq_.getTxInFlightBytes() == 0`), so the next transfer's FILE_START is only
ever sent after every frame of X was ACKed - received. That is what makes the switch safe against the era-change
salvage (`discardRxStateForEpochAdoption`), which delivers buffered slots ahead of a hole: it can deliver Y's START
before frames in a hole, but those can never be frames of a completed X. (A cancelled X is abandoned by its sender:
frames of it still in a hole are dropped as a finished transfer's, which is the intended outcome.) Removing or
weakening that gate makes this switch abandon a completed transfer's last frames - change both together.

**Where:** `FileTransferController::processFileStart` / `abandonRxForNewerTransfer` / `processFileData`
(`src/protocol/file_transfer.cpp`); `Connection::handleDataPayload` (`connection_handlers.cpp`).
Tests: `FileTransferController` (lost cancel, abandoned transfer stays closed, salvaged START never switches,
chunks before the START survive the switch), `Protocol` ("Next file after a lost sender FILE_CANCEL is received"),
`SelectiveRepeat` ("Below-window FILE frames salvaged", unchanged).
---

### INV-SESSION-PEER-001: a bound session acts only on its peer's frames (2026-12-10)

**Rule:** while a session is bound (state not DISCONNECTED, peer callsign known), a frame addressed to this
station whose `src_hash` is not the peer's is dropped before any handler or ARQ window, on every receive path
(`Connection::isThirdStationFrame`, `onFrameReceived` and `onBurstGroupReceived`). The CONNECT family is the
only exception: a call from another station is the handshake's to answer.
The same filter decides what measures the link (`Connection::rxFrameMeasuresOurLink`, A4): only a frame of
our link, compact or passing the filter, feeds the SNR scalar and the connect pool, and resets the silence clock
that ends a dead session.
**Why:** a stranger's DISCONNECT closed the session and its DATA entered the window
(BUG-THIRD-STATION-FRAMES-IN-SESSION). **Test:** WaveformFollow `test_session_handles_only_its_peers_frames`.

### INV-OBJECT-EPOCH-001: a message/binary object lives in one move epoch (2026-12-10)

**Rule:** every fragment of an object carries the move epoch it started in. The receiver ends a half-reassembled
object on any in-order frame of another epoch (its prefix kept for an OBJECT_RESUME; a below-window salvage
excepted, `Connection::handleDataPayload`). So every sender path that stops sending a started object changes the
epoch: a geometry change that cannot wait for the object re-grids it (`applyDataMode`: forced bump, then
OBJECT_RESUME from the acknowledged prefix, or byte 0), a terminal ARQ failure and Stop TX fail it with a forced
bump (`drainDeferredArqFailureAbort`, `abortTxNow` once its first fragments went out); every other geometry
change waits for the object (`hasGeometryBoundDataOperation`), and the MC-DPSK rung changes keep the epoch (same
rate and codewords, the frames go on).

**Why:** the receiver used to cut only on the EPOCH_REBASE frame: an unanchored salvage's file chunk completed a
dead message (BUG-SALVAGE-COMPLETES-STALE-OBJECT). Stop TX between two bursts kept the epoch, and the next message
was delivered appended to the stopped one's prefix (BUG-STOP-TX-STITCHES-OBJECTS).

**Test:** `ConnectionAdaptive` `test_salvaged_file_frame_never_completes_a_stale_object`; `WaveformFollow`
`test_two_station_message_survives_mid_object_rate_change` / `_crossing`,
`test_stop_tx_between_bursts_never_stitches_objects`.

### INV-FILE-CANCEL-ID-001: a FILE_CANCEL names the transfer it cancels and acts on no other (2026-12-10)

**Rule:** FILE_CANCEL's `payload[0]` is the transfer id (the FILE_START / FILE_DATA id) of the transfer it cancels;
0 = unnamed (an older peer). Every FILE_CANCEL a station sends - its cancel, its re-asserts, its confirmation of the
peer's cancel - names that transfer (`Connection::file_cancel_id_`). A received FILE_CANCEL cancels the transfer in
flight only when it names it (or names none, or that transfer has no id); one naming another transfer is a
confirmation of an earlier cancel: it clears the re-assert and changes nothing else. A peer FILE_CANCEL never touches
this station's not-yet-started queued file (only its own operator's cancel / Stop TX, or the session's end, fails
that). The receive drain after a cancel and its re-asserts end at once on a FILE_START / FILE_DATA of another
transfer id: that is the next file, not a late frame of the cancelled one.

**Why:** without the id a confirmation and a new cancel were the same frame. A next file submitted right after a
cancel waited in the queue for the cancel's guard; the peer's confirming FILE_CANCEL then killed it there, or - once
started - in flight, and the receiver's 5 s drain dropped (and re-asserted the cancel against) its first frames
(BUG-FILE-CANCEL-NAMES-NO-TRANSFER).

**Where:** `ControlFrame::makeFileCancel` / `fileCancelTransferId` (`src/wire/v2_frame.*`);
`Connection::handleFileCancel` (`connection_handlers.cpp`), `cancelFileTransfer` / `transmitFileCancelControl`
(`connection_data.cpp`), the drain in `Connection::onFrameReceived` (`connection_arq.cpp`);
`filePayloadTransferId` (`wire/file_payload.hpp`), `FileTransferController::activeTransferId` (`file_transfer.hpp`). Tests: `Protocol` ("Next
file right after our cancel survives the peer's confirmation"), `ConnectionAdaptive`
(`test_file_cancel_acts_only_on_the_transfer_it_names`, the peer-cancel arm of
`test_queued_file_dropped_reports_failure`), `FrameV2`.
---

### INV-MONITOR-SEED-001: A monitor shows a frame it decoded without the session's addresses only on a confirmed seed (2026-12-07)

**Rule:** a compact OFDM DATA frame carries no address: its turbo CRC-32C is XORed with its direction's seed,
`ofdm_frame::sessionCrcSeed(src, dst)` (INV-OFDM-FRAME-001). A monitor receiver that has no session addresses (a
scout: `MonitorStation::makeScout`, the wideband and the 500 Hz one) decodes such a frame
(`ofdm_frame::decodeSeedSearch`, through `StreamingDecoder::decodeOfdmTurboFrameSeedSearch`):
1. against the seeds the monitor knows (`MonitorSeedBook` hypotheses: both directions of every followed session,
   the directions known by seed alone) - verified = that seed's full CRC-32C and the compact header's CRC-16;
2. else, if the turbo decoder CONVERGED (`turbo::Stop::Stuck`: two iterations without a decision flip), it solves
   the seed the codeword was sent with, s = crc32c(info) XOR the transmitted CRC. A solved seed is a CANDIDATE: it
   must pass the header CRC-16 (XOR s's low 16 bits), a length that fits and the PRBS pad after it; it is a FAILED
   decode for the receiver (no state moves, no chase combining) and is never shown until `MonitorStation::
   noteSeedCandidate` confirms it - (a) its seed is a direction the monitor knows, (b) its seed is `sessionCrcSeed`
   of a pair of stations heard together on the air (either order; at most 2 x 64 pairs), or (c) another held
   candidate of the same seed carries a different sequence number (two transmissions). (c) shows the direction
   under placeholder addresses (`?N`: 24-bit values drawn so that they never equal a hash heard on the air or a
   station's) until a frame names the pair (`MonitorEvent::Kind::Identified`). Held: at most 32 seeds x 16 frames
   (`kMaxPendingSeeds`, `kMaxHeldFramesPerSeed` = the SR window), expired after the longest silence a session
   survives (`SessionFollower::longestSilenceHorizonMs`).
A session whose CONNECT was not heard is joined by any v2 frame that names two assignable stations (a control frame,
a v2-layout DATA frame; not the handshake, a burst descriptor, PING / PONG / BEACON, never a placeholder pair, never a
pair whose session ended within the close timeout).
Nothing of this runs on a station: `turbo::DecodeOptions::extra_crc_seeds` is empty and `solve_crc_seed` false
unless a `MonitorSeedBook` is set, and only `MonitorStation` sets one.
**MC-DPSK (2026-12-10, BUG-MONITOR-MCDPSK-NO-JOIN):** a compact MC-DPSK DATA frame (INV-MCDPSK-FRAME-001) is
joined the same way, by the wideband scout's dual-listen MC-DPSK decoder (`StreamingDecoder::
decodeMcDpskCompactFrame` -> `mcdpsk_frame::decodeSeedSearch`), on the first frame of a burst at every hypothesis
the station's first-frame trial already tries (16-FSK / 16-FSK-F / DQPSK x the ladder's codeword counts), on its
continuation frames and the CFO-step retry at the burst's rung. The decoder enters the search only with a seed
book and no session addresses (`mcDpskSessionAddressed()`): a station's receiver decodes exactly as before, and
`mcDpskSeedSearchDecodes()` counts the search's decodes (0 on a station, CTest `MonitorStation_addresses`).
Differences from OFDM: (1) the frame has no header CRC, so a candidate passes `mcdpsk_frame::candidateFrameShape`
(VERSION_V2 set, a length that fits, every byte after the payload zero); (2) one chirp carries one frame: the
candidates of all its hypotheses are reported only when they agree on one seed (`reportMcDpskSeedCandidates`;
a disagreement is counted, `JoinStats::mcdpsk_ambiguous`), and that candidate fixes the burst's rung and geometry
- its continuation frames are demodulated there, the first frame is final (no later stage re-solves it); (3) the
book keeps every direction in the OFDM seed space (`ofdm_frame::ofdmSeedOfMcDpskSeed`: the MC-DPSK seed XOR
"OFDM"), so an MC-DPSK and an OFDM frame of one direction confirm each other - but each waveform has its own
candidate hold (`MonitorStation::pending_[0]` OFDM, `[1]` MC-DPSK, 32 seeds each): one waveform's junk never
evicts the other's real candidates; (4) the CPU bound: the solve runs only while the live monitor's audio backlog
is under `MonitorRunner::kSeedSolveBacklogSamples` (2 s); past it a first frame is decoded against the known seeds
only and the skip is counted once per chirp (`JoinStats::mcdpsk_solve_skipped`, `MonitorRunner::
seedSolvesSkipped`). False accept: a candidate needs a converged wrong codeword (measured 0 of 20,160 hypothesis
decodes on unstructured junk, 95 % bound 1.5e-4; deterministic on a carrier and on a 16-FSK-F frame read as 16-FSK)
that passes the frame shape (every one of the 112 converged junk codewords failed it), whose chirp's hypotheses
agree, and then the same independent 32-bit confirmation (<= 2^-25).

**Why:** a monitor that tuned in mid-QSO, or lost the CONNECT to its own fade, held nothing to decode the session's
DATA frames with. The seed solve finds the direction from the frames themselves; the confirmation keeps a wrong
codeword out. False accept, per wrong codeword the turbo decoder converges on: it becomes a candidate with the
header CRC-16 (2^-16) times a length that fits and its pad (summed over the lengths, about 2^-16) - about 2^-32 - and
its seed is then a random 32-bit value that confirmation must match independently: one of the <= 32 held seeds (c),
of the known directions (a) or of the <= 128 heard-pair seeds (b), each <= 2^7 x 2^-32 = 2^-25 - about 2^-57 per
wrong converged codeword in all. A near-codeword whose bit errors sit only in the CRC field's upper half passes the
header and pad checks (they are the frame's own) with a wrong seed: the same independent 32-bit match keeps it out
(<= 2^-25). A frame verified against H hypotheses: H x 2^-32 (CRC) x 2^-16 (header) per decode, 2^-43 at H = 32 -
below a station's own acceptance (a v2 frame: plain CRC-32C, 2^-32).

**Proof:** CTest `MonitorJoin` (codec: seed solve and extra seeds; false accept measured: 600 noise blocks, 0
converged; 960 frames on the waterfall, 536 candidates all the frame sent, 0 false, 0 verified with a wrong seed;
another session's frames never verify) and `MonitorStation` (end to end: held, confirmed by the second frame,
placeholders, identified by a TURN_REQUEST, the next frame under the stations' addresses; join off sees nothing;
30 s of noise shows nothing). Tuned in mid-QSO on the replay corpus and the mixed-audio gate (106 + 80 late runs):
0 false frames (0 misattributed; the one frame the corpus score could not match is a DISCONNECT the sender's log
shows it sent); all 68 candidates logged on the 25 % cuts carry the true seed; 10 minutes of
noise: no candidate (`docs/MONITOR_MODE_DESIGN_2026_12_07.md` "Step 5", Measured).

**Location (MC-DPSK):** `src/protocol/mcdpsk_frame.{hpp,cpp}` (`decodeSeedSearch`, `candidateFrameShape`,
`rebuildFrame`), `streaming_mcdpsk_decode.cpp` (`decodeMcDpskCompactFrame`, `reportMcDpskSeedCandidates`,
`decodeMcDpskCompactFirstFrame`, `continueMcDpskCompactBurstAfterLostFirstFrame`), `monitor_runner.cpp` (the
backlog bound); CTest `MonitorJoin` (codec), `MonitorStation_mcjoin` (end to end) and `MonitorStation_mcbehind` (the CPU bound).
**Location:** `src/fec/turbo_codec.{hpp,cpp}` (`DecodeOptions::extra_crc_seeds`, `solve_crc_seed`),
`src/protocol/ofdm_data_frame.{hpp,cpp}` (`decodeSeedSearch`, `parseHeaderWithSeed`, `padMatches`,
`rebuildFrame`), `src/gui/modem/monitor_seed_book.hpp`, `streaming_ofdm_decode.cpp`
(`decodeOfdmTurboFrameSeedSearch`), `monitor_station.cpp` (`makeScout`, `noteSeedCandidate`, `identifyPair`,
`joinSession`).

---

### INV-MONITOR-TEXT-001: A text object started out of step is shown only whole and only as text a line can hold (2026-12-08)

**Rule:** a direction the monitor did not hear from an object boundary is out of step (a fragment's first byte may
be content, not a payload type). A delivered DATA frame there whose payload reads `{TEXT_MESSAGE_OBJECT (0x04),
id != 0}` starts a text object PROVISIONALLY (`startsTextObject`): it is reassembled as an in-step one, and when
its last fragment completes it, it is shown only if (1) it is still a text object, (2) its text passes
`plausibleText` - strict UTF-8 (shortest form, no surrogates, nothing past U+10FFFF; `display_safe_detail::
decodeUtf8`), no C0 control but TAB / LF / CR, no DEL, no C1 - and (3) its id is not one the direction delivered.
Anything else ends it unseen: a failed test; a skipped seq (`skipTo`); a frame of another move era, or a binary
frame (`deliver`: dropped, never resumed - OBJECT_RESUME continues only an object whose start was trusted);
`kMaxObjectBytes`. A dropped provisional object leaves the direction out of step until the next object end, as
before. Its FILE_START cannot be trusted either (`fileFrame(..., trusted = !provisional)`). The flag moves with the
direction (Identified) and is cleared at every reset of the reassembly.

**Why:** a monitor that joins mid-QSO (INV-MONITOR-SEED-001) lost the first message of every direction it heard
from mid-session - in a chat that is often the only one (`monitor_late`: one of three messages shown). The test is
sound because of who makes a fragment's first byte: inside a TEXT object it is a byte of its sender's text, and
0x04 there is the EOT control, which no chat line or TNC `SENDMSG` line holds; a text object that starts there would
also need its whole tail to pass the test. A random byte string of n bytes passes with probability about 0.47^n
(98 of 256 single bytes, or a well-formed multi-byte character, per position): 1.5e-10 at 30 bytes, so a binary
block's or a compressed payload's fragment is not shown.

**Residual (stated, not closed):** a sender whose own text holds 0x04 exactly at a fragment boundary, followed by
text that passes, is shown as a message: that fragment's tail, the byte after the 0x04 read as the id. The same
holds for a binary block (BINARY_OBJECT in DATA frames) whose bytes happen to be 0x04 then clean text from a
fragment boundary on. Only a sender that puts an EOT control (or such bytes) on the air can cause it, and what is
shown is that sender's own bytes, escaped as every off-air text is (INV-OFFAIR-001) - never a garbled mix.

**Proof:** CTest `MonitorTraffic` (12b: a joined direction's single-frame and multi-fragment first messages shown,
once; first heard in its middle: not shown, the next one is; a 0x04-led middle fragment followed by an ESC
sequence, a binary block's 0x04-led fragment: nothing; the residual case pinned; an id already delivered not
shown again; a skipped seq and a move-epoch change drop it; id 0 starts nothing; 12: the provisional object moves
with an Identified direction). `tools/tnc_scenario.py --scenario monitor_late` (report: messages after the join).

**Location:** `src/gui/modem/monitor_traffic.cpp` (`startsTextObject` :52, `plausibleText` :62, `dropProvisional`
:330, `deliver` :352, `completeObject` :476), `monitor_traffic.hpp` (`Direction::provisional` :155).

---

### INV-CALLBOOK-001: A remembered callsign is learned only from its own hash and never shown as one heard (2026-12-08)

**Rule:** the callbook (`src/gui/modem/callbook.{hpp,cpp}`) names a 24-bit address with a callsign from an earlier
session. (1) `Callbook::learn(call, hash)` keeps a callsign only if it is one - A-Z 0-9 / -, 3..9 characters (what
a ConnectFrame carries) - and `hashCallsign(call) == hash`, the address it came with. It learns from a heard
handshake frame (CONNECT / CONNECT_ACK / CONNECT_NAK: `MonitorStation`, its src callsign and src hash) and from
this station's own sessions (`Connection::on_session_callsigns_` at CONNECTED: its own callsign, and the peer's as
the peer's handshake frame named it with that frame's src hash; `StationCore` wires it for the GUI and the TNC
alike). (2) A hash two remembered callsigns share names nobody. (3) A remembered name is never shown as a heard
one: `MonitorStation::nameOf` returns it as `~CALL` only when no handshake named the hash since the monitor started;
the GUI shows it dimmed with a tooltip ("remembered from an earlier session (matched by its 24-bit address
hash)"), the TNC writes `0xHASH~CALL`, the saved log explains `~`. (4) The file (`callbook.txt` beside the GUI's
settings.ini; `--callbook` / `callbook=` or the per-user `ultra_tnc` config directory for the TNC; `none` = off) is
plain text, `CALLSIGN YYYY-MM-DDTHH:MM:SSZ` per line, read back strictly (any other line skipped, the hash
recomputed, at most `kMaxFileBytes` read and `kMaxEntries` = 4096 kept, the least recently heard evicted), written
whole to a temporary file and renamed over the old one after merging what the file holds now, by
`CallbookWriter` on a thread of its own - never on the render loop or the TNC tick that feed the receiver. It
stays on the computer: no frame, report bundle (`ultra_report`'s fixed file list) or log line carries it (the
logs give a count, not the path).

**Why:** a monitor that tuned in after the handshake shows a station it has worked or heard many times as its hash.
A name for a hash is a guess: 2^24 addresses, so any callsign learned without its hash check (a corrupted or
forged CONNECT whose callsign and address disagree) or shown like a heard one could put a wrong station's name on a
transmission - the check keeps the file consistent with the hash function, the marking keeps the guess visible.

**Proof:** CTest `Callbook` (wrong hash, case, alphabet, length; an ambiguous pair 25XKVSD / N3NH8WNKD = 0xC44590;
hostile lines - ANSI escape, bidi override, C0, two spaces, a hash field, impossible dates, 5000 bytes, 10
characters; a 100 000-line file read to its byte bound; round trip merged with another writer's; eviction;
the writer thread; Connection's session callsigns from both ends of a handshake), `MonitorStation` (8: learned from
a heard CONNECT, a CONNECT_NAK's hash-only peer named `~CALL`), `TNCSession` (`0xABCDEF~VK2XYZ`, escaped).

**Location:** `src/gui/modem/callbook.cpp` (`learn` :87, `nameFor` :134, `mergeText` :193, `save` :231,
`CallbookWriter::saveIfDirty` :315), `monitor_station.cpp` (`nameOf` :585, learning :1255),
`src/protocol/connection_session.cpp:986` (`on_session_callsigns_`), `connection_handlers.cpp:309`, `:754`,
`station_core.cpp:73`, `src/tnc/tnc_monitor.cpp` (`station`), `src/gui/widgets/monitor_window.cpp`
(`stationText`), `src/gui/app.cpp:423`, `tools/ultra_tnc.cpp:702` (`openCallbook`).

---

### INV-CFO-002: CFO Must Be Applied BEFORE Demodulation

**Rule:** Call `setFrequencyOffset()` BEFORE `process()`. Never after.

**Why:** CFO correction happens sample-by-sample during baseband conversion. If you set it after processing, it's too late.

**Correct order:**
```cpp
waveform->reset();
waveform->detectSync(samples, result);
waveform->setFrequencyOffset(result.cfo_hz);  // BEFORE process!
waveform->process(samples);
```

**Wrong order (WILL FAIL):**
```cpp
waveform->process(samples);
waveform->setFrequencyOffset(cfo);  // TOO LATE!
```

---

### INV-CFO-003: CFO Simulation Must Use Hilbert Transform

**Rule:** To simulate CFO in test signals, use Hilbert transform for single-sideband frequency shift. Simple `cos(2π·CFO·t)` multiplication creates mirror images.

**Why:** Real frequency shift is `e^{j·2π·CFO·t}` multiplication on complex signal. For real signals, we need Hilbert transform to get the analytic signal first.

**Correct implementation:** see the FFT/Hilbert CFO injection used by the maintained simulator/test tools.
```cpp
// 1. Compute Hilbert transform (imaginary part)
std::vector<float> hilbert = computeHilbert(signal);

// 2. Create analytic signal: z = signal + j·hilbert
// 3. Multiply by e^{j·2π·CFO·t}
// 4. Take real part
for (size_t i = 0; i < signal.size(); i++) {
    float phase = 2.0f * M_PI * cfo_hz * i / sample_rate;
    float cos_p = std::cos(phase);
    float sin_p = std::sin(phase);
    signal[i] = signal[i] * cos_p - hilbert[i] * sin_p;
}
```

**Wrong (creates images):**
```cpp
signal[i] *= std::cos(2.0f * M_PI * cfo_hz * i / sample_rate);  // WRONG!
```

### INV-OFDM-MIRROR-001: every OFDM symbol FFT of the real input is cleared of the input's mirror image (2026-12-12)

**Rule:** the OFDM demodulator mixes the REAL receive audio down by center + CFO; the mixed signal
`b = (v + conj(v) p^2) / 2` (v the wanted baseband, p the applied phasor) holds the input's
negative-frequency half 2 x (center + CFO) below the band. Every symbol FFT the demodulator takes
(`extractSymbol`: LTS, Wiener pre-pass, data) removes it from the carrier bins
(`cancelMirrorImage`, `channel_equalizer_baseband.cpp`): `C = G B - p_s^2 (G K) conj(B)`,
`K[m][q] = K(-q - m - nu)` the fractional-shift DFT kernel, `nu = 2 (center + CFO) N / fs`,
`G = (I - K conj(K))^-1`, exact to rounding; a no-op (bit-exact) when `nu` is a whole bin (0 Hz CFO).
Any new FFT of the mixed-down real input cancels the image the same way or takes an analytic signal
first.

**Why:** at 0 Hz the image lands on bins orthogonal to the carriers (3000 Hz = 64 wideband bins, 128 at
500 Hz) and hides; at any other CFO it is off the grid by 2 CFO / bin spacing and its Dirichlet tails
leak into every carrier, 1/d of the distance (6 bins for the lowest wideband carrier). Before the fix a
50 dB channel with the transmitter 7 Hz off read 21 dB on the lowest wideband carrier and 27 dB frame
EVM (45 at 0 Hz); every real QSO has a dial offset and the GUI gate runs at 7.3 Hz
(BUG-OFDM-RX-MIRROR-IMAGE). Iterating `C = B - p_s^2 K conj(C)` gains only ~9 dB a pass: the 59
carriers' leaks add coherently.

**Test:** CTest `OFDMMirrorImage` (wideband 7 / 12 Hz, 500 Hz 3 / 5 Hz: every carrier within 3 dB of 0 Hz).

---

## Chirp Detection Invariants

### INV-CHIRP-001: Use Complex Correlation for Chirp Detection

**Rule:** Always use I/Q (complex) correlation, never real-only correlation.

**Why:** Real correlation oscillates at the CFO beat frequency, causing position errors. Complex correlation magnitude is CFO-invariant.

**Correct:**
```cpp
float corr_I = sum(signal * cos(chirp_phase));  // In-phase
float corr_Q = sum(signal * sin(chirp_phase));  // Quadrature
float magnitude = sqrt(corr_I*corr_I + corr_Q*corr_Q);  // CFO-invariant!
```

**Location:** `src/sync/chirp_sync.hpp:373` (`initFFT`: the analytic templates cos + j sin) and `:497`
(`detectChirpTemplateFFT`: the magnitude of the complex correlation). Since 2026-12-06 the FFT path is
the only chirp correlation: the time-domain one (`computeComplexTemplateCorrelation`, on a 1 ms grid at the
fixed 0.15) took the down-chirp search near a window's end (BUG-CHIRP-TD-COARSE-GRID)

---

### INV-CHIRP-002: Dual Chirp Gap Timing Gives CFO

**Rule:** CFO is calculated from the gap change between up and down chirp peaks.

**Formula:**
```
expected_gap = chirp_length + gap_duration  (samples)
actual_gap = down_pos - up_pos
gap_error = actual_gap - expected_gap
CFO = gap_error / (2 × cfo_to_samples)

where: cfo_to_samples = sample_rate / chirp_rate = 48000 / 4800 = 10 samples/Hz
```

**Why opposite shifts:**
- Up chirp (300→2700 Hz): CFO shifts correlation peak LEFT by CFO×10 samples
- Down chirp (2700→300 Hz): CFO shifts correlation peak RIGHT by CFO×10 samples
- Total gap change = 2 × CFO × 10 samples

**Location:** `src/sync/chirp_sync.hpp:260-280` (`detectDualChirp`)

**cfo_to_samples depends on the chirp:** 10 samples/Hz on the wideband chirp, 96 on the narrowband
handshake chirp (500 Hz in 1 s). A bound on a CFO-dependent timing quantity must be written in Hz and
converted with the chirp's own rate, never as a fixed sample count (BUG-NARROW-PING-GAP: 1000 samples
was +/-50 Hz wideband and +/-5.2 Hz narrowband).

---

### INV-SYNC-CHIRP-002: a normalized chirp correlation never exceeds 1 (2026-11-10)

**Rule:** `detectChirpTemplateFFT` normalizes by window energies from a DOUBLE running sum, floored
at 1e-6 of the whole buffer's energy. Never normalize an FFT correlation by a window energy that can
fall below the FFT's rounding noise.
**Why:** the FFT correlation's rounding noise (about u log2 N of sqrt(E_buffer E_template)) sits at
every lag, however quiet the window there. Divided by a near-zero window energy it gave 3477 and
false chirps that hid real ones (BUG-CHIRP-NORM-SILENCE, a 44.1 kHz WAV).
**Test:** `CliLoopback`; scan of a resampled multi-frame file (CHANGELOG 2026-11-10).

---

### INV-SYNC-LTS-001: an LTS lock is the TOP of the first peak, placed by the matched filter (2026-11-10)

**Rule:** `detectDataSync` may stop at the first high-confidence Schmidl-Cox peak (later identical
data symbols make false peaks), but it reports that peak's location, not its confidence crossing
and not the maximum of its flat top: when the matched filter against the known LTS clearly sees
the peak, the lock is the matched filter's maximum over the WHOLE peak region (one symbol either
side of the crossing; searching one side only finds its side peak at the second LTS symbol, one
symbol late). Never report a threshold crossing as a timing.
**Why:** two identical LTS symbols give a Schmidl-Cox peak about one symbol wide whose top is
flat; at high SNR it crosses 0.95 tens of samples before the start. Every member of a burst is
sliced at stride from this lock (INV-SCO-001), so the error hit whole groups: ~33 samples early,
~6 dB of EVM (BUG-LTS-EARLY-EXIT).
**Test:** `WaveformLoopback` (`test_ofdm_chirp_data_preamble_timing_high_snr`).

### INV-SYNC-LTS-002: the light-LTS acceptance rule never reads the session's rung (2026-12-11)

**Rule:** `signal_policy::lightSyncThresholds` takes the grid (wideband / 500 Hz), the connection
state, the reject streak and the window - never the modulation or code rate. The warm cadence window
takes `kWarmWindowFloor` with no weak band and the WARM position gate below it; a cold window takes the
connected floors and their reject-streak ladder. Any future change to a floor derives it from the
score's noise law over the window (`ltsPairNoiseThreshold`) for that grid, the same for every rung.
**Why:** the score is the light LTS's - its designed cell on every carrier, identical for every rung
(and since 2026-12-12 never clipped, INV-TX-LTS-UNCLIPPED-001)
- so neither its noise law nor its value on a real frame depends on the payload constellation. A rule
keyed on "QPSK or BPSK" (written 2026-02, when the other OFDM rungs were differential) sent coherent
8PSK-64QAM to the differential rung's warm floor, 0.25, under the window's noise ceiling (~0.44): a
dense-rung frame whose LTS sat in a fade was placed at a noise peak instead of its predicted position
(BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION).
**Test:** `StreamingSignalPolicy` (`test_light_sync_thresholds_same_for_every_rung`: the production
decoder in a connected session at BPSK-64QAM, wideband and 500 Hz, gets one rule); `SyncControllerPhase`
(`test_warm_window_subfloor_score_takes_the_predicted_position`: a warm score under the floor goes to the
predicted position).

## Structure Acquisition Invariants (2026-11-08; the only connected group-start search since 2026-12-04, R15)

### INV-SYNC-STRUCT-001: Structure detection is for GROUP STARTS only

**Rule:** `IWaveform::detectFrameStructure` runs only in the connected group-start search
(`searchForSync`, `structure_anchor_search` — where a handshake-less receiver waits for the dual
chirp, `sync::chirpGroupAcquisition`). Never
route `detectDataSync` or the warm cadence window through it. (Since 2026-12-05 the connected search
at any unknown position IS this group-start search, INV-SYNC-STRUCT-006.)

**Why:** its template spans at least 10 symbols (wideband 11 200 samples, 500 Hz 53 760); the warm
narrow window is 4 416 samples, so it can never fire there. The first build hooked it into
`detectDataSync` and stalled every transfer at 6 % (no data frame was ever acquired → RTO loop).

**Location:** `streaming_sync_acquisition.cpp` `searchForSync`; test `FrameStructureDetector` §5.

### INV-SYNC-STRUCT-002: Test BOTH marker hypotheses

**Rule:** a group-start frame carries LTS1 negated (`markFirstLTSSymbolForBurstGroup`). Any
coherent statistic that sums LTS1-referenced and LTS2-referenced pairs together must evaluate
both signs (χ₊ = Σ|B+A|²/n, χ₋ = Σ|B−A|²/n) and count both in the union bound.

**Why:** the single sum cancels on marked frames: the marked head was missed, the unmarked
frame 2 locked as a "group start", and every member was dropped as HEADNULL.

**Location:** `ofdm_chirp_waveform.cpp` `detectFrameStructure` (`chiOf`); test §6.

### INV-SYNC-STRUCT-003: The search window is derived, not chosen

**Rule:** window = template span + `SyncController::kSearchBacktrackSamples` +
`kRmsProbeSamples` (`structureSearchWindowSamples`). Once the RMS probe sees a frame, the window
starts one backtrack before the cursor, so the frame can begin up to backtrack + probe into it.
Change the backtrack or the probe only through those constants. The template span is derived too
(2026-12-05, `structureTemplateSymbols`): LTS pair + the data symbols of the grid's one-codeword
control frame (the shortest connected frame), plus one symbol of timing - 9 + 1 symbols wideband,
23 + 1 at 500 Hz. Never a constant shared by grids: 9 symbols on 21 carriers held too few known cells
to find a 500 Hz data frame below ~9 dB per cell (BUG-STRUCTURE-TEMPLATE-WIDEBAND-LENGTH). The
template cache is keyed by the grid (FFT, carriers, pilot spacing, length).

### INV-SYNC-STRUCT-004: The threshold comes from a false-lock budget

**Rule:** per-pass budget = (false locks per hour) × `CORRELATION_STEP` / (3600 · fs), split by
the detector over candidates × templates × 2 marker hypotheses; threshold = Gamma(K,1) inverse
survival. Never replace it with a tuned χ number.

### INV-SYNC-STRUCT-005: Where the chirp stays

**Rule:** handshake (PING/PONG/CONNECT), MC-DPSK, OFDM_NARROW, the session-first burst and the
handshake-confirmation window (the half-open MC-DPSK CONNECT fallback needs a dual-chirp lock),
and RTO resends (no ACK evidence ⇒ cold re-anchor). A chirp-less burst start gets the settling
lead-in fill (30 ms silent T/R floor first).

### INV-SYNC-STRUCT-006: The light LTS searches only where the warm cadence predicts a frame (2026-12-05)

**Rule:** a connected receiver runs the light-LTS detector (`detectConnectedLightSync`) only on the DUE
warm cadence window: the frame contiguous with the last one decoded (a kept descriptor's group head,
the next frame of a turn decoded frame by frame), the plan active or waiting for its samples, no miss
since that frame (`frame_arrival_policy::cadenceWindowDue`). Any other light pass - the prediction
missed, behind the cursor, ahead of it, or absent - arms the group-start search
(`expect_full_ofdm_anchor_`) in `SyncController::acquireSearchWindow`, under the ring lock and
atomically with the plan, and yields no window. Never reintroduce a light-LTS scan of unknown positions
or a reject-count hand-over.
**Why:** a frame at an unknown position is what the group-start detector finds with a false-alarm
budget (INV-SYNC-STRUCT-004); the light LTS scanned that span with thresholds keyed on the modulation
and handed over after 12 rejects (~1.2 s), past the next turn's descriptor
(BUG-WARM-HANDOFF-LIGHT-SEARCH-GRINDS; replay corpus: wb_good5_s44_misses lost a descriptor and its
group, wb_poor15 a DATA frame, both found by the structure detector now).
**Test:** `SyncControllerPhase` (`test_light_search_only_on_a_due_cadence_window`); replay corpus.

### INV-SYNC-STRUCT-007: A fallback lock is a group start only when noise could not have made it (2026-12-09)

**Rule:** in the full-anchor wait, a light-LTS fallback lock (`SyncController::detectFullAnchorFallback`)
that read the group-start marker keeps it only when its score reaches the score noise reaches once per
hour of searching: `IWaveform::groupStartMarkerNoiseThreshold(budget)` with the per-pass budget of
INV-SYNC-STRUCT-004 (`signal_policy::connectedSearchPassFalseLockBudget`). Below it the marker is
released (`releaseGroupStartMarkerLatch`): the frame is sized and judged as an unmarked frame
(control-first peek, first-codeword LLR check); the demodulator still undoes the negated LTS1 it saw.
The threshold is the score's noise law over the geometry, never a tuned number:
P(max >= t) = R · n · t² · (1 − t²)^(n − 1) (Pickands, H₁ = 1), n = carriers × (FFT + CP) / FFT
independent complex samples per symbol with the noise confined to the signal's band (the worst case),
R = `OFDMChirpWaveform::kDataSyncSearchSymbols` (`signal_policy::ltsPairNoiseThreshold`): 0.70 at
500 Hz, 0.46 wideband.
**Why:** a marked frame is sliced whole and enters group accumulation without the first-codeword
check. At 500 Hz behind a 500 Hz IF filter, noise alone scores 0.35-0.62 (median 0.41; 6.5 % of passes
reach 0.50), against a 0.50 fallback threshold that relaxes to 0.44. Half of those noise locks drew the
marker's sign and held the receiver for a whole 4.6 s frame plus a phantom group, while the expected
chirp of the session's first burst went past. The first group was lost, and the ARQ timeout cost
18-35 s (BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK). The quick rejection of an unmarked noise lock moves
the search half a preamble.
**Test:** `StreamingSignalPolicy` (`test_lts_pair_noise_law`: the law against `detectDataSync` on
in-band noise, both geometries, and no noise pass at the threshold).

---

## Tone-Burst ACK Invariants (2026-11-08)

### INV-TONE-ACK-001: The staircase can only emit rungs the monitor scans

**Rule:** `kStaircaseSymbolMs` (`tone_burst_constants.hpp`) is BOTH the set `symbolMsForSNR`
returns from and the production monitor's scan set (`streaming_decoder.cpp` assigns it and sizes
the monitor buffer from its slowest member). Never add a rung to one without the other.
**Why:** a rung the sender emits but the monitor does not scan is a guaranteed miss and a full
RTO; until 2026-11-08 the staircase floor was 200 ms, which the monitor could not even buffer.
**Test:** `ToneBurstAckPayload` (`symbol_ms_staircase`: every return value is in the set).

### INV-TONE-ACK-006: one staircase input rule for every frontend, fast to lengthen

**Rule:** the GUI and the headless TNC size every tone ACK through `ToneAckStaircase`
(`gui/modem/tone_ack_staircase.hpp`), fed by the shared binding's `before_rx_data` hook - BEFORE the
protocol handles the frame, so the reply to a frame is sized on that frame's reading (a tone CONNECT_ACK
is keyed inside `onRxData`, a group's ACK inside `onBurstGroupReceived`): since 2026-12-11 the reading is
the frame's CHANNEL SNR (the dial, INV-SNR-SCALE-001; a group's: its members' linear power mean; a frame of
another link, or one without a channel SNR, leaves it as it was), min(median of the last 5 frames, the
latest one), one rule whatever waveform carried the frame (fading column when the frames measured fading);
the table is the sweep's, converted by `snr_scale::kAckSweepToDialDb` (-0.92 dB: the sweep's ACK peak 0.45 against
the radio's 0.5, CTest SnrTruth). No frontend computes its own. (Until then an OFDM reading sat 1.9-5.4 dB
under the dial by its rung's LTS level, and an MC-DPSK reading 5.4 dB under it and was confined to the
AWGN column at 25 ms or longer.)
**Why:** a lost ACK costs the sender's whole round (8-17 s), a needlessly long one at most ~3 s of air;
the median alone held a pre-drop reading for three frames (12 ms ACKs lost at 0.3-6 dB), the TNC sent
every ACK at 25 ms, and MC-DPSK sessions never left 25 ms (BUG-ACK-STAIRCASE-SLOW-ON-DROP,
BUG-TNC-ACK-FIXED-25MS, BUG-MCDPSK-ACK-STAIRCASE-BYPASSED). Fed after `onRxData`, a station's first
tone CONNECT_ACK went out on the staircase's 25 ms start value whatever the CONNECT read: unheard at AWGN
-10 dB (BUG-CONNECT-ACK-TONE-STALE-STAIRCASE, 2026-12-09).
**Test:** `ToneAckStaircase`; `ConnectAckToneStation` (the CONNECT_ACK on the CONNECT's own rung);
`SnrTruth` (`kAckSweepToDialDb` against the rendered ACKs).

### INV-TONE-ACK-002: Diversity is lockstep and power-combined

**Rule:** the two-subband ACK (`kToneFreqHzDiversity`, on every wideband ACK; its opt-out
`ULTRA_TONE_ACK_DIVERSITY` was deleted 2026-12-04, d062c858) is a wire change — both stations must
run the same band plan. TX sends each symbol on both subbands at
HALF amplitude (same peak as one tone); RX square-law combines (|X_A|^2 + |X_B|^2 per tone) and
the monitor's ideal-peak reference is scaled by 1/sqrt(2). The offset is derived (minimax of
cos^2(pi df tau) over the ITU delays, IMD3 out of band) — pinned by `ToneBurstAckPayload`
`constants_sanity`; do not move a subband without re-running that derivation.

### INV-TONE-ACK-003: The tone detector's carrier-offset prior is the tracked reverse-link CFO

**Rule:** before every monitor feed the decoder sets the detector prior to
`cfo_tracker_.tracked()` (the physical shift of the received audio, rx = tx shifted by +cfo) with
half-width 0 when pilot-certified, the dual-chirp phantom bound (tau_max x chirp_rate / 2 =
4.8 Hz) when uncertified, and the +-50 Hz acquisition range when no estimate exists. The detector
probes f + prior on a 1/(2T) grid. **Why:** the Goertzel main lobe is 2/T wide — 7.3 Hz of dial
offset cost the 100 ms rung > 6 dB. **Test:** `StreamingDecoderToneBurstMonitor` (a +7.3 Hz
100 ms ACK at -4 dB: tracker +7.3 decodes 10/10, -7.3 decodes 0/10 — the sign is pinned) and
`ToneBurstAckWatterson` (`cfo_*` cells).

### INV-TONE-ACK-004: Timing candidates are lobe maxima above a noise-referenced floor

**Rule:** `detectAndDecode` tries the local maxima of the coarse Costas statistic, strongest
first, while above the floor, within the distinct-candidate budget. Since 2026-11-10 (195d6da1,
BUG-RX-ABSOLUTE-LEVEL) the floor is `noiseRatioFloor()` x the noise-only expectation of the Costas
statistic measured at the tones (the monitor sets the ratio per pass from `toneAckNoiseRatioFloorFor`);
the monitor's absolute floor is gone (`min_peak_fraction` x `idealCostasPeak`), and
`min_candidate_peak` remains only as an optional absolute floor for tests and tools. Since 2026-12-08
(BUG-TONE-ACK-NOISE-REF-CONTAMINATED) that expectation is EACH CANDIDATE'S OWN, from cells its ACK
cannot occupy (`candidateNoiseStatistic`): symbol windows outside its 34 symbols (a sweep step of
guard, at most 16 windows a side; in each, per subband, the strongest tone dropped and the other
three kept, 23/12 mu on noise, so a single-tone neighbour - its own VOX trigger fill, another
station's ACK, a carrier - costs those windows at most 1.56x) and its Costas preamble's unlit tones
at least 3 bins from the lit one after the carrier-offset residual. Never a
reference over cells the candidate's ACK may hold: the ACK fills most of the monitor's tail window,
and dropping each window's strongest tone does not cure it (on noise the dropped tone is the largest
of four, 23/12 mu kept; on the ACK it is the lit one, 3 mu kept: 1.56x by construction). Never gate candidates on a statistic of
the window itself (average, median): the ACK fills most of a tail window, so such a gate admits
only the global maximum, and a payload containing the Costas sequence (~10 % of payloads) then
loses its ACK whenever the alias outscores the preamble (BUG-TONE-ACK-CLEAN-MISS).
**Test:** `ToneBurstAckRoundTrip` (`costas_alias_in_payload_does_not_hide_the_preamble`;
`noise_reference_ignores_the_ack`: the reference reads the injected noise within 7 % with the ACK
600 samples into the monitor's tail window or ending 600 before its end, 12 and 50 ms, and decodes).

### INV-TONE-ACK-005: a deferred ACK is held only by evidence newer than its own decode

**Rule:** a tone ACK that cannot be keyed at once (carrier sense busy, declared airtime still ahead,
or no completed-turn provenance with recent decoder evidence) is decided on every GUI and headless
TNC tick by `connection_policy::decideDeferredToneAck`: three consecutive quiet polls send; at the
deadline (2.5 s, or the remaining declared airtime + 0.5 s) declared airtime or NEW decoder evidence
drops it and carrier-sense-only busy sends it (F127, F129, F176). For an ACK produced by a decode, new
decoder evidence is a substantive stamp (accepted sync, consumed descriptor, decoded codewords -
every frame the decoder hands out stamps it in `StreamingDecoder::publishFrame`, 2026-12-12; until
then a control frame decoded on its first peek never did) newer than the one present when the ACK was deferred (`deferredToneAckSeesNewInbound`) — never the
age of any evidence: the decode that produced the ACK is itself evidence, so an age window held
every such ACK through its deadline (BUG-ASYNC-ACK-ALWAYS-DROPPED). Never count the broad stamp;
noise false-lock attempts set it (F147). The anchored-burst backstop's re-confirm (recognized by
the decoder's backstop stamp, `toneAckIsTimerReconfirm`) keeps the age rule: it fires about when
the sender's RTO resend starts, before that resend has produced any evidence
(BUG-BACKSTOP-RACES-RTO). For the same reason the connection withholds any re-confirm that could
not END before the sender's resend of the last framed group (`anchoredBackstopReconfirmFits`; the
window is timed from the anchor's training start), and drops its pending delayed SACK: no sensor here
sees a resend's first ~1.5 s. And a DEFERRED asynchronous ACK is dropped, at every poll, once keying it
could not end before the sender's resend of the group whose anchor this end accepted
(`deferredToneAckCannotEndBeforeResend`, GUI and TNC alike; BUG-DEFERRED-ACK-INTO-RESEND). The novelty rule is the only path:
the `ULTRA_ASYNC_ACK_NOVELTY=0` arm was deleted 2026-11-29 (8fe92b8f; it applied the age rule to every ACK, and the
TNC's immediate drop). A disconnect teardown discards a deferred ACK (it must not collide with the peer's
close retry), except at this station's own close: a deferred group-boundary ACK (inbound group complete,
held only for the peer's burst tail) goes out ahead of the DISCONNECT (`Connection::LocalCloseCallback`
-> `StationCore::onLocalClose`; BUG-LOCAL-CLOSE-DROPS-HELD-ACK: discarded, the peer resent its delivered
data into the close and never heard the session end). **Test:** `ConnectionPolicy`
(`test_deferred_tone_ack_policy`), `ConnectionAdaptive` (`test_local_close_fires_before_teardown_and_disconnect`).

---

### INV-TONE-ACK-007: every tone-ACK field is under its CRC; the move epoch is the connection's (2026-12-06)

**Rule:** the tone-ACK payload CRC covers every field, the move-epoch echo (bits 40-41) included, in the
form under which an epoch-0 ACK keeps its pre-coverage CRC (`wire/tone_ack.cpp`, `payloadCrc`).
The ARQ move epoch is reset to 0 only at session boundaries (`SelectiveRepeatARQ::reset`: enterConnected,
enterDisconnected, `Connection::reset`); a transfer that ends inside the connection (a file cancel)
restarts the window with `resetForNewTransfer`, which bumps the TX era when its seqs were used and keeps
the RX era. **Why:** a Hamming mis-correction onto the sender's current era passed a CRC that left the
epoch out, and a mid-connection reset to era 0 let a late ACK of the cancelled transfer retire the next
one's seqs (BUG-TONEACK-EPOCH-UNPROTECTED). **Test:** `ToneBurstAckPayload`
(`test_move_epoch_is_crc_covered`), `ConnectionAdaptive` (`test_file_cancel_keeps_the_move_epoch`).

### INV-TONE-ACK-008: a tone ACK is accepted only with every Costas symbol decided on its pattern tone (2026-12-08)

**Rule:** `detectAndDecode` treats a CRC-passing candidate whose preamble is broken as a failed timing
hypothesis: each of the four Costas symbols, demapped like a payload symbol (subbands power-summed), must
decide on its pattern tone (`DecodeAlignedResult::costas_intact`, `decodeAlignedAt`). **Why:** the sweep
scores a preamble by the energy at the pattern's tones only, so any strong signal with two of the four in
place clears a noise-referenced floor. A slower ACK read at a faster rung is such a signal: four reads at
rung T span 4T, at most two symbols of a rung >= 2T, so at most three distinct tones, and 1 in 4096 of
those reads passes the 12-bit CRC. The monitor scans every rung each pass, shortest first, and takes the
first pass, so the alias lands while the real ACK is still on the air (BUG-TONE-ACK-CROSS-RUNG-ALIAS:
a 25 ms ACK decoded at 12 ms as seq 1 for 7 at every SNR of a Good 2-8 dB sweep; a 100 ms ACK decoded at
50 ms as seq 26 for 24, inside the predicate's window). The pattern is four distinct tones, so noiseless
the alias never passes; on noise it needs a read flipped onto exactly the missing tone. Never relax it to
three of four: three distinct tones is what the alias has. **Test:** `ToneBurstAckRoundTrip`
(`slower_ack_never_passes_a_faster_rung`: 25/50 ms read at 12, 50 at 25, 100 at 50, 200 at 100, every
quarter-symbol offset, 64 payloads: 0 intact preambles in ~63k reads, 4 of which pass the CRC).

### INV-TONE-ACK-009: a tone symbol of digital silence is an erasure, never a decision (2026-12-11)

**Rule:** `decodeAlignedAt` counts a symbol whose every tone measured exactly zero energy
(`DecodeAlignedResult::silent_symbols`): one in the preamble leaves `costas_intact` false, one in the
payload leaves no payload (the word is not decoded around it). A symbol only partly silent measured its
tone and decides. **Why:** digital silence is the one absolute level a receiver reads (INV-RX-LEVEL-001),
and since 2026-12-10 a keyed station's receive is exactly that (the radio path blanks it). The demapper
broke the all-zero tie to tone 0, so a silent symbol was a confident tone 0 with no evidence: in a call
collision BRAVO's monitor accepted a tone CONNECT_ACK ALPHA never sent - a Costas match on the tail of
ALPHA's 16-FSK CONNECT, the payload running into BRAVO's own blanked receive (min_conf 0.000, the only
accept of 41,906 in the logs below 1.0; BUG-TONE-CONNECT-ACK-COLLISION-FALSE-ACCEPT). Hamming(15,11) could
fill two erasures a block, but the CRC-12 is the burst's only protection and each fill spends it: an ACK
heard only in part is the sender's to repeat. Never replace the exact-zero test with a level threshold
(INV-RX-LEVEL-001). **Test:** `ToneBurstAckRoundTrip` (`silent_symbols_are_erasures`: every tone-0 symbol
of 4 payloads silenced - 13-26 of 34 - decoded the sent payload before; now none decodes, and half of each
silenced still decodes).

### INV-RX-SILENCE-001: a demodulated symbol heard as digital silence is an erasure, and no statistic reads it (2026-12-12)

**Rule:** the MC-DPSK demodulators (`MultiCarrierDPSKDemodulator::demodulateSoft` for DBPSK/DQPSK,
`demodulateMfskSoft` for 16-FSK) find the symbol times whose samples' power sums below n x
`kDigitalSilenceRms`^2 (the one absolute receive level, INV-RX-LEVEL-001). Their bits are erasures (LLR 0)
and the output keeps its length; a trailing run of them is cut before the demodulation, so no noise,
amplitude, EM, fading or SNR statistic reads it. A DPSK symbol whose differential reference was silent
is an erasure too: the next symbol after a silent one, the first of the next span after a span that ended
silent (`reference_silent_`, carried by `ContinuationState`), the first after a silent reference symbol
(`setReference`). The 16-FSK observation spans the whole frame with its silent symbols marked
(`MfskObservation::silent`), and `jointMfskSoftBits` and `handshake_mfsk::signatureZ` skip them. A frame
with no silent symbol demodulates exactly as before. **Why:** since 2026-12-10 a keyed receiver is fed
zeros (INV-RX-KEYED-001), so a frame whose end falls under this station's own key-down (a call collision,
a reply keyed over the peer) arrives with a silent tail. The demodulators read it as maximally confident
coin flips (|LLR| 20, half wrong): a frame cut 15 % short decoded 0 of 40 times on DBPSK (2 dB) and
DQPSK (6 dB) and 25 of 40 on 16-FSK at -8 dB; as erasures 40 of 40 (BUG-MCDPSK-SILENCE-CONFIDENT-LLR).
INV-TONE-ACK-009 is the tone ACK's form of the same rule. Never replace the digital-silence test with a
level threshold (INV-RX-LEVEL-001). **Test:** `McDpskDigitalSilence`.

## Handshake Invariants (2026-11-10)

### INV-HANDSHAKE-001: a connect frame carries its sender's callsign and fits the smallest frame

**Rule:** CONNECT / CONNECT_ACK / CONNECT_NAK carry the SENDER's full callsign (station
identification) and address the peer by `dst_hash` only; nothing that is display-only goes on
air. The MC-DPSK fixed frame is `v2::kConnectFrameCodewords`, the smallest R1/4 codeword count
that holds the frame (two static_asserts pin it), and every connect-specific site — the encoder's
fixed CONNECT, the receiver's fixed-CONNECT wait and decode, the half-open fallback span, the
connect airtime and retry interval — uses that constant, never `kDefaultFixedFrameCodewords`
(the data-frame default). **Why:** each handshake codeword costs 81 DBPSK symbols (1.73 s); the
destination callsign and a padding codeword made the two connect frames 16.6 s of a 24 s
handshake. **Test:** `FrameV2` (35-byte roundtrip, `TOTAL_CW` = 2), `StreamingMCDPSK` (CONNECT
loopback, half-open fallback), `UltraTncSimAudio` (two TNCs connect end to end).
**Airtime (2026-12-03):** the connect airtime the protocol's handshake timers derive from (CONNECT_ACK
wait / retry interval = 4 x airtime, listen-before-talk window, responder fail-safe) prices the
profile the handshake actually rides: the narrowband MC-DPSK preset (`kNarrowMCDPSKControlCarriers`,
`kNarrowMCDPSKControlSamplesPerSymbol`, `kNarrowMCDPSKDualChirpPreambleMs`, test-pinned to
`mc_dpsk_presets::narrowband()`) whenever the session is narrowband (forced `OFDM_NARROW` or a heard
narrowband chirp), the 8-carrier wideband profile otherwise. **Test:** `ConnectionAdaptive`
(`test_narrowband_connect_airtime_is_narrowband_profile`), `ConnectionPolicy`.

### INV-MCDPSK-CHIRP-PEAK-001: an MC-DPSK burst's chirp sits at the peak of the rest of the burst

**Rule:** on the final transmit waveform (after the TX filter and the clip), the dual chirp that
opens an MC-DPSK burst — PING, PONG, a DBPSK or 16-FSK handshake frame, an MC-DPSK frame or burst —
has the same peak as the rest of the burst, and the burst sits at the transmit peak
(`ModemEngine::liftMcDpskChirpToBurstPeak`, fed the chirp's span by
`StreamingEncoder::takeMcDpskChirpSpan`). **Why:** a transmitter is limited by its PEAK. The chirp
is generated at 0.5 while the training and reference symbols sum every carrier in phase (peak 1.0)
and a DBPSK payload's filtered peaks sit elsewhere again, so on air a PING's chirp rode 6.0 dB and a
DBPSK CONNECT's 3.7-4.0 dB under the burst's peak: every handshake was acquired that much later than
the transmitter allowed. Lab (prx, noise referenced to the 0.8 transmit peak, 0 or 16 Hz dial offset
alike, 6 seeds): PING 1/6 at -13 dB before (floor ~-12), 6/6 at -17 and 5/6 at -18 after. Fitting the chirp before the TX filter is wrong: the
filter smooths a DPSK payload's peaks, the pre-filter fit then left the chirp ABOVE the burst and the
payload lost 2.2 dB. Detection is a normalized correlation, but the chirp's POWER feeds the
physical-SNR ring (the entry cap, the SNR sanity test) and the idle SNR's signal reference, all
calibrated on the pre-lift chirp: the receiver takes the lift back off, measured as the chirp's excess
over the unlifted training beyond the pre-lift design ratio N/4 (`streaming_sync_acquisition.cpp`).
Uncompensated, the lifted reading raised the ITU Good 6 dB entry pick to 8-codeword frames and slowed
4 of 6 fading A/B pairs (GUI gate 2026-12-01). **Test:** `TxBurstHardwareNormalization` proof 8 (PING,
DBPSK CONNECT, 16-FSK CONNECT retry: chirp within 0.3 dB of the rest's peak, burst at 0.8; fails
at -6.0 / -3.7 dB with the lift disabled).

### INV-HANDSHAKE-FAST-001: only an initiator's first CONNECT may be the fast frame; a reply mirrors (2026-12-04)

**Since 2026-12-10 (PING/PONG removed) no station sends the fast frame:** the first CONNECT's choice read
the PONG's in-band reading, and a call now opens with the CONNECT itself, so every first CONNECT is the
robust frame (`ModemEngine::armHandshakeFrameEncoding`). (2) and (3) below still run - a reply mirrors a
fast peer, and the idle receiver still tries the fast frame first - and are logged for deletion
(`docs/REMOVAL_BACKLOG.md`).

**Rule:** the FAST handshake frame (`handshake_mfsk.hpp`, `ModemEngine::fastHandshakeForFirstConnect`; its switch `ULTRA_FAST_HANDSHAKE` was deleted 2026-12-04, auto is the only behaviour) is the
M-FSK handshake frame's single R1/2 codeword (`handshake_mfsk::wireBytes`, header codeword count 1) on the
DBPSK control carriers - half the symbols of the 2-codeword R1/4 frame. (1) Only an initiator's FIRST
CONNECT is sent fast (`ModemEngine::fastHandshakeForFirstConnect`: mode 2 always, mode 1 when the PONG's
operator in-band reading is >= 6 dB); every retry is the robust frame (wideband: 16-FSK). (2) A
CONNECT_ACK / NAK mirrors the peer's last handshake frame (`peer_handshake_fast_`, like
`peer_handshake_mfsk_`). (3) A DISCONNECTED MC-DPSK receiver whose first-codeword peek fails with payload
energy first waits ONE DBPSK codeword at the handshake profile and tries the fast frame - always, the
knob gates sending only, so every receiver of this version reads a peer's fast frame
(`mc_handshake_fast_stage_`), then the 2-codeword frame; the stage is honoured only while live (MC-DPSK,
disconnected, exactly one codeword awaited). A CONNECTED listener never stages: CONNECT retries (half-open
replay) are never fast, and staging there dropped every retry (GUI ITU Good 5, no connection).
**Why:** ~3.4 s off a wideband connect and ~6.9 s off a 500 Hz one where the link has margin; a robust
receiver of an old version cannot read the fast frame and costs the initiator one CONNECT timeout.
**Test:** `FastHandshake` (both frames, DBPSK-idle decoder, connected listener; the last two fail on the
first drafts' staging).

### INV-CALLSIGN-CODEC-001: a callsign is carried exactly or refused with its reason, never cut (2026-12-10)

**Rule:** a callsign is a base of 3-11 characters `A-Z 0-9 /` ('/' only between two parts) and an optional
SSID -0..-15 as written (-0 distinct from none, no leading zero). `protocol::parseCallsign` decides at every
entry - the GUI's own and remote callsign, TNC MYCALL / CONNECT (`isValidCallsignToken`), the console
(`callRefusal`), `ultra_tnc --callsign` / the config file, the callbook (`Callbook::normalize`) - and what it
refuses is refused with its reason; `sanitizeCallsign` only upper-cases and filters, it never shortens. On the
air: call64 (8 bytes: 11 base-38 digits x 17 + the SSID code) in the CONNECT frames and an IDENT (its seq +
payload); call48 (6 bytes: the base of <= 9, no SSID - not part of the licensed call; `stationIdOf` recovers
it from the source hash) in a DISCONNECT and the close's ACK, or the marker 38^9 for a 10-11 character base,
whose station keys an IDENT ahead of every copy of those frames, budgeted in the close's timers on the side
that pays it. `hashCallsign` covers the full text (unchanged for every callsign of <= 8 characters).

**Why:** the station-ID frames are the legal identification. Every path cut a callsign to 8 characters
(`CALLSIGN_LEN`): 8P/VE2ABC identified as 8P/VE2AB (another station), VA2MVR-15 as VA2MVR-1, and the TNC
accepted 15 characters it then altered. Prefix calls (VP2V/VE2ABC, 11) are where the long calls come from.

**Where:** `src/wire/callsign.hpp:23` (limits), `:33` (`CallsignParse`), `:57`
(`callsignNeedsTeardownIdentLead`); `wire/callsign.cpp:105-152` (call64 / call48 / marker), `:156`
(`parseCallsign`); `wire/v2_frame.cpp:352` (`stampStationId`), `:380` (`makeIdent`), `:209`
(`isDisconnectAck`), `:215` (`stationIdOf`), `:867` (`ConnectFrame::setSrcCallsign`); `connection_handlers.cpp:227`
(`renderTeardownIdentLeadIfNeeded`, called from `Connection::transmitFrame`, `connection.cpp:1086`);
`connection_session.cpp:811-830` (the close key-downs); `station_core.cpp:99` (the lead ahead of a close
frame). Tests: `FrameV2` (`test_callsign_codec`: parse rules, bounds, every frame at 8-11 characters with and
without SSID, SSID recovery), `Protocol` ("An 11-character callsign with SSID"), `MonitorStation` ("long
callsigns"), `Callbook`, `TNCSession`.
---

### INV-STATION-ID-001: each station sends its callsign at least every 10 minutes and in the close (2026-12-08)

**Rule:** (1) A callsign rides a control frame under `Flags::STATION_ID` (the codec: INV-CALLSIGN-CODEC-001 -
the full call64 over an IDENT's seq + payload; the base, call48, or the long-base marker in a DISCONNECT /
close ACK, whose station then keys an IDENT ahead of each copy), in an `IDENT` (0x18), the `DISCONNECT` and the close's ACK
(`ControlFrame::makeIdent / makeDisconnect / makeCloseAck`). A receiver takes it only when the callsign
hashes to the frame's source (`v2::stationIdOf`), and the close's ACK is an ACK at DISCONNECT_SEQ that
carries one (`v2::isDisconnectAck`: a SACK whose base is 0xFFFF never does). (2) In a session each
station keys an IDENT at the head of its next transmission once `Connection::kStationIdIntervalMs`
(8 min) has passed since its last: the sender ahead of its next data burst (`flushBurstBuffer`; the
round's deadline moves out by the IDENT's airtime: the play head on wideband OFDM, the round's slots
by `SelectiveRepeatARQ::extendTransmittedDataFrames` elsewhere), the receiver ahead of a group-boundary
tone ACK when it costs that ACK no staircase rung (`publishToneAckAirtimeCap(lead_ms)`; the frontend's
measured cap counts it too), and past `kStationIdHardLimitMs` (9.5 min) ahead of any ACK whatever it
costs. (3) Audio that carried the IDENT and never reached the transmitter (a deferred ACK dropped or
superseded, a refused burst) makes it due again (`noteStationIdLeadUnsent`). (4) The frontend renders
the IDENT on the session waveform without the reply-arrival seed and without consuming the
DISCONNECT-ACK one-shot (`ModemEngine::renderStationIdent`). (5) The rule is that the call is ON THE
AIR, not that the peer decodes it: on wideband OFDM the sender does not hear the receiver's IDENT ahead
of a tone ACK (its warm OFDM search is suppressed while its ACK monitor is armed,
`StreamingDecoder::searchForSync`'s ACK-listen guard; only an IDENT that carries the encoder's first
full chirp gets through), while a third station decodes both (GUI 2026-12-08, AWGN 20: the monitor
4/4). The peer learns nothing it needs from it - it knows whom it called or answered - and hears the
other's call in the close. (6) A station whose CONNECT_ACK went as a tone (INV-HANDSHAKE-TONE-ACK-001)
named itself in no frame: its first ID is due at once (`station_id_first_early_`), sent where the
interval's would be - ahead of its first data burst, or ahead of a group-boundary tone ACK that it costs
no rung - and never forced before the hard limit.
**Why:** amateur rules require a station's call at least every ten minutes and at the end (e.g.
47 CFR 97.119(a)); before 2026-12-08 a session named its stations only in the CONNECT / CONNECT_ACK,
so any transfer past ten minutes broke the rule, and a tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001)
names nobody. Keying the IDENT after an ACK would collide with the sender's next burst, which keys
~150 ms after the ACK decodes; inside a burst it would break the members' spacing.
**Test:** `FrameV2` (packing, the three carriers, the source-hash check, the SACK at 0xFFFF),
`ConnectionAdaptive` `test_station_id_leads_the_data_burst`, `MonitorStation_*` (the close's ACK);
GUI gate with `ULTRA_STATION_ID_INTERVAL_MS` (a gate hook that may only shorten the interval).

### INV-HANDSHAKE-TONE-ACK-001: a CONNECT_ACK may be one tone burst, bound to its call by the CRC domain (2026-12-08)

**Rule:** (1) An initiator whose frontend listens for it sets `Flags::CONNECT_TONE_ACK_OK` (0x80) on every
CONNECT and, after each, listens for `ExpectConnectAckToneCallback`'s window (until the next retry) with
every receive decoder verifying tone bursts in the call's CRC domain (`v2::connectAckCrcDomain(initiator
hash, responder hash)`, never the data ACKs' 0) on the band it called on (`Connection::callNarrowband`),
at the widest-span candidate floor (`tone_ack_armed_span_` = SIZE_MAX: the word's own predicate is as weak
as a full window's - field validity and, since 2026-12-11, fields that agree with the waveform
(`connectAckProfileConsistent`: an OFDM commit on its waveform's rung, an MC-DPSK constellation on an
MC-DPSK rung or none), 4.0 bits; field validity alone was 1.2). Entering CONNECTED or DISCONNECTED (or a cancelled
call) ends the wait: domain 0, the session's band. (2) A responder answering such a CONNECT puts its pick
in the 32-bit word (`wire/connect_ack_tone.hpp`: waveform, modulation, rate, codewords, rung, forced,
PHY mask, its reading in 2 dB, fading in 0.2, its transmit release rounded UP to 40 ms) and keys it as a
tone burst on the band of the CONNECT it heard (`narrowband_override_`), when every protocol field
round-trips the word (the same unpack the initiator runs, so a profile it refuses - a forced one whose
fields disagree with the waveform - goes as the frame, never refused) and the tone (staircase rung for its reading, 34 symbols) is shorter on the air than
the frame the reply would mirror (FAST or robust, `connectControlFrameAirtimeMs(cw)`); else the frame
goes, as before. A replay (duplicate CONNECT) re-keys the same tone. (3) The initiator handles the word as
the CONNECT_ACK frame it replaces (`handleConnectAckTone` -> `handleConnectAck`). (4) The responder's
callsign is not on the air at the connect any more: its first ID is its first IDENT (INV-STATION-ID-001),
the operator's decision (2026-12-08). (5) A tone carries no chirp: the initiator's session CFO reference
(INV-CFO-006, what the CONNECT_ACK frame's dual chirp gave) is its PONG's chirp reading
(`ModemEngine::notePingHeard` keeps it with that chirp's phantom bound), taken when the tone's
CRC-verified carrier hypothesis agrees with it to half a hypothesis step plus the phantom bound
(`ModemEngine::noteConnectAckToneHeard`, from `wireModemToProtocol` before the protocol enters the
session). A reading the tone contradicts seeds nothing, nor does the coarse tone alone (half step 21 Hz
at 12 ms): unseeded, the first group's chirp anchor measures it. (6) The same PONG reading centres the
wait's carrier search (`StreamingDecoder::setToneAckHandshakePrior`, set by `expectConnectAckTone`):
+- its phantom bound while the decoder's tracker holds no value, as a data ACK's wait searches around an
uncertified tracker value, not the +-100 Hz acquisition range (at 200 ms symbols ~4 hypotheses instead of
~80); a window that expires unheard searches the whole range on the next CONNECT's
(`consecutiveExpiredWindows`); no PONG reading, the whole range. (7) A monitor that heard a CONNECT with
the flag waits as the initiator does (`SessionFollower::waitForToneConnectAck`, the station action
`ConnectAckToneWait` on the initiator's receiver): the call's domain and band, at the widest-span floor
with the same field-validity predicate, for the initiator's longest window (`connectRetryIntervalMs` of
the DBPSK handshake frame plus the retry's back-off, half an interval), re-armed by each CONNECT retry it
hears, ended by the CONNECT_ACK (tone or frame) or the session's first traffic. A tone it reads is the
CONNECT_ACK frame it replaces (`v2::connectAckFrameOf`, the initiator's own): the pick on both
receivers, shown as `CONNECT_ACK ... (tone, N ms symbols): <pick>`. No PONG prior: a bare chirp names no
station, so the monitor cannot tell the PONG's reading from the PING's; it searches the whole range,
and the tone seeds no receiver's CFO (each direction receiver reads its sender's offset itself,
`MonitorCfoPrior`).
**Why:** a CONNECT_ACK frame is 3.3 s (FAST) / 5.0 s wideband and 6.0 / 9.5 s at 500 Hz on the critical
path of every connect; the tone is 0.4-3.4 s. The CRC domain makes a tone CONNECT_ACK verify only at the
initiator of that call, never as a data ACK, and a data ACK never as it (2^-12 by accident).
**Test:** `FrameV2` (`test_connect_ack_tone_word`: round trip, invalid codes, domain separation),
`Protocol` (`test_tone_connect_ack`: the handshake on the tone, the frame fallback, an initiator without
the flag), `DualListenEngine` (`peerCfoAfterToneConnectAck`: the PONG seed, a contradicted reading, the
tone alone; `toneConnectAckSearch`: searched at the PONG's 7.3 Hz and heard there, the whole range
without a PONG), `MonitorStation_follower` (rule 7's wait: armed, re-armed, ended; the window) and
`MonitorStation_tone0`..`3` (one CTest per arm; rule 7 end to end: a real tone read in the call's domain; another call's domain, a
data ACK and a CONNECT without the flag show nothing).

### INV-HANDSHAKE-COMBINE-001: failed 16-FSK handshake copies are demodulated jointly; a signed frame is not a PING

**Rule:** every M-FSK CONNECT retry of an attempt and every CONNECT_ACK replay is bit-identical
(seq 0, no counter, fixed-seed pad). When one fails to decode, the receiver (any front end: it is in
`StreamingDecoder`) (1) keeps it only if it carries the handshake signature
(`handshake_mfsk::signatureZ` >= `kSignatureStoreZ` = 3: the energy at the 29 tones every handshake
frame sends, learned by encoding random frames), (2) demodulates it jointly with the held copies
(`MultiCarrierDPSKDemodulator::jointMfskSoftBits`: the posterior of the sent tone is shared, each
copy's amplitude re-estimated from it; summing per-copy BIT LLRs instead loses ~2 dB at 4 copies),
all held copies then each leave-one-out, at most 8 copies within 150 s of the decoder's monotonic
sample clock (`lifetime_fed_`; `reset()` restarts `total_fed_`), and accepts a
combined decode only if the NEW copy's PARITY tones agree with the decoded codeword
(`handshake_mfsk::parityAgreementZ` >= 3), (3) treats a copy whose parity tones match an
already-decoded frame's beyond 5 sigma of the 1/16 chance rate as that frame again, so a responder
replays its CONNECT_ACK (parity only: two different handshake frames between the same stations share
49-78 of 162 tones through their common fields but 2-7 of 81 parity tones), (4) never calls a frame
with `signatureZ` >= `kSignatureFrameZ` (6) a PING (16-FSK frames only: a failed DBPSK handshake
frame, the first CONNECT of an attempt, can still read as a PING), and (5) drops the held copies and the reference
when a session ends (`setMode` to disconnected). **Why:** one copy decodes down to -10..-11 dB PEP-SNR; 2 / 4 / 8 copies reach -12..-13 / -14..-15 / -16
dB (isolated), and through the decoder 6 copies decode at -16 dB with a 16 Hz offset. A PONG for a
failed CONNECT wasted airtime and could collide with the next retry; the GUI's 20 s window did not
cover a retry interval and the TNC had none. **Test:** `MfskJointCombining` (one copy through the
joint path is bit-identical to `demodulateMfskSoft`; four copies buy >= 4 dB; the signature reads
noise below kSignatureFrameZ in 2000 trials and keeps >= 95 % of real frames down to -16 dB; a
different handshake frame never reaches kCopyCarriesFrameZ while a real copy at -15 dB is recognized
>= 36/40).

### INV-MCDPSK-DATA-COMBINE-001: failed compact MC-DPSK DATA frames are combined by content; the CRC judges

**Rule:** a compact MC-DPSK DATA frame (INV-MCDPSK-FRAME-001) that fails alone, in a burst's first
frame (`decodeMcDpskCompactFirstFrame`, after every rung/CFO retry, at the configured rung) or in a
continuation (`continueMCDPSKCompactBurst`), goes to `DataFrameCombiner::onFailed`
(`gui/modem/data_frame_combiner`, named `McDpskDataCombiner` until 2026-12-12, when OFDM joined it:
INV-OFDM-HARQ-001) with its air LLRs, its 16-FSK observation
(`MCDPSKWaveform::lastDataMfskObservation`) and its position on the monotonic sample clock. The seq
rides inside the failed codeword, so copies are matched by CONTENT: (1) the identity statistic
z = sum(t_a t_b)/sqrt(sum(t_a^2 t_b^2)), t = tanh(LLR/2), over the air positions of turbo ENCODER 2's
parity only (`parityPositions`): the systematic bits and encoder 1's parity confuse frames of a
constant-byte file (different frames measured z 12-16: encoder 1 reads the fields in order and the
8-state RSC's response is periodic); (2) every match is tried as sent and with the end-of-turn flag
flipped: PHYSICAL_BURST_END is the only byte a resend may change, and the code is affine, so the two
codewords differ by one fixed pattern (`turnEndFlipPattern`; DPSK: negated LLRs, 16-FSK: tone-index
XOR through `jointMfskSoftBits`' `tone_masks`); (3) z only PROPOSES: the copy is combined with the
3 likeliest clusters at z >= `kTryZ` (2.5), then for the likeliest each leave-one-out, then with all
of them together (weak copies of one frame often never recognise each other), and every decode must
pass the 32-bit session CRC AND be carried by the new copy (`kCopyCarriesZ` 3); (4) a copy that
decodes nothing joins a cluster at `kJoinZ` (4), else waits alone; DPSK copies add LLRs, 16-FSK copies
are demodulated jointly (shared tone posterior); (5) a combined frame comes up with the NEW copy's
end-of-turn flag; (6) a re-demodulation of one reception (within `kSameReceptionSamples`) replaces its
copy, never combines with it - at the SAME geometry only (another rung is another hypothesis), and
nothing is stored during the fixed-CONNECT pass (`mc_handshake_profile_frame_`: the waveform then holds
the handshake's DBPSK, and its reading of a 16-FSK frame evicted the reception's real copy on every
resend - GUI AWGN -15 dB, 11-13 copies held, none ever matched); copies age out after 300 s; at most 24
copies, 8 per cluster; a decoded
frame retires its held copies (`noteDecoded`, z >= `kDropZ` 5, from `makeMcDpskCompactResult`); a
session end clears all (`mc_data_combiner_clear_requested_`, set with the handshake clear). A failed
resend of an already-decoded frame is NOT recognised on z alone (no CRC to check it: a different frame
of a constant file could be taken for it every time). Always on (its A/B switch `ULTRA_MCDPSK_DATA_COMBINE` was deleted 2026-12-04).
**Why:** a DATA frame lost at the bottom rung was resent from scratch: each resend had to decode alone,
so a link 1-3 dB under 16-FSK's single-copy threshold (where real 50-100 W stations on daytime paths
sit: on air 2026-12-02, -11..-19 dB at 850-2200 km) delivered almost nothing. Combining makes every
resend add energy: N copies up to +10 log10 N dB, and copies a resend round apart fade independently.
Encoder-1 / systematic matching, and recognising decoded frames' resends by z, were rejected for the
false matches above. **Test:** `McDpskDataCombining` (the flag's flip pattern is one pattern for every
content at every rung; different frames - random and constant-byte - stay under kJoinZ while copies of
one frame reach kTryZ at ~2 dB under threshold; 2 copies ~1 dB under recover 100 % (16-FSK) / 96 %
(DBPSK), 4 copies ~2.5 dB under 79 % / 96 % against an all-copies oracle of 100 %; mixed flags combine
with the resend's flag; a decoded frame retires its copies; single copies are never handed up; a
reception never combines with itself).


### INV-STATION-CORE-001: one copy of the station's protocol <-> modem behaviour, for every front end

**Rule:** the protocol <-> modem wiring of a station - the modem -> protocol binding
(`wireModemToProtocol`), every protocol -> modem callback (TX frame, burst, PING, PONG, tone ACK and
its listen-before-ACK deferral, drive advisory, data mode, waveform, connect waveform, handshake,
teardown, channel-busy and transmitter-keyed queries), the modem's side of every connection-state
change (connected through DISCONNECTING, control-only receive, bare-chirp PING reception, the
session-end reset with capture quiesced, the idle waveforms) and the deferred-ACK / responder-re-arm
tick - lives in `ultra::gui::StationCore` (`gui/modem/station_core.{hpp,cpp}`) only. A front end
(ultra_gui, ultra_tnc, any future one) constructs it after its ModemEngine and ProtocolEngine, calls
`install(StationFrontend, rx_hooks)` once and `tick()` from its main loop, and supplies only what is
its own: `queue_tx` (its transmitter: carrier sense, ALC, OTASim or sound card), `tx_active`,
`quiesce_input`, `log` and display observers. No front end registers one of the owned callbacks
itself, and none keeps a private copy of modem state the engine owns (OFDM config, data mode,
waveform). The station slot (`ProtocolEngine::setStationConnectionChangedCallback`) fires before the
front end's `setConnectionChangedCallback`, from every place that fires it.
**Why:** until 2026-12-02 ultra_gui and ultra_tnc each wired the engines themselves, and the copies
drifted where no self-pair test could see it (GUI<->GUI and TNC<->TNC each agree with themselves):
the TNC never switched the carrier-LDPC interleaver PHY_MASK_V1 negotiates, so a GUI and a TNC never
decoded each other's OFDM data (BUG-TNC-PHY-MASK-NOT-WIRED); it never disarmed the chirp-lock PING
classification while a CONNECT / CONNECT_ACK was due, set a stale DQPSK OFDM config at connect, reset
the modem after the disconnect and deferred ACKs by its own rule (BUG-TNC-STATION-DRIFT).
**Enforced by:** CTest `UltraGuiOtaClient` (source guard: StationCore registers each owned callback;
neither `app.cpp` nor `tools/ultra_tnc.cpp` does), `TncScenario*`, `tools/gui_tnc_scenario.py` (the
mixed pair).

### INV-HANDSHAKE-HALFOPEN-001: a half-open responder reads both handshake framings and replays its CONNECT_ACK once per transmission (2026-12-06)

**Rule:** the connected wide-OFDM decoder's half-open CONNECT fallback tries the span as the fixed DBPSK
CONNECT and then as the 16-FSK handshake frame, on its own MC-DPSK waveform (the decode stages take the
demodulating waveform; never assume `waveform_` is the one that demodulated). The connection replays
its cached CONNECT_ACK once per peer CONNECT transmission: a duplicate within half a CONNECT retry
interval of the last replay is the same transmission, heard by both decoders (the MC-DPSK listener
reads it too). **Why:** every wideband CONNECT retry is 16-FSK, so a DBPSK-only fallback recovered none
(BUG-HALF-OPEN-FALLBACK-STALE-MFSK); two decoders reading one retry would key two CONNECT_ACKs back to
back. **Test:** `StreamingMCDPSK` (half-open fallback, DBPSK and 16-FSK), `ConnectionAdaptive`
(`test_duplicate_connect_replays_once_per_peer_transmission`), `DualListenEngine`.
**500 Hz (2026-12-06):** a 500 Hz session's decoders never find a CONNECT retry: the session's anchor
chirp is 500 ms and the 500 Hz handshake chirp 1 s (on wideband OFDM and MC-DPSK share one chirp). So
while the responder awaits confirmation (`Connection::awaitingConnectAckConfirmation`: connected, not the
initiator, the CONNECT_ACK still cached) on an OFDM_NARROW session, StationCore runs the modem's idle
receiver beside the session (`ModemEngine::setHalfOpenReceive`, the close grace's receiver), which
delivers a CONNECT it decodes; the replay-once rule above holds. The retry itself stays on the call's
bandwidth: the encoder judges and builds the 16-FSK handshake frame on the profile the frame rides, and
the 4-carrier 500 Hz profile keeps DBPSK (`handshake_mfsk::fits`). Judged on the wideband profile, every
500 Hz CONNECT retry left as a wideband 16-FSK frame (BUG-NARROW-CONNECT-RETRY-WIDEBAND). **Test:**
`CallBandwidth` (`connectRetryStaysOnTheCallBandwidth`: the retry is the 500 Hz DBPSK frame, a wideband
caller's is wideband, a half-open 500 Hz station replays its CONNECT_ACK on 500 Hz).

### INV-HANDSHAKE-002: RETIRED 2026-12-10 (was: only a payload-free PING is decided early)

PING/PONG were removed: a call opens with its CONNECT. A disconnected MC-DPSK lock is held until its
full fixed CONNECT frame has arrived and is decoded (`peekMcDpskFirstCodeword` -> the fixed-CONNECT
wait); a weak first-codeword peek proves nothing about a two-codeword frame and goes on to that wait
(`rejectFalseLockOnWeakLlrs`). The early release at the PING window (`pingWindowSamples`) and every PING
verdict (PATH1 silence, the noise-gap verdict, PATH2 after a failed decode, the robust chirp-lock emit)
were deleted with it.

### INV-HALF-DUPLEX-REPLY-001: no reply is keyed over a frame that may still be arriving (2026-11-13; restated 2026-12-10)

**Rule:** an idle station replies only to a frame it has decoded in full: the CONNECT (its tone
CONNECT_ACK), CRC-checked. No decision is taken on a partial slice of a frame that may still be on the
air - the receiver holds a disconnected MC-DPSK lock for the whole fixed CONNECT frame
(INV-HANDSHAKE-002, retired form). **Why:** a half-duplex radio is deaf while keyed. Until 2026-12-10 a
receiver could call a slice a PING before the full CONNECT had arrived and PONG over its last 1.6 s
(BUG-PONG-JAMS-WEAK-CONNECT, 2026-11-13: at -4.5 dB in-band nine CONNECT retries destroyed by the
responder itself); the rule then needed proven payload absence (`payloadAbsenceProvenBeforeDecode`).
With PING/PONG gone there is no pre-decode reply left to guard. **Test:** `StreamingMCDPSK`, GUI ITU Good
-3 dB and the realistic radio (`--tx-model hardware --tx-pa on --clock-ppm 50`) at Good 5 dB.

### INV-CLOSE-GRACE-CALL-001: a close grace hears calls, and a CONNECT addressed to the station ends it (2026-12-10; was INV-CLOSE-GRACE-PING-001, 2026-12-06)

**Rule:** while a close grace runs - the peer's DISCONNECT is in hand (the responder's grace, or a crossed
close's; `Connection::closeGraceActive`) and the station only re-acknowledges a repeat of it - the
station hears both the session's control frames (the repeated DISCONNECT, control-only receive on the
session's waveform) and new calls: `StationCore::tick` runs the modem's close-grace idle receiver
(`ModemEngine::setCloseGraceReceive`: a third StreamingDecoder, disconnected MC-DPSK, the wideband chirp
with the 500 Hz one as its dual listen, INV-CALL-BANDWIDTH-001) beside the session's decoders. Its only
output is a CRC-verified CONNECT (`ModemEngine::onIdleReceiverFrame`), and only one addressed to this
station ends the grace: the modem's call gate (`setCloseGraceCallGate` -> `Connection::endCloseGraceForCall`)
checks the CONNECT's destination hash against the local callsign's and that the station takes calls
(`answer_calls`, TNC LISTEN). The CONNECT then goes the idle path: the call's bandwidth is its chirp's,
the peer CFO and handshake framing are noted, and the frame is delivered to the protocol with the
evidence a session decoder's frame carries (`ModemEngine::deliverIdleReceiverFrame`: its SNR metrics into
the engine's stats, its physical reading into the just-reset primary decoder's ring, the decode observer),
which answers it as any idle CONNECT. A closer without the peer's DISCONNECT keeps waiting for its ACK.
**Why:** a CONNECT to this station proves its sender is idle - a peer still owed the DISCONNECT ACK
repeats DISCONNECT, it does not call. Until 2026-12-06 a redial waited the whole grace (23.6 s wideband,
71.8 s after a 500 Hz session) plus a retry (BUG-DISCONNECT-GRACE-DEAF-TO-PING). A CRC-verified frame
addressed to us replaces the PING's payload-absence proof: the peer's repeated DISCONNECT, or an OFDM
anchor, can no longer end a grace (they never decode as a CONNECT to us). The cost of ending a grace on
a call while the peer still lacks every ACK copy: the peer's close ends on its own hard timeout.
**Test:** `CloseGraceCall` (StationCore stations: a repeated DISCONNECT is re-acknowledged and the grace
runs on; a CONNECT to the station ends it and becomes a session on its bandwidth, negotiated on the
CONNECT's own SNR; a CONNECT to another station does not), `ConnectionAdaptive` (`test_call_ends_close_grace`: every waveform, crossed close, a
closer, not taking calls, another station's call), `UltraGuiOtaClient`.

### INV-PEER-RECALL-001: a session peer that calls again ends the session and is answered as a new call (2026-12-10)

**Rule:** in an established session (we initiated it, or its handshake confirmed), a CONNECT from the session
peer heard more than `Connection::staleConnectCopyWindowMs()` into the session (the receive ring's span,
`SyncRingBuffer::kDefaultBufferSamples` at 48 kHz = 50 s) ends the session (`enterDisconnected`, the host told)
and is admitted as a new inbound call under the station's own call settings. Before the window it is the
session's own CONNECT decoded late, never a new call.
**Why:** the peer holds no session; ours was dead, and it refused the peer busy forever
(BUG-PEER-RECALL-GETS-BUSY, A3).
**Test:** Protocol `test_session_peer_calling_again_starts_a_new_session`.

### INV-CALL-COLLISION-001: while our call is out, only the station we call makes a call collision (2026-12-10)

**Rule:** in CONNECTING, a CONNECT from our call's target (by callsign, or by hash) is a call collision: the
callsign tie-break decides which call becomes the session. A CONNECT from any other station is refused with
the busy CONNECT_NAK, and our call goes on, its target and retries unchanged.
**Why:** a third caller with the lower callsign cancelled our call silently, and we answered it instead
(BUG-THIRD-CALLER-CANCELS-OUR-CALL, A2).
**Test:** Protocol `test_third_station_connect_does_not_cancel_our_call`.

### INV-CALL-CANCEL-001: a call cancelled after its CONNECT went out sends the target one DISCONNECT (2026-12-10)

**Rule:** a host DISCONNECT while CONNECTING ends the call at once (DISCONNECTED, a new CONNECT accepted,
GitHub #38).
- If a CONNECT of the call reached the transmitter, one DISCONNECT to the target follows, keyed from idle on
  the call's handshake waveform and band.
- It keys after the target's answer window (3 CONNECT airtimes from the last CONNECT keyed, the
  retry-interval bound) on a clear channel (INV-CONNECT-LBT-001).
- No retries, no ACK wait.
- A CONNECT held by listen-before-talk (never on the air) sends nothing. ABORT is silent and drops a held
  DISCONNECT; so do a new call and a new session.
- A half-open responder's MC-DPSK fallback delivers that DISCONNECT. Connection takes it only from the session
  peer (INV-SESSION-PEER-001).

**Why:** the target that answered the CONNECT holds a session only the caller knows is dead; it sat half-open
until its 240 s release (BUG-CANCELLED-CALL-LEAVES-TARGET-CONNECTED).
**Test:** Protocol `test_cancelled_call_disconnects_its_target`, DualListenEngine, TncScenarioSessions `cancel`.

### INV-CONNECT-LBT-001: a call's first CONNECT listens before it keys, as its retries do (2026-12-10; was INV-PING-LBT-001, 2026-12-06)

**Rule:** `Connection::connect` keys the first CONNECT only when `handshakeChannelBusy()` reads clear
(our transmitter idle, the carrier sense / declared burst air, the decoder's chirp-lock evidence);
otherwise the next tick keys it once the channel clears (`CallSetup::tickCalling`, `Calling::first_pending`;
`connect()` runs `tick(0)` right after `placeCall`). It is held at most one CONNECT interval, like a retry
(BUG-SIMULTANEOUS-PING-LOCKSTEP), and the hold is counted in time, not in carrier-sense polls
(BUG-LBT-HOLD-COUNTS-POLLS-NOT-TIME). Its timeout runs from the CONNECT actually keyed
(`CallSetup::keyConnect`), with jitter on every wait (`Env::jitter` = `retryJitterMs`, seeded from the callsign
hash, so two stations that call each other at once drift apart).
**Why:** a half-duplex station that is transmitting hears nothing. A caller that redialled straight
after a session keyed its first frame over the responder's second proactive DISCONNECT ACK copy: the
responder lost ~75 % of the up-chirp and could not acquire it even with its close-grace idle receiver,
so the call waited a timeout (TNC reconnect seed 42: 40.8 s without the rule, 21.8 s with it, measured
on the PING the CONNECT replaced).
**Test:** `CallSetup`, `ConnectionAdaptive`, TNC `reconnect` / `bw_switch` ("channel busy - the first CONNECT
waits for it to clear").

### INV-PING-SPECTRAL-001: the window after a chirp is read symbol by symbol on its spectrum, against the frame's own silence (2026-12-05; the PING verdict it fed was deleted 2026-12-10)

**Rule:** the lock gap reading `ping_gap_spectral::evaluate` (`StreamingDecoder::readLockGap`) uses no
absolute level and no noise estimate from outside the frame. Since 2026-12-10 its one consumer is the
connected MC-DPSK decoder's OFDM-anchor test (`connectedLockIsOfdmAnchor`: item 6, and item 3's training
visibility). Until then it was also the PING verdict's noise arm (`gap_is_noise`, `gap_test_informative`,
read by PATH1, `pingVerdictBeforeDecodeAllowed`, the pre-LDPC robust emit, the fixed-CONNECT wait and
PATH2); items 4, 5 and 7 served only that verdict and are log content now (the evaluator's rename and
pruning are in `docs/REMOVAL_BACKLOG.md`). What it reads:
1. **Concentration.** Each whole symbol of the window (4 at 1024 samples) through rectangular
   correlators, at the chirp's CFO, at the profile's DPSK carriers, at the whole bins between them (>= 1
   bin from both: 35 wideband, 6 at 500 Hz) and, where the profile carries 16-FSK frames
   (`handshake_mfsk::fits`: wideband), at its 16 tones. DPSK: p_k = P(Beta(Nc, J) >= a/(a+s)) (a, s the
   carrier and noise-bin power sums); 16-FSK: Fisher's g = max/sum of the tone powers, its exact null.
   Both are exact under noise whatever the symbol's level, so the symbol's level - a crash's included -
   cancels. The K symbols combine by Fisher's method (chi-square(2K)); a payload when either test clears
   the quantile of `kFalseAlarmProbability` (1e-3, split between the tests).
2. **Excision.** The frame's two silent spans (between the chirps, after the down chirp; 10 ms guards,
   read from the ring) show which frequencies a steady interferer occupies: a frequency whose power over
   their symbols (each normalized by its median bin over ln 2) exceeds the Gamma(K') quantile of
   `kExcisionFalseProbability` (1e-2) is dropped from both tests. A CW signal or birdie is not a payload.
3. **Broadband guard.** A payload spread over the band (an OFDM frame's anchor heard by an idle
   station) fills the training span all the time, a crash only while it lasts: the training span's
   QUIETEST 5 ms of in-band power standing over the louder silent span's median 5 ms is a payload. No
   factor - noise does it only by swelling over the whole 192 ms against both spans (2^-37 for
   independent sub-slots). The training span, not the window: a short OFDM frame ends inside the
   window. It judges only frames that do not visibly
   carry the MC-DPSK training (the DPSK statistic over all 9 training symbols under the same
   false-alarm quantile): such a frame is a PING or a frame whose payload concentrates where test 1
   looks, and its own training would hold the span's level up (a strong PING in an 80 m swell read as
   broadband on ~5 % of frames before this rule).
4. **Informative.** The training's symbols (the payload's per-carrier level), their signal power down
   `kPingGapInformativeMarginDb` (3 dB) and down by the window's noise rise over the training span's
   where the noise swelled (median noise-bin powers): their mean per-symbol Fisher term over all 9,
   times K, clears the window's DPSK threshold.
The arm runs only while a bare chirp is plausible (`bare_chirp_expected_`); unmeasured = no noise verdict.
5. **Silence agrees.** The ratiometric silence test (PATH1, every state) compares the spans' MEDIAN 5 ms
   levels (`medianSubSlotRms`, raw and in-band), and where the spectral reading exists it also needs the
   training visible, no concentration in the window and no OFDM anchor (item 6): a crash in a
   CONNECT's training, or a swell over it, read its buried payload as a silent window (PATH1 PINGs
   keyed over CONNECTs on the 80 m bed).
6. **OFDM anchor** (2026-12-05 follow-up, BUG-PING-OFDM-ANCHOR). Where a production OFDM grid's anchor
   shares the profile's chirp (`planFor`: same sweep and duration - wideband OFDM_CHIRP, 1024/59, CP 96;
   none at 500 Hz, whose OFDM anchor sweeps 500 ms against the MC-DPSK chirp's 1000 ms), its two
   identical LTS symbols start at the training start. `ltsPairStatistic`: correlators A_k over
   [ts + CP/2, + N) and B_k = the same one symbol (N + CP) later at every carrier, at the chirp CFO;
   Rayleigh's test on the unit phasors B_k conj(A_k)/|B_k A_k| (one phase on every carrier whatever
   the channel; iid uniform under noise of any level or spectrum, a crash in one window included):
   Z = |sum u_k|^2 / n against ln(tests / kFalseAlarmProbability) (P(Z >= z) <= e^-z at these n). It
   shares the false-alarm budget and judges only frames that do not visibly carry the MC-DPSK family:
   neither the training shows (a PING's 8 restarting tones line phasors up: Z ~8 at some lock errors) nor
   the window's 16-FSK statistic clears its test (since 2026-12-10, BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR:
   a 16-FSK frame's training does not show below ~0 dB on most frames while its payload does; the
   statistic's max-over-sum is scale-free and reads an OFDM window visible at its null rate only). The
   broadband guard shares the gate; the PING verdict's own training test and the listener's
   `lockIsMcDpskFrameForThisRole` keep the training alone. A frame that reads as an LTS pair is a
   payload: not a noise gap, not a silent window.
7. **First contact weighs the window against a payload of THIS frame** (2026-12-06,
   BUG-PING-FIRST-CONTACT-NOISE-QUANTILE). Where no CONNECT can be on the air (no PONG sent, no own
   PING keyed: the `!connect_plausible` branch of `pingVerdictBeforeDecodeAllowed`), a payload would be
   k more symbols like the training's: the same carriers, level and slot alignment. The window's DPSK
   statistic under that hypothesis is a sum of k draws from the distribution the n training symbols'
   margin-attenuated Fisher terms sample. Its lower 1e-3 prediction bound,
   k m - t_{n-1}(1e-3) s sqrt(k + k^2 / n), with Student's t for a variance from n terms, is the DPSK
   threshold at first contact (`Verdict::first_contact_threshold`), never below the bare quantile.
   A window over the noise quantile but under every reading a payload of this frame would give is
   noise there. After a PONG or an own PING the bare test stands (a CONNECT that faded under its
   training must still be decoded first), as do the 16-FSK, OFDM-anchor and broadband tests.
8. **Each bin is read over the receiver's own noise in it** (2026-12-09,
   BUG-PING-SSB-FILTER-TRAINING-UNSEEN). Items 1, 2 and 6 assume one noise level in every bin of a slot.
   With the receiver's learned floor (`SpectralCarrierSense::noiseFloorShape`: per periodogram bin, so a
   filter's slope or an audio chain's tilt IS the floor), `ping_gap_spectral::binNoiseFor` gives each
   correlator its noise, the floor through its Dirichlet kernel (the negative-frequency image too). The
   part inside its main lobe is its own; the rest is leakage. A bin whose own noise is under its leakage
   (outside the receive filter) is left out of every test, the OFDM pair test included; the others are
   divided by their noise, so each one's noise is unit and the laws hold as derived. The floor is the one
   learned before the frame's up chirp (`StreamingDecoder::noise_floor_history_`, each chunk's snapshot
   keyed by its first sample): the carrier sense learns a weak frame into its floor while it plays (a
   CONNECT's DPSK carriers near 0 dB per bin pass its per-bin noise test; 3.5 s of one fills 41 of its 48
   history blocks), and the frame's own carriers then read as noise (through 300-2100 Hz at 0 dB, 11 of
   20 undecodable CONNECTs after a PONG called PINGs, against 0). With no floor learned before the frame
   every bin is read as received. Ratios only (INV-RX-LEVEL-001).
**Why:** BUG-PING-CLASSIFIER-CRASH. The arm compared the window's mean in-band RMS with the inter-chirp
gap / idle min-statistics floor (the old idle estimator, replaced 2026-12-10 by INV-NOISE-FLOOR-001): an atmospheric crash in the 104 ms window, or the noise swelling over
the tenths of a second between the two, read as a payload, and the PING was answered neither at the
window nor after the decode (80 m QRN bed: 17-28 of 30 PINGs answered at every SNR). Its
informativeness (training in-band RMS >= 2.12x the floor) and the silence ratio read a crash in the
TRAINING as a strong training, and called CONNECTs PINGs while they were on the air (80 m bed, after a
PONG: 1-3 per cell of 20-30 DBPSK, fast and 16-FSK CONNECTs at -12..-6 dB).
**Residual:** a chirp false lock (in noise, at the detector's own once-an-hour rate) has a meaningless
CFO and position: its window can hold the start of the next real frame's chirp, which no test here
reads as a payload. Until the 2026-12-05 follow-up the detector locked on noise far more often than
that while a strong chirp entered its buffer (the 500 Hz bench, after a narrowband PING was answered and
bare chirps re-armed: 1-5 of 30 CONNECTs at 6-10 dB PINGed while on the air) - INV-CHIRP-CFAR-001.
**Also (2026-12-05 follow-up, item 6):** an OFDM_CHIRP anchor heard by an idle station was a PING
whenever its training span did not stand over the silence (the broadband guard alone): at a
peak-normalized 0 and 3 dB (-3 and 0 dB average in-band) 19 13 / 28 19 / 30 26 of 30 on the 80 m QRN /
40 m power-line beds / AWGN at 9205ddd8 (CHANGELOG 2026-12-05, follow-up).
**Also (item 8, 2026-12-09):** a 1.8 kHz SSB filter (300-2100 Hz) left the bins above it only the
rectangular correlators' leakage from the passband - the same few edge samples in every bin, so they
moved together. The pair test read noise alone as an OFDM anchor (202 of 1000 windows), the excision's
median fell among those empty bins and excised the passband (10-30 bins at 1.8-1.2 kHz), and the PING's
training went unseen: 14 of 20 PINGs answered at AWGN -9 dB and ITU Good -6 dB (20 / 19 open).
Residual: through such a filter an idle station's OFDM test sees 38 of 59 carriers, and an OFDM anchor at
0 dB reads as a PING in 18-19 of 20 on AWGN and 17-18 on the 20 m bed (unfiltered 9-13 / 13-16; base through
the filter 13-14 / 11-13, where the leakage read pure noise as an anchor in 202 of 1000 windows).
**Measured:** concentration false alarms 7e-4 (wideband) / 1.0e-3 (500 Hz) on Gaussian noise, ~1e-3 on
the beds; the guard trips on ~1.6 % of 80 m QRN and ~0.2 % of 40 m power-line PING frames whose training
does not show (the residual), never on stationary noise; a broadband payload 6 dB in-band over the
noise caught on ~90 % (80 m) / ~97 % (40 m) / 100 % (AWGN) of frames, a 210 ms one too. End to end:
CHANGELOG 2026-12-05.
**Test:** `PingGapSpectral` (item 7's prediction bound and its first-contact verdict; exact null with and
without a 15-30 dB crash, the LTS-pair test's share on noise and under a crash over the pair, a 40 dB PING's
training never running it at lock errors +-48 samples / +-2.4 Hz, an OFDM anchor at 0 dB average in a 3 dB
noise ebb seen where the broadband guard is blind; level-free to the bit over -84..+54 dB, DBPSK/16-FSK
payloads seen, a steady CW excised, a broadband payload tripping the guard, the 500 Hz plan; the
receive-filter cases), `ChirpCfar` (INV-CHIRP-CFAR-001), `StreamingMCDPSK` (`runConnectedMcDpskDropsOfdmAnchor`).
Its end-to-end PING part, `PingDetector` (on-air PING captures), the StreamingMCDPSK PING verdict delays
and the bench `tools/ping_verdict_bench` went with the PING on 2026-12-10.

### INV-CHIRP-CFAR-001: a chirp peak clears the noise null at its own lag, not only the buffer's (2026-12-05)

**Rule:** `ChirpSync::detectChirpTemplateFFT` accepts its best lag only if the normalized correlation
clears BOTH the buffer's noise-referenced floor (`noiseReferencedCorrelationFloor` over every lag: the
Rayleigh scale from the median, once per hour of audio) AND the same floor measured at the peak: the
greater of the two sides' floors (greatest-of CFAR), each side the cells within a quarter template of
the peak (their windows share >= 3/4 of its samples; T B / 4 independent cells per side, 62-300 for
the chirps in use; a side under 64 cells gives none). The fixed threshold still applies only where no
floor can be measured.
**Why:** BUG-NB-CHIRP-FALSE-LOCK-NONSTATIONARY. A lag's normalized correlation is divided by its own
window's energy, so its null depends on what that window holds: energy the template does not match
there (the leading edge of a real chirp still arriving, a frame's payload, a crash) lowers those lags'
noise cells. A buffer partly filled with it dragged the median - the one noise reference - down, and
noise-only lags elsewhere cleared a floor that no longer bounded them: a 500 Hz receiver behind its IF
filter (noise floor ~0.17 for the 1000 ms chirp) locked at 0.13-0.16 on noise while a strong CONNECT's
chirp entered the buffer, with a CFO tens of Hz off, and PINGed the CONNECT while it was on the air.
Two-sided local reference: still 2 / 60 such locks (the side reaching into the incoming chirp read low
too); greatest-of: 0 / 60.
**Effect:** it only ever refuses a peak the buffer's floor accepted, where the peak's neighbourhood reads
noisier than the buffer's median. A real chirp's neighbourhood reads quieter on both sides (its own
energy is in those windows), and there the buffer's floor decides as before.
**Test:** `ChirpCfar` (a +14 dB 500 Hz chirp entering band-limited noise past the search: 41 / 60 windows
claimed an up chirp before it at 9205ddd8, 0 / 60 now; the floors, white-noise and IF-filtered, and the
real chirps' reach unchanged).

### INV-CHIRP-SCRATCH-001: a ChirpSync's search scratch is its own, one thread at a time (2026-12-11)

**Rule:** `detectChirpTemplateFFT` correlates in member scratch (`scratch_time_`, `scratch_freq_`,
`scratch_energy_`, `scratch_cells_`, `scratch_side_`), never in a static or shared buffer, and writes
every element it reads first in each call - the zero-padded input's tail past a shorter input is zeroed
explicitly. A `ChirpSync` instance searches on one thread at a time: the `detectDualChirp*` methods are
`const` but not reentrant. Each instance belongs to one waveform (`OFDMChirpWaveform::chirp_sync_`,
`MCDPSKWaveform::chirp_sync_`), whose `detectSync` runs only on the decode thread of the
`StreamingDecoder` that owns it (INV-DECODER-OWNER-001); every decoder (session, dual-listen wide /
narrow, listener, idle receiver) has its own waveforms. A new caller that searches one instance from two
threads needs its own instance.
**Why:** the search allocated ~5 MB per correlation (four 128k complex vectors, a double running sum),
up to ten correlations per search (an up and a down per dual chirp, up to four more dual-chirp passes in the earlier-anchor recovery) (ARCHITECTURE_PLAN Layer 2 slice 4). A tail left by a longer
earlier input changes every lag's FFT rounding: without the zeroing, normalized correlations reached 361
and real chirps were missed (`ChirpCfar` case 7's negative control).
**Test:** `ChirpCfar` case 7 (a search after a longer one returns what a fresh instance returns, bit for
bit).

---

## Carrier Sense Invariants (2026-12-06)

### INV-CS-SPECTRAL-001: carrier sense hears with the processing gain of the modem's own signals, in every mode

**Rule:** `SpectralCarrierSense` is the modem's only carrier sense, in every mode (the energy CCA,
`ChannelBusyDetector`, was merged into it and deleted 2026-12-06). `ModemEngine::channelIdleForTx`
(and `channelBusyForTx`, the protocol's busy query, the listen-before-ACK) is its block test: no hit
for the hang or the guard. The sensor averages four 2048-point Hann periodograms (50 %
overlap) and tests each 23 Hz bin of 200-2900 Hz against that bin's own floor (the per-bin test) and the
passband's summed power over its floors (the band test, below): the 30th percentile of
its last 48 noise blocks (non-overlapping), divided by that percentile of the noise law. A block is a
noise block in a bin when it reads under the threshold and over the noise law's 1 % lower quantile (7.1 dB
under the floor; a rig muted while it transmits, ducked by its AGC under a strong signal, or holding only
that signal's leakage is not the band's noise); a bin
outside that range for 40 s - longer than any key-down - is learned again (a carrier that stays, a
noisier band). Every block is decided, whatever it learns. The
threshold comes from the noise statistics alone: the block average of noise is Gamma with Welch's
shape for the window (3.84: the periodograms' power correlation is the square of the overlap's 1/6),
the floor estimate's own spread (asymptotic order-statistic variance at the history depth) is folded
in, and the level is set for half of 6 false busies per hour over every bin, counting each hop's
decision. The band test takes the other half: the sum over the passband bins (those not held at the
stopband floor) of each bin's power over its floor, over its mean (1 on noise), against the Gamma law
of the sum's two moments - its variance from the exact power correlation of Hann periodograms of white
noise across bins and overlapping frames (|sum w[n] w[n+d hop] e^-i2pi j n/N|^2 / (sum w^2)^2: 4/9
between neighbouring bins; shape 59.4 for one periodogram's 115 bins, 223.3 for the block, as the
eigenvalues of the exact covariance give), plus the floors' spread, plus the excess the band's own noise
blocks show (a band whose level wanders is measured): x1.31 (block), x1.63 (one periodogram) on white
noise. The Gamma fit's tail is light by 1.1x (block) and 1.4x (frame) at that level (exact law by
eigen-decomposition; the threshold 0.15 % / 0.9 % low). A band-test hit starts a signal episode that
lasts until the band reads under its noise law's median; no bin learns in it, and an episode longer
than 40 s is the band's new level, learned in every bin (a noise rise of a few dB holds busy up to
40 s - each caller's hold is bounded).
Busy holds 250 ms after the last hit (one block span of decision lag, the dual chirp's 100 ms gap, two
hops). Blanked (exact-zero) blocks are neither decided nor learned. A second test on the same
periodograms and floors, the single-frame test (`active()`, `ModemEngine::channelActiveForTx`), tests
the newest periodogram alone, per bin and over the band, at the thresholds the same budget gives a single
periodogram (per bin exponential: x17.6 at 48 blocks of history) and holds two hops (43 ms): a signal on
the air now, let go within ~0.1 s
of the audio's end, where the block test holds ~0.36 s. A tone ACK for a group this station has just
decoded reads the single-frame test only (that transmission has ended; the block test still reads its
tail), in every mode. The peer's VOX release (INV-TX-RELEASE-001) runs from the latest of the last
completed decode and the two tests' last hits (an early end keys into the release, a late one only waits).
Holds the sensor can now cause are bounded: a MODE_CHANGE retry waits at most one retry interval
(INV-CONNECT-LBT-001), the GUI's in-QSO DATA at most 40 s. Ratios only (INV-RX-LEVEL-001).
**Why:** the energy CCA (in-band RMS over twice its floor) read busy from ~+5 dB and was consulted
only in OFDM sessions: MC-DPSK sessions had no carrier sense, and a DISCONNECT retry keyed over the
peer's 5 dB tone ACK (TNC sweep 6, Good 5 dB seed 45, BUG-CLOSE-RETRY-BLIND-TO-TONE-ACK). Every
signal of the modem is narrowband over tens of milliseconds; in a 35 Hz noise bandwidth a tone stands
~19 dB above its in-band SNR. OFDM is the other kind: flat over its band, no bin above the rest - a
bin finds wideband OFDM only from ~+9 dB in-band, so the per-bin tests alone, merged as first built,
missed a ~9 dB OFDM burst's tail at a group boundary and keyed a VOX station's ACK into the peer's
release (GUI race, VOX 50/500 ms, AWGN 10 dB: the ACK never heard). The band sum is the energy test
done per bin (a filter's slope is no signal) and finds OFDM ~10 dB lower. Measured: tone ACK to
-10..-12 dB in-band, 16-FSK-like to -8, the chirp pair to -6, OFDM (wideband and 500 Hz) and broadband
noise to -4 (block) and from ~-1 (one periodogram); noise alone 3 false busies in 2400 s (4 expected;
white at three levels 70 dB apart, an SSB skirt, a 500 Hz IF filter); a 20 s OFDM transmission at
-3 dB is read to its end. A carrier that stays is the floor after the 40 s horizon. With the block test
beside it the energy CCA decided nothing (an AND with the more sensitive test); its two other jobs - the
group-boundary ACK and the VOX release - read the single-frame test, in every mode.
**Test:** `SpectralCarrierSense`.

## Rate Selection Invariants (2026-11-09)

### INV-RUNG-001: every per-rung property lives in the rung's catalog record (2026-12-10)
**Rule:** a data rung's properties are held once, in its record in the rung catalog
(`src/protocol/rung_catalog.hpp`): the OFDM rungs in canonical order (`rung::kOfdm`, `rung::ofdm(id)`,
`rung::ofdmId(mod, rate)`; the canonical index `kRungIdx*` is defined there) with their EVM decode
threshold, MI code gap, wideband and 500 Hz latent 50 %-FER points and TX crest gap, and the MC-DPSK
rungs (`rung::kMcDpsk`, session rung words 13..15) with their up-step margins. A function that answers
a per-rung question reads the record; a new per-rung property is a new record field, never a new
`switch (rung)`. Each column's measurement stays documented with its model (the header lists where).
The connect anchors are record fields too (wideband per class, 500 Hz); the two connect ladders are
built from the records, fastest first, and "commandable" (the old "locally enabled") is a record
test. Speed order is information bits per symbol, a tie going to the lower 50 %-FER point
(`rung::kBySpeed`); a step between rungs walks it (`rung::up` / `rung::down`), never the canonical
index, which is not monotone in speed (16QAM R1/2 is index 7). Frame geometry (codewords, pilot grid,
ARQ window) is a rule over modulation and rate, not a per-rung number, and stays one.
**Why:** the same rung's numbers were restated in 61 places,
each its own switch; two "dense" definitions and two 16QAM R2/3 Good 50 % points drifted apart unseen.
**Test:** `RungCatalog` (every function and ladder the catalog replaced, frozen as it stood, equal for
every input - both connect picks over an SNR x fading-index grid; the catalog's order, round trips,
speed order and neighbours).

### INV-RATE-EVM-001: EVM decode thresholds belong to ONE PHY configuration

**Rule:** `evmDecodeThresholdDb` is the per-frame EVM SNR at which each rung's frame decodes half
the time, for the CURRENT pilot pattern, codeword geometry, equalizer, LLR model and data-frame
code (the turbo frame, the only one since 2026-12-04). Any change to one of those moves them: re-measure
with `measure_ack_fer --frame-log` (Good fits) AND the GUI gate's own burst frames (the only
source for turbo, BUG-HARNESS-TURBO-NO-RESULT) before trusting the EVM rate selector. Never derive
them from the channel-SNR waterfall: EVM and channel SNR differ by fading- and rung-dependent
amounts, and only the EVM-domain threshold is channel-independent.
**Test:** `EvmRateSelector` (`test_thresholds_are_ordered`).

### INV-RATE-EVM-004: a rung is judged on the mutual information its code would see

**Rule:** for a frame with per-carrier sums, rung r = (constellation m, rate R) succeeds with
`miDecodeProbability(r, snr) = logistic((I_m(snr) - R - gap_r) / kMiWaterfallBits)`, where snr is the
frame's multi-carrier effective SNR for m (`effective_snr::effectiveSnrsDb`: each carrier's
decision-directed reading mapped to a true SNR through the frame constellation's decision model, the
carriers' BICM mutual information per bit averaged with erased cells at zero, inverted) shifted by r's
outer-loop margin (`EvmRateSelector::frameSuccessOn`). A frame of another rung is carried to r's
transmitter clip CARRIER BY CARRIER, before the pooling (`effective_snr::ClipCarry`,
`EvmRateSelector::rungReadings`: 1/theta = (1/gamma - 1/D_frame) G_frame/G_r, gamma_r = 1/(1/theta +
1/D_r)); never shift the pooled SNR by the carry - the pooling is nonlinear, and a pooled shift credits
erased carriers with what only the live ones gain (BUG-MI-PEAK-CARRY-AFTER-POOLING). gap_r
(`miCodeGapBits`) is measured, per rung, over AWGN, Good, Moderate and an IF filter together. The pooled
reading against the per-rung pooled threshold stays only as the fallback for a frame without per-carrier
sums. Never judge a rung on a pooled reading across carriers of different SNR: it is a harmonic-style mean
the weak carriers dominate and the erased ones escape, and its thresholds move with the filter (up to 1.2
dB), the MI model's do not (<= 0.2 dB). The MI table (`bicm_mi_table.hpp`) is GENERATED from the
transmitter's constellations (`tools/gen_bicm_mi`); a change of constellation, labels or data-frame code
regenerates the table and re-measures the gaps (`measure_ack_fer --frame-log`, burst groups, `--rx-filter`).
**Measured (2026-12-04):** group-outcome log-loss over QPSK R1/2..R3/4, 8PSK R2/3, 16QAM R2/3 with and
without a 300-2700 Hz filter: pooled per-rung thresholds 2252, MI model 1550 (joint gap) / 1504 (per rung).
GUI gate A/B behind the filter: AWGN 10/15/20 dB +14/+14/+7 %, Good even; without a filter even (9
cases within +-4 %).
**Test:** `EffectiveSnr`, `EvmRateSelector` (`test_effective_readings_judge_each_rung`),
`EvmRateSelectorClipped` (production peak control: `test_clip_carry_is_per_carrier`).

### INV-RATE-EVM-002: the outer-loop margin calibrates; it never tracks fades

**Rule:** the margin moves only by a group's residual between delivered frames and the success
its OWN frames' EVMs predicted, on fully measured groups. A loss the EVM predicted (a fade) leaves
it unchanged; making it react to raw losses (as an SNR-driven outer loop must) would make the
selector chase fades.
**Test:** `EvmRateSelector` (`test_margin_moves_on_calibration_error_only`).

### INV-RATE-EVM-003: compare a threshold with frames of another constellation only through the EVM model (2026-11-10)

**Rule:** a rung's EVM decode threshold is measured on that rung's own frames. When the selector
judges it from frames of a different constellation it uses `evmThresholdOnFramesDb(rung,
frame_mod)`, which carries the threshold through `ofdm/dd_evm_model.hpp` (the reading the frames'
constellation gives at the same true SNR). Never compare raw EVMs across constellations, and
keep the model's geometry equal to the transmitter's (CTest `DdEvmModel` checks it against a
brute-force run of the receiver's estimator).
**Why:** the decision-directed EVM reads high by a constellation-dependent amount near each
constellation's operating point: at a true 12 dB, QPSK reads 12.3, 16QAM 13.0, 32QAM 15.2. Raw
comparison left 32QAM R2/3 unreachable from 16QAM frames on channels where it loses no frame.
**Test:** `EvmRateSelector` (`test_thresholds_carried_between_constellations`), `DdEvmModel`.

### INV-RATE-RUNG-001: a ladder rung exists only on the PHY it was measured on (2026-11-10)

**Rule:** a ladder row exists only for a PHY it was measured on. The dense rows (16QAM R3/4, 32QAM
R2/3, 64QAM R2/3 and R3/4) and the 500 Hz 8PSK R2/3 row were measured only on the turbo data frame;
since 2026-12-04 that is the only OFDM data-frame code, so every row is usable
(`CoherentRung::turbo_only`, `coherentRungUsableWithDataFec` and `ULTRA_DATA_FEC` were deleted).
A future data-frame code must re-measure the ladder or mark the rows it has not measured. Canonical
rung indices stay below `kRungAuthorityStartupProbeFlag` (the tone-ACK command carries 4 bits).
**Why:** with LDPC data frames 16QAM R3/4 had a 20 % error floor on ITU Good and 32QAM was never
measured.
**Test:** `WaveformPolicy` (the dense-rung picks and `coherentRungLocallyEnabled`).

### INV-RATE-PRICE-001: price only the anchors the sender will actually emit

**Rule:** the latent selector's candidate geometry charges the descriptor-switch full anchor only
when `flushBurstBuffer` sends one — chirp acquisition. Structure acquisition never anchors a
switch; pricing one there is a ~25 % phantom penalty that kept the controller off 16QAM R2/3.
**Test:** GUI gate arm C (`docs/EVM_RATE_SELECTION_2026_11_08.md` §4).

### INV-ACK-TURN-001: the ACK for a turn's last frame carries completed-turn provenance

**Rule:** every physical DATA turn whose end the receiver must ACK carries a CRC-protected
`PHYSICAL_BURST_END` on its last frame (EVERY OFDM and EVERY MC-DPSK turn, singletons included,
on EVERY transmit path: the burst encoder, the singleton flush and a timeout batch sent frame by
frame, `Connection::physicalTurnEndWireCopy`; OFDM single frames since 2026-11-12,
BUG-OFDM-SINGLETON-UNMARKED), and the receiver reports
`physical_turn_complete` for it BEFORE the frame callback, so
the ACK takes the completed-group path. An ACK without that provenance goes through
listen-before-ACK's evidence-novelty rule (INV-TONE-ACK-005), which is right only for genuinely
asynchronous ACKs (timer backstops, descriptor loss): it waits out a peer that is still on the air.
Never infer the end of an MC-DPSK turn from MORE_FRAG: it says the FILE continues. A connected MC-DPSK burst that
delivered frames and lost its end-of-turn frame is answered with the turn's ACK once the burst's latest air end
(the slot it stopped at plus the window's slots left) has passed, never earlier
(`StreamingDecoder::maybeReleaseMcDpskTailReport`, `Connection::noteMcDpskBurstTailLost`;
BUG-MCDPSK-TAIL-LOST-NO-ACK). A frame decoded
at an accepted anchor proves a standalone turn only when a DUAL CHIRP found that anchor: the
frame-structure detector locks on any frame's LTS pair, a mid-burst member after a lost head included
(`armProvisionalBurstAirGate(..., proven_full_chirp = !used_structure_anchor)`,
BUG-STRUCTURE-MEMBER-STANDALONE). The provisional gate (12 s plus a descriptor: the longest turn) waits
for decoded structure to replace it. A teardown receiver decodes no DATA, so the frame it rejects ends
its own anchor's gate (`boundProvisionalBurstAirGateToFrame`, one data frame at the session's codewords;
carrier sense still holds a key-down while the peer transmits): held at the ceiling, a peer resending
every 8.3 s kept the close's retry off the air for good (BUG-TEARDOWN-GATE-LIVELOCK). A turn's end
stated by a decoded member's position (INV-OFDM-FRAME-001) is kept: a half-duplex peer starts no group
before its own turn ends, so an anchor accepted before that end - the group-start search re-finding the
burst after the warm cadence lost a faded member - arms its ceiling only up to it
(`position_turn_end_abs_`; BUG-REACQUIRE-REARMS-AIR-CEILING: re-armed to ~11 s, the turn's ACK waited out
its deadline and was dropped). An anchor at or after the known end is a new turn.
**Test:** `Protocol` (`test_burst_tail_lost_acknowledges_delivered_frames`), `DualListenEngine`
(`checkBurstTailLost`), `StreamingFramePolicy` (`test_physical_burst_end_wire_policy`), `BurstStructureMemberAnchor`
(incl. `runReacquiredMemberKeepsKnownEndTrial`),
`StreamingConfig` (`test_control_only_teardown_accepts_control_and_rejects_data_fallback`: the air gate);
GUI gate AWGN@7 MC-DPSK.

### INV-GUI-LOOP-001: the GUI loop never waits on the display

**Rule:** `ultra_gui` drains RX audio and ticks the protocol from its render loop, so nothing in
that loop may block on the display: no vsync swap interval, no `SDL_RENDERER_PRESENTVSYNC`. The
loop paces itself (`main_gui.cpp`, ~60 Hz). SDL's Cocoa vsync waits on a CVDisplayLink that stops
while the display sleeps — an unattended station's receiver froze
(BUG-GUI-DISPLAY-SLEEP-STALL).
The same holds for audio devices: never call `SDL_OpenAudioDevice` for the OS default when SDL counts
zero endpoints in that direction (SDL 2.32 WASAPI blocks 8 s, then fails). `AudioEngine` enforces it
through `gateAudioDeviceOpen()` (BUG-GUI-AUDIO-OPEN-NO-ENDPOINT-STALL); do not bypass it with a direct
SDL open from the GUI.
**Test:** `tools/gui_qso_scenario.sh` with the display asleep (`pmset displaysleepnow`, gate copy
without `caffeinate -d/-u`).

### INV-FAST-001: `ULTRA_FAST` sets defaults, never overrides — RETIRED 2026-12-04

The `ULTRA_FAST` umbrella was deleted (R19); its members' defaults are unconditional and the
member knobs `ULTRA_BURST_ACQ` (R15) and `ULTRA_LATENT_ANCHORS` (R18) are gone too.
`ULTRA_OFDM_FLOOR_AWGN_DB` remains as an independent knob (`ULTRA_DATA_FEC` was deleted 2026-12-04:
turbo is the only OFDM data-frame code; `ULTRA_RATE_EVM` the same day: the climb is the only mode).
A test that encodes a non-default contract still pins it explicitly (ctest `ENVIRONMENT`), never
by relying on the process default.

### INV-SCO-001: in-burst members follow the session drift model, never their own estimate

**Rule:** a burst member is sliced at the fixed frame stride plus `ScoTracker::correctionSamples`
(the session clock-drift slope x the member's nominal distance from the group anchor). A member's
own LTS timing estimate is evidence for the model, never a re-slice of that member: on fading a
single faded frame's estimate is wrong, and per-frame re-slicing lost ~50 % of bursts (§14.25).
The slope is applied only when significant against the between-group spread (>= 2 groups, 3
standard errors), so a fading trend never moves a slice. The model belongs to the soundcard pair:
reset at session end, not on the per-turnaround decoder reset. Correction is the only path: the
measure-only arm `ULTRA_SCO_TRACK=0` was deleted 2026-11-28 (be47cff0).

### INV-TX-FILTER-001: a transmission filters with its own copy of the published TX bandpass (2026-12-12)
**Rule:** the operator's TX bandpass (`FilterConfig`, off by default) is designed by `ModemEngine::setFilterConfig`
on the caller's thread and published as an immutable `std::shared_ptr<const FIRFilter>` (null when off) under
`tx_filter_mutex_`. `postProcessTx` takes the published pointer under that lock, copies the filter, resets it and
filters the whole key-down from silence. The lock is never held across an encode, and no filter object is shared
between threads.

**Why:** the settings window's callback replaced the filter (`unique_ptr` reset) and wrote its config with no lock
while another thread could be running `process()` on it: a freed filter under a transmission (ARCHITECTURE_PLAN
B6). The setter could not take the TX lock instead: every encode holds it for the whole frame, so the GUI render
loop - which feeds the receiver - would wait on it at every settings change. A per-transmission copy also keeps one
transmission's filter state out of the next (a key-down starts from silence on the air too).

**Test:** CTest `TxFilterRace`: the filter is in the path (on and off differ at one length); a frame comes out the
same whatever was keyed before it; 200 frames keyed while another thread changes the setting every 200 us all come
out whole and finite (run under -fsanitize=thread/address for a deterministic report of the old race).

### INV-OFDM-LTS-CREST-001: the OFDM LTS is one designed low-crest cell on every carrier (2026-12-12)

**Rule:** the LTS training symbol carries `ofdm_pilots::ltsCells(Nc)[l]` on EVERY logical carrier l,
pilot positions included (`src/ofdm/lts_sequence.hpp`): unit-modulus cells whose phases are designed
for the lowest envelope crest - a table for the production geometries (`tools/design_lts_phases.py`,
reproducible bit for bit: 1.30 dB per symbol body on the 59 wideband carriers, 1.29 dB on the 21 at
500 Hz; ~1.5 / ~2.4 dB over the pair with the symbol boundary), the Zadoff-Chu sequence of the length
for any other carrier count. The modulator (`createTrainingSymbol`), the channel estimate
(`estimateChannelFromLTS`, data AND pilot carriers) and the frame-structure template
(`buildStructTemplate`) read the same cells. A table, not a start-up computation: both stations must
hold the same cells bit for bit, and an iterative optimizer on two platforms' floating point can
settle on different optima.

**Why:** until 2026-12-12 the LTS was a Zadoff-Chu sequence on the data carriers with the BPSK pilots
on the pilot carriers; the pilots broke the chirp-like phase and the crest was 7.7 dB wideband / 5.1 dB
at 500 Hz (3.5 / 3.7 without pilots). Peak control clipped it at every rung, each at its own headroom:
the channel reference changed shape with the rung (SDR 11.7 dB at h = 0 to 25.5 dB at h = 6 wideband),
which moved the fading index's z with the rung on AWGN and biased the per-carrier channel estimate of
a 20 dB control frame (BUG-OFDM-LTS-RUNG-HEADROOM, found by win dev), and at 500 Hz the clipped LTS
still set the burst's peak on 3 of 8 bursts. The cells' phases do not change any sync correlator: a
cyclic symbol's autocorrelation depends on the per-carrier power alone. A wire change: every OFDM frame's
reference (the replay corpus is re-recorded for it).

**Test:** CTest `LtsCrest`: the cells unit-modulus, the modulator's crest per body and per pair on both
geometries, and INV-TX-LTS-UNCLIPPED-001 below.

### INV-TX-LTS-UNCLIPPED-001: the LTS pair leaves the clip as the modulator made it, at the data's gain (2026-12-12)

**Rule:** peak control does not clip an OFDM frame's LTS pair (`peak_control::apply`'s `unclipped`
spans, from `StreamingEncoder::takeOfdmLtsSpans`): the pair leaves as its input samples, scaled by the
clip's gain on the symbols it clips - their Bussgang gain, the in-band correlation of the clipped
samples with their input over the input's power. That is the gain the data's useful part and its pilots
go through (the clip's distortion is uncorrelated with its input), so the LTS channel estimate, which
seeds the Wiener pilot history, has the pilots' scale - as on a linear transmitter, where both are 1.
(Matching the clipped data's mean POWER instead put the LTS above the pilots by the clip's distortion,
up to ~0.5 dB at h = 0.) The scaled span is put back before every band limit of the clip's passes but
the last, so the step where it meets the clipped symbols rings into them and the next pass clips that
like any other regrowth; before the last (no pass follows) it keeps what the previous limit left in it
(reset there too, a burst's peak rose 0.26 dB, 7 samples past an LTS; reset only after the passes,
0.75 dB: the level table's per-burst scatter went 0.01 -> 0.10-0.32 dB until this). The
result: the same reference at every rung (shape exact, level = the data's; CTest `LtsCrest`: > 150 dB
to the modulator's pair up to its level at every headroom h = 0 .. 6), an exact repeat (80-86 dB; the
LTS meter's noise is the channel's, INV-TX-LTS-REPEAT-001 below), and the burst's peak never in it (its
crest sits 0.9-4.6 dB under the clipped data's at every headroom). Free only because of
INV-OFDM-LTS-CREST-001: the old 7.7 dB LTS at the data's gain would have set the peak.

### INV-TX-LTS-REPEAT-001: an OFDM frame's LTS pair leaves the transmitter as an exact repeat (2026-12-11)

*Since 2026-12-12 met by INV-TX-LTS-UNCLIPPED-001 (the pair leaves the clip as the modulator's own,
an exact repeat); the copy mechanism below and `RepeatPair` are gone.*

**Rule:** the receiver's LTS meter (the OFDM channel SNR's source, INV-SNR-SCALE-001) takes its noise
from the difference of a frame's two LTS symbols, so the transmitter must send them identical (a
group-start marker pair: the first negated). Peak control's clip-and-band-limit does not: each symbol
catches the brickwall's ringing from different neighbours (the clip's corrections spread with 1/n
tails), and on a noise-free channel the pair differed by 21-38 dB - the meter's floor
(BUG-OFDM-LTS-METER-CLIP-FLOOR: a first member read 27.6 dB at a true 37). The encoder reports each
frame's pair (`StreamingEncoder::takeOfdmLtsRepeats`), and `peak_control::apply` makes the second
symbol the first's copy (times the sign and the mixer's phase over the gap) after the clip, band-limits,
and copies again: exact on air. The cost is a one-sample step at the pair's two ends about the clip's
distortion in size - energy outside the carriers -50.6 -> -43.5 dB on a modelled QPSK R1/2 burst,
inside the SSB passband; no data symbol's FFT window changes (the steps sit at a CP start and at the
end of the LTS body). Any new clip, filter or window on the OFDM TX path keeps the pair exact (CTest
`SnrTruthOfdm` judges the pair SDR >= 50 dB noise-free; `PeakControl` the mechanism and the band).

### INV-TX-CLIP-REFERENCE-001: the clip's level reference is the waveform's own symbols (2026-12-10)

**Rule:** peak control's headroom h is defined over the RMS envelope of the waveform's own symbols -
the curves G(h) / D(h) were measured on them. A span the clip did not design for stays out of the
reference: an OFDM burst's or frame's sync chirps (`StreamingEncoder::takeOfdmChirpSpans`) and the
key-up lead-in with its settling fill (`peak_control::apply(..., not_reference)`). The chirps then go
out at the burst's peak (`ModemEngine::liftChirpSpansToBurstPeak`), as MC-DPSK's always did.
Until 2026-12-10 the whole burst was the reference: a burst carrying the 1.2 s anchor chirp (a session's
first groups, an RTO resend, a switch) was clipped 0.6 dB (QPSK R1/4) to 2.0 dB (64QAM) less than the
same rung without it, so each rung left the transmitter at two levels and two distortion floors
(BUG-PEAK-CONTROL-CHIRP-IN-REFERENCE). Measured since: each rung's LTS level within ~0.15 dB across
anchored and chirpless bursts of 1 to 16 frames (CTest `SnrTruthOfdm`, TRUTH_LEVELS_ONLY).
MC-DPSK data bursts keep the whole burst as reference (always chirp + training; 1-3 frames move the
payload level <= 0.13 dB, measured; its curve was measured on whole bursts).

### INV-SNR-PAPR-001: RETIRED 2026-12-11, superseded by INV-SNR-SCALE-001 (was: an SNR measured on one waveform is converted before judging another)

**Retired:** the connect pick and the follow read the channel SNR, each OFDM rung at its own data
span's level (INV-SNR-SCALE-001, `selectLadderRungOnChannel` / `recommendDataModeOnChannel`), so no
pick converts a reading any more. Slice 3e (R27, operator-approved) deleted the correction and its
plumbing: `selectLadderRungPaprCorrected`, `ULTRA_PAPR_SNR_CORRECTION`, `TxLevelModel`
(`src/gui/modem/tx_level_model.hpp`), `StationCore::setTxPeakLimited` / `noteTransmitted`,
`Connection` / `ProtocolEngine::setTxPaprOffsetDb` (engine-trace kind `QueryTxPaprOffset` = 68 and
config key `TxPaprOffsetDb` = 14 reserved). The crest table (`ultra/tx_level.hpp`, CTest
`TxLevelModel`) stays as a measured record. The rule as it stood:

**Rule (retired):** the connect SNR is measured on the peer's MC-DPSK CONNECT frames. A transmitter that
scales every burst to the same PEAK (the hardware TX path; any real PA) sends OFDM data weaker in
average power, by the station's measured TX PAPR offset. Judge OFDM candidacy and its entry rate at
`measured - offset` (`selectLadderRungPaprCorrected`); never shift the MC-DPSK rungs, which were
measured on MC-DPSK. The offset comes from the station's own normalized bursts (0 when the TX
normalizes average power, as the default simulator does), is handed to `Connection` lock-free, and
is disabled with `ULTRA_PAPR_SNR_CORRECTION=0` on a bench whose noise tracks the signal level.

The offset is COMPUTED, not learned from audio (2026-12-10): `TxLevelModel`
(`src/gui/modem/tx_level_model.hpp`, one per `StationCore`, GUI and TNC alike) =
`tx_level::ofdmBelowHandshakeDb` at the wideband ladder's lowest rung (the rung OFDM candidacy is
judged on) minus the drive gap 20 log10(OFDM data peak / handshake peak) that the front end reports
per transmission (`StationCore::noteTransmitted`; the GUI's software ALC drives OFDM data harder).
It is 0 on an average-normalized transmitter (`StationCore::setTxPeakLimited(false)`).
`ultra/tx_level.hpp` holds the per-rung crest gap, measured from the encoder's own output:
-3.13 dB at QPSK R1/4 to +0.93 dB at 64QAM R3/4. CTest `TxLevelModel` re-measures every entry
(0.25 dB tolerance); re-read the table from it whenever a burst's content, a rung's peak-control
headroom or the control frame changes. Without peak control (`ULTRA_PEAK_CONTROL=0`, a diagnostic
switch) it is 1.0 dB flat.
History: -2.9 dB stood for every rung until 2026-12-10 (measured on QPSK sessions; 3.4 dB before
control-frame whitening). Before that date only the GUI learned the offset from its bursts' audio. That
learner had three faults:
- it averaged every rung a session ran;
- it counted a 16-FSK CONNECT retry as handshake;
- the TNC never learned it.

### INV-SNR-TRUTH-001: every published SNR is certified against the truth of the span it is defined on (2026-12-10)

**Rule:** an SNR estimator the receiver publishes has a written definition (the span it measures, and
whether it is a CHANNEL SNR - a power ratio, the TX clip in the signal - or a DECODING SNR - what the
demodulator sees, the clip's distortion included) and a truth test that renders the production TX
(ModemEngine, peak control, the TX filter, the radio's peak), adds noise of known in-band power,
locates the span on the CLEAN signal (never the receiver's sync), and judges the estimate over its
certified range: CTests `SnrTruth` / `SnrTruthLinearTx` (MC-DPSK: physical, data-aided, training) and
`SnrTruthOfdm` / `SnrTruthOfdmLinearTx` (OFDM: the LTS meter, the EVM SNR, per-carrier / MI-effective).
The certified ranges are in each test's header; a reading outside its range is printed, not judged, and
each range edge names the bug that sets it.
- A change to an estimator, a span, the in-band convention or the TX chain re-runs these tests; a
  constant fitted to readings is a defect (it absorbs the estimator's errors: `kMfskOverDbpskReadingDb`
  6.5 had absorbed BUG-MFSK-READING-CEILING; the measured TX gap is 7.06).
- An Es/N0 -> in-band conversion weighs each carrier by the reference filter's power response at it
  (`in_band::meanPowerResponse`), never by the carrier count (BUG-INBAND-CARRIER-RESPONSE).
- A noise estimate never takes the max of two estimates (BUG-PHYSICAL-NOISE-REF-MAX-BIAS,
  BUG-OFDM-LTS-METER-GUARD-NOISE): pick the one whose definition matches, by a significance test.
- Cells, symbols or bins that carry no signal by construction (pad cells, symbol-boundary splatter,
  the tones' known cross-talk) are excluded from both the signal and the noise sums.

### INV-SNR-SCALE-001: one channel SNR, referenced to the transmitter's peak (2026-12-10)

**Rule:** a frame's CHANNEL SNR is the same number whichever waveform carried it. A peak-limited
transmitter sends every burst at one peak A; each span of it (a chirp, a training, a payload, an LTS)
rides at its own in-band power under A^2/2. A power-ratio reading of a span (the MC-DPSK physical SNR,
the OFDM LTS meter) therefore gives
    channel SNR = span SNR - levelDb(span) - kPepOverChannelDb   (phy/core/snr_scale.hpp)
on the gate's dial scale (kPepOverChannelDb = 10 log10((0.5^2/2)/0.3048^2) = 1.29 dB, the hardware TX
peak over the PING noise reference). The span levels are MEASURED on the production TX render (CTests
`SnrTruth` / `SnrTruthOfdm` re-render them noise-free and fail on a drift beyond 0.15 dB), never fitted
to readings. Each decoded frame carries it (`DecodeResult::channel_snr`, `SnrReading::channel`, an OFDM
group's `getLastGroupChannelSnrFrames`): the estimate `db`, its estimator's certified range on the dial
`[lo_db, hi_db]` and a status - `measured` inside it (INV-SNR-TRUTH-001), `at_most` / `at_least`
outside it (a bound at the range's edge, `boundDb()`), or `not_measured` (an erasure, a frame whose
LTS published nothing - never a reading carried from an earlier frame).
- `db` is kept whatever the status (2026-12-11). One frame's reading scatters (0.6 dB per OFDM frame
  wideband, 1 dB at 500 Hz), so near a range edge a frame's status depends on its own noise: keeping
  only the `measured` frames there keeps the ones that read high (+1.9 dB on one 32QAM frame at a true
  9.5 dB). A consumer pools `db` over every frame and judges the POOL against the range; the truth tests
  judge every frame by its TRUE level, never by its status.
- A DECODING SNR (MC-DPSK data-aided, OFDM EVM / per-carrier) stays on its waveform: it measures what
  the demodulator sees, the clip's distortion included, and decides the rung within a waveform.
  Waveform choice, the follow's crossings, displays and logs read the channel SNR.
- What an operator, a host or the peer is SHOWN is the channel SNR (2026-12-11,
  `gui/modem/operator_snr.hpp`): the GUI meter and status line, the TNC's `SN` (posted while connected)
  and the SN query / `STATS`, the `[MODE]` line, the monitor's per-frame column (each burst member its
  own), and the SNR byte of the CONNECT_ACK (frame and tone) and MODE_CHANGE (`wireChannelSnrDb`), which
  the peer shows as "peer hears us". Connected: the session's pool over its recent frames
  (`kChannelSnrRecent*`: 8 frames within 60 s; none recent: its last frame, marked stale); not
  connected: the last frame the station decoded, with its age. A bound shows as one ("<=" / ">=").
  Never a routed per-estimator reading, a display EMA, the peer's value under our label, or a
  correlation quality (a held monitor candidate's `sync_snr_` is not an SNR). StationCore caches it
  in `tick()`; a reader never takes the protocol lock (the GUI render loop feeds the receiver).
- Two readings of a span, one rule (`snr_scale::preferInFrame`, 2026-12-11): the POWER RATIO (the
  span's power over a noise reference beside the frame: MC-DPSK the burst's gap or the receiver's
  floor, OFDM the floor) is P/N by definition on any channel but multiplies its reference's error by
  1 + 1/snr; the IN-FRAME reading (16-FSK data-aided: noise from the non-signal tones; OFDM LTS meter:
  noise from the LTS pair's difference) is precise at low SNR but counts multipath echo and channel
  motion as noise (SELF-NOISE, which only lowers it). The in-frame reading is the channel SNR unless
  it lies more than 2 standard deviations of their difference BELOW the power ratio; then the power
  ratio is. Each standard deviation comes from its sample counts (`in_band::powerRatioSdDb`, the
  meter's carrier count), carried as `ChannelSnr::sd_db`. Never one reading on every channel: on ITU
  Moderate/Poor the 16-FSK data-aided read 1-2 dB low at 8 dB and 10-20 dB low at 25-35, the LTS
  meter 3.5-8 dB low at 22-30 (BUG-INFRAME-SNR-SELF-NOISE); on AWGN the 16-FSK power ratio read 1 dB
  low (sd 1.2) below -3 dB where the data-aided held 0.35. A frame's 16-FSK-ness is the FRAME's (the
  M-FSK handshake frame is demodulated by a waveform set to DBPSK): `decoded_mcdpsk_mod`.
- An OFDM frame's channel SNR is taken at its burst's rung level: the whole burst is clipped at the
  rung's headroom (INV-TX-CLIP-REFERENCE-001).
- Changing a frame layout, a clip headroom, the chirp lift or the TX filter moves span levels: re-run
  `TRUTH_LEVELS_ONLY=1 build/tests/test_snr_truth` and `..._ofdm` (both PC on and
  ULTRA_PEAK_CONTROL=0) and update the table.
- Each MC-DPSK profile has its own levels: the wideband 8-carrier session profile, and the 500 Hz
  4-carrier handshake profile (`SpanId::narrow`; a linear TX - no peak-control curve covers it - so its
  table holds the mean over renders and `SnrTruth` judges it within 3 sd of the run).
- THE CONSUMERS (slice 3, 2026-12-11). The connection pools every frame's channel SNR with its age
  (`ChannelSnrPool`, `Connection::addChannelSnr`, trace record `ChannelSnr`): a LINEAR power mean (a dB
  mean reads a Rayleigh channel ~2.5 dB low), its range the mean of the frames' ranges, its status judged
  on the pool. Cleared with the session; kept across a follow crossing (the channel did not change).
  - The connect pick (`readConnectEntryInputs` / `pickConnectEntryRung`, `negotiateMode`) and the
    follow's up-crossing (`sessionLadderPick`, the frames of the burst being acknowledged) pick on it:
    `selectLadderRungOnChannel` - OFDM from the measured OFDM / MC-DPSK crossovers on the dial (AWGN
    and fading 0.5 dB: forced OFDM QPSK R1/4 against MC-DPSK DQPSK R1/4, peak-limited TX, 2026-12-11,
    OFDM slower at 0 dB and 2.6-3x faster at 1 dB on both; Moderate 11.5, derived from the old judged
    14 dB and not measured), 16-FSK below -11 dB AWGN / -12 fading, 16-FSK-F above - and each OFDM rung
    at its own data span's SNR, `spanSnrDb(channel, OfdmData rung)` (`recommendDataModeOnChannel`;
    the rung anchors are the data span's in-band SNR). The OFDM data span level per rung replaces the
    one PAPR offset (INV-SNR-PAPR-001, retired and deleted 2026-12-11) for these consumers, and the follow has no floors of its own.
  - No channel SNR (no frame measured one): MC-DPSK (a forced OFDM waveform: its floor rung, QPSK R1/4),
    never a reading of another scale.
- A reading enters the pool only from a span proven to be this link's frame (2026-12-11): a frame by its
  CRC; an OFDM group's members only when a member decoded or the descriptor did
  (`modem_protocol_binding.hpp`, the group EVM's provenance). Within such a group a failed member's
  power ratio stands only on its LTS meter's presence test or its decode (`populateDecodeMetrics`;
  BUG-GROUP-CHANNEL-SNR-UNPROVEN). Each member's reading sits in its own slot: a late join takes its
  member index from the descriptor's geometry and its missed head carries no readings
  (BUG-LATE-JOIN-MEMBER-INDEX: member 1's -3.5 dB was filed as member 0 on a 5 dB channel). The MC-DPSK noise reference is the receiver's
  floor unless the burst's gap reads above it beyond the noise law's 1e-3 false-alarm point (z = 3.09 of
  the gap's sampling error; z = 2 picked a chance-high gap in 2.3 % of frames, BUG-NOISE-RISE-FALSE-SWITCH).

### INV-SNR-READING-001: a frame's SNR reading travels with the frame, tagged with its waveform (its channel-scale map RETIRED 2026-12-11, superseded by INV-SNR-SCALE-001)

**Retired part:** the per-level map onto the channel scale (`channelSnrDb(SnrReading)`,
`tx_level::readingBelowChannelDb`, `kMcDpskReadingBelowChannelDb` 5.4 dB) was deleted 2026-12-11
(slice 3e, R27): a frame's channel SNR is measured on its own span (`SnrReading::channel`,
INV-SNR-SCALE-001) and no consumer converted a reading. The first paragraph below still holds (the
frame carries its reading: `frameSnrReading`, the three-argument `setRawDataCallback`); the
paragraphs on `channelSnrDb` and the physical cap are kept as history.

**Rule:** the decoder routes one SNR per frame, and the frame reaches the protocol with that reading
(`frameSnrReading(DecodeResult)`, `ultra/snr_reading.hpp`; the three-argument
`ModemEngine::setRawDataCallback`). Never re-read a frame's SNR from `getStats()`: its live overlay
puts the primary decoder's last OFDM reading on the snapshot, so a frame the other dual-listen decoder
delivered was fed as that stale OFDM reading (BUG-SNR-READING-OVERLAY, fixed 2026-12-10).
The frame's fading reading travels the same way (2026-12-11): `SnrReading::fading_index` is the fading
index of the decoder that decoded the frame, as it held it at the hand-off (`deliverFrame(result,
source)`), NaN when that decoder has measured none. Never read a frame's fading from
`ModemEngine::getFadingIndex()` / `hasFadingIndex()` (the primary decoder's, for displays): the idle
receiver's CONNECT after a close was fed the reset session decoder's "unmeasured"
(BUG-IDLE-RECEIVER-CONNECT-NO-FADING). A delivered burst group feeds its deliverer's
(`getGroupFadingIndex`). CTest `CloseGraceCall` pins the idle receiver's CONNECT.

The reading carries its level, the waveform it was taken on. The level comes from the transmitter: each
waveform leaves a peak-limited transmitter at its own average level under the peak.
- `McDpskControl`: a v2 frame at the control clip. 16-FSK readings are mapped onto this scale where
  they are measured (`kMfskOverDbpskReadingDb`).
- `McDpskData`: a compact DBPSK / DQPSK DATA frame at the data clip.
- `Ofdm`: the frame's rung.
- `Unknown`: the idle meter, whose chirp reference is not verified against the dial.

`channelSnrDb(reading)` is the one map onto the channel (dial) scale,
`tx_level::readingBelowChannelDb`:
- `McDpskControl`: `kMcDpskReadingBelowChannelDb` (5.4 dB, measured);
- `McDpskData`: 5.4 minus the data clip's gain over the control clip (`peak_control`, 2.94 dB);
- `Ofdm`: 5.4 plus the rung's crest gap from the catalog (INV-SNR-PAPR-001).

Anything that compares, pools or averages readings of different waveforms converts through
`channelSnrDb`. The connection's consumers still read the raw value; they move over one at a time,
each with a GUI proof (Q1c). Measured per level by CTest `SnrReadingCalibration` (one transmitter
peak, white noise, the receiver's own estimators): every commandable OFDM rung reads its catalog
offset from the CONNECT within 0.5 dB, and DBPSK DATA its +2.94 dB where noise dominates. DQPSK DATA
does not: the data clip caps its reading near 4.4 dB (BUG-DQPSK-DATA-READING-FLOOR), so no consumer
converts a DQPSK reading yet.

A physical reading (the power of a frame's span over the noise) has a level too. Each sample of the
decoder's physical ring carries its frame's level and modulation (`PhysicalSnrSample`,
`mcDpskPhysicalSampleOf`; a chirp's reading is `Unknown`). The SNR-SANITY test convicts a reading only
against samples of its own level and modulation (`physicalSnrStatsAt`). Against the whole ring, a
DQPSK DATA reading sat ~4 dB above the 16-FSK-F frames before it, so every DQPSK reading was dropped
and the waveform follow judged a DQPSK spell on the last 16-FSK-F reading
(BUG-SNR-SANITY-CROSS-LEVEL, fixed 2026-12-10). `physicalSnrStats` (every sample) fed the connect
pick's physical cap until 2026-12-11 (deleted with the cap, R27; the accessor stays for CTests).
Pinned by CTest `SnrReading` (a reading's validity and level; its offset checks went with the map), `DualListenEngine` (the frame's
reading, OFDM then MC-DPSK through the listener) and `SnrSanityLevels` (a 16-FSK-F spell, then DQPSK,
on one receiver: every DQPSK reading reaches the protocol).

### INV-OFDM-FRAME-001: a session's OFDM DATA frame says where it sits in its physical turn

**Rule:** a sender inside a session (ModemEngine has the session's addresses)
sends OFDM DATA frames in the compact layout (`wire/compact_frame.hpp` `ofdm_frame::layout`: FLAGS SEQ POS LEN HCRC +
payload, CRC-32C seeded from the direction's callsign hashes), each with its true physical position
(index among the turn's DATA frames, and their count) set by `encodeBurstLight` per frame and 0/1 for a
frame sent on its own. Every capacity that sizes a session's OFDM DATA (`Connection` chunker and rung
sites, the SR-ARQ's fixed-frame accept) is `v2::ofdmSessionPayloadCapacity`, so a chunk always fits the
layout the encoder will use; pad frames (addressed away) keep the v2 layout and size. The receiver
accepts both layouts in one decode and rebuilds the v2 frame. A decoded member's position is used only
where the slicer put it (accumulated index == position index): then it proves a descriptorless group's N
(`noteBurstMemberPosition`: the group finalizes and acknowledges at N instead of being abandoned) and,
on the classic path, replaces the descriptorless air ceiling with the turn's real end.

**Why:** the v2 layout spent 19 bytes of a turbo frame on framing the codec already provides (24 % of a
QPSK R1/4 4-codeword frame), and no frame told the receiver how long its burst was: a group whose
descriptor and tail were lost could not be acknowledged even when its middle decoded.

### INV-OFDM-HARQ-001: a failed OFDM DATA frame is placed by its slot and combined by content (2026-12-12)

**Rule:** a compact OFDM DATA frame (INV-OFDM-FRAME-001) whose decode fails goes to the decoder's
`DataFrameCombiner` (the MC-DPSK combiner of INV-MCDPSK-DATA-COMBINE-001, one class for both layouts,
`Geometry::layout`), never to a buffer keyed on a header the failed decode read. The receiver places
the copy by where it sliced it - a burst member is index i of the group's size, a lone frame 0 of 1
(`StreamingDecoder::turboReceptionPosition`) - and the combiner carries it to the same frame with the
position not known (`DataFrameCombiner::positionFlipPattern`); every held OFDM copy is in that
codeword. From there the MC-DPSK rules hold unchanged: identity z over encoder 2's parity, as sent or
with the end-of-turn flag flipped (`turnEndFlipPattern`), a combined decode only for the likeliest
clusters, the 32-bit session CRC judges, the new copy must carry the decoded codeword. A frame decoded
by combining carries no position: it proves no group size. A copy is one reception by where it sits on
the decoder's stream clock (`turboReceptionStreamPos`: a member at its group's first heard frame plus
one frame length per member; a lone frame at its own place), never by when it is decoded: a second
decode of one reception (a timing retry, a CFO step, a member's group-end decode, a head decoded alone
and then as member 0) replaces its copy. The geometry is the CODE (rate, codewords, direction), not the
modulation: copies at two rungs of one rate combine.

**Why:** the turbo codeword covers the 8-byte header, and a resend's header differs from the first
copy's - its position in another turn and the end-of-turn flag (~28 % of the air bits at QPSK R1/2,
5 codewords). The old chase buffer keyed on the header CRC a FAILED decode read: below one copy's
threshold, where combining is the only way to decode, that header almost never passes its CRC, and a
resend's header names another position anyway. From the compact layout (2026-11-12) to 2026-12-12 no
compact frame was chase-combined (0 recoveries in ~3000 GUI logs, 0 in the replay corpus;
BUG-OFDM-HARQ-NEVER-COMBINES). The code is linear over GF(2) and the whitening, seeded CRC-32C and
trellis tail are affine, so a header field's change is one fixed pattern whatever the frame carries:
the placement is exact. Tests: `OfdmCompactFrame` `testPositionPattern` / `testChaseAcrossTransmissions`,
`McDpskDataCombining`.

### INV-TX-RELEASE-001: no transmission starts its audio while the peer's transmitter is still keyed

**Rule:** each station announces its transmit release in CONNECT / CONNECT_ACK (`tx_release_10ms`):
how long its radio stays keyed - deaf - after its audio ends. A radio keyed by VOX holds TX for its
VOX delay (operator setting: GUI "VOX delay (ms)", `ultra_tnc --vox-delay-ms`), plus the T/R switch
(`connection_policy::ownTxReleaseMs`: delay + `kTxRelaySilentFloorMs`); PTT keying announces 0. The
peer's announcement goes to `ModemEngine::setPeerTxReleaseMs`, and `postProcessTx` - the one path
every transmission takes (data, ACK, control, handshake) - grows the silent TX lead-in to cover what
is left of the peer's release since its audio ended (`peerTxReleaseRemainingMs`: the latest of the last
completed decode and the carrier sense's last hits, INV-CS-SPECTRAL-001). A station whose own radio keys
by VOX fills the end of that lead-in (after the 30 ms silent relay floor) with its transmission's own
start - the OFDM settling fill (a chirpless OFDM burst carries it with or without VOX) and, since
2026-12-06, the tone ACK's first tones run on phase-continuously - so the VOX keys on the fill and its
attack eats no header (a 12 ms-symbol ACK's whole Costas header is 48 ms: a 50 ms attack took all of it,
and the ACK was never decoded). An MC-DPSK transmission (PING, CONNECT, MC-DPSK data and control) carries
no fill: its 150 ms lead-in stays silent and the attack eats the start of its chirp (`tx_golden`: VOX
changes none of them; until 2026-12-10 this rule said the connect was filled too). Detection was measured
unaffected with the first 200 ms lost (2026-11-30, PING rows); the bias a truncated up-chirp puts on the
dual-chirp CFO is not measured.

The release is the session's (2026-12-10, A5): only a CONNECT the station may answer sets it (an idle
station's caller, its session peer or call target; a third station refused busy does not), a CONNECT_ACK
sets the initiator's, and `connect()` clears it to 0 until the target's CONNECT_ACK. A session's end keeps
it for its last ACKs (BUG-PEER-TX-RELEASE-NOT-SESSION-SCOPED; Protocol `test_peer_tx_release_is_the_sessions`).

**Why:** a station answers ~150 ms after the peer's audio ends (the TX lead-in). A VOX radio stays
keyed for its VOX delay after its audio stops, so every answer inside it was never heard: with a
500 ms VOX delay every ACK was lost and a file transfer failed outright (GUI gate, Good 20 dB). The
release is not observable from the far side (an SSB transmitter with no audio radiates nothing), so
the station that knows it announces it.

### INV-RX-KEYED-001: a keyed station's receiver is fed zeros at its sample clock, never a gap, and no decoder is reset for a transmission (2026-12-10)

**Rule:** while this station transmits, and for the receiver's recovery after the release
(`AudioEngine::receiveRecoveryMs`: the 20 ms T/R recovery OTASim models + one capture buffer), the
receiver is fed digital silence, sample for sample, from a capture that keeps running
(`AudioEngine::setRxKeyed`; the GUI keys it in `doQueueRealTxSamples` and releases it with the
transmission: when its last sample is on the air (INV-TX-AIR-END-001), or after the PTT tail when PTT
keys the radio; `ultra_tnc`'s
`receiveBlankedWhileKeyed` uses the same hold). Nothing is dropped and no decoder is reset for a
transmission (`ModemEngine::clearRxBuffer` is for a file cancel's drain and the monitor handing the
receiver back). The simulator's half-duplex blanking feeds the same zeros; `gui_qso_scenario.sh
--radio-path` runs the GUI radio path's keying in the sim.

**Why:** everything that times the air counts fed samples: the tone ACK monitor's 1 s duplicate window,
the warm-sync arrival seeded from our own transmission, the reply windows, the combiner's clock. With the
capture stopped for each transmission (the GUI until 2026-12-10), fed time ran short by every key-down,
and the sender dropped the peer's next 12 ms tone ACK as a duplicate of the last one (ACK + turnaround +
reply ~0.9 s of FED audio however long the burst between them): AWGN 20, 490 bps with 3 ACK timeouts on
the radio path, 880 with none on the sim path (BUG-GUI-RADIO-TX-CAPTURE-GAP). The per-transmission reset
cost the MC-DPSK decoders their CFO tracker and the sender-side tone-ACK re-centre (INV-CFO-007) at every
key-down. Zeros keep the own-TX echo out as the capture stop did (f569d25d: a laptop speaker into its
microphone decoded its own PING).

### INV-TX-AIR-END-001: a transmission ends when its last sample is on the air, not when the transmit queue empties (2026-12-10)

**Rule:** the output device plays a callback's buffer one buffer after the callback hands it out, so the
last transmitted sample airs at callback + (buffer + its position) / rate (`AudioEngine::renderOutput`
records it, `txAirEndNs`; the queue is handed out from a buffer's start). A frontend keeps its transmitter
keyed and its receiver blanked until `AudioEngine::isTxPlayedOut()` - the queue empty AND that time
reached - then runs its PTT tail (GUI `tx_tail_ms`, default 50; TNC `TNCBridge::kPttTailMs`, 200), which
covers the device's own latency past the model. The GUI's `tx_in_progress_` (the station's `tx_active`:
retry deadlines held while keyed) ends there too. On OTASim the frontends' sample-count estimate stands
(`tx_end_time_`, `tx_keyed_until_ms_`): no device.

**Why:** both frontends ended a transmission at the queue's end. At the default 8192-sample period (170.7 ms)
the last sample was still up to two periods from the air: measured through a loopback (CoreAudio, BlackHole,
2026-12-10), the sample k of a callback's buffer is heard callback + one period + k/rate + 15-26 ms, at 8192,
4096 and 1024 alike (`tools/measure_tx_playout`). The GUI dropped PTT 50 ms after the queue emptied: ~100-275
ms before the audio ended, of which only the 50 ms silent tail of every transmission (`kDefaultTxTailMs`) was
spare, so a rig with fast PTT (serial RTS/DTR) lost up to ~225 ms of signal from the end of every
transmission - the last OFDM frame's symbols, half a 12 ms tone ACK (BUG-PTT-RELEASE-BEFORE-AIR-END). CAT
PTT's own latency (100-500 ms through rigctld) hid it; no gate runs a sound card. Measure each platform's
backend with `tools/measure_tx_playout` (a loopback device or cable): only CoreAudio is measured.

### INV-LONE-RATE-001: a DATA frame sent on its own rides the lowest rate on the session's pilot grid that holds it

**Rule:** a wideband OFDM DATA frame encoded on its own (`encodeFrame` / `encodeFrameLight`, not a burst
member) in the compact turbo layout is coded at the lowest rate in
`ofdm_link_adaptation::sameGridLowerRates(mod, session_rate)` whose compact capacity holds its payload,
else at the session rate (`StreamingEncoder::encodeStandaloneFrameBytes`). The same pilot grid means the
same carriers, symbols and frame length: only the FEC differs. A connected wideband receiver whose
session-rate decode of a frame outside a burst group (`burst_logical_index_ < 0`) fails, with the LTS
showing a frame is there (pair chi >= ln 1000), decodes the same soft bits at each of those rates,
lowest first, and keeps the first that passes its CRC. Burst members never change rate: their
descriptor declares it.

**Why:** a short message is one frame of the session's codewords, mostly padding (41 bytes in 8 QPSK
R3/4 codewords that hold 486). At the session rate it was lost on a fade in ~1 turn in 8 at ITU Good
15 dB, at ~10 s each. At R1/2 it has ~3 dB more margin in the same airtime (QPSK: R1/2 from 4 dB
in-band, R3/4 from 6 dB), and no descriptor exists to announce the rate, so the receiver tries the
grid's rates.

### INV-DESC-KNOWN-001: a connected receiver decodes every descriptor it acquires, and uses what the protocol fixes

**Rule:** in a connected OFDM session the control-first decode of a one-codeword control frame never
skips on its LLR magnitude (frame-structure detection or an anchored search found it; the LDPC decode and
the CRC arbitrate). When that decode yields no control frame, the codeword is decoded once more as a
BURST_HEADER descriptor with its protocol-fixed information bits pinned
(`v2::burstDescriptorKnownBits`: magic, type, VERSION_V2 flags, the two hashes of
`kBurstDescriptorIdentity`, the pad bits) and accepted only as a CRC-valid BURST_HEADER. Anything that
changes a fixed descriptor field (its identity, flags or layout) must change the table with it - the
CTest `DescriptorKnownBits` compares the table with real descriptors bit for bit.

**Why:** at the OFDM floor a real descriptor's mean |LLR| is 0.6-1.5; the old 1.5 pre-screen lost 41 % of
them at ITU Good 5 dB (BUG-CONTROL-PRESCREEN-DROPS-DESCRIPTORS), and pinning the 82 fixed bits is a
shortened code worth ~2 dB on a fading channel, from the same air bits.

### INV-DESC-CONSUME-001: a decoded descriptor configures its group whichever demodulation decoded it (2026-12-12)

**Rule:** a BURST_HEADER decoded in a connected OFDM session is consumed (`consumeBurstDescriptor`: the
group geometry, rate, warm handoff, window anchor and mode hop) and never published as a frame, whether
the control-first peek decoded it or, after the peek failed, the escalated full-length decode's
one-codeword salvage (`salvageOneCodewordControlFrame`), the one-codeword re-demodulation
(`recoverOfdmSmallControlFrame`) or the frame's CFO-step retry did (`consumeRecoveredBurstDescriptor`,
after the frame's CFO settles; its arrival is measured from the descriptor's one-codeword end).

**Why:** the protocol has no BURST_HEADER handler. Until 2026-12-12 only the peek consumed a descriptor;
one recovered later went up as a frame, was dropped, and its group arrived undeclared. It surfaced when
the per-frame CFO rule (INV-CFO-FRAME-001) moved the escalated demodulation onto the link's CFO, which
made the salvage succeed where the peek had failed (measure_ack_fer `desc_light`, AWGN 3 dB, +3 Hz).

**Check:** `measure_ack_fer --config desc_light` counts consumed descriptors (`descriptorsConsumedForTesting`).

### INV-DESC-RUNG-PRIOR-001: a frame without its descriptor is tried at the rung its receiver commanded, then at the rung in use (2026-12-05)

**Rule:** every tone ACK a station keys in an OFDM session hands its decoders the rung that ACK
commands (`Connection::publishRxRungPrior` -> `ModemEngine::setRxRungPrior` ->
`StreamingDecoder::setCommandedRungPrior`), with the codeword count the sender gives that rung: the
rung's agreed count, which reads no channel measurement (`Connection::channelFrameCodewordsFor` ->
`connection_policy::agreedFrameCodewords`, the expression `tryDescriptorModeSwitch` commits; only the
receiver measures the channel, so a count from either end's reading would differ, 2026-12-11); an ACK that commands no OFDM rung hands over none. A connected OFDM
frame outside any descriptor's group, after its control-first peek, while that rung differs from the
rung in use and no decode has settled it since that ACK, is demodulated at the commanded rung first
(its own pilot grid, codeword count and frame length; the slice holds both rungs' frames) and, on a CRC
failure or LLRs that read as no frame, ONCE more at the rung in use. A DATA frame decoded at the
commanded rung adopts it (decoder profile and codeword count kept, the DESC-SWITCH callback to the
protocol before the frame is delivered; the protocol's follow-through `setConnectedOFDMMode` for that
same rung keeps the decoder's state - no rebuild, no cursor jump); a DATA frame decoded at the rung in
use, or a consumed descriptor, sets the prior aside until the next ACK. A marked group head without its
descriptor arms a marker-only group only at the rung its CRC proved (neither: no group; its members are
acquired one by one). A lone frame decoded at a lower rate of a constellation both rungs share proves
neither. The CFO feedback of a first demodulation on another pilot grid than the rung in use waits for
its CRC. While the commanded rung is in doubt its pilot grid is a third structure-search template
(`setStructurePriorPilotSpacing`; INV-SYNC-STRUCT-004's union bound counts it). A prior naming the rung
in use - no switch commanded - starts nothing: the rung in use stays the only hypothesis.
**Why:** the sender obeys the command at its next burst and names the rung only in that burst's
descriptor; when the descriptor was lost, every frame was demodulated at the OLD rung and the burst was
lost whole (GUI ITU Good 20 seed 42: 8PSK R2/3 frames sliced as QPSK, EVM 5.6-6.4 dB on a 15 dB channel,
8 RTOs, 95 s against 62-65 s; BUG-DESC-LOST-MEMBERS-AT-OLD-RUNG), although the receiver had decided the
rung itself and its protocol already kept the command through the loss (`geometry-unproven-hold`). Each
hypothesis is judged by the CRC, so a wrong prior costs one demodulation per frame and never a frame; a
decoded frame fixes the burst's rung, so the cost stops there. Members of a switch that changes the pilot
grid (QPSK R1/4 <-> R1/2) were not even acquired: neither template held their pilots.
**Test:** `DescriptorlessRungPrior` (members one by one, wideband 8PSK R2/3 over QPSK R2/3 and the grid
change QPSK R1/2 over R1/4; a command not obeyed; no switch commanded; a marked head; 500 Hz); replay
corpus case `wb_good20_s42_desc_lost_switch`.

### INV-DESC-WINDOW-001: every burst descriptor names the sender's window; the receiver anchors to it

**Rule:** a BURST_HEADER's 16-bit header seq field carries the sender's ARQ window anchor
(`protocol/descriptor_window_anchor.hpp`): bit 15 present, bits 13-14 its move epoch (`tx_epoch_`),
bits 0-12 its tx base (oldest unacknowledged seq) mod 8192. `Connection::burstWindowAnchorWord()`
stamps it at both burst-send sites; the decoder hands it to the protocol before the group's frames
(`BurstWindowAnchorCallback`, from every decoder - one ARQ per session), and
`SelectiveRepeatARQ::adoptPeerWindowAnchor` adopts the era and sets `rx_base` to that base unless
the receiver is already anchored in that era. It refuses a base more than one window behind its own
next-expected seq (the sender cannot have sent less than this end holds) or more than one window per
era change ahead of it (an era change abandons at most the frames in flight - `abortPendingTx` moves
the base past them and re-queues their bytes; the epoch's mod-4 distance counts the changes, 1 for
the unanchored same-epoch case).
Both halves are always on: the `ULTRA_DESCRIPTOR_WINDOW_ANCHOR=0` switch was deleted 2026-11-29
(8fe92b8f). A zero field (no anchor) is still accepted and ignored.

**Why:** a rate change that re-cuts the window starts a new era, and the sender ignores any ACK of
another era (its seq claims were made on the old grid). Learning the era only from a decoded DATA
frame left two holes at the margin, both measured at ITU Good after a 20 -> 5 dB drop: a first
group at the new rung that failed entirely drew an ACK in the old era that the sender discarded -
the receiver's "drop another rung" never arrived and the sender repeated the failing rung for four
rounds (~63 s) until the follow left OFDM (seed 44, every run); a group whose era-head frame failed
while the rest decoded left the receiver unanchored and ACK-silent for six rounds (seed 45). The
descriptor reaches the receiver before any of its frames, so both become ordinary ACKs.
**Safety:** anchoring at the sender's tx base can only make the receiver's cumulative ACK claim
seqs the sender already retired - the EPOCH_REBASE argument; a corrupt descriptor that passes its
CRC must also land inside the one-window span to be used.

### INV-FRAME-WHITEN-001: nothing but the data sets an OFDM burst's peak

**Rule:** every burst is scaled to its loudest sample on a peak-limited transmitter, so no
deterministic content in a burst may peak above the data that follows. One-codeword OFDM control
frames (the BURST_HEADER descriptor leads every burst) are XORed with `v2::kControlFrameWhitening`
before LDPC encoding; the receiver restores them after decoding by their whitened magic (the LDPC
decode does not depend on the whitening), in `ControlUnwhiteningCodec` / `robustDecodeSingleCW`,
before any header peek. The chirp-less burst's settling fill redraws any
symbol whose sample peak exceeds a typical data symbol's (10 dB over RMS). **Why:** unscrambled,
the descriptor's systematic header bits put one QPSK point on 34 of 59 carriers and its symbol
peaked 15.3 dB over the burst RMS against the data's own 12.3-13.3 dB, holding every OFDM burst
2.0-2.9 dB down; a fixed fill symbol at 13.1 dB cost chirp-less bursts up to 0.7 dB more.
**Test:** `ControlFrameWhitening` (both forms round-trip byte-exact, raw headers and data
codewords untouched, the codec wrapper, descriptor envelope peak 13.1 -> 10.3 dB, fill bound).
---

## Addressing Invariants (2026-12-04)

### INV-ADDR-HASH-001: no callsign takes a reserved address

The 24-bit callsign hash (`v2::hashCallsign`, DJB2) never returns 0 (`kNoAddressHash`: "no address /
no session" - `ModemEngine::setMcDpskSessionAddresses(0, 0)`, the compact-frame gates, the data and
chase combiners, the handshake's responder check) or 0xFFFFFF (`kBroadcastHash`: accepted by every
station). A reserved DJB2 result takes one more round with a fixed byte (`isAssignableCallsignHash`).
Until 2026-12-04 real-format callsigns hashed onto both (KM0FBW -> 0: compact frames, MC-DPSK data
combining and OFDM chase combining off for the whole session, and an OFDM file chunk cut at the compact
capacity never fit the v2 layout; FP6AVM -> 0xFFFFFF: read as broadcast; BUG-CALLSIGN-HASH-RESERVED).
Any new sentinel address must be added to `isAssignableCallsignHash`, never tested ad hoc. Test:
FrameV2 `no callsign hashes to a reserved address`.

## Sample Position Invariants

### INV-POS-001: detectSync() Returns TRAINING Start, Not Data Start

**Rule:** `SyncResult.start_sample` points to where TRAINING symbols begin, not where data begins.

**Why:** Both MC-DPSK and OFDM need training symbols for channel estimation. The waveform's `process()` method expects to receive training+data, not just data.

**Frame layout:**
```
[CHIRP][GAP][CHIRP][GAP][TRAINING][REF/MORE-TRAINING][DATA...]
                        ^
                        start_sample points HERE
```

**Locations:**
- `src/waveform/mc_dpsk_waveform.cpp:135-162` (`MCDPSKWaveform::detectSync`)
- `src/waveform/ofdm_chirp_waveform.cpp:488-507` (`OFDMChirpWaveform::detectSync`)

---

### INV-POS-002: Position Correction After CFO Estimation

**Rule:** Raw chirp peak positions must be corrected using estimated CFO before returning.

**Formula:**
```cpp
float up_correction = cfo_hz * cfo_to_samples;
corrected_up_pos = raw_up_pos + up_correction;
corrected_down_pos = raw_down_pos - up_correction;
```

**Why:** The correlation peak shifts with CFO. We correct the position to get the true chirp start.

**Location:** `src/sync/chirp_sync.hpp:309-313` (`detectDualChirp`)

---

## IWaveform Interface Invariants

### INV-WAVE-001: Call Sequence Must Be Exact

**Rule:** The IWaveform usage pattern is:
```cpp
1. waveform->reset();                           // Clear state
2. waveform->detectSync(samples, result);       // Find preamble
3. waveform->setFrequencyOffset(result.cfo_hz); // Store CFO
4. waveform->process(samples_from_start);       // Demodulate
5. auto bits = waveform->getSoftBits();         // Get output
```

**Violations that will fail:**
- Calling `process()` before `detectSync()` - no sync position
- Calling `reset()` after `setFrequencyOffset()` - clears CFO
- Calling `getSoftBits()` before `process()` returns true - no data

---

### INV-WAVE-002: the decoder sets the CFO before every process() (SUPERSEDED the old "reset() clears CFO")

**Rule (2026-12-05):** every decode hands the waveform the session's CFO (`setFrequencyOffset`, from
`sync::CFOTracker`) before `process()`; the waveform never decides a frame's CFO from its own past.
`OFDMChirpWaveform::reset()` keeps `cfo_hz_` / `last_cfo_` (with `has_last_cfo_`) on purpose - they
are status (`estimatedCFO`), not an input to the next frame.

**Why:** the stale-CFO hazard the old rule guarded (a 30 Hz frame followed by a 0 Hz frame decoded
at 30 Hz) is closed by the per-frame set, which also covers frames that never reset the waveform.
The old rule ("reset() MUST clear cfo_hz_ and last_cfo_") described a design before the CFO tracker;
the code had not followed it for months (found by the 2026-12-05 docs pass). Related: INV-CFO-001,
INV-CFO-006 (a burst that proves nothing restores the session reference, never 0 Hz).

---

## LDPC Invariants

### INV-LDPC-001: Soft Bits Are Log-Likelihood Ratios

**Rule:** Soft bits passed to LDPC decoder are LLRs: positive = likely 0, negative = likely 1.

**Scale:** Typical range is [-10, +10]. Values outside this may indicate scaling issues.

**Sign convention:**
- LLR > 0 → bit is likely 0
- LLR < 0 → bit is likely 1
- |LLR| = confidence (higher = more certain)

---

### INV-LDPC-002: Codeword Size is Fixed at 648 Bits

**Rule:** All LDPC codewords are exactly 648 bits. Frame must contain integer number of codewords.

**Data bits by rate:**
- R1/4: 162 data bits per codeword
- R1/2: 324 data bits per codeword
- R2/3: 432 data bits per codeword
- R3/4: 486 data bits per codeword
- R5/6: 540 data bits per codeword

---

## Thread Safety Invariants

### INV-THREAD-001: Audio Feed Thread and Decode Thread Share Decoder Buffer

**Rule:** `StreamingDecoder` buffer/state is concurrently touched by:
- audio feed path (`feedAudio()`), and
- decode path (`processBuffer()`).

Access to shared decoder internals must stay synchronized through decoder-owned locks/atomics.

**Current implementation:** bounded circular buffer in `StreamingDecoder` (owned by `sync::SyncRingBuffer`, `sync_controller_.ring_`, `src/sync/sync_ring_buffer.hpp`) with mutex + condition variable coordination.

**Hazard:** unsynchronized pointer/state updates can produce false syncs, dropped frames, or buffer corruption.

---

### INV-THREAD-002: Shared Runtime State Requires Atomic/Mutex Protection

**Rule:** cross-thread state (connection flags, TX/RX indicators, queue contents, meters) must use atomics or mutexes.

**Locations to audit:**
- `src/gui/modem/streaming_decoder.cpp` - shared RX decode state
- `src/gui/modem/modem_rx.cpp` - decode-thread lifecycle and mode switching
- `src/gui/audio_engine.cpp` - SDL callback queue access
- `src/gui/app.cpp` - simulator thread shared buffers/flags

---

### INV-LOCK-ORDER-FEED-001: nothing holding the protocol mutex waits on a feed-side lock (2026-12-08)

**Rule:** the audio-feed path may take the ProtocolEngine mutex - by design, the tone-ACK monitor's acceptance
predicate (`isToneBurstAckCandidatePlausible`) and its detection callback (`onToneBurstAck`) run inside
`ModemEngine::feedAudio` (`modem_protocol_binding.hpp`), and a front end feeds under its own input lock. So nothing
that runs with the protocol mutex held - every connection-state callback (`notifyConnectionChanged`, synchronous
inside Connection on the decode thread and the protocol tick), StationCore's handlers, a front end's
`quiesce_input` - may wait on a lock the feed path holds. A state change that needs the feeding thread to pause asks
it without blocking (ultra_tnc: `InputQuiesceGate`, `src/tnc/input_quiesce_gate.hpp`; `tick()` skips and drains
under its own input lock).

**Why:** ultra_tnc's session-end quiesce locked its input mutex inside the connection callback (protocol mutex held,
decode thread) while `tick()` held the input mutex inside `feedAudio`, in the monitor's predicate, waiting for the
protocol mutex: a permanent hang (CTest `TncLockOrder`, deadlocked before the gate). An engine-level lock between feed
and reset would recreate the same inversion: reconfiguration from another thread is recorded and applied by the
owner, as `StreamingEncoder::applyPendingNarrowbandControl` does.

**Test:** CTest `TncLockOrder` (the real engine lock against the gate; the gate's skip/drain order).

---

### INV-STATION-TX-MAIN-THREAD-001: the station's queue_tx may be called from any thread; the GUI applies it on the main thread (2026-12-08)

**Rule:** `StationFrontend::queue_tx` is called from whichever thread the protocol callback runs on (the decode thread
answers a PING from inside the modem's ping callback). The GUI's TX state - the carrier-sense queue `deferred_tx_`,
the key-down bookkeeping, the audio device - is main-thread only: `App::applyStationTx` applies a call made on the main
thread at once (after what was posted before it), posts any other to `posted_tx_`
(`src/gui/modem/main_thread_inbox.hpp`), and `render()` drains it before `flushDeferredTxIfReady()`. A posted request
reports true; a refusal on the main thread is logged.

**Why:** `deferred_tx_` was pushed on the decode thread and popped on the render thread with no lock
(BUG-GUI-DEFERRED-TX-CROSS-THREAD).

**Test:** CTest `StationTxThread`.

---

## Testing Invariants

### INV-TEST-001: SNR Calculated from Active Samples Only

**Rule:** SNR must be calculated from the portion of the signal that contains actual transmission, not including silence.

**Why:** Including silence inflates noise power, giving wrong SNR.

**Correct:**
```cpp
float signal_power = computePower(signal, chirp_start, signal_end);
float noise_power = computePower(noise, chirp_start, signal_end);
float snr_db = 10 * log10(signal_power / noise_power);
```

---

### INV-TEST-002: Channel Must Be Applied to Entire Signal

**Rule:** HF channel simulation (fading, delay spread) must be applied to the ENTIRE signal including preamble, not just data.

**Why:** Real HF affects everything. Testing only data portion would be unrealistic.

---

### INV-TEST-003: the CLI is a ModemEngine station, not a harness (2026-11-10)

**Rule:** `ultra ptx`/`prx` drive `ModemEngine` only: the session state comes from
`ModemEngine::joinConnectedSession` (as the GUI's `--monitor-ofdm` developer flag did until it was removed
2026-12-07), receive goes through
`feedAudio` + `processRxBuffer`, and data frames are built by the connection's own builder
(`v2::makeFixedDataFrame` at the session's codeword count). No private `StreamingDecoder` setup,
no decoder features the GUI does not use, no file-splitting around the receivers.
**Why:** `cli_simulator` was retired for diverging from the production modem wrapper; the old CLI
diverged the same way and could not decode most frames (BUG-CLI-PTX-PRX-BROKEN). A frame `prx`
decodes is a frame a GUI station in that state decodes.
**Test:** `CliLoopback`.

### INV-GEOM-NARROW-001: the OFDM geometry follows the waveform inside ModemEngine (2026-11-10)

**Rule:** `ModemEngine::applyOfdmGeometryFor` (from `setWaveformMode`;
its other caller `setConfig` was deleted 2026-12-04, 991e9b06) puts
OFDM_NARROW on `presets::narrowbandOFDM()` (FFT 2048, 21 carriers, 1250-1750 Hz chirp) and every
other waveform on the configured wideband geometry, keeping the data mode. Frontends do not pick
the geometry themselves.
**Why:** only `ultra_tnc` switched it; the GUI ran OFDM_NARROW on the wideband geometry and could
not talk to a TNC in narrowband (BUG-GUI-NARROW-WIDEBAND-GEOMETRY).
**Test:** `CliLoopback` (`ofdm_narrow`); `ptx -w narrow` occupies 1247-1755 Hz.

---

## Narrowband Invariants (coherent OFDM_NARROW, 2026-11-10)

### INV-CALL-BANDWIDTH-001: the bandwidth a station answers on is the call's, never the station's (2026-12-06)
**Rule:** an idle receiver hears both bandwidths: its waveform's own chirp, then the other one's
(`tryOtherBandwidthDualListenSync`: the 500 Hz chirp while the waveform is wideband, the wideband chirp
while a 500 Hz call has it on the narrowband profile). Every accepted lock sets the detected bandwidth
to its own, both ways. Control frames are narrowband when the operator asks (`setNarrowbandControl`) or
the current call is narrowband (the PING / PONG and handshake frames heard while not connected); the
protocol's OFDM_NARROW override follows each PING / PONG while idle or probing. A call ends at every
DISCONNECTED (StationCore), a session's end, a connection reset and our own PING (`ModemEngine::endCall`,
`StreamingDecoder::endCallBandwidth`): detection WIDE, idle waveform wideband. Never on
`ModemEngine::clearRxBuffer`'s reset (a file cancel's drain, the monitor handing the receiver back).
**Why:** a narrowband reading that nothing undid made every later caller narrowband until restart and left
the idle receiver deaf to wideband chirps (BUG-STICKY-NARROWBAND-DETECTION, BUG-FALSE-NARROWBAND-LOCK).
**Test:** `CallBandwidth` (ModemEngine and StationCore; narrowband then wideband callers, receive gain
-40/0/+10 dB).

### INV-NARROW-ANCHOR-001: every narrowband burst is chirp-anchored, and its receiver searches for the chirp
**Rule:** connected-OFDM acquisition (full-anchor search, `expectFullOFDMAnchorOnce`, the spent-cadence
hand-over to the group-start search (INV-SYNC-STRUCT-006; the light-reject escalation it replaced was
deleted 2026-12-05), crater re-anchor, burst-group marker, arrival prediction, ACK-listen suppression,
connect-time full preamble) is gated on `isOFDMMode`, never on `OFDM_CHIRP`. Structure acquisition is
the one wideband-only part, on BOTH ends: the receiver runs it only for OFDM_CHIRP and the sender never
omits a narrowband chirp (`chirp_skip_allowed`). A `detectDataSync` window is valid from the LTS pair
plus one candidate offset.
**Why:** the wideband-only gates left coherent narrowband unanchored (BUG-NARROW-NO-ANCHOR); a fixed
3-symbol window minimum rejected every narrowband warm window (6656 < 3 x 2240).
**Test:** `measure_ack_fer --waveform narrow --config data4_full` (19/20 at 12-25 dB, 7.3 Hz); GUI gate
`ULTRA_FORCE_WAVEFORM=OFDM_NARROW`.

### INV-NARROW-TIMING-001: narrowband timing is derived from the rung's own layout and includes the anchor
**Rule:** `narrowOFDMFrameTiming(mod, rate, cw)` uses `recommendedPilotSpacing(mod, rate)` on the 21
carriers (control frames at QPSK R1/4); the ACK timeout budgets `kNarrowOFDMFullAnchorExtraMs` (2 x
1000 ms chirp + 2 x 100 ms gap), the descriptor, the window's frames, the turnaround and the receiver
SACK hold.
**Why:** a fixed pilot spacing timed QPSK R1/4 frames (83 symbols) as 74 and the anchor was not
budgeted: the ACK of an R1/4 burst arrived 0.4 s after the monitor window closed.
**Test:** `ConnectionPolicy` (`test_narrow_ofdm_timing_and_timeout`, coverage loop).

### INV-NARROW-ENTRY-001: an entry cap applies only to a session whose rate adapts
**Rule:** `capInitialOFDMRate` and the RX-authority first-group probe run only when
`Connection::entryRateCapsApply()`: wideband OFDM only
(the `ULTRA_RATE_ADAPT=1` arm that extended it to every OFDM mode was deleted 2026-11-29, 8fe92b8f).
**Why:** both start a session below its measured pick for the rate controller to climb from; a
narrowband session had no controller then, so they pinned it at QPSK R1/2 for the whole session
(since 2026-12-03 its climb-only adaptation starts from the pick).
**Test:** GUI gate `ULTRA_FORCE_WAVEFORM=OFDM_NARROW` at AWGN 20 dB enters at the ladder's QPSK R3/4.

### INV-TONE-ACK-BAND-001: tone ACKs stay inside the session's channel
**Rule:** both stations set `ToneAckBand` from the negotiated waveform (`ModemEngine::setWaveformMode`);
OFDM_NARROW uses the narrowband plan (1375-1600 Hz, no diversity). The detector searches the shifted
tones and reports the carrier offset without the shift.
**Why:** the wideband plan (2400-2625 + 1075-1300 Hz) does not pass a 500 Hz filter
(BUG-NARROW-ACK-OUT-OF-BAND).
**Test:** `ToneBurstAckRoundTrip` (`test_narrowband_band_plan`); GUI gate `--rx-filter 1250-1750`.

### INV-RATE-EVIDENCE-001: a rung decision rests on evidence about the rung (2026-11-12)
**Rule:** (1) a climb of more than one rung needs EVM frames from at least two groups
(`EvmRateSelector::kMinGroupsForMultiRungClimb`): a group's frames are one fade realization;
(2) an escape-drop needs the latest round to have drawn an ACK (`escapeHasPeerEvidence`):
retransmission timeouts in a row say the channel or the return path is dead, which no rung fixes;
under the receiver authority the collapse escape (whose rounds are timeouts only) never acts, and
the stuck-frame escape counts the ACKs a frame was missing from (`heard_miss_count`), never its
resends into silence;
(3) the down-crossing is decided when a round ends without an ACK (its timeout), never while a
burst it sent is still on the air or awaiting its ACK.
**Why:** one crest group took 8PSK R2/3 -> 32QAM R2/3 and the next group failed whole; escapes
fired in a dead channel and committed a needless drop at the return (22 s handshake); an empty ACK
after two silent rounds fired the collapse escape on the trough's rounds; a crossing abandoned a
20 dB resend 6 s into its air (BUG-POST-CROSSING-OVERCLIMB, BUG-ESCAPE-STALE-AFTER-DEAD-CHANNEL,
2026-11-12 QSB seed 44).
**Test:** `EvmRateSelector`, `WaveformFollow` (`test_first_ofdm_group_climbs_one_rung`,
`test_escape_needs_the_peer_heard`).

### INV-THREAD-003: state shared between the engine's threads is atomic or locked (2026-11-12; numbered INV-THREAD-001 until 2026-12-12, a duplicate of the feed/decode buffer rule)
**Rule:** the receiving engine runs one decode thread per decoder (two under dual-listen), the GUI's
main thread (protocol tick, mode changes, TX) and its render reads. Anything two of them touch is an
atomic or is read and written under one mutex; a lazily built table is built by `std::call_once`
or a function-local static initializer, never behind a plain flag; a function-level `static` on a
decode, demap, sync or TX path is atomic (or `const`). The render thread reads decoder snapshots
only (`captureConstellationSnapshot`), never the waveform.
**Why:** a plain-flag lazy table let two threads resize the same vectors (heap corruption); plain
fields raced between the engine's thread and the decode thread; the render thread's waveform read
crashed the GUI (BUG-DECODER-THREAD-RACES, BUG-GUI-CONSTELLATION-RACE).
**Test:** `EngineConcurrency` under `-fsanitize=thread` (zero reports), `DualListenEngine`.

### INV-FILE-LEDGER-001: the file ledger rewinds exactly when the ARQ abandons frames (2026-11-11)
**Rule:** the file transfer re-queues its pending chunks (`requeuePendingChunks`) if and only if
the ARQ abandoned the in-flight frames that carry them - `SelectiveRepeatARQ::txAbortGeneration`
advanced across the ARQ reconfiguration - never on a prediction of it (a geometry change).
**Why:** the ARQ keeps in-flight frames across a change that leaves the frame payload capacity alone
(modulation only: 32QAM R2/3 <-> 16QAM R2/3) and retransmits them. A file layer rewound for it sends
the same bytes again as new frames and its sent/acked counts fall out of step with the ARQ's; the
next real abort then re-queues nothing and a chunk is lost while the sender reports the file
complete (BUG-FILE-REQUEUE-WITHOUT-ARQ-ABORT).
**Test:** `ConnectionAdaptive` `test_mod_only_move_keeps_the_file_ledger_with_the_arq`.

### INV-RX-LEVEL-001: the receiver reads no absolute level
**Rule:** every receive-side presence, noise or SNR decision is a ratio of two measured quantities
or relative to a measured noise reference, never a fixed RMS/power/amplitude: a station hears its
peer at whatever level its operator set (AF gain, USB audio level, sound-card gain), tens of dB
apart between stations. The one absolute test allowed is digital silence
(`signal_policy::kDigitalSilenceRms` = 1e-7, under a 24-bit converter step), and digital silence
is never a noise observation: a half-duplex radio's receive while its own transmitter is keyed, a
muted or unplugged input (the carrier-sense floor learned it and read busy for most of a session,
BUG-CCA-SILENCE-FLOOR).
**Why:** the simulator delivered every station's audio at its peer's transmit level, so gates
calibrated there (sync search 0.015-0.040 RMS, tone-ACK floor at 5 % of the transmit amplitude,
MC-DPSK burst tail 0.012, PING ceiling 0.16, carrier-sense floor 0.005, burst-erasure backstop
0.005, an idle SNR referenced to 0.3048) never failed a test and failed a real station: with both receivers 30 dB quieter a link
connected and moved no data, at -40 dB it never connected (BUG-RX-ABSOLUTE-LEVEL).
**Test:** `gui_qso_scenario.sh --rx-gain-db G` (-40 .. +10 dB must all pass);
`ToneBurstAckRoundTrip` (`test_detection_is_level_invariant`, `test_noise_only_never_reaches_the_floor`),
`NoiseFloorCalibration` (a receive level 40 dB down), `SpectralCarrierSense` (white noise at
sigma 1e-3, 1 and 30: 70 dB apart).

### INV-RX-BLANKER-001: the receive impulse blanker cuts bursts and nothing the modem sends (2026-12-01)
**Rule:** `ModemEngine::feedAudio` passes the audio through `dsp::ImpulseBlanker` before both decoders
and carrier sense. It zeroes a sample whose magnitude exceeds Z x a slow |x| envelope (tau 85 ms),
plus a guard of 0.4/B either side (B = 2.4 kHz, the narrowest common IF filter: 8 samples at 48 kHz).
Every parameter is derived: Z = 7.30 solves erfc(Z/sqrt(pi)) = one false blank per hour on Gaussian
audio (|x| of Gaussian noise has mean sigma sqrt(2/pi)); the envelope ignores a burst (each block's
magnitudes clipped at 3x the envelope); a block whose median is more than 2x the envelope - or the
rest of a block after a hit, when its median is - is a station keying up and re-seeds the envelope
instead of being blanked. No absolute level anywhere (INV-RX-LEVEL-001). `ULTRA_RX_BLANKER=0` turns
it off (A/B only).
**Why:** real HF noise is impulsive (20m, a Caribbean station: kurtosis 3.24, samples beyond 6 sigma
4000x the Gaussian rate) and every LLR assumes Gaussian noise, so a crash makes confident wrong bits.
GUI gate on recorded noise beds (`--channel real_hf_loop --noise-bed-wav`, 1 KB-6 KB, 2026-12-01):
80m atmospheric QRN 8 dB 1030 -> 1080 bps, 0 dB 269 -> 168 s; 20 dB 2660 -> 2880 bps; power-line
noise and Gaussian noise neutral. A 2.5/B guard blanked 15 % of a power-line bed and halved its
throughput at 0 dB (140 -> 288 s); 1/B still cost 14 % at 8 dB.
**Test:** `ImpulseBlanker` (Gaussian never blanked, bursts blanked with no collateral beyond the
guard, a +40 dB keying station and a mid-block +9 dB onset never blanked, tone and clipped OFDM
never blanked, digital silence untouched).

### INV-INBAND-001: one in-band convention (2026-12-01)
**Rule:** an in-band power is power through the reference 101-tap 50-2950 Hz FIR, and any estimator
converting a per-symbol or per-carrier Es/N0 to in-band SNR divides by that filter's noise bandwidth
(sum h^2 x fs/2 = 2606.1 Hz at 48 kHz). The filter, B and the broadband-to-in-band offset have ONE home,
`include/ultra/in_band.hpp` (`in_band::filter`, `spanPower`, `noiseBandwidthHz`, `broadbandToInBandDb`,
since 2026-12-10): the receiver's estimators and the simulator's noise sizing both read it, and the
simulator's convention never feeds the PHY (the OFDM SNR read its 9.642 dB from a simulator header
until 2026-12-10). No literal band, tap count or bandwidth anywhere.
**Why:** three conventions coexisted (FIR powers, a nominal "2900 Hz", OFDM per-carrier); the 2900
estimators read 0.46 dB low against every FIR-measured power, and the MC-DPSK data-aided SNR carried a
flat "+0.5 dB residual calibration" that was that gap, while 16-FSK did not (so the measured
16-FSK/DBPSK offset absorbed it).
**Test:** `McDpskNoiseBins` (the simulator's 10 dB dial reads 10 dB in the modem's B; the noise-bin SNR
reads the FIR-referenced truth to 0.1 dB), `ChannelNoiseContract` (the filter keeps
`noisePowerFraction()` of white noise), `MCDPSKSnrCalibration`.

### INV-CLOCK-001: the station's time is the receive audio's (2026-12-10)
**Rule:** every receive-side and protocol timing decision reads ONE clock, `StationClock`
(`include/ultra/station_clock.hpp`): the receive samples fed at 48 kHz, advanced by
`ModemEngine::feedAudio` alone (`ModemEngine::clock()`). The protocol's steady time is its `timePoint()`
(`StationCore::install` -> `setSteadyClock`), its countdowns tick by the clock's ms (`StationCore::tick`),
the carrier sense stamps each frame at its own last sample, and the decoder's evidence stamps, the
deferred tone-ACK deadline and the peer-release estimate are in clock ms. A front end feeds digital
silence where it has no audio to give (keyed, a cancel drain), never a gap, and never ticks the protocol
itself. Wall time only where the CPU or a device is the subject (decode-stall arms, the TX output
watchdog, latency diagnostics).
**Why:** the GUI dropped protocol ticks of 1 s or more and the TNC clamped them to 1 s; the carrier
sense and the evidence stamps read wall time while the audio they judged could still be queued, so after
a stall a "quiet for 250 ms" verdict could precede that audio's processing.
**Consequence:** no receive audio, no time: a station whose input died does not time out its calls (it
is deaf anyway; the GUI's no-RX-data watchdog reports it).
**Test:** `SpectralCarrierSense` (frames stamped at their own sample: one call and 20 ms chunks give the
same last-hit time; release and last-hit timing on sample positions), `ProtocolHarness` (the protocol on
an injected clock).

### INV-AIRTIME-001: one airtime model, equal to what the engine emits (2026-12-10)
**Rule:** a frame's, a burst's, an anchor's and a tone ACK's length in samples is computed in ONE
place, `ultra::airtime` (`include/ultra/airtime.hpp`, `src/waveform/airtime.cpp`), from the geometry
the encoder builds on: the OFDM presets (FFT + CP, carriers, the rung's pilot grid,
`ofdm_link_adaptation::minSamplesForCWCountExplicit`), the MC-DPSK rung geometry and the one
modulation -> constellation mapping (`MultiCarrierDPSKConfig::setModulation` / `bitsPerSymbolFor`),
the chirp configs (`ChirpSync::totalSamplesFor`, `OFDMChirpWaveform::chirpConfigFor`,
`band_plan::kChirpGapMs`), the control profile (`ultra/control_profile.hpp`) and the tone ACK's 34
symbols. It is for what is not yet sent; a burst already queued is priced by its actual samples
(whether its descriptor carries the chirp depends on the encoder's history). Engine facts the model
encodes (each pinned): a joined session's first descriptor and a data turn's first descriptor take the
full anchor while the group start stays light (`forceNextFrameFullPreamble` is consumed by the
descriptor); the descriptor drops its chirp only warm after warm; a steady 500 Hz group drops its
descriptor; a light turn token exists only on wideband OFDM (a 500 Hz control frame keeps its chirp);
MC-DPSK control frames in a session ride the session's constellation (16-FSK, DQPSK), only the handshake
rides DBPSK; an MC-DPSK burst is one preamble (chirp, 8 training, 1 reference symbol) and every frame's
data symbols.
**Why:** the protocol priced airtime with hand-typed copies of the geometry (1152-sample wideband
symbols where the wire sends 1120, a phantom descriptor chirp on warm bursts, control frames at the data
rung, MC-DPSK codewords rounded one by one, a tone ACK priced as a control frame, "the longest ACK" at
half the staircase's): timeouts and window budgets drifted from the air.
**Test:** `Airtime` (188 shapes through ModemEngine, exact sample counts: every wideband and 500 Hz OFDM
rung's session bursts, turn and resend bursts, lone and control frames; every MC-DPSK rung's bursts of 1-3
frames and control frame; the wideband and 500 Hz CONNECT; the tone ACK at every staircase step).

### INV-NOISE-FLOOR-001: the receiver has one noise floor, the carrier sense's (2026-12-10)
**Rule:** the station's in-band noise power is ONE quantity, learned in ONE place: the carrier sense's
per-bin floors (`SpectralCarrierSense`, fed every receive chunk by `ModemEngine::feedAudio`) through the
in-band filter, `NoiseFloorShape::in_band_power` = sum over bins of c_k |H(f_k)|^2 floor_k / (N sum w^2)
(c = 1 at DC and Nyquist, else 2; exact by Parseval for noise whose spectrum is flat across a bin). The
floors are learned over every bin the in-band filter passes above 1e-6 of its peak (DC to ~4.3 kHz);
the carrier sense's decisions still read 200-2900 Hz only, from their own held floors. Every consumer
reads it through `StreamingDecoder::idleNoise()`: the idle in-band SNR (the peer's measured chirp power
over it), the physical SNR's noise reference (max of the inter-chirp gap and this floor), the
software ALC's headroom, the SNR meter. A decoder used alone (a test, a tool without an engine) learns
its own the same way from what it is fed; every decoder an engine owns reads the engine's.
**Why:** the idle estimator it replaced learned only from audio its own decoder searched without a lock,
after 12 s without receive activity, and lost it on every decoder reset: in a session it froze at its
pre-session value (or held none), a dual-listen listener had to be kept from learning the peer's other
waveform as noise (BUG-PHYSICAL-REF-IDLE-FLOOR-CONTAMINATED), and on the rig a window of the peer's own
burst set the ALC's floor 24.5 dB high. The carrier-sense floor is censored by the tests that detect
signals (a block enters a bin's history only while under its threshold and outside any band episode),
so a signal cannot raise it and it keeps learning in every gap between bursts, whatever waveform runs.
**Test:** `NoiseFloorCalibration` (the floor against the in-band power of the audio it learned: AWGN and
the recorded HF noise bed at three levels and three seeds, the AWGN dial, an SSB filter, a receive level
40 dB down, a 12 s transmission and 3 s bursts at +10 dB), `SpectralCarrierSense` (decisions unchanged),
`DualListenEngine` (the listener's physical reading after an OFDM spell).

### INV-FADING-CFAR-001: the channel class is a three-state CFAR test on the frames' temporal evidence (2026-12-11)

**Rule:** `fading_cfar::classify` (`src/protocol/fading_cfar.hpp`) turns the frames' temporal-fading
evidence into FADING, AWGN or UNKNOWN. Each frame gives z (its temporal statistic over the statistic's
own standard error, ~N(0, 1) with no fading) and, from its own cells, what z would read on the design
channel (ITU-R F.1487 Good): mean z_design, spread z_sd, skew z_skew.
- FADING: sum (z - z_floor) / sqrt(N) > 3 (Stouffer; a channel whose temporal variation is no larger
  than the floor reads this at most 0.13 % of the time). z_floor (2026-12-12, BUG-OFDM-Z-HIGH-SNR-FLOOR)
  is the effect-size floor, z_design / N with N the decision cells behind the frame's own EVM
  (`FadingEvidence::decision_cells`): the rate selector cannot see a power variation below the frame's
  EVM noise, 4.343 / sqrt(N) dB, i.e. CV^2 = 1 / N against the design's 1, and z is linear in the
  channel's temporal power variance. 0 where a frame has no design or no N (MC-DPSK today). Without it
  a strong clean link read FADING on any variation at all. Under H0 at a variation of the floor's size
  var(z) exceeds 1 by a variation x noise term, negligible at 1 / N ~ 4e-4.
- AWGN: sum z below the pooled design reading's 0.13 % point, mean + sqrt(V) (-3 + 4 g / 3), V = sum
  z_sd^2, g = sum z_skew z_sd^3 / V^1.5 clamped to [-1, 1] (first-order Cornish-Fisher; beyond |g| = 1
  the term overshoots). Only frames that carry z_design and z_sd, and whose source vouches they sit
  above their rung's decode knee (`above_knee`), count toward AWGN; a missing skew reads 0 there.
- UNKNOWN otherwise. Consumers treat it as fading (`treatAsFading`).
The frequency term is never read: a static response (an IF filter) cannot be told from
frequency-selective fading in one frame.
**Why:** reading a fading channel as AWGN is the costly error (BUG-FADING-CLASS-LATCHED-AT-CONNECT: one
CONNECT reading set the class of a whole session), so AWGN must rule fading out, not merely fail to
detect it. The design reading's lower tail is heavy (a Rayleigh pair can hold nearly steady for a frame:
skew -0.84 to -1.35 on MC-DPSK Good), and a symmetric 3 sd bound read 2.3 % of Good frames as AWGN.
Evidence rides decoded frames only, and below the knee the frames that decode are the ones that did not
fade (the OFDM index's decoded-only pool read ITU Poor 3 dB as AWGN), hence `above_knee`.
**Measured** (`tools/lowsnr_floor --connect`, 20 CONNECTs per cell, -8..30 dB, none and 300-2400 Hz,
design from 200 fixed-seed Good draws per frame): AWGN null z mean -0.4..+0.5, sd 0.7-1.4, 6 of 2234
frames above 3 (0.27 %). Good, one frame alone (seed bases 100/200/300 x 60 trials, none and 300-2400
Hz; the filter does not change the channel draw, so 1237 independent realisations): false AWGN 3
realisations (16-FSK 2 of 703 at -4..3 dB, DBPSK 1 of 535 at 6..15 dB), consistent with the design (1.6
expected; P(>= 3) = 0.22). Mechanism: a still Good stretch over the whole CONNECT (16-FSK z -0.4..-0.7), and
each frame's design skew was below -1 (-1.37..-2.15), where the clamp loosens the bound; unclamped, only 1
of the 6 frames (one filter's copy of one realisation) stays out, so the clamp is not the cause. A class re-evaluated every frame turns this per-frame rate into a per-session one on a
still channel, correlated across nearby frames: the binding gives AWGN only on pooled evidence spanning
at least 2 decorrelation times of the design channel (Tc(0.1 Hz) = 4.23 s, the OFDM profile's constant;
2-3 MC-DPSK frames); FADING may decide on any frame (the safe error); UNKNOWN until then.
**Known gaps:** a radio's ALC releasing over 100 ms - seconds is a smooth amplitude the temporal
statistic reads as fading (the safe direction; an ALC pumping 0.5-1 dB stays above the floor, rightly:
it costs margin); the TX's folded sidelobes move the lowest OFDM carriers 0.1-0.3 dB under a dial
offset well below 1 Hz at >= 30 dB per carrier, above the floor (a transmitter item, not the test's); `above_knee` goes when the receiver reports evidence
from every present frame, CRC or not (receiver slice 5).
**Test:** `FadingCfar`.

### INV-FADING-VERDICT-001: the session's channel class pools its frames' evidence over a window, with a span rule and a carried AWGN proof (2026-12-11)

**Rule:** `FadingVerdictPool` (`src/protocol/fading_verdict_pool.hpp`, fed by
`Connection::noteFrameFadingEvidence`) classifies (INV-FADING-CFAR-001) the measured frames of the last
4 coherence times of the design channel (Tc = 0.423 / 0.1 Hz = 4.23 s; window 16.9 s).
- AWGN needs the window's AWGN verdict over frames (above their knee, with a design reading) that span
  >= 2 Tc (8.46 s). Frames within one Tc see one fade; the pooled design spread assumes independent frames.
- FADING needs no span: the window's pooled z > 3 decides, from the first frame on.
- A proven AWGN carries until a window says FADING. OFDM frames (z, no design yet) can contradict it,
  never re-prove it; one frame at 3 sigma among a full window's null frames does not contradict it.
- After FADING nothing carries: UNKNOWN until a new proof (UNKNOWN is read as fading).
- Time is the caller's modem clock, recorded with the evidence (trace `FrameFading`); out-of-order frames
  count at the newest time seen. The pool clears at the session boundary with the fading reading.
- Failed frames count when they carry their own z (decoded = false); unmeasured frames never count.
- Until BUG-OFDM-Z-HIGH-SNR-FLOOR is fixed, no consumer may act on a FADING verdict that contradicts a
  carried AWGN on OFDM evidence alone: at >= 25 dB per carrier with any dial offset the lowest carriers'
  LTS power moves 0.1-0.3 dB frame to frame (the TX's folded sidelobes, physical; and, until the mirror
  fix, the receiver's image), so a clean strong link reads FADING (offline 35 dB: z mean 7-9; GUI
  AWGN 20 at 7.3 Hz: 2 of 3 seeds). The short-session null (BUG-OFDM-Z-PROFILE-VARIANCE, sd 1.6-2.6 with
  a 1-3 frame profile) was fixed 2026-12-11; a residual sd ~1.2-1.3 remains at 10 dB per carrier with a
  1-2 frame profile. The fix adds an effect-size floor; under it var(z) on a still channel exceeds 1 by a
  variation x noise term (negligible at rho ~ 5e-4).

**Why:** a per-frame test run for a whole session meets multiple looks (a 3-sigma frame is a false alarm
somewhere in any long AWGN session) and correlated frames (a still stretch of Good). The window bounds
how long old evidence outvotes a channel that changes; the span rule makes the AWGN proof cover two
independent fades; the carry keeps a proof that the session's later frames cannot repeat but can refute.
A false FADING window clears the proof; the next window spanning 2 Tc restores it: the error is the safe one.

**Never:** prove AWGN from one coherence time of frames; drop a proven AWGN for want of new design
evidence; let one frame's z override a window once a proof stands; count a frame whose z is another
frame's.

- The feed (2026-12-11, `wireModemToProtocol`, `modem_protocol_binding.hpp`): every decoded frame of this
  link (`Frame`, the A4 stranger rule `rxFrameMeasuresOurLink`), every present failed MC-DPSK frame
  (`FrameFailed`: a position in the burst the session decoder demodulates), and every member of a proven
  group (`Group`, a member decoded or the descriptor;
  member i decoded iff bit i of `frame_mask`, one logical frame per physical frame), each at its event's
  `rx_ms` (members share the group's). Every present frame reports, decoded or not (INV-RX-EVENT-001), so
  each is vouched above its knee (`above_knee` true). What still never reports: a burst never acquired,
  and an MC-DPSK first frame lost at every constellation (no evidence: its rung is unknown). Both are
  deep fades, the survivor bias the knee guarded; measured by the pool's verdicts on fading GUI runs at
  the MC-DPSK floor (CHANGELOG 2026-12-11). A lone OFDM frame that failed is not fed: the session CRC
  (seeded from the pair's callsigns) fails another QSO's frames too, so nothing proves its owner; this
  link's OFDM failures arrive as members of proven groups, and OFDM evidence cannot prove AWGN anyway.
  Residual: an MC-DPSK burst of another session at this session's rung (its chirp is the same) is counted
  as this link's, as the MC-DPSK rate controller already counts it.

**Test:** CTest `FadingVerdictPool`; the feed, CTest `RxEventStream` (`bindingFeedsTheChannelClass`: a
decoded and a lost MC-DPSK frame, a group's members by their mask bits, a stranger's frame - failed at this
session's CRC - feeding nothing, read off the protocol engine's trace).

### INV-FADING-CLASS-001: the fading index classes AWGN or fading; Moderate is the coherence verdict's (2026-12-06)

**Rule:** a fading index reading decides only AWGN vs fading. At or above `kFadingGoodMax` it enters
the class-keyed decisions as the representative Good channel (`connection_policy::fadingIndexClassInput`,
applied by `entryClassificationFadingIndex` and `coherenceAdjustedFadingIndex`). The Moderate class
comes only from a confident Doppler-coherence verdict. No index reading reaches Poor.
**Why:** both current estimators read ITU Good and Moderate alike:
- the MC-DPSK CONNECT index (`tools/lowsnr_floor --connect`, 40 frames per cell, -4..20 dB): 16-FSK
  Good 0.47-0.64 (sd 0.15-0.24), Moderate 0.58-0.68; DBPSK Good 0.39-0.53, Moderate 0.48-0.57;
- the OFDM index: medians 0.27-0.30 on Good, Moderate and Poor alike.

The 0.62 / 0.90 centers the boundary came from belong to the July estimator. A reading above it is the
upper tail of any fading channel, not evidence of Moderate. One faded 16-FSK CONNECT read 0.99 and held
a Good 5 dB TNC session on MC-DPSK for 600 s (BUG-FOLLOW-STAYS-MCDPSK-ON-GOOD-10DB): MC-DPSK session
frames publish no fading, so that reading set the class of the whole session.
**Test:** `ConnectionPolicy` (`test_fading_index_classes`, the trough-pacing fallback, the trough
suppression pool).

### INV-FADING-EVIDENCE-001: every delivered frame carries its own fading measurement, never a latched one (2026-12-11)

- **Rule:** a decoded frame hands the protocol `SnrReading::frame_fading` (`FadingEvidence`,
  `include/ultra/snr_reading.hpp`), filled from THIS frame's demodulation in `populateDecodeMetrics`:
  - OFDM: the frame's LTS reading as `SessionIndex::add` took it, only if that LTS joined the pool
    (a real pair or a decoded frame); its temporal term and z only against a static profile decorrelated
    from the frame;
  - MC-DPSK / 16-FSK: the waveform's terms from its last demodulation (this frame's), and its temporal z
    with the design channel's mean, spread and skew (`IWaveform::getTemporalFadingZ`,
    INV-MCDPSK-TEMPORAL-Z-001).

  A frame that did not demodulate (a burst erasure, an unheard member) carries none: the waveform's last
  LTS is another frame's.
  An OFDM burst member never passes `deliverFrame`: its evidence reaches the protocol on the group path
  (`getLastGroupFadingEvidenceFrames()`, beside the members' channel SNRs), never on a `SnrReading`.
- **Why:** the decoder's latched index (`SnrReading::fading_index`) does not follow the channel in a
  session (MC-DPSK DATA never refreshes it; an OFDM burst session never fed the protocol after CONNECT:
  BUG-FADING-CLASS-LATCHED-AT-CONNECT). A class decision that pools per-frame evidence needs each frame's
  own measurement, with its null law (z), and what the smallest fading worth classing would read on this
  frame (z_design, sd), derived by the source from its own geometry (MC-DPSK: Doppler over the frame span;
  OFDM: delay over the band).
- **Classify on the temporal term, never the frequency term:** a static IF filter or a still multipath
  reads in a frame's across-carrier selectivity exactly as fading does (BUG-FADING-INDEX-IF-FILTER).
- **Test:** CTest `FrameFadingEvidence` (one receiver: MC-DPSK frames' temporal follows a flat then a
  swinging channel while the latched index does not move, their z stays inside 4 on the flat channel and
  clears the one-frame FADING bound of 3 on the swinging one, with a finite design mean and spread; OFDM
  flat frames' z stays in the null after the profile exists, two-path frames' z is far outside it).

### INV-OFDM-FADING-INDEX-001: the OFDM fading index is the pooled lag-1 carrier-power autocovariance against the session's static profile (2026-12-05)
**Rule:** an OFDM frame's READING (`src/ofdm/fading_index.hpp`, `frameReading`) is computed from its
2-LTS averaged channel estimate X_k = H_k + e_k over every carrier (data and pilot, by LOGICAL carrier):
c = C1 / m^2, C1 = mean over adjacent pairs of (R_k - Rbar)(R_{k+1} - Rbar) plus the exact
mean-subtraction bias (sum of the pair's noise variances / n - sum of all / n^2), m = mean of
w_k (P_k - s2), with P_k = |X_k|^2, R_k = w_k P_k and s2 the variance of X_k measured from the LTS pair
difference with its common phase removed; its noise variance is sum over pairs of v_k v_{k+1} / pairs^2
/ m^4, v_k = w_k^2 (2 P_k s2 - s2^2 + (m S_k)^2 Var(S_k) / S_k^2) - the last term the static profile's
own estimation noise (Var(S_k) = sum over its K frames of Var(q) / K^2, Var(q) = (2 P s2 - s2^2) / m^2;
first order in S's relative error), without which a frame read against a 1-3 frame profile reported
its z = c / sqrt(var) with sd 1.6-2.6 on a flat channel (BUG-OFDM-Z-PROFILE-VARIANCE, 2026-12-11). The weights w_k = 1 / S_k divide out the session's STATIC carrier
power profile S_k: the mean of the frame-normalized, noise-debiased powers of the EVIDENCE frames at least
one ITU Good design coherence time (`coherenceTimeMsForDoppler(kGoodHFDesignDopplerHz)`, 4.23 s) older
than the frame measured; w_k = 1 while no such frame exists; a carrier whose static response puts it
below the noise (S_k m < s2) is left out. Evidence is a real LTS pair (its pair statistic chi >=
`lts_cfo::kEvidenceChi`: ~Exp(1) on noise or a misplaced window, P_fa 1e-3, faded or not) or a decoded
frame - never decoded frames only (near the floor the frames that decode are the ones without deep
notches: a decoded-only pool read ITU Poor 3 dB as AWGN on every published frame), and never gated on
the LTS timing estimate (its phase slope carries the channel's mean delay). The PUBLISHED index
(`SessionIndex::published`) is the inverse-variance mean of the evidence readings of the last
`kConnectWireSnrFreshTcMultiple` coherence times (12.7 s; once readings against a profile exist, only
those), index = sqrt(max(0, c_pool)) / 2, and is NaN
(unmeasured: the decoder's `noteFadingIndex` clears its valid flag, every consumer keeps its last
measurement) unless the pool resolves the class boundary: (2 kFadingAwgnMax)^2 >= 1.645 x SE. It lives
in the `StreamingDecoder` (`sessionFadingIndex`, beside the Doppler-coherence estimator: it survives the
demodulator's rebuilds and the pre-TX buffer clear; a connection/mode reset clears it, on the decode
thread), each LTS is taken once by its serial, and every OFDM fading reading the decoder publishes
(burst members, decoded frames, the handshake path) is this value. Scale: amplitude-equivalent
(power CV / 2), the scale of the MC-DPSK temporal and 16-FSK indices and of `kFading*Max`.
**Why:** the magnitude-CV index it replaces subtracted 0.25 / (SNR M) with the IN-BAND SNR and read
AWGN 5 dB as fading (0.16 median on the production receiver; 0.23 at 0 dB), and it carried the static
response (0.05 at 30 dB on the plain gate path from the peak-control distortion of the LTS, 0.13-0.21
under the GUI's TX filter, 0.33-0.38 behind a 300-2700 Hz IF filter, 0.15-0.21 behind the gate's 500 Hz
IF filter). The lag-1 covariance needs NO noise model: noise
and any perturbation independent between adjacent bins have zero cross-covariance, while fading is
smooth over a carrier spacing (rho(1) = 0.99 / 0.96 / 0.83 on the 46.9 Hz grid for ITU Good / Moderate
/ Poor). The profile's frames are decorrelated from the measured one, so dividing by it cannot cancel
the current fade: its residual fading only adds to the reading and fades out as the session goes on. A
single frame cannot tell a static response from a frozen fade - only time can. Near the OFDM floor
(0-5 dB per carrier per symbol, what the gate's AWGN 3 / Good 5 dB sessions read) one frame's standard
error exceeds the boundary: unpooled, a Good 5 dB recording read half its frames as AWGN (deep flat fades
bury the selectivity in noise) - pooling resolves it in ~7 frames, and a reading that cannot resolve is
not published rather than published as a guess.
**Limits:** blind to FLAT fading by construction (each frame is normalized by its own mean; a level
step from an AF-gain change or the peer's drive advisory is not fading): a 500 Hz channel fades mostly
flat, which the coherence-time estimators measure. It carries no Good/Moderate information (the ITU
presets have the same two-path depth; `DopplerCoherenceEstimator` decides that axis).
**Design reading (2026-12-12).** Each profiled reading carries z_design / z_sd / z_skew
(`SessionIndex::designZ`): 200 fixed-seed draws of the design channel (ITU-R F.1487 Good, two equal
paths 0.5 ms apart, Gaussian Doppler sigma 0.05 Hz as sums of 32 sinusoids), each read at the measured
frame's time and at its profile frames' real ages, the design frame synthesised from the profile's static
response (m S_k times the draw's gain, plus fresh CN(0, s2) noise) - not the frame's own P_k - s2 times the
draw: that is already faded on a fading channel, and the double fade read ~1.7x the design. Carrier
frequencies from `LtsPowers::freq_hz` (the DC skip included). Measured against Watterson channels (lone
frames, 7.3 Hz): real z / design z = 1.03-1.15 on Good 5-25 dB and Moderate 15 dB; AWGN 15 dB reads
z -0.2 against a design of 102.
**Test:** `FadingIndex` (a flat channel's reading unbiased at 0/10/30 dB per carrier; two-path
snapshots above the boundary; a static response reads fading on the first frame and AWGN once the
profile reads it; independent and slow fading under a static response not hidden; carriers below the
noise left out; at 5 dB per carrier one frame unresolved, the pool AWGN / fading correctly; the
production receiver with the TX filter and a 300-2700 Hz IF filter: AWGN 5/20 dB below
`kFadingAwgnMax`, ITU Good/Moderate 20 dB above). Sweep: `tools/fading_index_sweep`.

### INV-MCDPSK-NOISE-BINS-001: MC-DPSK measures each symbol's noise between its carriers (2026-12-01)
**Rule:** the DPSK demodulator (`MultiCarrierDPSKDemodulator::demodulateSoft`) correlates every symbol
at nc + 1 noise frequencies - m symbol-rate bins above each carrier and below the lowest, m =
floor(spacing / 2 bins), Hann-windowed (`noiseBinPlan`, `noiseBinPowers`): an integer number of bins
from the nearer carrier, where the window's spectrum is zero, and >= 2 bins from the other (-49 dB at
3.1). Their power on the carrier correlator's noise scale (exact window factor (sum w)^2 / (n sum w^2),
no calibration constant) is the noise every cell of that symbol carries. From it:
(a) the temporal fading index subtracts the noise's mean AND its own swing:
Var(a^2) = Var(P) - Var(s^) - 2 a^2 s_mean - mean(s^^2) (J-1)/(J+1) (`noiseBinFadingAndSnr`);
(b) each symbol's LLRs are scaled by its noise, w_k = 2 / (L^_k + L^_{k-1}), L^ shrunk toward the
frame mean by the share of its spread that is real (`noiseLevelWeights`, empirical Bayes: steady noise
keeps the former LLRs); the frame scale is measured per unit noise level;
(c) the frame's NOISE-EFFECTIVE in-band SNR is published (`getNoiseBinSNRdB`; the ratio of the
means beside it, `getNoiseBinMeanSNRdB`): each cell at 2^(mean_k log2(1 + gamma_mean m / s^_k)) - 1
(`NoiseLevelProfile::effectiveSnr`, the capacity-equivalent SNR a decoder that knows each symbol's
noise extracts). It equals the ratio of the means on steady noise and on fading (the signal is the
frame's mean: the channel class carries fading), lies above it under crashes (the quiet between them
carries data: +1.8 dB at 10x crashes 1/8 of the time, derivation +2.2) and below the mean of the
per-symbol ratios. It is a diagnostic: a PUBLISHED reading (16-FSK's, on its tones) is the RATIO OF THE
MEANS, because readings decide OFDM entry and the up-crossing and OFDM's decoder knows no per-symbol
noise - the capacity-equivalent credit sent a 40m power-line 0 dB session into OFDM (GUI: 304 s against
177 s on main). The effective SNR is the measure for MC-DPSK-internal decisions (none consume it yet). A geometry with no room between its carriers (512 samples per symbol)
has no bins and keeps the median-residual estimators.
**Why:** atmospheric noise is crashes over a quieter floor. The former noise (median decided-step
residual) was the floor between crashes, so the crashes' power swings read as fading: 0.26-0.44 on an
80m QRN bed at 0 / -4 dB, a Good class, and the connect pick added the fading basis and entered OFDM at
a true 0 dB (GUI: sel -3.0 -> 8.0). And one LLR scale per frame gave a crash's symbols full confidence.
16-FSK measures it in the tones: the median of the M-1 non-maximal tones of each symbol over its exact
order-statistic mean (`mfskNoiseProfile`), feeding the same profile: its log-I0 metrics and EM run at
each symbol's noise, its data-aided SNR on the frame's MEAN noise, its fading index subtracts the
noise's swing, and the joint handshake combiner carries the per-symbol noise
(`MfskObservation::s2_sym`, so one copy still gives the single-frame bits exactly).
**Measured** (`tools/lowsnr_floor`, 80m QRN bed): DBPSK CONNECT -10 dB 4/48 -> 18-20/48, power line
-9 dB 30 -> 39/48; 16-FSK handshake frame -14 dB 3 -> 13/40, 16-FSK R1/4 session frame -14 dB
3 -> 30/30; AWGN, ITU Good, Moderate and a quiet 20m bed unchanged within +-2/48.
**Test:** `McDpskNoiseBins` (noise-bin SNR = true in-band SNR to 0.1 dB at 0-20 dB, three geometries;
steady channel under crashes reads no fading; a real 0.3 Hz fade reads its depth; a crash's LLRs <=
0.5x the clean ones; no bins at 512 samples per symbol), `MfskJointCombining` (one copy = single-frame
bits; combining floors unchanged on Gaussian noise).

### INV-MCDPSK-CARRIER-LLR-001: each MC-DPSK carrier's LLRs carry its own phase noise (2026-12-09)
**Rule:** the DPSK demodulator's soft bits (`MultiCarrierDPSKDemodulator::computeSoftBits`,
`multi_carrier_dpsk.cpp:1124` `carrier_factors`) give carrier c the frame scale times sqrt(mean / var_c):
var_c is the carrier's decided phase-error variance per unit noise level (each error weighted by its symbol's
noise weight w_k, INV-MCDPSK-NOISE-BINS-001 (b)), shrunk toward the frame mean by the share of the carriers'
spread its estimation does not explain (`noiseLevelProfile`, empirical Bayes; r = each carrier's own relative
estimation variance (m4/m2^2 - 1)/K over its K symbols); the frame law 2/sigma then holds per carrier, capped
at 20 as before. Carriers alike (any flat channel) give beta = 0: a factor of exactly 1, the former LLRs.
Fewer than 8 carriers (the 500 Hz profile, 4) keep one scale. The tracked and untracked soft bits each get
their own factors; `lastCarrierFactors()` publishes the tracked ones.
**Why:** the soft bits are phase-only (scale x cos / sin of the differential phase), with one scale per frame
(per symbol since 2026-12-01). A carrier a receive filter removed, a fade's notch, a filter edge's group delay
or a steady QRM carrier reads a phase no better than its neighbours' leakage and decided with the clean
carriers' confidence. Behind a 300-1800 Hz IF filter 3 of the 8 handshake carriers (500-2500 Hz) decided at
random with full weight, and the 2-codeword DBPSK CONNECT never decoded (BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER;
CHEAP_CARD_ROBUSTNESS_PLAN.md lever 2, planned 2026-06-15).
**Limit:** a removed carrier's decided error is bounded by its decision region, so its variance saturates at
pi^2/12 (DBPSK: scale 2.2 against the clean carriers' 20) and pi^2/48 (DQPSK: 4.4). The law does not reach an
erasure; a DQPSK frame with removed carriers keeps ~0.1 bit per coded bit where an erasure would leave ~0.6. A
concentration (von Mises) law, LLR ~ kappa_c, would - a change of the frame law itself, not made here. 16-FSK
has its own per-tone law (INV-MFSK-TONE-LLR-001).
**Measured:** (`tools/lowsnr_floor`, the PING fix 523389c5 against this; 30-40 trials a cell): the DBPSK CONNECT through a 300-1800 Hz IF filter at 5 / 10 / 20 dB 0 / 1 / 0 -> 25 / 30 / 30 of 30, 300-1500 0 / 0 / 0 -> 20 / 29 / 30, 300-2100 at 0 / 3 dB 12 / 26 -> 20 / 29, ITU Good through 300-1800 at 5 / 10 / 20 dB 0 / 0 / 0 -> 8 / 19 / 28; unfiltered (AWGN, ITU Good, Moderate, the 20 m noise bed; the CONNECT and DBPSK / DQPSK R1/4 DATA, at and across each floor) every cell equal or 1-3 decodes up. GUI (seeds 41-43, 4 KB, `--narrow-filter-wideband`): AWGN 20 dB behind 300-1800 connects on the first CONNECT (14.9 s; base 58-105 s or never); ITU Good 10 dB behind 300-1800 seed 42 PASS 110 bps (base never connected); unfiltered floors (Good -2, 20 m bed -4, AWGN -3) identical. The file then still fails behind 300-1800 (16-FSK and the OFDM pick, BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER). Replay corpus IDENTICAL.
**Test:** `McDpskNoiseBins` case 7 (OTASim's IF filter 300-1800 Hz at 20 dB: removed carriers' LLR magnitude
0.07 DBPSK / 0.19 DQPSK of the passed ones', every removed carrier's factor under every passed one's, the
LLRs' mutual information over 0.4 DBPSK and over 0 DQPSK; flat AWGN 0 / 10 dB: every factor within 0.15 of 1).

### INV-DECODER-OWNER-001: the decode thread owns the StreamingDecoder's decode state; the feeder owns the tone-ACK monitor (2026-12-09)
**Rule:** a `StreamingDecoder` member that the decode thread reads or writes during a pass is written only by that
thread. Any other thread only posts:
- `setMode`, `setOFDMConfig`, the connected OFDM mode, the MC-DPSK config and `reset()` write a REQUESTED copy under
  the ring mutex. The owner applies requested -> applied at the top of `processBuffer`
  (`src/gui/modem/streaming_decoder.cpp:658`, `applyPendingModeLocked` first). A caller that is the owner outside a
  pass (`ownerContextLocked`, `:1131`: synchronous mode, tests, before the decode thread starts) applies at once.
- `reset()` keeps only the ring (guarded by the mutex on both sides) on the caller's thread. Its decode-owned half
  (`resetDecodeOwnedLocked`) runs at the owner's next boundary, and a pass checks the generation taken there.
- The light-sync reject streak is cleared from other threads by `SyncController::requestRejectStreakClear`
  (`src/sync/sync_controller.hpp:259`), which the owner consumes before every read or read-modify-write.
- The tone-ACK monitor is the FEEDER's (it buffers and detects inside `feedAudio`). Arms, re-arms and its three hooks
  are posted under `tone_arm_mutex_` (`postToneMonitorArm`, `:380`) and applied at `feedAudio` entry
  (`applyPendingToneMonitorArm`, `:397`). Other threads read the armed state and the detection count from atomics.
- Cross-thread reads go through published copies, never the owner's working fields. The decode profile
  (modulation, rate) is one atomic word the owner stores after its boundary's applies and at the end of each pass
  (`publishDataModeLocked`), so a rung tried and restored inside a pass is never seen and the pair never tears
  (BUG-DECODER-MOD-GETTER-UNLOCKED); a reader that needs both calls `getDataMode` / `getDecoderDataMode`.
- Requests apply in the order they were made, whatever channel carries them: a connected-mode request
  (`setConnectedOFDMMode`) supersedes a session data-mode request posted before it on the descriptor channel; a
  descriptor read off the air (the intercept, `pending_descriptor_from_air_`) is not a request and still applies
  after it (BUG-CONNECTED-DATAMODE-OVERTAKEN).
- The engine's stored settings (`applyStoredDecoderSettings`) reach a decoder that may be running: each setter
  it calls is posted, atomic or locked on both sides, and the log prefix is a `LogPrefix` (an atomic pointer to an
  interned string, readable from any thread) - BUG-LISTENER-SETTINGS-CROSS-THREAD.
- A label the operator can change at runtime and a decode thread reads (the log prefixes, the RX address filter's
  callsign) is an `AtomicLabel`, never a plain `std::string` (BUG-FILTER-CALLSIGN-CROSS-THREAD).
- The TX encoder has no thread: every `ModemEngine` function that touches it (or the TX config it reads) holds
  `tx_mutex_`. Lock order: protocol mutex -> `tx_mutex_` -> a decoder's ring mutex; nothing under `tx_mutex_` calls the
  protocol (BUG-ENCODER-CROSS-THREAD). So does every writer of a field the TX plan reads (data mode, `config_`,
  the one-shot TX flags, the handshake state): a crossing is one step to a transmit (BUG-TX-PLAN-FIELDS-CROSS-THREAD).
- `StreamingDecoder::setBurstGroupSize` is a request: the owner applies it, and decides the descriptor lock there
  (BUG-BURST-GROUP-SIZE-CROSS-THREAD).

**Why:** the session changes on whatever thread ends or enters it: the protocol tick, the GUI, the TNC reactor, the
decode thread delivering a frame, the feeding thread delivering a tone CONNECT_ACK. Writes under the ring mutex did
not protect state the decode thread uses without it. CTest `ResetFeedRace` crashed 4/8 and 7/8, TSan showed 5-13
reports per run, and a tone-monitor arm could be lost to the feeder's expiry (BUG-MODEM-RESET-RACES-DECODE,
BUG-TONE-MONITOR-ARM-CROSS-THREAD).

**Check:** a new member the decode thread touches during a pass: if any other thread can write it, give it a
requested copy (or an atomic request flag) and apply it at the owner's boundary. Prove with
`ULTRA_RESET_FEED_MODE=<sync|decode|thread|waveform|toneack|getters|listener|callbacks|callsign|encoder|groupsize|crossing|connectrx|rxtime> build/tests/test_reset_feed_race` under TSan
(`docs/DECODER_OWNERSHIP_DESIGN_2026_12_08.md`).

### INV-DECODER-CALLBACKS-001: a decoder's callbacks are installed once, before its thread runs; the engine's targets are read at call time (2026-12-11)
**Rule:** a `StreamingDecoder` that `ModemEngine` runs gets its `std::function` callbacks (frame, failed frame, burst group,
data sync, anchored-no-group, MC-DPSK margin / geometry / frame lost / tail lost, outcome unknown, descriptor
mode change, window anchor, chirp lock) exactly once, from `ModemEngine::makeRxDecoder` ->
`installDecoderCallbacks` (`src/gui/modem/modem_dual_listen.cpp`), before any thread runs it: the primary in
the constructor, the dual-listen listener when the first wideband session creates it (its thread starts
after). The idle receiver's one callback (`onIdleReceiverFrame`) is installed where `setIdleReceiveReason`
creates it, before its thread starts. Nothing reassigns them afterwards. What varies is decided at CALL time
by the lambda:
- the decoder's role: `streaming_decoder_.isPrimary(decoder)` (a role flip, `RxDecoderPair::flip`, moves no
  callback), read where the outcome is DELIVERED (`dispatchRx`, INV-RX-THREAD-001), not where it is captured;
- the protocol's target: the receiver's event sink (`setRxEventSink`, INV-RX-EVENT-001) and each per-kind
  view (`setRawDataCallback`, `setBurstGroupCallback`, `setAnchoredBurstNoGroupCallback`, ...
  `setDecodeObserver`, `setStatusCallback`, `setCloseGraceCallGate`) is a `CallbackSlot` (`src/gui/modem/callback_slot.hpp`): set() publishes an
  immutable `std::function` behind a `shared_ptr` under a leaf mutex, the caller copies the pointer under it
  and invokes its copy outside. The setters may run on any thread at any time.
The tone-ACK hooks are not in this rule: they are posted to the feeder (INV-DECODER-OWNER-001).

**Why:** a `std::function` assigned on one thread while another calls it is a data race; a torn call target
can crash. Until 2026-12-11 every protocol setter re-ran the role wiring (`wireDecoderRoleCallbacks`) on
every decoder slot, and so did the session start that created the listener beside a running primary
(possibly on the feeding thread, a tone CONNECT_ACK's session entry); the engine members the lambdas read
were plain `std::function`s too (Layer 5 audit H1, BUG-DECODER-CALLBACK-REWIRE-RACE). The slot's mutex
orders a set() before every later get() (a reader sees a fully built target), the reader's reference keeps a
target replaced mid-call alive until the call returns, and nothing is called or destroyed under the lock (no
lock-order edge; a callback may replace its own slot).

**Check:** a new decoder callback goes into `installDecoderCallbacks` and reads its engine target from a
`CallbackSlot` at call time; never call a `StreamingDecoder::set*Callback` on a decoder a thread may be
running. Prove with `ULTRA_RESET_FEED_MODE=callbacks build/tests/test_reset_feed_race` (CTest
`ResetFeedRaceCallbacks`) under TSan.

### INV-RX-EVENT-001: the receiver's output is one event stream, and each event carries its evidence (2026-12-11)
**Rule:** every decode outcome the session acts on leaves `ModemEngine` as one `rx_event::RxEvent`
(`src/gui/modem/rx_event.hpp`) through `ModemEngine::emitRxEvent`: the sink (`setRxEventSink`) first, then
the event's per-kind view (`setRawDataCallback`, `setBurstGroupCallback`, ... - kept for the tools and
tests that read one kind). The protocol binding (`wireModemToProtocol`) installs only the sink. An event
carries the evidence its consumer reads, captured where it is emitted. Every demodulated frame's evidence
is ONE record, `rx_event::FrameEvidence` (2026-12-12): its decoder (primary / listener), capture time,
CRC verdict, fading evidence, channel SNR, MC-DPSK rung, EVM, carriers, pilot temporal autocovariance,
codewords, presence proof, sync correlation and (a decoded lone frame) its decoder's Doppler verdict -
filled from the frame's `DecodeResult` by `ModemEngine::frameEvidenceOf`, a burst member's from the
group's per-member readings:
- `Frame`: the bytes, the frame's `SnrReading` (INV-SNR-READING-001, the front end's scalar) and its
  `FrameEvidence`;
- `Group`: the group, one `FrameEvidence` per physical member (`members`, decoded = its `frame_mask` bit,
  the group's capture time), the level verdict, the broadband reading - read with the same accessors
  inside the group's scope (`t_group_decoder_`), so a consumer never reads `getLastGroup*()`;
- `FrameFailed`: a PRESENT frame that failed, on the session decoder (never the dual-listen listener), its
  `FrameEvidence`. "Present" is the decoder's own proof (`StreamingDecoder::setFrameFailedCallback`): an
  OFDM lone frame with decoded codewords or an LTS pair above its noise law (`frame_evidence`); an MC-DPSK
  frame the rate controller counts lost (`noteMcDpskFrameLost`), at its rung, or `AUTO` with no evidence
  when it failed at every constellation. Burst members ride `Group` (every member's evidence, `frame_mask`
  the decoded ones). Its consumer is the class decision's unbiased pool (survivors alone are the frames
  the channel let through; INV-FADING-VERDICT-001);
- the rest (waveform observed, data sync, anchored-no-group, outcome unknown, the MC-DPSK rate evidence,
  descriptor mode change, window anchor) carry their callbacks' arguments.
Each `FrameEvidence` and `Group` carries `rx_ms`, the station clock (`StationClock::ms`, the fed audio)
when the decode thread captured the outcome: a delivery that waits behind others keeps its time.
Events are delivered in the order the per-kind callbacks fired before (a frame: its waveform, then its bytes;
a listener's frame: `WaveformObserved`, then the frame), on the receiver's dispatcher (INV-RX-THREAD-001).

**Why:** until 2026-12-11 the binding read a group's evidence off the engine DURING the group callback,
through accessors valid only inside it, and the frame's coherence verdict off the primary decoder: an outcome
could not be queued, so the protocol had to run on the decode threads (two delivery paths, the frame path
and the group path, each reading the engine differently; ARCHITECTURE_PLAN Layer 5). An event that carries
its evidence can be queued: slice 5b drains the stream on one protocol thread. Queries stay synchronous
(the tone-ACK acceptance predicate, the in-flight span, the close-grace gate, the rx-activity query).
The failed-frame report exists because the frame callback only ever saw decoded frames: the engine's failure
branch (the `decode.fail` journal line) never ran. One `FrameEvidence` for all three (2026-12-12): until then
a lone frame, a failed one and a group member each carried their own fields (a group five parallel vectors)
and the binding fed each kind by its own code, which is how the EVM selector came to see only group members
and the Doppler coherence only lone frames (ARCHITECTURE_PLAN Layer 5 slice 6); one record lets the
binding feed every frame through one function.

**Check:** a new decode outcome is a new `RxEvent` alternative emitted through `emitRxEvent`, with the
evidence its consumer needs inside it; a consumer never reads an engine accessor that is valid only during
a callback. CTest `RxEventStream` (each frame reaches the sink before its view, the Group event equals the
accessors in scope, a present OFDM and MC-DPSK failure reach the sink as `FrameFailed`), `ResetFeedRaceCallbacks`
(the sink re-installed while both decoders run).

### INV-RX-SHUTDOWN-001: the receiver ends before the station its callbacks reach (2026-12-12)
**Rule:** whoever owns the targets of the receiver's callbacks ends the receiver before they die:
`StationCore`'s destructor calls `ModemEngine::stopReceiving()` first (queued deliveries dropped, the one in
flight finished, every receive thread joined; nothing delivered or started afterwards; idempotent, and
`~ModemEngine` calls it too). The destructor holds no StationCore lock while it waits: the delivery in
flight may need one.
Then it clears every hook it installed that captures it: the protocol's callbacks and queries (each set to
null; the protocol's clock falls back to the system steady clock) and the modem's close-grace call gate. A
protocol driven after its station dies (an abort, a tick, a connect) finds no callback, never a dead
station; every protocol call site tests its callback first. A new hook installed in `StationCore::install`
gets its line in the destructor.

**Why:** the GUI (`app.hpp`: modem, then protocol, then station) and the TNC (`ultra_tnc.cpp`: modem, then
station) declare the modem first, so it is destroyed last, and until 2026-12-12 its receive threads stopped
only in `~ModemEngine`: StationCore (and in the GUI the ProtocolEngine) was destroyed under a running
dispatcher whose next delivery - or the one in flight - ran its hooks on freed objects (the tone-ACK
staircase, `ProtocolEngine::onRxData`). Quitting while a frame was being delivered could crash
(BUG-RX-SINK-SHUTDOWN-UAF, ARCHITECTURE_PLAN Layer 5 audit).

**Test:** CTest `StationShutdown`: a CONNECT delivered on the asynchronous receiver; the frontend's
before-RX hook sleeps inside the delivery while the StationCore is destroyed - the hook has returned before
the destructor does, and no delivery reaches the destroyed station afterwards. Then the protocol, which
outlives the station, is aborted, ticked 30 s, connected and aborted (without the hook clearing: a
fail-fast crash, 0xC0000409, on Windows).

### INV-RX-LOCK-ORDER-001: no decoder holds its sample-ring lock while it takes another decoder's (2026-12-12)
**Rule:** a decoder's ring mutex (`sync_controller_.ring_.buffer_mutex_`) is the innermost lock of its
own state: while it is held the decoder takes no other decoder's ring and calls no callback that could.
The dual-listen chirp hint (`setChirpLockCallback` -> the other decoder's `noteExternalChirpAnchor`,
which locks that decoder's ring) is recorded under the lock by `commitSyncLocked`
(`pending_chirp_hint_samples_ago_`) and sent by `searchForSync` after the lock is released. The decoder
pair's slot pointers are read through atomics (`RxDecoderPair::raw_`): a decode thread reads the other
slot while the front end's thread creates the listener (`setSlot`, which only fills an empty slot).

**Why:** a lock-order inventory (2026-12-12, ARCHITECTURE_PLAN B6 "nested ring mutexes") found one cycle:
each decoder's decode thread held its own ring while it locked the other's to deliver the hint, and both
decoders run the same code, so the two orders were opposite. It needed both decoders in connected
MC-DPSK at once, which only the engine's configuration prevented; had it fired, `feedAudio` - the GUI's
render loop - would have blocked on the held ring and frozen the station. Without the cycle the hint
still made one decoder's audio feed wait on the other's ring. Every other nesting in the receive path
runs one way (the engine's `tx_mutex_` -> a ring -> `physical_ring_mutex_` / `CfoTracker` / the decoder's
queue and stats mutexes; `StationCore::ack_mutex_` -> the primary's ring) and ends in a mutex that takes
nothing further. The slot read was a data race on a `unique_ptr` during the listener's first creation.

**Check:** CTest `StreamingMcDpsk` (`runListenerGateClearedByCompletedTurn`): while the hint callback
runs, a probe thread takes the sending decoder's ring lock (`burstAirSamplesRemaining`) within 2 s.
A new callback fired from inside a ring-lock scope, or a new lock taken under one, needs the same
inventory (the order above).

### INV-RX-THREAD-001: the receiver's outcomes are delivered on one thread, in decode order (2026-12-11)
**Rule:** a decode thread (the primary's, the dual-listen listener's, the idle receiver's) never runs the
protocol. It CAPTURES an outcome (`ModemEngine::captureRx`, `modem_dual_listen.cpp`): the result, plus
everything its delivery reads off the decoder that produced it, read NOW - the detected bandwidth, the
fading index, the Doppler verdict, a group's per-member evidence, broadband reading and level verdict, the
decode stamps (`lastRxSubstantiveMs`, `lastAnchoredBackstopMs`) of that decoder and of the primary, the
decoder's explicit-reset count - and posts it (`postRx`). The receiver's dispatcher (`rxDispatchLoop`, one
thread per engine, started with the decode thread) DELIVERS each in the order posted (`dispatchRx`):
- the decoder-role rules: a listener's failures and empty groups are dropped, a listener's DATA frame or
  group moves the session first (`noteListenerDelivery`), the failure reports are the primary's only;
- the session-state writes a frame makes: the peer's CFO, the call's bandwidth, the handshake framing;
- the address filter and the event (`deliverFrame`, `emitRxEvent`), then `last_rx_complete_ms_`;
- the idle receiver's CONNECT (the half-open repeat, the close grace's gate and call).
During a delivery `lastRxSubstantiveMs()` answers the captured stamp and `lastAnchoredBackstopMs()` the
captured stamp shifted by the delivery's lag (its AGE is the one at capture): the decode that produced the
outcome, not what the decoders heard while it waited. An outcome captured before its decoder's `reset()`
(a reset that came with an earlier outcome's delivery, or an operator discard) is not delivered, as the
decode pass the reset abandoned never delivered it; an overflow's discard keeps what was decoded. In
synchronous mode (`setSynchronousMode(true)`: tests, tools, replay) `postRx` delivers inline, on the
thread driving `processRxBuffer`. Shutdown (INV-RX-SHUTDOWN-001): `ModemEngine::stopReceiving` - called
by `~StationCore` and by `~ModemEngine` - ends the deliveries first (queued outcomes are dropped, the one in
flight finishes; nothing is delivered or started after it), then stops the decode threads; `setSynchronousMode(true)` stops the decode threads, then delivers what is queued.
The tone-ACK callback (on the feeder) and the queries (the tone-ACK acceptance predicate, the in-flight
span, the rx-activity query) stay synchronous.

**Why:** until 2026-12-11 each decode thread ran the protocol inside its decode pass: the primary's and the
listener's threads entered the protocol concurrently (serialised only by its mutex, in whatever order the
locks fell), a decode pass stalled while the protocol rendered a reply, and session state written by one
decode thread (the peer's CFO, the call's bandwidth) raced the other's delivery. One delivery thread puts
every receive reaction in decode order on one thread. Queuing moves the delivery after the decode pass, so
everything the delivery reads off a decoder is captured with the outcome: read at delivery it would be a
later frame's (a role flip, a new frame's Doppler, a newer backstop stamp, the next MC-DPSK rung).
A descriptor's mode hop requested by the protocol now lands after the decoder has applied it on the
descriptor channel: `applyPendingConnectedOFDMMode` keeps the decoder state for a request equal to what it
runs while the group is collected (`descriptor_follow_through`), as it did for an adopted rung.

**Check:** a new outcome is captured on the decode thread with every decoder-side fact its delivery needs
(`PendingRx`) and posted; the role rules and session-state writes go in `dispatchRx`/`dispatchFrame`. Never
read a decoder's "last" accessor during a delivery. Never stop the dispatcher from a delivery
(`stopRxDispatchThread` refuses its own thread). CTest `RxEventStream` (`asyncDeliveryOnOneThread`: every
event and view on one thread, not the feeder, in decode order), `ResetFeedRace*` under TSan.

### INV-RX-HYPOTHESIS-001: every receiver hypothesis is counted in the ledger (2026-12-12)
**Rule:** a decode attempt the receiver makes beyond a frame's first reading - another CFO, rung, codeword
count, timing, reading of the same audio, or a combination with earlier copies - is a hypothesis, and it
runs inside a `HypothesisAttempt` of its family (`src/gui/modem/hypothesis_ledger.hpp`, 25 families). The
scope opens after the family's gate passed and before its first demodulation or decode, and closes with
the verdict:
- `decoded` only on the produced frame's CRC (or a decode's own CRC-valid header for a control codeword);
- `accept()` for a family whose acceptance is not a CRC (`kAcceptsWithoutCrc`: the marker timing re-slice,
  the MC-DPSK header at another rung), credited `decoded` through the
  frame's `credit_on_crc` when the frame then passes its CRC (the marker frame is judged with its group and
  not credited);
- `cancel()` when the attempt turned out to spend nothing.
An attempt that runs inside another's (the pinned descriptor inside the control peek, every hypothesis
inside a `decodeFrame` call) is in both rows. The ledger decides nothing: it is written on the decode
thread (relaxed atomics), summed over both decoders by `ModemEngine::hypothesisTotals`, logged as `[HYP]`
lines at every session end, and reported by `ultra_replay` (`hypotheses` in the JSON, a table in the text)
and summed over the corpus by `tools/replay_corpus.sh` (`hypotheses.txt`, not fingerprinted).

**Why:** a frame that failed its first reading could be tried up to ~9 more demodulations and ~40 turbo
decodes, under 26 families added one bug at a time, with no CPU budget and no measure of what each buys.
The first measurement (replay corpus, 30 bundles): three MC-DPSK rung searches spent ~12 s of decode-thread
time and saved no frame; the nearby-sync retry recovered nothing in ~2000 scratch GUI logs, though it ran
~500 times (deleted 2026-12-12 on that evidence, REMOVAL_BACKLOG R30). A budget across hypotheses
(ARCHITECTURE_PLAN Layer 5 slice 6b) is set from this ledger, and a family that never pays is deleted on its
evidence.

**Test:** CTest `StreamingConfig`: `test_hypothesis_ledger_bookkeeping` (attempt, accept, decoded, cancel,
CRC credit, unique names); the CFO-step tests require the ledger's OFDM CFO-step rows to equal the decoder's
own re-decode and adopted-step counters, failed and passed.

### INV-RX-HYPOTHESIS-002: a hypothesis is decided once per frame (2026-12-12)
**Rule:** a hypothesis that reads only the frame's own audio - another rung, another CFO, another codeword
count - gives the same answer every time it is tried on the same audio, so it is demodulated once per
frame, whatever the slice stage that reaches it. The MC-DPSK first frame keeps its decided set per frame
(`StreamingDecoder::mcDpskTriedForFrame`, keyed on the frame's stream position): the header at the held
CFO per other rung once the slice held that rung's first codeword, the compact frame at the held CFO per
other rung once the slice held that rung's frame at every codeword-count hypothesis, the CFO-step header,
the CFO-step compact frame per rung. A rung whose compact frame fits the slice at no hypothesis is not
demodulated at all (`mcdpsk_frame::decode` refuses fewer LLRs than the frame's air bits). A search that
demodulated nothing restores nothing and leaves no ledger attempt (`HypothesisAttempt::cancel`). A longer
slice re-tries only what it newly holds.

**Why:** a first frame is re-sliced up to five times as its audio arrives (the slice stages), and each
stage ran every rung search again on audio the last stage had already read: in the replay corpus the
held-CFO rung searches cost ~11 s of decode-thread time for no frame (INV-RX-HYPOTHESIS-001's ledger);
deciding each once cut that to ~3.3 s (-71 %) with every bundle decoding the same frames.

**Test:** the replay corpus (`tools/replay_corpus.sh --compare`: IDENTICAL; `hypotheses.txt`: the rung
families' attempts and time); CTest `StreamingMCDPSK` / `MCDPSKCfoStep` / `MCDPSKFrame` (the rung switch and
CFO-step decodes it must keep).

### INV-MFSK-TONE-TEMPORAL-001: the 16-FSK temporal fading term is each tone's variation about its own mean (2026-12-11)
**Rule:** `updateMfskFadingIndices` (`src/psk/multi_carrier_dpsk.cpp`) measures the temporal term on the decided
tone's power E about EACH TONE'S OWN MEAN, pooled over the tones (confident symbols, posterior >= 0.9):
- tone m's n_m cells give SS_m = sum (E - mean_m)^2; the noise's share of a cell's variance is
  v_m = `noiseVarianceOfPower(g_m, a2_m)` with a2_m = mean_m - s2 g_m;
- fade_var = sum_m [SS_m - (n_m - 1) v_m] / sum_m (n_m - 1); index 0.5 sqrt(fade_var) / a2 (frame a2);
- tones seen once drop out (no within-tone degree of freedom).
E[SS_m] = (n_m - 1) Var_m exactly, and v_m is linear in the tone's signal estimate, so the numerator has mean
zero on a non-fading channel for ANY n_m: the null does not depend on the frame's length (16-FSK CONNECT,
16-FSK, 16-FSK-F frames alike) and needs no tuned offset.

**Why:** 16-FSK sends one tone per symbol. About the frame mean, a fixed gain per tone (a receiver's IF filter, a
still multipath response) reads as time variation: 0.003 -> 0.072 behind 100-2900 Hz, 0.111 behind 300-2400 at
30 dB AWGN, and 9-10 of 10 clean CONNECTs classed fading (BUG-FADING-INDEX-IF-FILTER). A static gain cannot
make a tone's power vary in time. DBPSK's temporal term was already per carrier and is unchanged.

**Test:** CTest `StreamingMCDPSK` "fading components (16-FSK CONNECT) behind a static ripple" (y = x + 0.5 x[n-10]:
temporal 0.30 before, 0.007 now; limit 0.02).

### INV-MCDPSK-TEMPORAL-Z-001: an MC-DPSK frame's temporal fading evidence is a self-normalised lagged statistic with a design-channel reference (2026-12-11)

**Rule:** each MC-DPSK frame (DBPSK/DQPSK carriers, 16-FSK tones) publishes z and its design triple
(`getTemporalFadingZ`, `...ZDesign`, `...ZDesignSd`, `...ZDesignSkew`, `src/psk/multi_carrier_dpsk_demodulator.hpp`).
- z: each cell's power deviation d (from its group's mean, the noise level's drift removed) times its
  group's next cell at least `kZLag` = 2 symbols later; one time step's products summed over the groups;
  z = (sum + centering) / sqrt(sum of squared terms). Centering adds SS_g / (n (n - 1)) per pair (a
  group's own mean makes its deviations correlate -sigma^2 / n). ~N(0, 1) with no fading, no noise model.
- design: a parametric bootstrap of the frame's own cells through 200 fixed-seed ITU-R F.1487 Good draws
  (two equal Rayleigh paths 0.5 ms apart, Gaussian Doppler sigma 0.05 Hz, 32 sinusoids per path), cached
  per (symbol count, symbol period); mean, sd and skewness of the draws' z.
- 16-FSK (PROTOTYPE until the decoder's known-symbol seam): only confident cells (posterior >= 0.9) enter,
  so the bootstrap drops a faded cell whose signal-to-noise falls below the frame's lowest kept cell.
**Why:** the TX's peak control scales whole symbols to 0.58-0.70 on every carrier: a variance test read
z 114 at 30 dB AWGN. Lagged products cancel anything white in time (noise, QRN, clipping, the TX's
common-mode gain); a fade is smooth over seconds (Good coherence ~3 s). Lag 2: a symbol's power carries
its predecessor's transition (16-FSK repeated tones alternate +-2-3 %, adjacent pairs read z -3 at 30 dB).
A fixed threshold on z cannot class a channel (its fading reading grows with SNR and frame length); the
design triple puts every frame on one scale for `fading_cfar::classify` (INV-FADING-CFAR-001).
**Measured** (`tools/lowsnr_floor --connect`, seed bases 11 and 21, -8..30 dB, none / 300-2400 /
500-2500 Hz): AWGN z mean -0.4..+0.5, sd 0.7-1.4, 6 of 2234 frames above 3 (0.27 %); Good z vs design
means within +-0.8, standardised residual sd 1.05, skew -0.84 to -1.35. Clipped DATA (LOW_CLIP, h = 0):
16-FSK / 16-FSK-F 0 +- 1 on AWGN; DBPSK 1.38 (sd 0.06) at 15-30 dB with lowsnr's constant 0x5A payload
(a deterministic clip pattern; random payloads not yet measured). Good DATA reads FADING on every frame
from 0 dB.
**Known gaps:** a radio's ALC releasing over 100 ms - seconds reads as fading (the safe direction); the
DBPSK clip bias above; evidence on decoded frames only (the class's `above_knee` gate).
**Test:** none of its own yet (the validation is `lowsnr_floor` FIDX); the session class consumes it
when the evidence binding lands.

### INV-MCDPSK-TEMPORAL-MEASURED-001: a DBPSK carrier enters the temporal fading index only if its signal is measured (2026-12-11)
**Rule:** in `noiseBinFadingAndSnr` and `updateFadingIndices` (`src/psk/multi_carrier_dpsk.cpp`) carrier c's
signal estimate a2_c = mean(|x|^2) - noise is MEASURED iff a2_c > 3 sqrt(v0 / K) (`signalMeasured`,
`multi_carrier_dpsk_demodulator.hpp`): v0 is the noise's own power variance (`noiseVarianceOfPower(g, 0)`; s2^2
without noise bins), K the carrier's symbols. The granularity is the CARRIER:
- an unmeasured carrier drops out of the temporal pool (the mean of 0.5 sqrt(fade_var_c) / a2_c over measured
  carriers), but still counts in the frame's signal and noise sums, so the SNR is unchanged;
- only a frame with NO measured carrier reports temporal NaN (unmeasured; consumers keep their last reading).
Never floor a2_c to keep the CV finite: the CV has a pole at a2_c = 0, and a floored carrier read 11-37.

**Why:** a deep flat fade or an IF filter's skirt leaves a carrier the frame cannot tell from noise. Its CV is
then noise over noise and dominated the frame's mean (BUG-MCDPSK-TEMPORAL-WEAK-CARRIER-BLOWUP). 3 sigma is
the one-sided 0.13 % false-pass rule of the CFAR null; nothing is tuned.

**Test:** CTest `StreamingMCDPSK` "fading components (DBPSK CONNECT) with one carrier notched out" (finite,
within the AWGN limit); the pole itself reproduces only in `lowsnr_floor --connect` on ITU Good behind 300-2400 /
500-2500 Hz (20.3 / 37.1 / 11.1 before, 0.18 / 0.15 / 0.35 after).

### INV-MFSK-TONE-LLR-001: each 16-FSK tone's metric carries its own noise and signal (2026-12-09)
**Rule:** the 16-FSK soft metric reads cell (s, m) over the noise n_s g_m and against the signal A_m^2
(`estimateMfskToneLevels`, `src/psk/multi_carrier_dpsk.cpp:566`).
- g_m is the median over symbols of E / n_s on the cells tone m did not win, divided by ln 2 (relative variance
  1 / (n ln^2 2)).
- A_m^2 is M x (mean over the frame - mean over the cells it did not win), used as a shape on the frame's a2.
- Each is shrunk toward the tones' mean by its OWN estimation variance (`shrinkEachByOwnVariance`,
  beta_m = tau^2 / (tau^2 + V_m)).
- The amplitude EM (`estimateMfskToneAmplitudes`, `jointMfskSoftBits`) weighs a cell of tone m by
  c_m = A_m^2 / (n_m (2 A_m^2 + n_m)), with n_m = s2 g_m (`mfskToneWeights`). The prior is one typical cell.
- Tones alike reproduce the former metric and update exactly.
- `MfskObservation` carries `tone_g` / `tone_a2`; the DATA combiner's cuts keep them.

**Why:** one noise level and one gain for every tone made a filter-removed tone's symbol a confident decision for
the loudest passband noise tone. Behind 300-1800 Hz (6 of 16 tones removed) the 16-FSK CONNECT retry decoded 0-2 of
30 at any SNR (BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER, its 16-FSK half).

Three design points are load-bearing:
- The difference "frame mean - lost mean" matters because the tones are not orthogonal (2.84 bins apart; the
  nearest leaks -25.6 dB). A removed tone's raw mean energy is its passband neighbour's leakage, which made it win
  whenever that neighbour was sent.
- The per-tone shrinkage matters because a shared variance lifted a removed tone's precise near-zero signal to ~16 %
  of the mean (mutual information -2.8 bit).

**Measured:** `tools/lowsnr_floor`, 16-FSK CONNECT:
- through 300-1800 at 0 / 5 / 10 / 20 dB: 0 / 1 / 2 / 0 -> 28 / 28 / 27 / 22 of 30;
- through 300-1500: 0 -> 28-30;
- ITU Good through 300-1800 at 5 / 10 / 20 dB: 0 -> 25 / 28 / 20.

16-FSK-F DATA through 300-1800:
- AWGN -6..20 dB: 0 / 0 / 0 / 16 / 26 / 18 -> 17 / 17 / 21 / 28 / 27 / 25;
- ITU Good 0..20 dB: 0 / 0 / 2 / 8 -> 18 / 21 / 23 / 24.

Unfiltered floors unchanged (CHANGELOG 2026-12-09).

**Test:** `McDpskNoiseBins` case 8 (OTASim's 300-1800 Hz IF filter at 20 dB):
- LLR mutual information over 0.6, with noise added at the receiver and with the transmitter cut;
- the removed tones' SNR is under 0.1 x the passband's;
- flat AWGN at -5 / 10 dB: each tone's gain within its derived bound.

### INV-TX-LEVEL-001: every OFDM geometry leaves the modulator at the same per-symbol power
**Rule:** the modulator scales by `output_scale` x N/1024 x sqrt(59/Ncar) (Parseval with the 1/N
inverse FFT), so a symbol's average power does not depend on FFT size or carrier count; the wideband
geometry is the reference (factor 1, byte-identical).
**Why:** one scale for every geometry put narrowband data 10.5 dB under wideband in the modulator and,
after the 0.8 peak normalization, 6.7 dB under the transmitter's budget (BUG-NARROW-TX-LEVEL): ~9 dB
per narrowband rung. The level reference itself (`output_scale = 40`) is still hand-set
(BUG-TX-LEVEL-HANDSET).
**Test:** `ptx` narrowband vs wideband frame RMS (0.194 / 0.175); wideband `ptx` frame byte-identical.

### INV-MCDPSK-ORTHO-001: MC-DPSK carriers are orthogonal over a symbol
**Rule:** carrier spacing x symbol time is a whole number (>= 2 preferred) for any shipped MC-DPSK
layout. Production layouts: 8 carriers 500-2500 Hz at 1024 samples (6.1, -28.5 dB worst leakage) and
the narrowband preset (3.0, exact).
**Why:** a spacing of 1.42 symbol rates leaked -10 dB between carriers; the narrowband handshake never
decoded (BUG-NARROW-MCDPSK-CONNECT).
**Test:** `CliLoopback` (`narrow_connect`); reported SNR of a noiseless narrowband frame is ~48 dB.

### INV-MCDPSK-RATE-001: an MC-DPSK constellation change happens between bursts and only there
**Rule:** the sender changes its MC-DPSK data constellation (DBPSK <-> DQPSK) only between bursts:
on the receiver's command in a tone ACK, or one rung down before an ARQ tick that resends on timeout
(`Connection::maybeFallBackMcDpskRungOnTimeout`). Only the constellation changes; every MC-DPSK rung
shares sps, code rate and codewords per frame (`kMcDpskRungModulations`), so the ARQ geometry and
the frames already cut stay valid. The receiver never assumes the sender heard its command: a
connected burst's first frame whose first codeword fails is re-demodulated at the other
constellation before any false-lock or PING verdict (`decodeMcDpskFrameAtOtherRung`, at the control
stage already since BUG-MCDPSK-OTHER-RUNG-CONTROL-WAITS), and the
first-frame look-ahead covers one DBPSK codeword (`MCDPSKWaveform::getMinSamplesForFrame`).
**Why:** a lost ACK would otherwise leave the two ends on different constellations with no way
back. A mid-burst change would need per-codeword trial decoding (continuation frames carry no
preamble), and changing the codeword count aborts in-flight frames (`setFixedFrameCodewords`; it was
`setFixedFrameGeometry` until 2026-12-04, 7148de7c).
**Pin:** an operator-pinned data profile (forced CONNECT fields, an environment force, `ULTRA_LOCK_RATE`:
`Connection::dataProfilePinned`) moves no MC-DPSK rung - every move goes through `applyMcDpskTxModulation`, which
refuses it, as the OFDM ladder (`rateAdaptationActive`) and the waveform follow (`waveformFollowActive`) do on the
same predicate (BUG-FORCED-PROFILE-MCDPSK-RUNG-UNPINNED, CTest `WaveformFollow`
`test_forced_mcdpsk_profile_holds_its_rung`). A close retry still steps down: control, and the session is ending.
**Test:** `StreamingMCDPSK` (`TURN_REQUEST at DQPSK at a DBPSK receiver` and at a 16-FSK-F
receiver: a control frame through `decodeMcDpskFrameAtOtherRung`, disabling the retry fails it,
verified 2026-12-04; `compact DQPSK burst at a DBPSK receiver` and the reverse: a DATA burst through
the compact first frame's own rung search), `ConnectionPolicy` `test_mcdpsk_rate_controller`. (Until
2026-12-04 the retry was proven on a 3-frame v2 DATA burst; MC-DPSK DATA is compact-only now.)

### INV-MCDPSK-FRAME-001: a compact MC-DPSK DATA frame's length is fixed for the session
**Rule:** in a connected MC-DPSK session every DATA frame is ONE turbo codeword of exactly the
session's codewords x 648 air bits (`protocol/mcdpsk_frame`), at any constellation; its CRC-32C is
seeded from the direction's callsign hashes (the sender takes them from the v2 frame, the receiver
from `setMcDpskSessionAddresses`), and the receiver rebuilds the v2 DATA frame for the protocol.
MC-DPSK DATA goes on the air in NO other form (2026-12-04): the encoder refuses DATA outside a session
or larger than the compact frame (`StreamingEncoder::encodeFrameBytes`, an empty encode, so nothing is
keyed), and the receiver's v2 path decodes one-codeword control frames and the handshake only
(`decodeMCDPSKFrameImpl`). Control frames keep the v2 one-codeword frame. The v2 DATA codeword chain
and its codeword repair (DATA_REPAIR, codeword NACKs, partial RX slots) are deleted. The receiver
decodes a burst at fixed frame positions past
a failure, at most the sender's window (`mcDpskWindowSizeForTiming`), and hands the chirp search back
the first position of any trailing failures. Both ends derive that window from the rung, so every sender
rung change goes through `Connection::applyMcDpskTxModulation`, which re-derives the ARQ window and
timeouts: the TURN_REQUEST retry's step-down (R8) set the rung alone until 2026-12-06 and sent 16-FSK-F's
window of 3 at 16-FSK, whose receiver expects 1 and ACKs into the burst (BUG-MCDPSK-STEPDOWN-KEEPS-WINDOW;
test `WaveformFollow` `test_mcdpsk_turn_request_step_down_rederives_the_window`). The close retry's
step-down (R5) sends no data and keeps setting the rung alone. A control frame's step down (R5, R8, R9)
goes only to a rung whose CONTROL frame is another PHY (`mcDpskControlRungBelow`): 16-FSK-F's control
frames are 16-FSK's, so a step between them makes no request more robust and only changes the DATA frame
length behind the receiver's back (BUG-MCDPSK-CONTROL-STEP-SAME-PHY; test `LinkControlPlan`).
**Why:** a frame whose length lives in its own first codeword makes one failure lose the rest of the
burst; a fixed length lets the end-of-turn frame still arrive, so the sender gets a SACK with the hole
instead of waiting out its timeout. The window cap and the search hand-back keep the decoder from
eating the next burst, which the sender queues back to back.
A LOST FIRST frame continues the burst too (BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST, 2026-12-02): when
no rung decodes it, the v2 path (a 16-FSK control frame decodes there) fails as well, and its own data
span carried a frame (`mcDpskFirstFrameLostWithData` returns true: energy over the burst's noise,
or a proving chirp) yet read under 0 dB in-band (`mc_lost_first_frame_strong_` false: every MC-DPSK
rung decodes from <= -3 dB, so a stronger frame that failed was not a fade of ours - an OFDM frame's dual
chirp, interference; over digital silence it counts as strong), the decoder continues at the
session rung's fixed positions (`continueMcDpskCompactBurstAfterLostFirstFrame`; a dual-listen listener
only when the lock's MC-DPSK training showed, BUG-LISTENER-CONTINUES-FADED-ANCHOR, INV-DUAL-LISTEN-001;
the session rung, not the handshake profile the last pass holds) with `next_slot_proven` false, and
until a slot decodes the search would resume just past the lost frame's training
(BUG-MCDPSK-FAILED-SPAN-SKIP). Cost when the frame was not ours: the search resumes up to one window
later (latency, not loss). **A rewind is not a backlog (2026-12-06, BUG-MCDPSK-REWIND-SHED):** every
hand-back of the search into a span a failed decode held (a failed MC-DPSK decode resuming past its
training, an OFDM anchor dropped after the first stage, the continuation's failed slots) protects that
span from the search's load-shed (`SyncController::protectFromLoadShedUntilLocked`, the late-descriptor
protection): the shed caps a backlog at ~2.6 s, so before this it threw away any span held longer - the
look-ahead (10.5 s), the stages (up to 7.1 s), the continuation - with the frames the rewind was made to
find. The unit tests ran without `setRealTimeAudio`, where the shed never runs, and passed.
**Only the shed skips audio (2026-12-06, BUG-SYNC-CURSOR-ORIGIN-JUMP):** search cursor 0 is a ring
position like any other. `acquireSearchWindow` read it as "never searched" and jumped to the write head,
dropping the unsearched backlog (~2.5 s for the chirp search) whenever a 100 ms step wrapped onto the
origin of a full ring - once per 50 s for a cursor that only stepped since its reset (an idle listener).
`reset()` rewinds the cursor with `total_fed_`, so no other start state exists. Test: `SyncControllerPhase`.
One loss report per reception (`mc_first_frame_loss_reported_abs_`).
**Every rung carries the session's information block** (`infoBytesFor(codewords, session rate)`), so a
frame cut for one rung resends at any other. 16-FSK-F sends it in half the air bits, so it exists only
below a session rate of ~1/2 (R1/4, R1/3): at R1/2 and above its code rate would reach 1
(BUG-MCDPSK-FAST-RUNG-RATE-THROW, 2026-12-06). `mcdpsk_frame::carries(codewords, rate, mod)` is the one
definition: encode refuses, decode fails and the combiner skips such a geometry (the turbo codec throws
on it), and the sender never switches to it (`Connection::applyMcDpskTxModulation`). Automatic sessions
run the MC-DPSK ladder at R1/4; only a forced rate reaches this.
**Test:** `StreamingMCDPSK` (`compact burst, middle frame lost`, `compact burst, first frame lost`: the
first frame 40 dB down under channel noise, frames 2-3 decoded, one loss report), `MCDPSKFrame` (16-FSK-F
carries R1/4 and R1/3, not R1/2-R3/4; encode refuses and decode fails without a throw).

### INV-MCDPSK-TAIL-001: a burst continuation trusts a decoded frame's flags over a power test
**Rule:** a continuation never runs the in-band burst-tail test on a slot the previous frame proved: a
CRC-valid DATA frame with MORE_FRAG and without PHYSICAL_BURST_END means the sender's next frame is on
the air (the marker is stamped on the last DATA frame of every MC-DPSK turn,
`shouldStampPhysicalBurstEnd`, `Connection::physicalTurnEndWireCopy`). The test (window power against
the inter-chirp gap's noise, `inBandPowerReadsAsNoise`) decides only after a lost (compact) or partial
(v2) frame, which may have been the turn's last. State: `StreamingDecoder::mc_burst_next_slot_proven_`,
set by `startMCDPSKBurstContinuation(..., next_slot_proven)` and by each continuation frame.
**Why:** the reference is the 60 ms centre of one 100 ms gap (7.6 % spread, threshold 1.23x): a -5 dB
frame (1.32x the noise) read as noise in about one burst out of five and a static crash in the gap
ended bursts at any SNR; each false end lost the rest of the burst and cost a 25-45 s timeout
(BUG-MCDPSK-FALSE-TAIL).
**Test:** `DualListenEngine` (compact): a static crash in the gap, 3 of 3 frames. (Its v2 twin
`DualListenEngineV2GapCrash` was deleted 2026-11-29, 8fe92b8f, with `ULTRA_MCDPSK_COMPACT_FRAME=0`:
session DATA frames are always compact.)

### INV-MCDPSK-HANDSHAKE-001: handshake frames ride the control profile on both ends
**Rule:** CONNECT, CONNECT_ACK and CONNECT_NAK go out at the MC-DPSK control profile (DBPSK R1/4,
`streaming_control_profile::profileForMCDPSK`; `StreamingEncoder::encodeFrame`,
`isHandshakeNegotiationFrameBytes`, #72) whatever the session's data constellation, and a receiver
that waits for a fixed CONNECT sizes and demodulates it at that profile too, connected or not
(`StreamingDecoder::mc_handshake_profile_frame_`), restoring its own constellation afterwards.
**Why:** after a lost CONNECT_ACK the responder is already on its session constellation while the
initiator, unconnected, can only repeat the CONNECT at DBPSK; a responder demodulating the repeat at
DQPSK never replayed its CONNECT_ACK and the connection failed after ten attempts
(BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK; narrowband twin BUG-NARROW-MCDPSK-CONNECT).
**Test:** `DualListenEngine` (connected DQPSK responder decodes a repeated CONNECT).

### INV-FOLLOW-001: a waveform crossing switches the modem's waveform before its data mode
**Rule:** with waveform follow (always on since 2026-12-04, when its switch `ULTRA_WAVEFORM_FOLLOW` was deleted), a session crosses between MC-DPSK and wideband OFDM only
through `Connection::applyWaveformCrossing`, which fires the crossing callback (modem: waveform first,
then data mode and frame geometry, `ModemEngine::crossConnectedWaveform`) BEFORE the data-mode
callback; `StreamingDecoder::setMode` to a non-OFDM mode cancels a queued connected-OFDM
reconfiguration. The command is a session rung word in the tone ACK (1..12 OFDM, 13..15 MC-DPSK); the
sender crosses when it reads it, the receiver when the peer's frames arrive on the other waveform
(dual-listen, INV-DUAL-LISTEN-001; crossing by agreement was deleted 2026-12-04). The sender's
up-crossing is on probation until an ACK for OFDM data (docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md).
**Why:** the decoder applies a connected-OFDM reconfiguration later (top of `processBuffer`) while a
switch to MC-DPSK takes effect at once: a data-mode call made while the modem was still OFDM would put
the decoder back into OFDM after the switch. And a crossing applied inside the ARQ's ACK callback
would reconfigure the ARQ in the middle of its own operation.
**Corollaries:** follow rides the receiver authority (permanent since 2026-11-25): the
commands are its rung bits, read by the sender, which ends its probation on them. A down-crossing restarts the channel evidence (SNR pool, the
connection's physical measurement and the decoder's physical ring): the way back up is decided on
what the MC-DPSK spell measures, never on the channel that collapsed (BUG-FOLLOW-STALE-EVIDENCE).
The way back up reads only the burst being acknowledged: pool readings younger than this end's
previous burst verdict minus one ACK airtime, capped at the window span (`mcDpskBurstSpanMs`) - never
a fixed span, which holds earlier bursts when the sender's are shorter than its window. A fallback
spell shortens bursts on the TRANSMIT side only (`setTxInFlightCap`, `followFallbackSmallWindowMs`):
the burst length is the sender's choice and the receiver acknowledges at the burst's marked last
frame, so a receive window must never shrink with it (the two ends' spells age differently). The
pick read the same frames' physical SNR (`ConnectSnrPool::physicalMeanDb`, deleted 2026-12-11 with the
physical cap, R27: the up-crossing reads those frames' channel SNR), never the decoder's spell-wide ring. "Its frame's" is
literal, and so is its span: a DATA frame's physical SNR is its payload's (first frame and burst
continuation alike, `updateDataSpanPhysicalSNR`; a continuation has no training span), a DPSK v2 control
frame's is its training's, the span the connect pick's bound was measured on (`PhysicalSpan`,
`populateDecodeMetrics`). The training is not its data's level: a fixed carrier pattern 2.0 dB under a
DQPSK data span on the TX audio, and at in-band 2 dB a first DQPSK frame's training read ~6 dB under its
own reading and its burst's continuations (BUG-MCDPSK-PHYSICAL-TRAINING-SPAN). A frame that cannot
measure publishes nothing - never the burst's
first-frame snapshot again (BUG-MCDPSK-PHYSICAL-REPUBLISHED: one fade state read as three). A frame
whose CRC passed measures at any excess over its noise reference: the 3 dB signal-presence test
(P_rx > 2 N) keeps noise-only and failed spans out and no more; on a decoded frame it refused every
physical SNR below 0 dB, so a DQPSK burst at in-band 1-3 dB never carried one and the way back up
never started from DQPSK (BUG-PHYSICAL-SNR-PRESENCE-GATE-ON-DECODED; `populateDecodeMetrics`, pinned by
CTest `SnrSanityLevels`). A frame whose
decoder never measured a fading index carries none (NAN), never 0.0: the spell keeps the session's
measured channel class (BUG-FOLLOW-SPELL-FADING-AWGN) - the fading POOLED over the OFDM spell at the
down-crossing (`follow_spell_fading_`, shrunk by its own cluster count), never the last frame's single
reading (BUG-FOLLOW-SPELL-CLASS-ONE-FRAME: 0.21 shrunk to AWGN stranded a 5 dB session on MC-DPSK). A repeat of the ACK that
launched an up-crossing, heard while the first OFDM group is on air, is rejected in the monitor's
acceptance predicate (`isCrossingLaunchAckCopy`): a detection delivered to `onToneBurstAck` has
already disarmed the monitor, so consuming it there loses the group's real ACK.
**Test:** `WaveformFollow` (`test_waveform_follow_*`, own binary at the production defaults:
ConnectionAdaptive pins the authority off), `ConnectionPolicy` (word codec, gate, revert window),
`StreamingMCDPSK` (`runCompactBurstPhysicalPerFrame`).

---

### INV-DUAL-LISTEN-001: a listener's failures never reach the protocol; its successes switch first (2026-11-11)

**Rule:** with waveform follow (always on since 2026-12-04) the engine's second decoder (the listener, on the wideband
waveform the session is not running) delivers only frames and groups that decoded; every failure
report (MC-DPSK frame lost, anchored burst without a group, burst outcome unknown, descriptor, data
sync, PING, decode-failure diagnostics) comes from the primary alone (`installDecoderCallbacks`, each
callback testing its decoder's role when it is called, INV-DECODER-CALLBACKS-001). A listener's successful delivery is preceded by the waveform report
(`noteListenerDelivery`), so the connection crosses to that waveform and the decoders flip before the
frame is processed. Decoder threads are bound to slots (objects), never to roles. The listener runs
from the moment the session exists (`connected_`), not from handshake confirmation: a responder
confirms on the first frame it decodes from the initiator, and when the session started on a waveform
the channel cannot carry, that frame is the initiator's follow crossing, which only the listener
hears (BUG-LISTENER-WAITS-FOR-CONFIRMATION). A decoder that BECOMES the MC-DPSK listener by a flip
(the session crossed up to OFDM) is configured exactly as a new one (`configureListener`): the
down-crossing target ROBUST_MID, never the session's own MC-DPSK profile - a session that connected on
Robust (DQPSK, 4 codewords) otherwise slices every fallback burst wrong and never follows the sender
down (BUG-LISTENER-KEEPS-SESSION-PROFILE). No decoder learns a noise floor of its own:
every one reads the station's (INV-NOISE-FLOOR-001), which the carrier sense learns with signals
censored, so a listener that cannot lock the session waveform's bursts no longer takes them for noise
(BUG-PHYSICAL-REF-IDLE-FLOOR-CONTAMINATED: until 2026-12-10 a role flag kept it from learning). Every MC-DPSK decoder, primary or listener, tries a
connected compact first frame at every MC-DPSK ladder geometry (`mcDpskCompactCodewordHypotheses`:
the session's frame size first, then ROBUST_MID's and Robust's) and every constellation; a frame at
another geometry sets the burst's frame size and is reported (`setMcDpskGeometryCallback`) before
delivery, and the connection follows the peer to the down-target geometry
(`Connection::noteRxMcDpskGeometry`, an up-crossing it commanded counted as failed). A sender whose
OFDM burst went unacknowledged falls back there whatever geometry the receiver still listens at
(BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD).
**The MC-DPSK side drops an OFDM anchor at once (2026-12-06, BUG-LISTENER-LOCKS-OFDM-CHIRP):** a
connected MC-DPSK decoder's first slice after a lock runs the PING verdict's OFDM-anchor test
(INV-PING-SPECTRAL-001 item 6: an LTS pair at the training start and no MC-DPSK training,
`StreamingDecoder::connectedLockIsOfdmAnchor`); an anchor is dropped and the search resumes, instead
of staging toward a CONNECT-sized span and shedding ~4.9 s. A real MC-DPSK frame shows its training
and never runs the pair test (1e-3 on noise). **Test:** `StreamingMCDPSK`
(`runConnectedMcDpskDropsOfdmAnchor`).
**A listener keeps the 16-FSK look-ahead (2026-12-06, BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER):** with
OFDM anchors dropped before the first-frame stages, the consecutive-failure count that arms the look-ahead
(`mc_first_frame_failures_in_row_`, two in a row) counts MC-DPSK frames, on a listener as on a primary
(an anchor faded past its LTS pair still counts there); the per-role switch (`setMfskLookaheadAllowed`, off
on every listener since 2026-11-24, BUG-LISTENER-MFSK-LOOKAHEAD-BLIND) is deleted. On a listener both the
look-ahead's failure count and the lost-first-frame continuation take only an MC-DPSK lock
(`StreamingDecoder::lockIsMcDpskFrameForThisRole`; the role from `setDualListenListener`, set by
`ModemEngine::configureListener` and the flip): a lock whose MC-DPSK training did not show
(`PingGapNoise::training_visible`, judged at the first stage) is, on a decoder of the waveform the session
is NOT using, most likely an OFDM anchor faded past its LTS pair. Continuing it held the search for three
frame slots and hid the robust DISCONNECT behind it (TNC Good 5 dB s44 idle_turns,
BUG-LISTENER-CONTINUES-FADED-ANCHOR); counting them armed the 10.5 s look-ahead through a 0 dB dip (replay
wb_dip0). **No chirp hint from a walked-back span:** a listener lock older than its search's load-shed
horizon (`SyncController::search_backlog_cap_samples_`) - one found while the search walks audio a decode
held - sends no hint; the OFDM decoder rebuilt a faded group from one 4.4 s late (replay wb_dip0,
BUG-HINT-FROM-REWIND). Its premise - a sender leaving OFDM lands on 16-FSK-F, never on 16-FSK - fails after a turn
change: a station that crossed up to OFDM as the sender hears its peer's MC-DPSK frames on its listener,
and a peer whose TURN_REQUEST retry stepped down (16-FSK-F -> 16-FSK) sends its data there; the listener
cut every 16-FSK frame at the 16-FSK-F span (TNC AWGN 3 dB s44 pingpong: 9 copies, none decoded,
240 s timeout). **Test:** `StreamingMCDPSK`, every listener case in real time and in the listener role
(`16-FSK bursts at a 16FSK-F receiver`: the listener's ROBUST_MID rung decodes the third 16-FSK burst; the
DISCONNECT behind two and four OFDM frames decodes with every OFDM lock dropped as an anchor; behind one,
or three 1 s apart, OFDM frames faded past their chirp it decodes within 4 s of its end).
**Why:** the MC-DPSK chirp and the OFDM anchor chirp are identical, so each decoder locks on the
other's bursts and fails them: an OFDM listener would fire the anchored-burst backstop ACK on every
MC-DPSK frame, an MC-DPSK listener would feed the constellation controller a loss per OFDM anchor.
A frame processed before the switch would land in the wrong ARQ geometry and ACK semantics.
**Test:** `DualListenEngine` (both frames delivered, each after its report, receiver already on its
waveform; the control without dual-listen misses the MC-DPSK frame; a Robust session hears the
ROBUST_MID fallback after following the sender up, and without having seen the OFDM burst),
`WaveformFollow` (`test_receiver_follows_the_peer_to_the_fallback_geometry`) and its dual-listen
cases (receiver commands but does not switch; a repeat ACK carries the same command; it follows what
arrives; a missed up-crossing backs off).

---

## Modulation Invariants

### INV-MOD-001: DQPSK Uses Previous Symbol as Reference

**Rule:** Differential QPSK encodes data as phase CHANGE from previous symbol, not absolute phase.

**Decode:** `data = current_phase - previous_phase`

**Why this is robust:** Immune to constant phase offset from channel. Only needs phase to be stable between adjacent symbols.

---

### INV-MOD-002: Pilot Symbols Required for Coherent Modulation

**Rule:** Coherent modes (QPSK, 16QAM, 32QAM) REQUIRE pilot symbols for channel estimation. Differential modes (DQPSK, D8PSK) do NOT.

**OFDM_COX:** removed (enum `0x00` reserved; its Schmidl-Cox code was deleted 2026-12-04, R3).
**OFDM_CHIRP / OFDM_NARROW:** coherent only, always with pilots: the differential OFDM demod was
deleted 2026-05-31 (A3), and a forced DQPSK/D8PSK profile runs as QPSK (`ofdmCarriedModulation`,
`include/ultra/ofdm_link_adaptation.hpp`, 2026-12-05).
**MC-DPSK:** differential DBPSK / DQPSK, or non-coherent 16-FSK (`Modulation::MFSK16`); no pilots.

---

## Summary Checklist

Before submitting code changes, verify:

- [ ] CFO from chirp is not overwritten by training estimation
- [ ] `setFrequencyOffset()` called before `process()`
- [ ] CFO simulation uses Hilbert transform (if applicable)
- [ ] Complex correlation used for chirp detection
- [ ] `start_sample` points to training start
- [ ] `reset()` clears CFO state
- [ ] Thread-shared variables are protected
- [ ] SNR calculated from active samples only
- [ ] All tests pass with CFO = 0 AND CFO = ±30 Hz
