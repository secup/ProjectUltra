# Fixed Bugs

The fixed and closed entries of `docs/KNOWN_BUGS.md`, newest at the top (split out 2026-12-06 so the
open list reads in one pass). A bug fixed or closed moves here from `KNOWN_BUGS.md` with its evidence.

### BUG-DESC-RECOVERED-PUBLISHED-AS-FRAME (fixed 2026-12-12; found by the CFO change's frame-level A/B) — a descriptor decoded after its peek failed was published, not consumed
**Symptom:** measure_ack_fer `desc_light` at AWGN 3 dB, +3 Hz: fewer descriptors consumed once the escalated
demodulation ran at the link's CFO (26 -> 22 of 60).
**Cause:** only the control-first peek consumed a BURST_HEADER; the full-length decode's 1-CW salvage, the
1-CW re-demodulation and the CFO-step retry published one as a frame, which the protocol drops.
**Fix:** `consumeRecoveredBurstDescriptor` -> `consumeBurstDescriptor` (INV-DESC-CONSUME-001).
**Evidence:** 22 -> 42 / 23 -> 48 of 60 descriptors (certified / uncertified prior), no run worse.

### BUG-CFO-INGEST-CLAMP (fixed 2026-12-12; ARCHITECTURE_PLAN B5) — a frame's CFO reading was clamped to 2 Hz under four different rules
**Symptom:** an uncertified prior 4 Hz off left the tracker at prior + 2 after a frame that decoded at the
full LTS correction; the next frame started 2 Hz off (AWGN 3 dB, +3 Hz: 12 of 60 data frames decoded).
**Cause:** the data-frame feedback clamped each update to 2 Hz while the LTS stage may correct up to the
4.8 Hz phantom bound; control-first, lone, head/late-join and member frames each fed the tracker by a
different rule (slope or not, clamp or not, certify or not).
**Fix:** one reading per frame (`frame_cfo::read`), stored absolute, certified by one criterion;
INV-CFO-FRAME-001, CHANGELOG 2026-12-12.
**Evidence:** measure_ack_fer 288 runs per arm: data frames 2519 -> 2582 / 2532 -> 2583 of 2640, AWGN 3 dB
+3 Hz 12 -> 54 of 60; GUI gate 32/32 PASS both arms, -0.2 % time.

### BUG-CFO-STEP-COARSE-READING-ADOPTED (fixed 2026-12-12; found by the Linux CI of the low-crest LTS) — a CRC-proven CFO step was taken at the coarse LTS reading
**Symptom:** `StreamingConfig` failed on Linux only: a lone QPSK R1/4 frame at AWGN 3 dB, received at a
certified 5.3 Hz on a 7.3 Hz link, proved a CFO step that left the session more than 0.5 Hz off the link.
**Cause:** the step hypothesis (INV-CFO-007) was the LTS pair's step whenever the pair read one (sigma
~1.3 Hz at 3 dB); the frame's pilot slope (+-0.05 Hz) was asked only without a pair step. The frame
decodes through ~2 Hz of error, so it decoded at the pair's 8.8-9.1 Hz too, and that became the
session's CFO (macOS, 40 channel seeds: 5 adoptions off the link, all at the pair's reading). The
slope itself slipped by 2 pi on faded frames with a large error (500 Hz Good 10, 4 Hz: +1.1 / +2.7 Hz
read), its sigma not showing it.
**Fix:** `cfo_step::finest` (`src/ofdm/cfo_step_hypothesis.hpp`): every OFDM site's hypothesis is the
finer reading that agrees with the other; `cpe_cfo::fromTrajectory` refuses a slope whose unwrap may
have slipped (`kMaxExpectedSlips`). INV-CFO-007, CHANGELOG 2026-12-12.
**Evidence:** measure_ack_fer 576 runs: adopted-step error 0.203 -> 0.073 Hz mean, > 0.5 Hz off
359 -> 59; decoded 2515 -> 2519 data frames, descriptors and burst frames equal. 40-seed sweep: 5 -> 0
off-link adoptions. GUI gate, 15 paired cases with +-2/4 Hz steps and no-step controls: 15/15 PASS,
equal time (one 500 Hz Good case 110 -> 87 s).

### BUG-OFDM-LTS-RUNG-HEADROOM (fixed 2026-12-12; found by win dev through the fading index) — every rung clipped the OFDM LTS differently
**Cause:** the LTS (a Zadoff-Chu sequence with the BPSK pilots on the pilot carriers) had a 7.7 dB crest
wideband, 5.1 dB at 500 Hz, and peak control clipped it at each rung's headroom: the receiver's channel
reference changed shape with the rung (SDR 11.7 dB at h = 0 to 25.5 dB at h = 6), the fading index's z
moved with the rung on AWGN 20 dB, and at 500 Hz the clipped LTS still set the burst's peak on 3 of 8 bursts.
**Fix:** one designed unit-modulus cell on every carrier, pilots included (1.3 dB per symbol body,
INV-OFDM-LTS-CREST-001), and the LTS pair left unclipped at the clipped data's Bussgang gain
(INV-TX-LTS-UNCLIPPED-001): the same reference at every rung, its peak 0.9-4.6 dB under the data's.
Wire break for OFDM. CTest `LtsCrest`; the SNR scale's LTS levels re-measured (`SnrTruthOfdm`).

### BUG-CHIRP-PHANTOM-BOUND-LOBE (fixed 2026-12-12; ARCHITECTURE_PLAN Layer 2 slice 5, found by reading) — the 500 Hz chirp tracker's multipath phantom bound was 30-40 % tight
**Cause:** both phantom bounds (the tracker's tau / (2 kappa), the LTS prior's CP / (2 kappa)) took the
correlation peak to move by the delay alone; overlapping main lobes put it up to ~0.6 lobe outside the
paths, and the 500 Hz chirps' lobe is as wide as the 2 ms design delay. The production detector reads
1.375 Hz phantoms on the 500 Hz OFDM chirp (bound 1.0) and 0.677 Hz on the MC-DPSK one (bound 0.5).
**Fix:** one function, `sync::chirpPhantomBoundHz`, from the template's autocorrelation; each consumer
states its delay (INV-CFO-PHANTOM-001). CTest `ChirpPhantom`.

### BUG-RX-SINK-SHUTDOWN-UAF (fixed 2026-12-12; Layer 5 audit, found by reading) — a station quitting while its receiver delivered a frame ran the delivery on freed objects
**Cause:** the GUI and the TNC declare the modem before StationCore (and the GUI before its ProtocolEngine),
so those die first while the modem's receive threads - stopped only in `~ModemEngine` - keep calling
StationCore's hooks and the protocol.
**Fix:** `~StationCore` calls `ModemEngine::stopReceiving()` first (INV-RX-SHUTDOWN-001); CTest
`StationShutdown`.

### BUG-NARROW-CHIRP-LEAD-WIDEBAND (fixed 2026-12-12; ARCHITECTURE_PLAN B3, found by reading) — a 500 Hz chirp search looked back only as far as the wideband chirp needs
**Symptom (from the geometry):** a full-anchored 500 Hz group starting at the post-frame search floor loses
its up-chirp peak at a dial offset above ~+21 Hz (the 500 Hz acquisition range is ±50 Hz).
**Cause:** the search lead was a constant, the wideband chirp's κ × 100 Hz = 1000 samples; the 500 Hz
OFDM chirp's κ is 48 samples/Hz (2400 samples at +50 Hz).
**Fix:** the lead is the synced chirp's κ × its acquisition range (`sync::chirpCfoPeakLeadSamples`,
INV-CHIRP-003); CTest `SyncControllerPhase`.

### BUG-OFDM-HARQ-NEVER-COMBINES (fixed 2026-12-12; found by the Layer 5 hypothesis inventory) — no compact OFDM DATA frame was ever chase-combined
**Symptom:** 0 "Turbo HARQ ... recovered" lines in ~3000 GUI logs since the compact layout (2026-11-12), 0
HarqChase decodes in the replay corpus; a unit test at Es/N0 -3 dB (one copy never decodes, two do): a
frame sent as member 2 of 8 and resent alone combined 0 times in 6.
**Cause:** the chase buffer keyed a failed frame on the header its failed decode read. Below one copy's
threshold that header almost never passes its CRC (no key), and a resend's header differs anyway: the
compact header carries the frame's position in its turn and the end-of-turn flag, and the turbo codeword
covers it, so two transmissions of one frame are two codewords under two header CRCs.
**Fix:** failed compact OFDM frames go to the content-matched combiner MC-DPSK already used (generalized
as `DataFrameCombiner`), each copy placed by the slot the receiver sliced it from (`positionFlipPattern`,
exact: the code is affine); a reception is identified by its stream place. INV-OFDM-HARQ-001; CTest
`OfdmCompactFrame` 6/6 delivered.

### BUG-RUNG-TRIAL-CFO-WALK-KEPT (fixed 2026-12-12; found by the Layer 5 hypothesis inventory) — a frame that failed at both rungs of a rung trial kept its CFO walk
**Symptom:** CTest `StreamingConfig` (new case): the receiver holds 9.7 Hz (uncertified) on a 7.3 Hz link,
and its last ACK commanded QPSK R1/2 cw8 (pilot grid sp8) that the sender did not obey. A lone QPSK R1/4
cw4 frame (sp5) whose second data half is another frame's fails at the commanded rung and at the rung in
use; the tracker ended at 7.7 Hz. Without the commanded rung the same frame leaves 9.7 Hz.
**Cause:** `decodeCurrentFrame` noted the frame's walk start only when it fed the pilots itself, and a rung
trial on another pilot grid holds that feedback (`rungTrialHoldsCfoFeedback`). The fallback to the rung in
use then fed its pilots (`fallBackFromRungTrial`) with no snapshot, and `undoFailedFrameCfoWalk` found none
for the frame. A same-grid fallback fed the same frame's pilots a second time, on top of the first.
Reachable whenever a receiver's commanded switch is in doubt (a lost descriptor, or an ACK the sender
missed) and a frame fails: the failed frame's walk became the next frame's prior, which is what
BUG-FAILED-FRAME-CFO-LATCH fixed on the plain path.
**Fix:** the snapshot is taken for every OFDM frame, and a later demodulation of the same frame replaces
the earlier pilot reading instead of adding to it (`refeedFramePilotCfo`: the rung trial's fallback and
the monitor ladder's rung). CHANGELOG 2026-12-12.

### BUG-MCDPSK-SILENCE-CONFIDENT-LLR (fixed 2026-12-12) — MC-DPSK read its own key-down's silence as confident bits
**Symptom:** a DBPSK/DQPSK/16-FSK frame whose end fell under the station's own key-down (a keyed receiver is
fed zeros since 2026-12-10) failed: 15 % silent tail 0/40 decodes on DBPSK and DQPSK, 25/40 on 16-FSK at
-8 dB. **Cause:** the demodulators output |LLR| 20 (the clip) with random signs over digital silence, and
16-FSK's frame noise median read the zeros. **Fix:** INV-RX-SILENCE-001: silent symbols are erasures, a
trailing silent run is cut before the statistics, DPSK erases a symbol whose reference was silent, the
16-FSK observation marks silent symbols for joint combining. 40/40. CTest `McDpskDigitalSilence`.
CHANGELOG 2026-12-12.

### BUG-CALLSIGN-HASH-TOUPPER-UB (fixed 2026-12-12) — a callsign byte above 0x7F reached std::toupper as a negative char
**Symptom:** none seen (latent; found reading Layer 4). **Cause:** `hashCallsign` (`src/wire/callsign.cpp`)
called `std::toupper(char)`; a signed char above 0x7F is outside its domain (undefined; MSVC debug CRT
asserts). **Fix:** cast to `unsigned char` (as `parseCallsign` does); ASCII hashes unchanged. CTest
`Protocol` (`test_callsign_hash`). CHANGELOG 2026-12-12.

### BUG-COMPACT-REBUILD-SHORT-INFO (fixed 2026-12-12) — the compact OFDM rebuild read past a short block
**Symptom:** none seen (latent: both callers pass a block whose header was bounded by the frame capacity).
**Cause:** `ofdm_frame::rebuildFrame` read `info.begin() + 8` unchecked and wrote the header's length as
`payload_len` over a payload clamped to the block. **Fix:** returns `std::optional<Bytes>`, nullopt
unless the block holds header + payload; callers drop such a frame. CTest `OfdmCompactFrame`
(`testRebuildRefusesShortInfo`). CHANGELOG 2026-12-12.

### BUG-OFDM-RX-MIRROR-IMAGE (fixed 2026-12-12) — at any CFO the OFDM receiver leaked its input's mirror image into every carrier
**Symptom:** wideband frame EVM on a 50 dB AWGN channel 45 dB at 0 Hz, 27 at 7 Hz (the gate's dial is
7.3 Hz), 25 at 12 Hz; per-carrier readings sloped from the lowest carrier (21 dB at 7 Hz, 18 at 12) to
the top (33 / 31); periodic in the CFO (worst at 11.7 + 23.44 n Hz, clean at 23.44 n). 500 Hz:
52.9 -> 41.5 / 40.0 / 39.1 dB at 3 / 4 / 5 Hz. Measured with the real StreamingEncoder/Decoder, the
transmitter synthesized at 1500 + D Hz (no channel-model shift) and the receiver holding the CFO
(its applied CFO exact, the LTS residual <= 0.06 Hz: not a CFO-estimate error).
**Root cause:** `toBaseband` mixes the REAL input down by center + CFO and `extractSymbol` FFTs it with
nothing removing the negative-frequency half: `b = (v + conj(v) p^2) / 2`. The image sits
2 x (center + CFO) below the band; at 0 Hz on bins orthogonal to the carriers, at any other CFO off
the grid by 2 CFO / bin spacing, its Dirichlet tails leaking 1/d into every carrier (6 bins to the
lowest wideband carrier, 108 at 500 Hz). A pure-Python model of that mix predicted 19 / 29 / 32 dB at
7.3 Hz. Every real QSO has a dial offset: the dense rungs ran on a receiver capped near 27 dB.
**Fix:** `extractSymbol` -> `cancelMirrorImage`: the image in carrier bin m is
`p_s^2 Sum_q conj(V[q]/2) K(-q - m - nu)`, a known function of the carriers' own values, so
`C = G B - p_s^2 (G K) conj(B)`, `G = (I - K conj(K))^-1`, per CFO value; exact to rounding (an
iteration gains only ~9 dB a pass, measured: the leaks add coherently). INV-OFDM-MIRROR-001.
**Verified:** CTest `OFDMMirrorImage`: wideband 7 / 12 Hz 45.2 / 44.9 dB EVM (45.2 at 0 Hz), lowest
carriers 45.8 / 45.4; 500 Hz 3 / 5 Hz 52.9 / 52.0 (52.9). The paired GUI A/B and the replay corpus:
see the CHANGELOG entry.

### BUG-TONE-CONNECT-ACK-COLLISION-FALSE-ACCEPT (fixed 2026-12-11) — a call collision accepted a tone CONNECT_ACK nobody sent
**Symptom:** TNC `simultaneous` (both stations call each other; AWGN 10 dB, seed 42): BRAVO's monitor
accepted a tone CONNECT_ACK (`normalized_peak 0.048 min_conf 0.000 hamming_corrected 2 cfo -25 Hz`,
word OFDM_NARROW DBPSK R1/4 -20 dB); ALPHA never connected (300 s). Intermittent in CTest
`TncScenarioListen`. **Cause:** the demapper broke an all-zero tie to tone 0, and a keyed station's
receive is exactly zero since the radio path (2026-12-10): BRAVO keyed its CONNECT while it waited, a
Costas match on the tail of ALPHA's 16-FSK CONNECT ran the payload into BRAVO's blanked receive, and
the silent symbols decided tone 0 with no evidence; Hamming(15,11) decodes any word, so only the CRC-12
stood against a 24 s window's hypotheses. Of 41,906 accepts in the logs only this one had min_conf < 1.
**Fix:** a symbol of digital silence is an erasure (INV-TONE-ACK-009); the CONNECT_ACK word's fields
must agree with its waveform (`connectAckProfileConsistent`, 4.0 check bits, was 1.2; the responder uses
the same unpack to choose tone or frame). CHANGELOG 2026-12-11.

### BUG-FOLLOW-ENTRY-TWO-SCALES (fixed 2026-12-11, f8b31018) — the connect pick and the waveform follow judged OFDM on two scales
**Was:** the entry pick judged OFDM on the CONNECT's DBPSK control reading against 0.5 / 2.0 dB; the
follow (`Connection::sessionLadderPick`) judged DBPSK DATA readings (~2.9 dB higher,
`mcDpskDbpskDataOverControlReadingDb`) against floors of its own (2.5 / 5 dB, `ofdmFollowFloorShiftDb`).
**Fixed by** one channel SNR (slice 3b, f8b31018; the offset zoo deleted by R27, 942143e2):
`sessionLadderPick` reads the acknowledged burst's frames from `channel_snr_pool_` and picks with
`selectLadderRungOnChannel`, the entry's own function, against the one floor table
(`kOfdmChannelFloorAwgnDb` / `kOfdmChannelFloorFadingDb` 0.5, `kOfdmChannelFloorModerateDb` 11.5, on the
dial; measured as forced-OFDM against forced-MC-DPSK races, 2026-12-11). `ofdmFollowFloorShiftDb` no
longer exists; `snr_scale::mcDpskDbpskDataOverControlReadingDb` is read only by CTest
SnrReadingCalibration. The fix's measurement ("the follow's own crossover") is moot: both decisions read
the scale the floors were measured on. Closed in the post-batch-3 triage (found by mac dev's audit).

### BUG-GATE-PARALLEL-STOP (fixed 2026-12-11) — on Windows, a finishing gate run killed every other run's stations
**Cause:** `gui_qso_scenario.sh` `stop_bin_processes` matched Windows processes on the executable's path
alone (Git Bash has no pkill that sees them), so the cleanup of one run stopped the `ultra_gui` stations of
every run started from the same build. **Effect:** of two runs in parallel, the second to finish lost
both stations mid-transfer when the first ended: `RESULT=FAIL`, `REASON=process_exit_before_pass`,
`FILE_CRC_OK_COUNT=0`, both station logs ending on `OPERATOR_EVENT_STATS reason=shutdown` at the moment
the other run finished (2026-12-11, good 15 dB and moderate 20 dB seed 2, each a few seconds after seed
1 passed; awgn 15 survived because both seeds finished in the same second). A/Bs whose arms ran from
different builds were not affected. **Fix:** the match also requires this run's `OUT/` in the process's
command line (every station's `--log-file` and the server's `--captures-root` are under it); the trailing
slash keeps run `s1` from matching `s10`. **Not fixed:** the macOS/Linux branch (`pkill -f "$BIN/<name>"`)
has the same reach; it is only exposed by parallel runs from one build.

### BUG-DECODE-FAIL-BRANCH-DEAD (fixed 2026-12-11) — the engine's failed-frame branch never ran
**Found by:** Layer 5 slice 5a (INV-RX-EVENT-001), when its `FrameFailed` event was hung on it. **Cause:** the
session decoders' frame callback (`installDecoderCallbacks`, `modem_dual_listen.cpp`) had a failure branch
(`!result.success && codewords_failed > 0`: the `decode.fail` journal line), but `StreamingDecoder` calls its
frame callback only for decoded frames (`streaming_ofdm_decode.cpp` `if (result.success && frame_callback_)`,
and every other call site). **Effect:** diagnostics only - no `decode.fail` line ever reached a field
report, and nothing downstream could see a present frame that failed (the fading class decision pooled
survivors). **Fix:** `StreamingDecoder::setFrameFailedCallback`, fired on the decoder's own presence proof;
the engine journals and emits `FrameFailed` from it. **Verified:** CTest `RxEventStream`.

### BUG-OFDM-Z-PROFILE-VARIANCE (fixed 2026-12-11) — an OFDM frame's temporal z was over-dispersed on a short session
**Symptom.** GUI AWGN 10/15 dB, 6 runs, 100 OFDM frames: z mean 0.49, sd 1.61, 8 frames above 3 (the
null N(0, 1) expects ~0.13); AWGN 10 dB seed 6 read FADING on 13 of 20 window looks of the session
channel class (INV-FADING-VERDICT-001). Good 8/15 and Moderate 20 read far outside it (median 5-92).
**Cause.** `fading_index::frameReading` weights carrier k by 1/S_k, S_k the static profile's mean over
K decorrelated frames, and its variance counted the frame's own noise only. The profile's estimation
noise (~1/K) perturbs every weight independently between carriers: no bias in C1, but variance the
reading did not report. Offline, production ModemEngine (12 sessions x 20 burst members, 12 dB, CFO 7.3
Hz, clipped): sd 1.65 with 0-3 frames in the profile, 1.14 at 12-15 frames. Every GUI session is short.
**Fix.** The reading's per-carrier variance adds (m S_k)^2 Var(S_k) / S_k^2: Var(S_k) = sum Var(q) / K^2
accumulated beside the profile (`SessionIndex` `var_sum_`, `Pending::qv`), the carrier's signal power
from the profile (m S_k = m / w_k; the observed P_k, which carries the noise, over-corrected ~7x at 0 dB).
First order in S's relative error; the second order over-corrected (the plug-in divides by the observed
S_k, which the below-noise exclusion biases high). **Proof.** CTest FadingIndex A7 (flat channel, K =
1/2/3/8 profile frames, 0/5/10/20 dB per carrier, with and without a static response, 600 draws each):
sd < 1.45 and at most 3 % above 3 in every cell over 12 seeds (was up to 2.59 and 41 of 600; 19 of 32
cells fail without the term); the full null (sd 0.91-1.10) at >= 10 dB per carrier with >= 3 profile
frames and at 20 dB; conservative (sd 0.63-0.83) at <= 5 dB with a short profile; a residual excess with
a 1-2 frame profile at 10 dB (sd up to 1.31, 13 of 600 above 3), not the ratio's second-order term (it
overcorrects). Platform-independent draws (Box-Muller on mt19937). GUI A/B against main + the gate fix (AWGN 10/15, Good 5/10/15, Moderate 20 dB, seeds 1-3, 8 KB, 7.3 Hz; 36 runs, all PASS): time per case summed over seeds, base / fix: AWGN 10 179 / 176 s, AWGN 15 154 / 154, Good 5 394 / 373, Good 10 263 / 265, Good 15 209 / 201, Moderate 20 163 / 163 (no throughput regression). AWGN OFDM z: mean 0.48 sd 1.64, 8 of 105 above 3 -> mean -0.01 sd 1.24, 1 of 104; the session class's window looks reading FADING on AWGN 26 of 105 -> 0 of 104; Good / Moderate still FADING on every window from the first frame (Good 5 seed 1: 61 of 64 looks, was 69 of 69).
**Unchanged:** the single-frame index `frameIndex(powers)` (no profile): the demodulator's own index
(Wiener prior side), `OFDMDemodulator::getFadingIndex`, the frequency term. **Changed:** the profiled
reading (each frame's FadingEvidence index / temporal / z) and the published session index: its pool
weights and resolution test carry the larger early variance (published a little later in a session),
and its mean-subtraction bias term carries the profile's variance (+v / (n m^2), n = 59 carriers).

### BUG-GUI-FKEYS-KEY-TX (fixed 2026-12-11) — F1-F3 keyed the transmitter in any build, mid-session included
**Found by:** mac dev's Layer 9 audit. **Cause:** `App::render` acted on F1/F2/F3/F7 unconditionally;
F1-F3 queue test audio outside the protocol (no carrier sense), F2/F3 leave the encoder on DQPSK, F7
blocks the RX-feeding render loop on a file read. **Fix:** the keys need `-sim`, DISCONNECTED, nothing
keyed and no text input (`src/gui/app.cpp`, render). See CHANGELOG 2026-12-11.

### BUG-PEER-CFO-FROM-STRANGER-FRAME (fixed 2026-12-11) — a stranger's frame set this station's peer CFO and handshake state
**Found by:** the Layer 5 audit (ARCHITECTURE_PLAN H8). **Cause:** the session decoders' frame callback
(`modem_dual_listen.cpp`) saved every decoded frame's CFO as the peer's (`peer_cfo_hz_`) BEFORE
`deliverFrame`'s address filter, and every handshake frame set the call's bandwidth, the peer's handshake
framing (M-FSK / fast) and, for a CONNECT_ACK / CONNECT_NAK, reset this station's CONNECT retry count. A
stranger's frame - a CONNECT between two other stations on the frequency, a third station calling this
one mid-session - did all of it. **Effect (busy band only):** the session's CFO reference, which seeds the
dual-listen listener at every waveform crossing (`configureListener`) and the session decoders at
`setConnected`, took the stranger's dial offset; a stranger's CONNECT_ACK reset the caller's retry ladder.
The two-station gate cannot show it (every frame there is the peer's).
**Fix:** `ModemEngine::framePeerEvidence` (`modem_rx_decode.cpp`): a frame speaks for the peer when it is
addressed to this station (not a broadcast) and, in a session, sent by the session's peer
(`mcdpsk_peer_hash_`, now atomic: written by the CONNECTED action, read on the decode threads); a compact
frame carries the session pair's CRC; no local callsign = every frame (as `deliverFrame`). The callback
gates the peer CFO and the handshake block on it. **Verified:** CTest `DualListenEngine`: BRAVO hears a
stranger's CONNECT (CHARLY -> DELTA, 3.0 Hz, decoded) then ALPHA's CONNECT to it (7.3 Hz): the peer CFO
stays unmeasured after the stranger's frame and is 7.30 Hz at the caller's (the red-before run was not
made: the old code is not rebuilt with new tests here). Targeted ctest 72/72; GUI smoke (two stations:
identity by construction) in the CHANGELOG.

### BUG-DECODER-CALLBACK-REWIRE-RACE (fixed 2026-12-11, found the same day; Layer 5 audit hazard H1) — P3: the decoders' callbacks are reassigned while their decode threads call them
**Found by:** the Layer 5 receiver audit (ARCHITECTURE_PLAN B6, hazard H1), by reading.
**Cause:** `ModemEngine::wireDecoderRoleCallbacks()` re-set nine `std::function` callbacks on every decoder
slot; it ran from each of the eight protocol callback setters and from `updateDualListen` when the first
wideband session created the dual-listen listener - beside a primary whose decode thread had been running
since the first fed audio, on whatever thread entered the session (decode, feeding for a tone CONNECT_ACK,
protocol tick). The engine members the decoders' lambdas call (raw data, burst group, data sync, status,
decode observer, rx waveform observed / frame waveform, close-grace gate, the eight role targets) were plain
`std::function`s their setters wrote on the caller's thread. A `std::function` assigned while another thread
calls it is a data race: the call can read a torn target and crash.
**Effect:** none observed (no crash attributed to it). Every station's first wideband session took the
listener-creation path (a race when the session was entered off the primary's decode thread: a tone
CONNECT_ACK on the feeding thread, the protocol tick), and any setter called after the audio started (a tool,
a test, a re-bind) took the other.
**FIXED 2026-12-11** (Layer 5 slice 4, INV-DECODER-CALLBACKS-001): each decoder's callbacks are installed once,
by `makeRxDecoder` -> `installDecoderCallbacks`, before its thread runs, and never reassigned; the role is read
at call time (`isPrimary`, as before) and each engine target is a `CallbackSlot` (an immutable
`std::function` behind a `shared_ptr`, published and copied under a leaf mutex, called outside it).
**Evidence:** CTest `ResetFeedRaceCallbacks` under ThreadSanitizer: 11 races on the base (decoder member written by `wireDecoderRoleCallbacks` vs read on the listener thread; engine members and protocol targets written vs called on the decode threads), 0 on the fix in 3 runs (plus the `listener` and `toneack` arms). Replay corpus IDENTICAL;
ctest 251/251.

### BUG-IDLE-RECEIVER-CONNECT-NO-FADING (fixed 2026-12-11) — P3: a CONNECT heard by the close-grace idle receiver reaches the protocol without its fading reading
**Found by:** the TNC `reconnect` scenario (`tools/tnc_scenario.py --scenario reconnect --channel good --snr-db 10`,
seeds 1-2, both e9484c17 and main cd63eb65). Session 2's CONNECT, 3 s after the first session's DISCONNECT, is
decoded by the idle receiver (`[BRAVO/idle] MC-DPSK fixed CONNECT decode SUCCESS`, `temporal fading 0.129` in its
own demodulator), then fed as `SNR feed: CONNECT ... 4.2 dB ... fading=nan`.
**Cause:** the binding takes the fading from `ModemEngine::getFadingIndex()` / `hasFadingIndex()`, which read
`streaming_decoder_` (the session decoder, reset by the disconnect, `StreamingDecoder: Mode=MC-DPSK
(disconnected), reset`). `deliverIdleReceiverFrame` (modem_dual_listen.cpp) delivers the idle decoder's frame,
but that decoder's reading never reaches the binding. The half-open path delivers through the same function.
**Effect:** the responder's entry pick has no fading reading in the pool and falls back to `fading_index_`:
- on main, the previous session's 0.38: CONNECT_ACK `peer_fading=0.20` (the shrunk entry value), the right
  channel by luck;
- since BUG-FADING-READING-LEAKS-ACROSS-SESSIONS was fixed, the 0.0 default, the same as a fresh station's
  first session: classed AWGN, CONNECT_ACK `peer_fading=0.00`. Both runs picked QPSK R1/4 at 10 dB; the class
  matters for the entry column / R2/3 cap from ~12 dB.

**UPDATE 2026-12-11 (protocol half done):** an entry pick without a reading is now "unmeasured": it is
classed fading and the CONNECT_ACK byte says unknown (CHANGELOG 2026-12-11). Open for the receiver half.
**Fix (receiver side, Layer 5):** the frame's own reading travels with the frame (`DecodeResult` / `SnrReading`,
as the SNR already does, INV-SNR-READING-001), not from the session decoder's atomics. Also, an entry pick with no
fading reading should be "unmeasured", not AWGN, and so should the CONNECT_ACK's fading byte.

**FIXED 2026-12-11 (receiver half; the protocol half landed the same day):** the frame's fading reading
travels with the frame. `SnrReading::fading_index` is the fading index of the decoder that decoded it, as
that decoder held it at the hand-off: `ModemEngine::deliverFrame(result, source)` stamps it
(`modem_rx_decode.cpp`); the session decoders' callback names its decoder, `deliverIdleReceiverFrame`
names the idle receiver (`modem_dual_listen.cpp`). The binding feeds `reading.fading_index`, never
`modem.getFadingIndex()` (the primary's, displays only); a delivered burst group feeds its deliverer's
(`ModemEngine::getGroupFadingIndex`, `groupDecoder()`). The journal's `frame.rx` carries `fading`.
**Verified:** CTest `CloseGraceCall` gains a check per case that the grace caller's CONNECT reaches the
protocol with a measured fading reading: red 3/3 before the fix (NaN), green after. INV-SNR-READING-001.

### BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION (fixed 2026-12-11) — the light-LTS acceptance rule was keyed on "QPSK or BPSK"
**Found by:** the 2026-12-04 audit (open since, P3); docs/ARCHITECTURE_PLAN.md B9. **Cause:** the decoder
passed `is_coherent = (modulation == QPSK || BPSK)` to `signal_policy::lightSyncThresholds` (written
2026-02, when every other OFDM rung was differential). The OFDM band has been coherent-only since
2026-12-05, so 8PSK-64QAM took the differential rung's arms: in the warm cadence window a floor of 0.52
narrowed by sqrt(window ratio) to 0.25 (500 Hz: 0.24), under the window's noise ceiling (the noise law:
0.44 wideband, 0.66 at 500 Hz; band-limited noise alone crosses 0.25 in ~13 % of wideband windows), so a
dense-rung frame whose LTS sat in a fade was placed at a noise peak instead of its predicted position (the
WARM position gate); QPSK/BPSK alone had a cold 0.90 gate and a 0.55 override around it. The light LTS is
one Zadoff-Chu pair for every rung: neither the score's noise law nor its value on a frame depends on the
constellation. **Fix:** the rule reads the grid and the window only (INV-SYNC-LTS-002): warm window
`kWarmWindowFloor` 0.50, no weak band, position gate below; cold window the connected floors the
full-anchor fallback already used. Deleted: the 0.90/0.85 arm, the sqrt law, the 0.55 override (dead once
no gate sits at 0.90). QPSK/BPSK and the fallback are unchanged on every reachable path. **Verified:**
CTest `StreamingSignalPolicy` `test_light_sync_thresholds_same_for_every_rung` (the production decoder at
BPSK-64QAM, both grids; failed 12 checks before the fix: dense warm 0.248 / 0.238, QPSK/BPSK cold 0.90);
`SyncControllerPhase` `test_warm_window_subfloor_score_takes_the_predicted_position`; targeted CTest 95/95,
the EngineTrace fixtures unchanged; GUI A/B (6 cases x 3 seeds, all PASS both arms: AWGN 20/25, Good 20, QPSK
controls even; Moderate 20 +5 s on one seed from a different rung path, not this rule) in CHANGELOG 2026-12-11.

### BUG-SENDER-FADING-NEVER-MEASURED (fixed 2026-12-11) — the data sender's channel class was an unmeasured 0.0 read as AWGN
**Found by:** gate run logs (CFAR design Addendum 3). In every run checked, the data sender had 0
quality feeds for the whole session (its peer reaches it only as tone ACKs). `fading_index_` stayed at
its 0.0 default and `coherence_valid_` false, and every sender consumer read it as AWGN: the crossing
and MODE_CHANGE codeword counts, the probe / climb payload gates, the resend hold, the control retry
spacing and the MODE_CHANGE byte (0.00 on the wire).
**Fix:** "measured" is a flag (`fadingMeasured()`). The codeword count both ends must agree on reads no
channel (`agreedFrameCodewords`). Local pacing uses the measured Doppler or the declared 0.1 Hz design
point (`pacingDopplerHz`). An unmeasured end sends "unknown". Identity on today's flow.
**Verified:** CTest ConnectionAdaptive (CHANGELOG 2026-12-11).

### BUG-MODE-CHANGE-FADING-UNGATED-FIRST-SEND (fixed 2026-12-11) — one MODE_CHANGE said "AWGN" or "n/a" depending on which copy was heard
**Found by:** gate run logs. widebatch/good_6_50_500_s1: BRAVO decoded the first send, `fading=0.00`,
displayed `peer_fading=0.00 AWGN` on ITU Good. ab6/A_g10_s3: BRAVO decoded the retry, `fading=-1.00`.
**Cause:** `requestModeChange` serialized the raw `fading_index_`; `tickModeChangeRetry` the gated
`pending_fading_index_`.
**Fix:** both copies carry `pending_fading_index_`. Display only (the peer's
`notifyDataModeChanged`). **Verified:** CTest `test_mode_change_fading_byte_is_one_value`.

### BUG-FADING-READING-LEAKS-ACROSS-SESSIONS (fixed 2026-12-11) — a new session could read the previous peer's fading
**Found by:** code reading during the sender fix. `enterDisconnected` / `reset` cleared the connect-SNR
and channel-SNR pools but not `fading_index_` or `ms_since_fading_update_`. A session opened within
3 Tc (12.7 s) sent the previous session's reading as fresh in its MODE_CHANGE, and the entry pick's
fallback (`rateSelectionFadingIndex` with no pooled reading) read it.
**Fix:** `clearFadingReading()` beside the pool clears. **Verified:** CTest
`test_fading_reading_is_per_session`.

### BUG-NARROW-WARM-GROUP-START-COLD-GATE (fixed 2026-12-11) — a 500 Hz group start at low SNR was judged by the cold 0.90 gate
**Found by:** the landing A/B, 500 Hz AWGN 0 dB seed 42 (FAIL at 625 s; main 152 s). **Cause:**
`lightSyncThresholds` excluded the 500 Hz grid from the descriptor-located window rule (WARM floor 0.50 +
position gate), a leftover of the differential 500 Hz of 2026-05; coherent 500 Hz QPSK took the cold 0.90
gate, so a group-start member at ~0 dB (LTS 0.30) was never acquired. Fatal once the late join reported
the right member (a light-anchored hole repair of member 1 repeated forever). **Fix:** the window rule at
any bandwidth. **Verified:** CTest `StreamingSignalPolicy`; GUI 500 Hz low-SNR runs (CHANGELOG 2026-12-11).

### BUG-NOISE-RISE-FALSE-SWITCH (fixed 2026-12-11) — 2.3 % of MC-DPSK frames took a chance-high gap as their noise
**Found by:** the fading certification (`SnrTruth`, a DBPSK CONNECT at a true -3.7 dB span read -13.8, on
Good, Moderate and Poor alike: one noise draw). **Cause:** the burst's inter-chirp gap replaces the
receiver's floor as the noise reference when it reads 2 sigma above it ("the noise has risen"); under
constant noise that fires on 2.3 % of frames, each picking a gap that chance put high, and the reading
falls by the gap's excess x (1 + 1/snr). This gap's noise was 3.3 sigma high (`TRUTH_DIAG`: the realised
noise there +0.61 dB, the faded signal's leakage -57 dB). **Fix:** the test's threshold is the
receiver's noise-law false-alarm probability, 1e-3 (z = 3.09, `in_band::normalUpperQuantile`); the floor
re-learns a small rise itself within its 4.1 s history. That frame's gap stood 3.6 sigma over the floor and
still switches: a draw that rare is what a two-sigma bound allows, and the truth tests now judge the
bounds' miss RATE (`truth_judge.hpp`), not any single miss. **Verified:** the fading certification passes on every channel with this frame inside the bounds' miss rate (MC-DPSK Poor: 1 of 6) (CHANGELOG 2026-12-11).

### BUG-OPERATOR-SNR-MIXED-SCALES (fixed 2026-12-11) — the meter, SN, the monitor and the wire SNR byte each showed a different scale
**Found by:** the slice 3d inventory of every shown or sent SNR (2026-12-11). **Cause:** the operator
meter chose among routed per-estimator readings (OFDM LTS average, MC-DPSK control / data-aided, idle
chirp), 2-12 dB apart on one channel, with a display EMA and the peer's wire value as fallback; the TNC's
SN read the same through `getStats()`'s overlay and its query fell back to the protocol's 15 dB seed;
the monitor gave a burst's members one value and a held candidate its sync quality; the CONNECT_ACK and
MODE_CHANGE bytes carried data-aided dB means off the dial. **Fix:** one shown value, the channel SNR
(`gui/modem/operator_snr.hpp`, INV-SNR-SCALE-001's display rule): the session's recent pool, else the last
frame heard; each monitor frame and member its own; the wire byte the channel SNR. **Verified:**
CTest `OperatorSnr`, `TncBridge`; full CTest 219/219; five GUI-gate sessions on the build (the engine-trace re-recording) PASS (CHANGELOG 2026-12-11).

### BUG-LATE-JOIN-MEMBER-INDEX (fixed 2026-12-11) — a late join filed its member as the group's first and sliced past the burst's end
**Found by:** the fading certification (`SnrTruthOfdm`, ITU Good, 500 Hz 16QAM R2/3, noise +4): member 0's
channel SNR read -7.2 dB on a 5.2 dB channel. `TRUTH_FOCUS` replay: the descriptor decoded, member 0 (LTS
at 212320) faded under the warm search, the structure lock found member 1 (LTS 438560, its own channel
-3.5 dB: the reading's at_most -3.1 bound holds for it) and the late join took it. **Cause:**
`lateJoinBurstAccumulation` never worked out which member it had found: it filed it as the group's first
frame, the slicer cut the next stride as the second - past the burst's end on a join at the last
member - and the head erasures were inserted at finalize only when fewer members than declared had been
caught (here none: the stride past the end made two). So a late-joined member's decode, mask bit,
channel SNR and EVM sat in another member's slot. The finalize-time head erasures also copied their
readings from the waveform's last frame (`populateDecodeMetrics` reads it): another member's channel SNR
and EVM. **Fix:** the descriptor places its group's first LTS exactly (`declared_group_first_lts_abs_`:
its frame's end, behind the chirp when it announces a full anchor) and every member is one stride long:
`streaming_decode_policy::lateJoinMemberIndex` gives the member (within a quarter stride, inside the
declared group; else the old tail-anchored path). The join places that many head erasures at once, with
no readings (`unheardMemberTemplate`), the group ends at the declared N, and a group complete at the join
finalizes before any slice. **Verified:** the `TRUTH_FOCUS` replay of that burst ("accumulation at member 2 of 2 - 1 head erasure(s) in place", the group complete at 2, the reading in member 1's slot); CTest `StreamingDecodePolicy` (`lateJoinMemberIndex`); the fading certification passes (CHANGELOG 2026-12-11).

### BUG-GROUP-CHANNEL-SNR-UNPROVEN (fixed 2026-12-11) — a burst group nothing proved could feed its channel SNRs to the session
**Found by:** review, while chasing BUG-LATE-JOIN-MEMBER-INDEX (first suspected to be this; it was not:
that group's descriptor had decoded). **Cause:** the binding added every delivered group's member
readings to the session pool. A frame's own reading enters only on its CRC; a group armed on a marker
alone (`UNPROVEN_MARKER`, possibly a false lock or another station), nothing decoded, had no proof, and
the group EVM already refused such a group (`finalizeGroupEvmSnr`). A failed member's power ratio could
also stand on `channel_evidence_ok` (process-valid, above the erasure RMS), which noise passes
(BUG-OFDM-POWER-RATIO-UNPROVEN-SPAN). **Fix:** `modem_protocol_binding.hpp` - a group's channel SNRs
enter the pool and the frontend hook only when a member decoded or the descriptor did
(`frame_mask != 0 || geometry_proven`); `populateDecodeMetrics` admits a failed member's power ratio only
on its LTS meter or a decode. **Verified:** no fading certification run delivered an unproven group
(`SnrTruthOfdm` counts them: 0 on Good, Moderate, Poor); the gate is the EVM's provenance applied to the
channel SNR (CHANGELOG 2026-12-11).

### BUG-SIMCHANNEL-FADED-TAIL-HELD (fixed 2026-12-11) — the offline fading channel held each burst's last 18.7 ms until the next burst
**Found by:** an audit of every `WattersonChannel` user after BUG-TRUTH-FADED-SPAN-LAG. **Cause:** the
model's output lags its input by 896 samples (its analytic filter's centre tap); `SimulatedChannel` ran
each transmitted burst through it alone and padded the receiver with digital zeros, so a burst's tail came
out only at the start of the next transmission (a lone `measure_ack_fer` frame lost ~78 % of its last
wideband OFDM symbol), the gaps between bursts had no noise on fading channels, and the fade did not move
while nothing was transmitted. **Fix:** the channel runs on the air signal as the receiver pulls it,
silence included (`SimulatedChannel::receiveForB`). **Verified:** `ChannelCoreModels`
(`checkSimulatedChannelDeliversFadedTail`), the 19 CTests on `SimulatedChannel`; `measure_ack_fer` on ITU Good, held tail vs fixed: 16QAM R2/3 18 dB 36.8 -> 16.0 % FER,
22 dB 11.1 -> 2.8 %, 8PSK R2/3 16 dB 25.0 -> 11.1 %, QPSK R3/4 12 dB 36.1 -> 27.1 % (the fading anchors it measured:
BUG-FADING-THETA-TAIL-BIASED, open) (CHANGELOG
2026-12-11).

### BUG-TRUTH-FADED-SPAN-LAG (fixed 2026-12-11) — the SNR truth tests measured the faded signal 18.7 ms early
**Found by:** a decoded 500 Hz member whose truth read 8 dB under its meter and EVM in the fading
certification. **Cause:** `SnrTruth` / `SnrTruthOfdm` located spans on the clean signal and measured the
faded one over them, which lags by `WattersonChannel::latencySamples()` (896): a span after silence counted
silence. **Fix:** the faded signal is shifted back by the latency before any span is measured.
**Verified:** the fading certification passes on Good, Moderate and Poor once aligned (CHANGELOG 2026-12-11).

### BUG-INFRAME-SNR-SELF-NOISE (fixed 2026-12-11) — on ITU Moderate/Poor the channel SNR read up to 20 dB low: in-frame readings count multipath as noise
**Found by:** the fading certification of the channel SNR (CTests `SnrTruth` / `SnrTruthOfdm`,
`TRUTH_CHANNEL=moderate|poor`, each frame judged against its own faded span's truth). **Cause:** a 16-FSK
frame's channel SNR came from its data-aided reading inside that reading's range, and an OFDM frame's from
its LTS meter alone. Both take their noise inside the frame - the 16-FSK non-signal tones, the LTS pair's
difference - so the echo of the previous tone (delay spread) and the channel's motion between the two LTS
symbols (Doppler) count as noise: the 16-FSK data-aided read 1-2 dB low at 8 dB and 10-20 dB low at
25-35 dB, the LTS meter 3.5-8 dB low at 22-30 dB, while the frames' power ratios held within 0.2 dB. On
AWGN and ITU Good both readings held, which is where the earlier certification ran. **Fix:**
`snr_scale::preferInFrame` - the in-frame reading is the channel SNR unless it lies more than 2 standard
deviations of the difference below the power ratio (self-noise only lowers it); the standard deviations from
sample counts (`in_band::powerRatioSdDb`, the meter's carrier count). OFDM frames gained the power ratio
(the LTS span over the receiver's floor), admitted only for a frame the meter or its decode proves present.
**Verified:** channel mean-error failures Moderate 12 + 3 -> 0 + 0, Poor 12 + 10 -> 0 + 0 (MC-DPSK + OFDM),
Good 0; static SnrTruth* pass (CHANGELOG 2026-12-11).

### BUG-MFSK-CONNECT-READ-AS-DBPSK (fixed 2026-12-11) — the M-FSK CONNECT was reported as a DBPSK frame: its physical SNR read 7.06 dB high, and at -10 dB the connect pick got no channel SNR
**Found by:** the slice-3b engine-trace re-record (GUI gate, AWGN -10 dB, seed 42): the responder decoded
the 16-FSK CONNECT retry and logged "channel SNR nan dB over 0 frame(s)", so the pick fell to MC-DPSK
DQPSK R1/4 (no reading) where the channel calls for 16-FSK. **Cause:** `decodeMCDPSKFrame` reported every
decoded v2 frame at the demodulating waveform's modulation; the M-FSK handshake frame is decoded by a
waveform set to DBPSK (the receiver tries the span both ways), so `decoded_mcdpsk_mod` said DBPSK.
`populateDecodeMetrics` then read the frame as a DPSK control frame's payload, which has no span level
(a DPSK control frame is read on its training): the channel SNR was NotMeasured. Its published physical
skipped the 16-FSK scale too (`kMfskOverDbpskReadingDb`, applied in the demodulator by its configured
modulation): 7.06 dB over every other frame's - the reading main's connect pick bounded its fading basis
with. **Fix:** a decoded M-FSK handshake frame reports `Modulation::MFSK16`; a 16-FSK frame's physical is
put on the DPSK scale by the frame's constellation. CTest `SnrTruth` gained the family `CONNECT 16FSK`
(the retry, through the real decoder), which asserts both and judges its physical, data-aided and
channel SNR against the truth. It also showed the power ratio reading up to 1.0 dB low (sd 1.2) below
-3 dB, its noise reference's error times 1 + 1/snr, where the frame's data-aided reading (noise from its
own non-signal tones) held 0.35 dB: inside the data-aided's certified range, a 16-FSK frame's channel
SNR is now its data-aided reading (`snr_scale::mcDpskChannel`).

### BUG-OFDM-LTS-LEVEL-CP (fixed 2026-12-11) — the wideband OFDM channel SNR read ~0.3 dB high: the LTS level was taken over the CPs the meter never sees
**Found by:** the channel SNR's statistical certification (CTest `SnrTruthOfdm` code, 8 bursts x 4
members per level and family): every wideband family +0.2..+0.4 dB (32 frames per cell, s.e. ~0.1),
500 Hz +0.0..+0.3. Split per stage: the meter's per-carrier estimate +0.06 dB; the per-carrier ->
in-band conversion matched a DATA span's in-band power to +-0.02 dB but an LTS span's to +0.30.
**Cause:** the LTS is one fixed sequence, so its envelope over a symbol is fixed too, and its CP (the
body's last 96 samples) runs ~6 dB under the body's mean power: the CP-inclusive LTS span sits 0.30 dB
under its bodies wideband (random data symbols show no difference). The meter measures the bodies (its
FFT windows); the span level (`snr_scale::kOfdmLts`) and the test's truths were taken over the whole
span. **Fix:** the LTS level and the meter's truths are defined on the symbol bodies
(`bodiesMean`, test_snr_truth_ofdm.cpp) and the level table re-measured. Beside it, the meter's signal
became the reference-response-weighted mean of the carriers' powers (`ltsMeterDataCarrierWeights`):
the in-band power is sum_c P_c |H_ref(f_c)|^2, which the plain mean times the mean response equals only
on a flat spectrum (no effect on AWGN, measured; it matters behind an SSB filter's tilt or a selective fade).

### BUG-OFDM-LTS-METER-CLIP-FLOOR (fixed 2026-12-11) — on a peak-controlled TX the OFDM LTS meter floored at 34-47 dB wideband and 21-30 dB at 500 Hz
**Symptom:** CTest `SnrTruthOfdm`, noise-free production renders: the LTS meter reads 34-47 dB
(wideband rungs) and 21-30 dB (500 Hz QPSK R1/2, 16QAM R2/3) on a channel with no noise; at a true 30 dB
the 500 Hz meter reads ~24. On a linear TX (`SnrTruthOfdmLinearTx`) it reads 194+ dB noise-free.
**Cause:** the meter's noise is the difference of the frame's two LTS symbols. They are equal in
baseband, but the mixer phase advances between them, so the passband samples differ and peak control
clips them differently: the difference holds the clip's distortion. **Impact:** the meter is the channel
SNR's OFDM source (one-scale design): it under-reads a strong 500 Hz channel (display, the follow's
evidence above ~20 dB at 500 Hz). Decoding is unaffected. **Fix direction:** make the two LTS symbols
leave the TX identical (an LTS pair the clip sees as one repeated waveform, or the clip skipping the
known-PAPR LTS), then re-run SnrTruthOfdm noise-free.
**Fix (2026-12-11):** the encoder reports each frame's LTS pair (`StreamingEncoder::takeOfdmLtsRepeats`);
`peak_control::apply` copies the first symbol onto the second (times the sign and the mixer phase over
the gap), band-limits, and copies again, so the pair leaves the transmitter exact
(INV-TX-LTS-REPEAT-001; energy outside the carriers -50.6 -> -43.5 dB on a modelled QPSK R1/2 burst).
**Verified:** CTest `SnrTruthOfdm` noise-free pair SDR 319-325 dB on every family (was 21-38 dB);
`PeakControl` 316 dB declared against 21 dB undeclared, band < -40 dB.

### BUG-PEAK-CONTROL-CHIRP-IN-REFERENCE (fixed 2026-12-10) — an anchored OFDM burst was clipped up to 2 dB less than the same rung without its chirp
**Found by:** CTest `SnrTruthOfdm`'s span levels over four warm bursts: the first warm burst of a
session read its LTS 0.64 dB (QPSK R1/4) to 1.96 dB (64QAM R3/4) further under the peak than every
later one, with the same payload. **Cause:** `peak_control::apply` set its clip threshold from the RMS
envelope of the whole key-down; a session's first groups (and RTO resends, switches) carry a 1.2 s
constant-envelope chirp anchor ~4 dB above the OFDM symbols' RMS, which raised the threshold. So each
rung went out at two levels and two clip floors, and anchored bursts got less of the designed PEP gain.
**Fix:** the encoder records its OFDM chirp spans; the clip's reference leaves them and the lead-in out;
the chirps are lifted to the burst's peak (INV-TX-CLIP-REFERENCE-001). **Verified:** each rung's LTS
level within ~0.15 dB across anchored / chirpless bursts of 1-16 frames.

### BUG-OFDM-EVM-PAD-CELLS (FIXED 2026-12-10, SnrTruthOfdm) — P3: the OFDM EVM SNR counted the last symbol's empty pad cells as signal
**Root cause:** a frame's coded bits rarely fill its last symbol; the modulator sends the rest of its
cells empty (`modulator.cpp`, pad with 0). `accumulateDecisionDirectedEvm` decided each pad cell onto the
innermost point and counted it: a floor of 10log10(cells / (pad x E_min)), matched within 0.06 dB on
the noise-free renders - wideband QPSK R1/2 and 8PSK R2/3 24.6 dB, 16QAM R2/3 31.6, 32QAM R2/3 32.0,
64QAM R3/4 35.2; the 9 padded carriers read 16.4 dB per carrier where the others read 61 (MIESM's
inputs). At a true 20 dB QPSK read 18.7. The measured LLR residual counted them too (inflating the last
symbol's cell variances). 500 Hz frames fit exactly (no pad).
**Fix:** `cellCarriesCode` (the frame's valid air bits, which `demodulateDataSymbols` already computed
for the constellation display): the EVM sums, the per-carrier sums and the LLR residual skip a cell past
the last coded bit. **Evidence:** linear-TX noise-free floor 45 dB (the test's cap) on every rung (was
24.6-35.2); production floors are now the clip's alone (QPSK 15.0, 8PSK 20.2, 16QAM 24.3, 32QAM 28.4,
64QAM 31.4 dB); E8 vs the SNDR truth within 1 dB + sampling error on every rung.

### BUG-OFDM-LTS-METER-GUARD-NOISE (FIXED 2026-12-10, SnrTruthOfdm) — P3: the OFDM LTS meter took max(guard bins, LTS difference) for its noise
**Root cause:** the guard bins just above the band (3.0-5.7 kHz wideband, 1.8-2.3 kHz at 500 Hz) lie
outside the reference filter, are emptied by a real SSB filter, and on a peak-controlled TX hold the
clip's regrowth (peak control's filter passes +-3 carrier spacings): the max read white noise ~0.35 dB
high and capped the meter at ~33 dB wideband, -2.4 dB at a true 23 dB and -17.7 at 38 at 500 Hz.
**Fix:** the LTS difference alone (the noise the demodulator sees in the band); the guard-bin
accumulation deleted. With it: the conversion through the filter's response at the carriers (see
BUG-INBAND-CARRIER-RESPONSE: the meter read +0.6 dB on the data span, +0.93 on the LTS span) and the
fallback's assumed SNR no longer published. **Evidence:** `SnrTruthOfdmLinearTx` E7 within 1 dB +
sampling error from +2 to +40 dB on every family; production to the clip floor
(BUG-OFDM-LTS-METER-CLIP-FLOOR).

### BUG-NARROW-PSK-READING-CEILING (FIXED 2026-12-10, mostly; SnrTruthOfdm) — P3: 500 Hz QPSK and 8PSK readings flattened near 26 dB
**Root cause:** the LTS meter's guard-bin noise source (BUG-OFDM-LTS-METER-GUARD-NOISE) - at 500 Hz the
guard bins sit right next to the band, in the clip's regrowth. **After the fix** (`SnrReadingCalibration`,
CONNECT 27 dB): QPSK R1/2 31.1, 8PSK R2/3 29.3, 16QAM R2/3 29.9 dB (were 26.0, 26.6, 28.4): QPSK now
above 16QAM as its larger crest gap predicts. What remains above ~22 dB is the clip in the LTS pair
(BUG-OFDM-LTS-METER-CLIP-FLOOR).
Former entry:
#### BUG-NARROW-PSK-READING-CEILING (open, 2026-12-10; N4) — P3: 500 Hz QPSK and 8PSK readings flatten near 26 dB
**Symptom:** CTest `SnrReadingCalibration`: on a channel where the CONNECT reads 27.3 dB, 500 Hz QPSK
R1/2 reads 26.0 dB and 8PSK R2/3 26.6 dB, below 16QAM R2/3's 28.4 dB on the same channel (their crest
gaps predict QPSK 1.8 dB ABOVE 16QAM). Where the CONNECT reads 4.4 dB they read within 0.6 dB of the
prediction. Wideband QPSK and 8PSK hold the prediction at 27 dB.
**Impact:** none found: 500 Hz QPSK / 8PSK run below ~17 dB and the climb past 8PSK R2/3 judges frame
EVMs. Cause not looked at (a 500 Hz estimate floor on the PSK rungs' pilot grid is one candidate).


### BUG-MFSK-READING-CEILING (FIXED 2026-12-10, SnrTruth) — P3: a 16-FSK frame's SNR reading flattened above the 16-FSK range
**Root cause** (confirmed): the 16 tones sit 2000/15 Hz apart, off the 1/T grid (46.875 Hz), so a sent
tone leaks -25..-48 dB into every other tone's rectangular correlator; the frame's noise was read from
those bins. On a CLI 16-FSK render the steady-tone kernel explained 98 % of the off-tone energy
(residual 1.7e-5 against 8.5e-4 of the tone).
**Fix:** `MfskFrame::leak` (the kernel from the tone plan); the noise is read from the energies with the
strongest tone's cross-talk removed (`MfskFrame::En`), the per-tone levels in the same domain.
**Evidence:** CTest `SnrTruthLinearTx` / `SnrTruth`, 16-FSK and 16-FSK-F data-aided: within 0.35 dB from
-7 to +15 dB on the control scale (was -1.2 at 9 dB, -3.5 at 15, -19.6 at 35); the image term floors it
at ~28 dB (-1.2 at 25). Decode unchanged (StreamingMCDPSK, MfskJointCombining).
Former entry:
#### BUG-MFSK-READING-CEILING (open, 2026-12-10; N4, for the receiver rebuild) — P3: a 16-FSK frame's SNR reading flattens above the 16-FSK range
**Symptom:** CTest `SnrReadingCalibration`, MC-DPSK DATA on 16-FSK and 16-FSK-F, reading minus the
DBPSK CONNECT's on the same channel (predicted 0, `kMfskOverDbpskReadingDb` maps it onto the control
scale): +0.2 dB where a CONNECT reads ~-2 dB, -1.6 dB where it reads 4.4 dB, -18.3 dB where it reads
27 dB (16-FSK reads ~9 dB there, on the control scale).
**Impact:** small. A session runs 16-FSK below ~3 dB, where the mapping holds (the constant was fitted
at -12..-8 dB on the GUI gate). Above it a 16-FSK reading under-states the channel: the follow's
up-crossing judges OFDM on the reading, so a 16-FSK burst on a strong channel argues for OFDM less
than the channel would. One cause to test: the noncoherent tone-energy noise estimate takes the
signal's own leakage into the other tones' bins (a continuous-phase tone leaks -25.6 dB into a tone's
correlator, multi_carrier_dpsk.cpp), a floor ~15 dB under the tone before the mapping.
**Fix direction:** in the receiver rebuild's estimator work: subtract the known leakage, or take the
noise from bins outside the tone set; re-measure the mapping at -12, -6, 0 and +10 dB.


### BUG-INBAND-CARRIER-RESPONSE (FIXED 2026-12-10, SnrTruth) — P3: data-aided SNRs read +0.25..+0.6 dB over the in-band convention
**Root cause:** the in-band SNR's signal is what the 101-tap reference filter passes (-0.44 dB at
500 Hz, -1.49 dB at 2500 Hz, -5.4 dB at 2906 Hz); converting a per-carrier Es/N0 as (Es/N0) Rs Nc / B
treats the filter as flat: +0.30 dB on the 8 MC-DPSK carriers, +0.25 dB on the 16 tones, +0.61 dB on the
59 OFDM carriers. The physical (power through the filter) never had it.
**Fix:** `in_band::powerResponse` / `meanPowerResponse`; the MC-DPSK data-aided SNRs weigh the carriers
by it, and the OFDM LTS meter's per-carrier -> in-band conversion sums it over the occupied carriers
(`ltsMeterInBandGainDb`). **Evidence:** `SnrTruthLinearTx`, DPSK data-aided within 0.5 dB -6..+16 (was
+0.4 mean); `SnrTruthOfdmLinearTx`, the LTS meter within 1 dB + sampling error +2..+40 dB (it read +0.6 dB
on the data span, +0.93 on the LTS span, measured noise-free).

### BUG-NOISE-FLOOR-ORDER-STATISTIC (FIXED 2026-12-10, SnrTruth) — P3: the idle floor's in-band noise read +0.1 dB high
**Root cause:** the floor took rank floor(p n) of a bin's admitted blocks: rank 14 of 48 sits at
F = 15/49 = 0.306, and the admission cuts the law's lowest 1 %, which moves it as much again. Simulated:
+0.095 dB.
**Fix:** `raw_floor_` (the in-band noise power) is the order statistic at k = p_t (n + 1), p_t the
percentile on the truncated law, interpolated; the busy reference keeps its rank
(BUG-CS-THRESHOLD-LEANS-ON-FLOOR-BIAS).

### BUG-PHYSICAL-NOISE-REF-MAX-BIAS (FIXED 2026-12-10, SnrTruth) — P3: the physical SNR's noise reference read high
**Root cause:** max(inter-chirp gap, idle floor): the gap is a 60 ms sample (~0.37 dB scatter), and the
max of it and an unbiased floor is biased up (+0.1 dB, measured +0.25 dB with the floor's own bias);
-1.1 dB on the physical at a 0 dB span. **Fix:** the floor, unless the gap reads above it by more than
twice its sampling error (`in_band::meanPowerRelativeSd`): then the noise has risen and the gap is fresher.
**Evidence:** `SnrTruth` physical within 0.5 dB on every family -7..+32 dB.

### BUG-MCDPSK-PHYSICAL-TRAINING-SPAN (FIXED 2026-12-10, phys-gate) — P2: an MC-DPSK DATA frame's physical SNR was its training's
**Root cause:** the physical SNR was measured on the training span only; the training is a fixed
8-carrier pattern whose level relative to the payload depends on the payload's modulation and clip
(a 16-FSK payload sits at the full peak), so DATA frames read their training's level, not their payload's
(a 16-FSK frame ~6 dB low, failing the 3 dB presence gate at a 7 dB channel). **Fix:** each frame
measures its training and payload spans (`PhysicalSnr`, `PhysicalSpan`); a DATA frame publishes its
payload's, a DPSK v2 control frame its training's; a decoded frame publishes below the presence gate.

### BUG-MCDPSK-FIRST-FRAME-PAYLOAD-SPAN (FIXED 2026-12-10, phys-gate) — P3: a burst's first MC-DPSK frame measured its payload over the next frames too
**Root cause:** the first frame's payload span was the decode window's remainder (the longest
hypothesis plus the frames after it). **Fix:** `measureMcDpskFirstFramePayload`: exactly that frame's
data symbols (`getDataOnlySamplesForCompactFrame` of its codewords). **Evidence:** StreamingMCDPSK
per-frame physical through the retry (18.6 / 14.6 / 20.6 before).

### BUG-SNR-SANITY-CROSS-LEVEL (FIXED 2026-12-10) — P3 (the follow lost its evidence at 0-2 dB): SNR-SANITY compared DQPSK readings with 16-FSK physical readings and excluded every one
**Symptom:** at AWGN 1-2 dB, after a 16-FSK-F spell, every DQPSK DATA reading was downgraded to
SYNC_QUALITY ("SNR-SANITY", up to 158 per GUI session), so the follow judged the DQPSK spells with "none
from this burst, no evidence". Reproduced by CTest `SnrSanityLevels`: 0 of 3 DQPSK frames kept their
reading.
**Root cause:** the physical-SNR ring mixed waveforms. A 16-FSK frame reads on the control scale, a
DQPSK DATA frame on the data clip's ~3 dB higher scale; the sanity test compared each reading with the
mean + spread of all of them.
**Fix:** the ring's samples carry their level and modulation (`PhysicalSnrSample`), and SNR-SANITY
compares a reading only with samples of its own level and modulation (`physicalSnrStatsAt`). After:
3 of 3 kept; GUI 0 exclusions at AWGN 1-2 dB (CHANGELOG 2026-12-10, with the A/B; the one slower run
is BUG-PHYSICAL-SNR-PRESENCE-GATE-ON-DECODED).

### BUG-SNR-READING-OVERLAY (FIXED 2026-12-10) — P2 (a wrong SNR, ~10 dB off, on the follow path): a frame from the other dual-listen decoder was fed as the primary decoder's last OFDM reading
**Symptom:** found from reading while designing Q1b. A test reproduced it: a receiver on OFDM heard an
OFDM frame (13.0 dB), then an MC-DPSK frame through its listener decoder (reading 2.3 dB). At the
MC-DPSK delivery `getStats()` said 13.0 dB `ofdm_broadband`, and that is what the protocol was fed.
The frame's own reading was lost. The stale value went into the connection's scalar, its pool (wire
SNR) and the frontend hooks.
**Root cause:** the protocol binding read each frame's SNR from `ModemEngine::getStats()`. That shared
snapshot's live overlay replaces `snr_db` with the PRIMARY decoder's last OFDM reading whenever that
decoder holds one. A frame the other dual-listen decoder delivered (an MC-DPSK frame while the session
is still on OFDM: a control frame, or a frame before the protocol follows) got the overlay, not its
own reading.
**Fix:** the reading travels with the frame (INV-SNR-READING-001). `frameSnrReading(DecodeResult)`
builds it where the decoder routed it. `deliverFrame` hands it to the three-argument
`setRawDataCallback`, and the binding feeds the protocol from it.
**Test:** DualListenEngine "the MC-DPSK frame's reading is its own (16-FSK-F, on the control scale),
not the primary decoder's last OFDM reading" (the test prints `getStats()` beside it: `ofdm_broadband`
on the MC-DPSK frame).

### BUG-CONTROL-ACK-RETIRES-DATA (FIXED 2026-12-10) — P2 (file bytes lost, no error): a control ACK frame was read as a cumulative data ACK
**Symptom:** found from reading during L6 (c), confirmed by a test that fails on the old routing. In a session, an ACK
control frame that did not answer the pending MODE_CHANGE (a late duplicate re-ACK: `handleModeChange` sends one per
duplicate MODE_CHANGE it hears) went to the ARQ as a data SACK. `mode_change_seq_` counts 1, 2, ... - the same small
numbers as a session's first DATA seqs - and the ACK frame's payload decodes to bitmap 0, epoch 0. A seq-1 re-ACK with
DATA 0..2 in flight retired 0 and 1 as delivered; `on_send_complete(true)` pops them from the file ledger, so they are
never resent and the file arrives short (the receiver waits on a hole the sender has forgotten).
**Root cause:** Connection's ACK case sent every non-MODE_CHANGE ACK frame in CONNECTED to `processArqFrame` as a
"regular data ACK", and `SelectiveRepeatARQ::onFrameReceived` read any ACK frame's seq as a cumulative base. Data ACKs
have been tone bursts since the Transport Merge; nothing else should feed that path.
**Fix:** the ARQ ignores control frames; its only ACK input is `onToneBurstAck`, which places the 6-bit base in the
sent window and passes a typed `AckReport{base, frame_mask, epoch}` to `handleAck` (the fabricated ControlFrame is
gone). Connection keeps the TURN_REQUEST-on-ACK handling for other ACK frames and no longer forwards them.
**Test:** ConnectionAdaptive `test_control_ack_frame_does_not_retire_data` (fails with the old routing restored:
"a control ACK frame must not retire DATA seqs 0..1"); ArqToneburstFabrication "control ACK frames never retire DATA".

### BUG-LBT-HOLD-COUNTS-POLLS-NOT-TIME (FIXED 2026-12-10) — P3 (a call on a busy channel stalls about 2 min per CONNECT): the CONNECT's listen-before-talk hold counted carrier-sense polls, not time
**Symptom:** found from reading while moving the call into CallSetup, and confirmed by its test. On a channel that
reads busy without a break, a due CONNECT is meant to be held at most one retry interval (INV-CONNECT-LBT-001), then
keyed anyway. It was held interval × poll ÷ tick instead: about 125 s at the GUI's 60 Hz tick and about 200 s at the
N3 harness's 10 ms tick.
**Root cause:** `Connection::tickConnecting` added the hold time (`connect_defer_ms_ += elapsed_ms`) only on ticks
that polled the channel, which happens once every 100 ms poll (`kCarrierSenseSackCoalesceMs`). Each poll therefore
added one tick of time.
**Fix:** `CallSetup::tickCalling` adds every tick's elapsed time while a CONNECT is due and held. The carrier sense is
still read once per poll.
**Test:** `CallSetup` "a busy hold is bounded": a channel that never clears is keyed over after 20 s
(interval + jitter + one interval of hold), with at most one carrier-sense read per poll.

### BUG-IDLE-FLOOR-FROZEN-IN-SESSION (FIXED 2026-12-10) — P2 (a session's SNRs and the ALC read a stale or missing noise floor): the idle noise estimator learned only outside sessions and forgot on every decoder reset
**Symptom:** from reading (docs/ARCHITECTURE_PLAN.md, foundation Q2). The idle in-band SNR, the physical
SNR's noise reference and the software ALC's headroom read `IdleNoiseSNREstimator`. It learned only from
audio its decoder had searched without a lock, after 12 s without receive activity, plus a boot prefix of
at most 1 s. In a session there are never 12 quiet seconds: the floor froze at its pre-session value (none
if the station connected within its first second), and `StreamingDecoder::reset()` threw it away at every
call boundary. Noise rising mid-call left the ALC reading headroom that was gone. Earlier forms of the same
weakness: the listener learned the peer's bursts (BUG-PHYSICAL-REF-IDLE-FLOOR-CONTAMINATED), and on the rig
a window of the peer's burst set the ALC floor 24.5 dB high.
**Root cause:** a second noise-floor estimator beside the carrier sense's, fed by decoder state ("no lock",
"quiet for 12 s") instead of by a test that tells noise from signal.
**Fix (INV-NOISE-FLOOR-001):** one floor, the carrier sense's. It learns from all receive audio with
signals censored by its own tests, is kept across decoder resets, and is integrated through the in-band
filter. The estimator is deleted.
**Test:** `NoiseFloorCalibration` (the floor stays at the noise through a 12 s transmission and through
bursts; the deleted estimator could not learn there at all).

### BUG-PEER-TX-RELEASE-NOT-SESSION-SCOPED (FIXED 2026-12-10) — P3 (replies keyed into a VOX peer's hang, or needless waits): a third station rewrote our peer's transmit release, and a new call inherited the last peer's (A5)
**Symptom:** from reading (docs/ARCHITECTURE_PLAN.md A5), confirmed by a test. In a session with a peer whose
radio holds 500 ms after its audio (VOX), a third station's CONNECT (1500 ms release), refused busy, set the
release our replies wait out to 1500 ms. One with a shorter release than the peer's sets it shorter, and our
replies key into the peer's hang (INV-TX-RELEASE-001). The value then outlived the session: a new call waited
out the last peer's release until its target's CONNECT_ACK.
**Root cause:** `Connection::handleConnect` noted the release of every CONNECT heard before deciding whether to
answer it, and nothing reset it at a call boundary.
**Fix:** only a CONNECT we may answer sets the release: an idle station's caller, or our own session peer or
call target. A refused third station leaves it alone. `connect()` clears it (0, the modem told): the target's
CONNECT_ACK gives the new value. The session's end does not clear it: its last ACKs still wait it out. A busy
NAK to a third caller therefore waits our peer's release, not the caller's (a lost NAK costs the caller one retry).
**Test:** Protocol `test_peer_tx_release_is_the_sessions` (failed before the fix: "a third station's CONNECT
replaced the peer's release (1500 ms)"). The engine-trace fixtures on the caller side moved by the new call-start
output (OutPeerTxRelease 0) and were re-recorded.

### BUG-PEER-RECALL-GETS-BUSY (FIXED 2026-12-10) — P2 (a station that restarts can't reach its last peer; the dead session lingers): a session peer calling again got the busy NAK (A3)
**Symptom:** from reading (docs/ARCHITECTURE_PLAN.md A3), confirmed by a test. TEST1A and TEST2B are in a session
whose handshake confirmed. One station restarts (or declares the link lost) and calls the other again. The
survivor answered CONNECT_NAK (busy) to every attempt and kept its session, which nothing ends while it is
idle (link supervision acts only while data is owed, `Connection::tickPeerSilence`).
**Root cause:** `Connection::admitInboundConnect` in CONNECTED recognised the session peer only to replay a
cached CONNECT_ACK before the handshake confirmed. After confirmation the cache is cleared, and the peer fell
through to the busy NAK. An initiator never recognised it at all.
**Fix (INV-PEER-RECALL-001):** a CONNECT from the session peer, in a session that is established (we
initiated it, or its handshake confirmed), heard later into the session than the receive ring's span
(`staleConnectCopyWindowMs`, 50 s: older audio is overwritten and never decoded), was keyed after our session
began. The peer holds no session, so ours ends (`enterDisconnected`, the host is told) and the CONNECT is
taken as a new call (`answer_calls`, auto-accept or the parked prompt, as any call). Inside the window it is
treated as before (busy NAK).
**Found on the way:** `ModemEngine::MAX_PENDING_SAMPLES` (960000, "the 20 s testing invariant" in CLAUDE.md)
is declared and never read; nothing enforces it. The receive bound in force is the sync ring's 50 s.
**Test:** Protocol `test_session_peer_calling_again_starts_a_new_session`: the restarted responder and the
restarted initiator each get a new session, the survivor's host is told; a late copy of the session's own
CONNECT 5 s in changes nothing (fails with the window removed). Failed before the fix ("the survivor's host
was not told its old session ended"). Full ctest.

### BUG-THIRD-CALLER-CANCELS-OUR-CALL (FIXED 2026-12-10) — P2 (an operator's call dropped without a word): a third station's CONNECT cancelled our outgoing call (A2)
**Symptom:** from reading (docs/ARCHITECTURE_PLAN.md A2), confirmed by a test. TEST5M calls TEST7Q. TEST1A calls
TEST5M while that call is out. TEST5M dropped its call to TEST7Q and answered TEST1A (auto-accept) or parked it.
Its host was never told the call it placed had ended. A caller with a higher callsign than ours was refused.
**Root cause:** `Connection::admitInboundConnect` in CONNECTING treated every CONNECT addressed to us as a call
collision: the callsign tie-break (lower callsign wins) ran for any caller, and `cancelOutboundConnect` dropped
our call silently. `handleConnect` already knew which CONNECT was the collision (`from_station_we_call`, for
BUG-SIMULTANEOUS-CALL-LOCKSTEP), but the admit path did not use it.
**Fix (INV-CALL-COLLISION-001):** `Connection::isFromStationWeCall` (callsign or hash of our call's target) gates
the tie-break. Any other caller gets the busy CONNECT_NAK every non-idle state gives, and our call goes on.
**Test:** Protocol `test_third_station_connect_does_not_cancel_our_call`: callers below and above our callsign
are refused busy, our call keeps its target and retries; the collision with the station we call still
resolves to its session. Failed before the fix ("a CONNECT from TEST1A ended our call to TEST7Q"). Full ctest.

### BUG-PTT-RELEASE-BEFORE-AIR-END (FIXED 2026-12-10, found the same day; ARCHITECTURE_PLAN C1) — P1 on a rig with fast PTT: the end of every transmission was cut off the air
**Symptom (measured, no rig):** the GUI dropped PTT `tx_tail_ms` (50 ms) after the transmit queue emptied. Through
a loopback (CoreAudio -> BlackHole 2ch -> capture, 2026-12-10), a sample handed out at position k of an output
callback's buffer is heard callback + one period + k/rate + 15-26 ms: at the default 8192-sample period the
transmission's last sample left the device ~100-275 ms after the PTT release. Every transmission ends with 50 ms
of silence (`kDefaultTxTailMs`); the rest was signal: up to ~225 ms of the last OFDM frame, or about half a
12 ms-symbol tone ACK (0.41 s), never transmitted on a rig that unkeys at once (serial RTS/DTR PTT). CAT PTT
(100-500 ms through rigctld) hid it; no gate runs a sound card. The TNC keyed from a queue-time sample count
+ 100 ms or a non-empty queue, then a 200 ms tail: up to a few tens of ms cut at the default period.
**Root cause:** "the queue is empty" was read as "the transmission is over". SDL double-buffers the device: the
callback that empties the queue hands its buffer out one buffer ahead of the air.
**Fix:** INV-TX-AIR-END-001. `AudioEngine::renderOutput` (the output callback's body) records where the last
handed-out TX sample airs (callback + (buffer + its position) / rate); `isTxPlayedOut()` = queue empty and that
time reached. The GUI ends `tx_in_progress_` (StationCore's `tx_active`) there, then the PTT tail and the
receiver's release; the TNC's PTT (`TNCBridge::tick`), `tx_active` and receive blanking use it. The TNC's 200 ms
tail stays (now longer than needed; C4).
**Test:** CTest `AudioTxPlayout` drives `renderOutput` with its own clock: a 10000-sample transmission empties the
queue in the second callback and is played out only one buffer + 1808 samples later; back-to-back transmissions
extend it; a Stop TX keeps the buffer already handed out. `tools/measure_tx_playout` measures a platform's
device against the estimate (loopback device or cable). On CoreAudio -> BlackHole 2ch (2026-12-10), clean bursts
only: period 8192 - tone end heard 313.7-325.5 ms after the queue emptied, 14.9-25.7 ms beyond the estimate
(7 bursts); 4096 - 143.0-154.8, 14.9-25.6 (9); 1024 - 36.5-48.2, 15.0-25.7 (10). The estimate holds at every
period; the 50 ms PTT tail covers what remains.

### BUG-GUI-RADIO-TX-CAPTURE-GAP (FIXED 2026-12-10, found the same day; ARCHITECTURE_PLAN B1 + C2, reproduced with the new `--radio-path`) — P1, real radios only: the GUI's receiver loses its timeline at every transmission, and the sender drops the peer's next tone ACK as a duplicate
**Symptom (sim radio path, AWGN 20, 2 KB, seed 42, same build):** `--radio-path` 490 bps / 48 s with 3 ACK timeouts,
the sim path 880 bps / 34 s with none. Every lost ACK was fed whole (the decoder read RMS 0.25 at 20 dB) and never
reported.
**Mechanism:** on a radio the GUI stops the capture device for every transmission (`doQueueRealTxSamples`:
`setRxMuted(true)`, `stopCapture()`, `AudioEngine::clearRxBuffer()`, `ModemEngine::clearRxBuffer(for_tx_echo)`) and
restarts it after the key-down, so the receiver is fed nothing for the transmission's length. Everything that counts
time in fed samples then runs short by it. The tone ACK monitor drops a detection within
`suppress_window_samples` (1 s) of the previous one (`ToneBurstAckMonitor::suppressRepeatedDetection`): ACK N's
length (0.41 s at 12 ms symbols) + the sender's turnaround + the peer's reply latency is ~0.9 s of FED audio however
long the burst between them was, so at the 12 ms rung every ACK that follows a burst is suppressed, silently, and the
sender resends after its timeout. (25 ms ACKs, 0.85 s long, escape it.) The same gap moves every other fed-sample
timing: the warm-sync arrival seeded from local TX (`delay` = the TX length, which was never fed), the reply windows
(C2). And `clearRxBuffer(for_tx_echo)` resets the MC-DPSK decoders, the listener and the idle receiver at every
transmission (B1: the CFO tracker, the tone-ACK re-centre of INV-CFO-007). The capture stop dates from 2026-01-30
(f569d25d: a laptop speaker looped into its microphone and the modem decoded its own PING).
**Why the gates never saw it:** the sim path returns before all of it (`doQueueRealTxSamples`) and feeds the
receiver the server's half-duplex blanking, zeros at the sample clock: the timeline stays continuous. The TNC never
stops capture.
**Fix (7e2746d0):** the radio path keeps capturing while keyed and feeds zeros at the device clock
(`AudioEngine::setRxKeyed`, + `receiveRecoveryMs()` after the release, the TNC's hold), and resets no decoder for a
transmission (INV-RX-KEYED-001). Proof: paired GUI A/B, 7 cells x 3 seeds - the fixed radio path equals the sim path in every cell (21/21 PASS);
the pre-fix radio path lost 31 % in total (AWGN 20 -46 %, 500 Hz -28 %, a CFO step at 15 dB -43 %), and an
MC-DPSK session at -3 dB through a CFO step failed on all 3 seeds (CHANGELOG 2026-12-10 has the table).

### BUG-CANCELLED-CALL-LEAVES-TARGET-CONNECTED (FIXED 2026-12-10) — P2 (the target holds a dead session for 240 s): a call cancelled after its CONNECT went out never told the target
**Symptom:** CTest TncScenarioSessions, scenario `cancel` (AWGN 10, seed 42), failed once the PING removal
(88a17abc) made the CONNECT the call's first frame: BRAVO decoded ALPHA's CONNECT, answered it and went
CONNECTED, while ALPHA's host had sent DISCONNECT at 4.5 s and was told DISCONNECTED. Nothing ever reached
BRAVO, which held the session until its half-open release. Before the removal the cancel landed in the PING
phase, before any CONNECT was on the air.
**Root cause:** two gaps.
- `Connection::disconnect()` in CONNECTING went straight to DISCONNECTED: no frame to the target, which may
  already hold a session from the CONNECT. A cancel after the CONNECT finished leaves that on a real radio too.
  In the sim the CONNECT also plays out whole: OTASim ships each burst at once, so the TNC's unkey drops
  nothing. Mac files that sim-fidelity gap separately.
- A half-open responder's MC-DPSK fallback (`StreamingDecoder::tryDecodePendingHandshakeMCDPSKConnect`)
  decoded the DISCONNECT and dropped it as "not a CONNECT". The MC-DPSK listener did not deliver it either.
**Fix (INV-CALL-CANCEL-001):**
- `Connection` records that a CONNECT of the call reached the transmitter (`call_connect_keyed_`). The
  cancel then holds one DISCONNECT to the target. The DISCONNECTED tick keys it once the target's answer
  window is over, 3A after the last CONNECT keyed (the bound the retry interval is built on), and the channel
  reads clear (bounded by one retry interval, INV-CONNECT-LBT-001).
- Without the window it keyed 1.1 s after the cancel, into BRAVO's 850 ms tone CONNECT_ACK. ALPHA's carrier
  sense was still relearning the band after its own CONNECT, and BRAVO, keyed, heard nothing.
- No retries, no ACK wait. The host hears DISCONNECTED at once, and a new CONNECT is accepted at once
  (GitHub #38).
- A CONNECT still held by listen-before-talk was never on the air: nothing is sent. ABORT (`abortTxNow`),
  a new call and a new session drop the held frame.
- TNC: DISCONNECT while CONNECTING calls `ModemAdapter::cancelCall()` (TNCBridge: unkey, then
  `engine.disconnect()`), no longer the silent hard abort.
- Decoder: the half-open fallback also delivers a DISCONNECT. Connection checks its address and sender
  (INV-SESSION-PEER-001, so a cancel cannot close a session the target holds with another station).
**Tests:**
- Protocol `test_cancelled_call_disconnects_its_target`: one DISCONNECT, none inside the answer window, held
  while busy, none for an LBT-held CONNECT, none after ABORT or a new call, the target leaves the session.
- DualListenEngine "a half-open responder hears the cancelled call's DISCONNECT": 0 deliveries before the
  decoder fix.
- TncSession "DISCONNECT from CONNECTING cancels the call, not ABORT"; TncBridge "cancelCall unkeys and
  disconnects, never aborts the engine".
- TncScenarioSessions `cancel` PASS: BRAVO's host is told DISCONNECTED at 20.8 s, and the new call connects.

### BUG-STRANGER-FRAMES-MEASURE-OUR-LINK (FIXED 2026-12-10; A4 of docs/ARCHITECTURE_PLAN.md) — P3 (a wrong entry pick, a dead session held open): the SNR pool and link liveness counted frames not of our link
**Root cause:** two feeds took any CRC-valid frame the decoder delivered.
- The binding fed every frame's SNR. A frame not addressed to us still went through `setMeasuredSNR`, which sets
  the SNR scalar and adds a connect-pool reading. So another QSO's frames, heard before or during our call, moved
  the scalar and the entry pick by a stranger's path.
- `Connection::notePeerHeard`, the clock that ends a silent session at `peerSilentLinkLostMs`, was reset by every
  v2 frame before its destination was read, and by every burst group. A third station's traffic on the
  frequency kept a dead session open.
The plan's "every frame enters the pool twice" no longer holds: one SNR feed per frame since
BUG-CONNECT-POOL-DOUBLE-INSERT.
**Fix:** `Connection::rxFrameMeasuresOurLink` says whether a frame is of our link:
- a compact frame is (the session pair's callsign hashes seed its CRC);
- a v2 frame is when it is addressed to us and passes the session's sender filter (`isThirdStationFrame`, A1).
Users of the predicate:
- The binding feeds a frame's SNR only when it holds.
- The quality path (`shouldUseRxFrameForChannelQuality`) is built on it.
- Liveness resets only behind it: `onFrameReceived` after the address and sender filters, and a burst group
  when one of its frames is of our link. A group with no decoded frame still counts: its descriptor carries no
  address (B4).
**Evidence:** WaveformFollow `test_only_our_link_measures_it`. The predicate is checked idle and in session, for the
peer, a third station and a compact frame. Liveness is checked on the classic and burst paths. It failed with the
old behaviour stubbed in ("idle: another QSO's frame does not"). Full ctest 189/189 (Windows, Release).

### BUG-THIRD-STATION-FRAMES-IN-SESSION (FIXED 2026-12-10; A1 of docs/ARCHITECTURE_PLAN.md) — P2 (a stranger ends or feeds the session): a connected station acted on any frame addressed to it, whoever sent it
**Root cause:** `Connection::onFrameReceived` checked only a frame's destination (`dst_hash` == ours or
broadcast), never its source, and the burst path (`onBurstGroupReceived`) did the same. In a session, a
DISCONNECT addressed to us by any station closed it (`handleDisconnect` looks at no sender): a retry from a
station worked earlier whose close ACK faded, or another QSO's station for the same callsign. A third station's
DATA, ACK or MODE_CHANGE addressed to us entered the session's ARQ window and handlers.
**Fix:** `Connection::isThirdStationFrame`: while a session is bound (not DISCONNECTED, peer known), a frame
whose `src_hash` is not the peer's is dropped on both paths before any handler. The CONNECT family is excluded:
a call is the handshake's to answer (A2/A3). Compact DATA frames are unaffected: the decoder rebuilds them with
the source of the session pair whose CRC seed verified them.
**Evidence:** WaveformFollow `test_session_handles_only_its_peers_frames`. A connected K2DEF receives a DISCONNECT,
a one-frame message on the classic path and the same message on the burst path, each from N3XYZ and from its
peer W1ABC. Before the fix, N3XYZ's DISCONNECT closed the session. With only the burst-path check removed,
N3XYZ's message was delivered. The peer's frames act in both builds. Full ctest 189/189 (Windows, Release).
**Not covered here:** A4 (liveness and the SNR pool still count frames not addressed to us: `notePeerHeard` runs
before the destination check) and A2/A3 (calls from a third station).
### BUG-PING-ANSWERED-BY-ANY-STATION (FIXED 2026-12-10; found in the third-caller pool measurement) — P3 (fix before a wider public release): every idle station answers every PING, and a PONG proves nobody's presence

A PING is the bare MC-DPSK chirp preamble (PROTOCOL_V2 "Raw Ping/Pong": no data, no address, no source),
and a PONG is the same waveform. StationCore's `setPingReceivedCallback` answers every PING heard while
DISCONNECTED (`Connection::onPongReceived` -> `on_ping_received_`); the GUI always has `answer_probes` on,
the TNC while LISTEN. A PROBING station takes ANY bare chirp as its PONG and sends the CONNECT. On a
frequency with several modem stations idle-listening (a calling or gateway frequency):
- every PING keys every idle station's transmitter at once: colliding PONGs, QRM, unattended PA key-ups
  answering strangers;
- a PONG proves nobody's presence: the caller CONNECTs to an absent or busy target and spends its
  retries (each a 3-10 s MC-DPSK CONNECT at the floor);
- each such PONG is an unattended transmission without identification.
BUG-TNC-PENDING-ONLY-AT-CONNECTED (closed 2026-11-23, by design) noted the missing callsign, not these
consequences.

**Evidence:** GUI gate on Windows, `gui_qso_scenario.sh --channel awgn --snr-db 0 --seed 42 --file-kb 2
--third-caller 20:40` (2e572811; CHARLIE a third station heard 20 dB stronger, set to call BRAVO at
40 s): CHARLIE, idle, heard ALPHA's PING to BRAVO and keyed a PONG at 7.1 s ("Received incoming PING while
disconnected, firing PONG TX callback", "TX PONG (same as PING)"). With `--third-caller 20:6`, CHARLIE
heard BRAVO's PONG to ALPHA's PING, took it as its own, CONNECTed and took BRAVO from ALPHA (ALPHA's
transfer FAILED). Not yet measured: a fourth idle station's PONG sending a caller's CONNECT to a busy
target (the only route by which a non-peer reading enters a busy station's connect SNR pool).

**Priority:** P3 (operator decision, 2026-12-10): it bites only when other idle modem stations share the
frequency, rare at today's user count, and a connected session is unaffected. A fix to make before a wider
public release.

**Fix (2026-12-10, operator choice of the two options below):** the call opens with its CONNECT; PING/PONG,
PROBING and the receiver's PING verdict are gone (CHANGELOG 2026-12-10, `docs/REMOVAL_BACKLOG.md` R26). A
station answers only a CRC-verified CONNECT addressed to it, and only while it takes calls; the first CONNECT
listens before it keys (INV-CONNECT-LBT-001). What the option list said the CONNECT loses: the fast first
CONNECT (R26a removes its receive half), the PONG's CFO seed (the tone CONNECT_ACK search now spans +-100 Hz
unseeded) and the noise-gap PING verdict (nothing left to judge).
**Evidence:** `ConnectionAdaptive` / `ConnectionCallCollision` / `CloseGraceCall` (a CONNECT to another
station is neither answered nor ends a grace); GUI third-caller cells and A/B: see the CHANGELOG entry.

**Options considered:**
- **An addressed PING.** The chirp stays (presence, the SNR that picks the fast first CONNECT, the CFO
  seed, wide vs 500 Hz), followed by a short tone word in the target's CRC domain (the tone codec, as the
  tone CONNECT_ACK verifies in `connectAckCrcDomain`): only the target verifies it and answers, and its
  PONG answers in the (caller, target) domain, so it proves that station is there. Costs the tone word's
  airtime on every PING (0.4 s to 6.8 s on the staircase; the floor needs the long rungs) and must account
  for the 12-bit CRC's deterministic per-pair collisions.
- **Opening with the CONNECT** (no PING/PONG; the CONNECT already carries both calls). Loses the PONG's
  SNR for the fast-first choice, the PONG chirp's CFO seed for the tone CONNECT_ACK search (+-4.8 Hz
  today), and the noise-gap PING verdict; a call to an absent target costs a 4.9 s 16-FSK CONNECT per
  attempt instead of a 1.39 s PING.
Proof rig for either: `--third-caller` plus an idle bystander.

### BUG-CFO-PHASE-WRAP-HANG (FIXED 2026-12-10; found by the architecture review's sync reader) — P2 (RX, every front end): an OFDM decode that never returned after long uptime
**Root cause:**
- `OFDMChirpWaveform::process` starts each frame's CFO removal from the frame's absolute stream position:
  phase = -2*pi*cfo*n/fs.
- n counts every sample the decoder was fed since it started, so it grows for as long as the station runs.
- The phase was formed as a float and wrapped to [-pi, pi] by subtracting 2*pi in a loop. That is O(n) per frame.
  Once |phase| passed 2^27 rad, float's spacing exceeds 2*pi and the subtraction no longer changes the value,
  so the loop never ends:
  - ~59 h of uptime at a 100 Hz CFO;
  - ~12 days at 20 Hz;
  - ~34 days at 7.3 Hz.

  An idle or monitor station that runs that long would freeze its decoder at its next OFDM frame. Before that,
  the float phase was off by up to half its spacing (~0.004 rad after 35 min at 7.3 Hz); the LTS channel estimate
  absorbed it.

**Fix:** `OFDMChirpWaveform::cfoPhaseAtSample` computes -2*pi*frac(cfo*n/fs) in double, with no loop.

**Evidence:**
- A probe built on the unfixed library timed `process()` at a 100 Hz CFO: 28 ms at 1 day of uptime; at 60 h it
  had not returned when the probe's 20 s alarm ended it.
- With the fix: CTest `OfdmCfoPhaseOrigin`:
  - `process()` at 2^40 samples returns in ~15 ms;
  - the phase is within 3.3e-6 rad of the exact value over 48 cases up to 2^44 samples.
- Replay corpus IDENTICAL.

### BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR (FIXED 2026-12-10; found by mac dev in an AWGN -6 dB GUI run, seed 42) — P3 (one RTO resend in ~64 runs): a connected 16-FSK first frame was dropped as an OFDM anchor
**Root cause:** `StreamingDecoder::connectedLockIsOfdmAnchor` drops a connected MC-DPSK lock whose training span
reads as an OFDM anchor's LTS pair (`ping_gap_spectral::evaluate`), judged only where the frame does not visibly
carry MC-DPSK - and "visibly" was the DPSK training's statistic alone. A 16-FSK frame's training is the 8-carrier
DPSK training: below ~0 dB in-band it does not show on most frames (AWGN -6 dB: 95 %), while the payload, one
tone at full PEP, shows from ~-9 dB. The LTS-pair test then judged frames that plainly carried the MC-DPSK family;
the training's own tones raise its Z near the threshold there (up to 7.7 against 8.0 at -6 dB). BRAVO at 141.1 s:
`LTS pair z=10.5/8.0 ... mfsk_x=67.8 thr=28.9` - the payload's statistic 2.3x its threshold; an RTO resend.
**Fix:** the frame visibly carries the MC-DPSK family when its training OR its window's 16-FSK statistic clears
its test (`Verdict::mcdpsk_visible`); the OFDM-anchor test and the broadband guard judge only where neither
shows. The PING verdict and the listener's `lockIsMcDpskFrameForThisRole` keep the training alone (unchanged
meaning).
**Evidence:** `McDpskAnchorVerdict` (new), the verdict on real peak-limited encoder audio, lock timing +-48
samples and CFO +-1 Hz, 1000 frames per cell. 16-FSK and 16-FSK-F first frames, AWGN and ITU Good, -12 to
+20 dB (32,000 frames): 6 read as anchors before, 2 of them in a cell whose payload showed on 999/1000 frames
(AWGN -6 dB, 16-FSK-F); after, 4, none with the payload visible - the residue is frames where nothing shows
(-12 to -6 dB), the noise hypothesis's, under the test's false-alarm share (10.7 expected). Wideband OFDM anchors,
AWGN/Good/Moderate -3 to +30 dB: the 16-FSK statistic read an OFDM window visible on 9 of 21,000 (its null rate; 0 of 1,050 in the run with the fading model's 903-947-sample delay taken out),
so the guard (BUG-LISTENER-LOCKS-OFDM-CHIRP) loses nothing it had; every anchor from 20 dB is still dropped.
500 Hz has no anchor test. End to end through a connected decoder: 0 of 32 first frames dropped.

### BUG-STOP-TX-STITCHES-OBJECTS (FIXED 2026-12-10; found tracing 81d7a1ae's epoch sites) — P2 (data integrity): after Stop TX between two bursts of a message, the next message is delivered appended to the stopped one's prefix
**Root cause:** `Connection::abortTxNow` (Stop TX, GUI and TNC) called `SelectiveRepeatARQ::abortPendingTx()`
unforced: it changes the move epoch only when frames are in flight or unacknowledged. Between two bursts of a
multi-burst object - the first burst acknowledged, the refill held (a control exchange's turn guard, a MODE_CHANGE
in progress, the peer's turn request, the pacing hold) - nothing is in flight: the sender failed the object
(FAILED to the operator) but kept the epoch, and the receiver kept the object's acknowledged prefix with its
reassembly open. The next payload went out in the same era; at the receiver it continued the dead object and was
delivered as one message, the stopped object's prefix with the new message as its tail (under the old object's
id). Predates 81d7a1ae (the old rebase-only cut behaves the same).
**Fix:** `abortTxNow` forces the move-epoch bump when the object's first fragments already went out
(`next_fragment_idx_ > 0` with fragments pending), as the terminal-failure drain does: the next frame opens a
new era and the receiver discards the prefix.
**Evidence:** `WaveformFollow` `test_stop_tx_between_bursts_never_stitches_objects` (two Connections, real ARQ
at both ends; a 60-fragment message, 8 sent and acknowledged, the refill held by the turn guard, Stop TX, then
"second message"): before, the receiver delivered one 1230-byte message (the prefix + the new text); after, the
14-byte message alone.

### BUG-SALVAGE-COMPLETES-STALE-OBJECT (FIXED 2026-12-10; ARQ/data-integrity audit) — P2 (data integrity): a dead message delivered with a file's bytes as its tail
**Root cause:** `Connection::handleDataPayload` dropped a stale object prefix only on a frame carrying
EPOCH_REBASE with a changed epoch. A sender that gives up a part-delivered message (max retries: the move-epoch
advances) and starts a small file sends the new era's base, its FILE_START, with EPOCH_REBASE. If that frame is
lost, the receiver adopts the era UNANCHORED (`SelectiveRepeatARQ::handleMoveEpochOnData`) and salvages the era's
FILE frames up to the Connection with their own flags - no rebase bit. The stale prefix stayed; inside an object
a payload is not offered to the file layer, so the file's FINAL chunk (no MORE_FRAG) was taken as the object's
last fragment: the receiver delivered the dead message's prefix plus `0x02 | id | offset | file bytes` as a
complete message (a binary object: as a TNC data block), its id recorded delivered, while the sender had
reported it FAILED. MC-DPSK sessions (no descriptor anchors the era), or OFDM with the descriptor lost too.
**Fix:** any frame of another epoch than the reassembly's ends the object (its prefix kept for an
OBJECT_RESUME as before): every fragment of an object carries the epoch it started in, a re-grid resumes it
under the new one. A below-window salvage (an earlier era's frame, already delivered) is excluded.
**Evidence:** `ConnectionAdaptive` `test_salvaged_file_frame_never_completes_a_stale_object` (fragments 0-1 of a
text object, seq 2 and the epoch-1 FILE_START lost, epoch-1 FINAL FILE_DATA at seq 4): before, one message
"AAAABBBB\x02\x07\0\0\0file" and one data block; after, nothing delivered. ctest 186/186 (Windows Release).

### BUG-CONNECT-POOL-DOUBLE-INSERT (FIXED 2026-12-10, open since 2026-12-01) — P3: a channel-quality frame entered the connect SNR pool twice
**Root cause:** the binding's raw-data callback (`modem_protocol_binding.hpp`) called `setMeasuredSNR` (scalar + a
pool reading without fading or physical SNR) and then, for a frame that measures the channel (`use_quality`:
addressed to this station; once connected, a DATA frame), `setChannelQuality` (the same scalar + a reading WITH
them). The 8-slot `ConnectSnrPool` held ~4 such frames; the aggregates were unchanged (the pair is 0 ms apart, same
SNR; the fading and physical aggregates skip the half without them), but the horizon was half what the capacity said.
**Fix:** one feed per frame - `setChannelQuality` for a quality frame, `setMeasuredSNR` otherwise (both set the same
scalar) - and `ConnectSnrPool` = `BasicConnectSnrPool<4>`: the horizon every consumer was tuned on (entry pick,
wire SNR, decisionSnrDb, the follow's burst window), kept by identity, not re-tuned.
**Evidence:** `ConnectionPolicy` `test_connect_snr_pool_single_insert_is_identity`: 4000 random frames (SNR, the four
source / data-aided populations, fading and physical present or absent, ages, connection boundaries) through the old
form (double insert, `BasicConnectSnrPool<8>`) and the new (single, capacity 4), compared after every frame for Tc
1 ms..UINT32_MAX, handshake-only or not, no age gate / 2.5 s / 12.7 s: clustered SNR mean, fading, physical mean and
count, N_eff - 96,000 aggregate sets, 0 differ (worst SNR difference 0 dB). The old form at capacity 6 differs in
49,004. Not identity, by design: a frame the binding feeds only through `setMeasuredSNR` (connected control frames,
frames for another station) was ONE slot of 8 beside two-slot quality frames (half a quality frame's weight in its
Tc cluster, and a longer horizon in frames when such frames dominate); it now weighs as a frame. ctest 186/186
(Windows Release).

### BUG-REASSEMBLY-UNBOUNDED (FIXED 2026-12-10; receive-path audit) — P4 (robustness): a peer could grow a station's reassembly without limit
**Root cause:** `Connection::rx_reassembly_buffer_` appended every MORE_FRAG fragment with no bound, against
INV-OFFAIR-001 (whatever comes off the air is bounded). A connected peer streaming MORE_FRAG frames (a fault or
a hostile station) grew it for the whole session (~2 MB/h at HF rates), and no sender-side bound existed either:
an object past 2^24 bytes could not even be resumed (OBJECT_RESUME's offset is 24 bits). The monitor alone had a cap.
**Fix:** one constant, `protocol::kMaxObjectWireBytes` (2^24, prefix included), on every end. `sendPayload`
refuses a payload past `Connection::kMaxPayloadObjectBytes` (no entry point reaches it today: GUI 256 B, TNC
control line 4 KiB, data-port interactive unit 4 KiB); the receiver discards a reassembly that passes the bound
with a WARN, drops that object's fragments to its final one (`rx_reassembly_overflow_`) and goes on; the monitor's
`kMaxObjectBytes` is the same constant.
**Evidence:** `ConnectionAdaptive` `test_object_size_bound_on_both_ends`: a payload of exactly the bound is accepted,
one byte more refused; 16 MiB + 256 KiB of MORE_FRAG peaks the buffer at 16 MiB, delivers nothing, and the next
object arrives whole; in 65,537-byte fragments (not a divisor) nothing past the bound is held or delivered, a
FINAL fragment that would take a held object one byte past it discards the object, and an object of exactly the
bound arrives whole (the receiver tests held + incoming before appending, on both paths). Without the receiver
bound: 17,039,360 bytes held and the oversized object delivered; with the bound tested after the append only, the
one-byte-over object was delivered; without the sender's, the over-limit payload accepted. ctest 186/186 (Windows Release).

### BUG-MESSAGE-FRAGMENT-EATEN-BY-STALE-FILE (FIXED 2026-12-10; receive-path audit) — P2 (protocol): a block sent after an abandoned file vanished
**Root cause:** the BUG-FRAGMENT-ROUTED-AS-FILE guard (inside an object's reassembly a fragment is content) stood down
while a file was being received (`mid_object = rx_reassembly_active_ && state != RECEIVING`). A sender cancels a file
and the one FILE_CANCEL is lost: the receiver stays RECEIVING (the sender holds the turn, so no TURNOVER; nothing
re-asserts the cancel to it). The sender's next text message or TNC data-port block then had every fragment offered
to the file layer: one starting 0x02 was taken as FILE_DATA (cut out of the object), one starting 0x01 as an in-order
FILE_START of another transfer - the stale receive reported cancelled (a TNC ends its session) and a PHANTOM receive
opened with a garbage size and name, which went on eating fragments. Random binary: ~0.8 % per fragment per byte.
**Fix:** the guard holds in every state. And since the sender runs one operation at a time (a message starts only
once its file stopped SENDING with nothing in flight, `hasLocalOutboundDataTurn`; a file never starts with fragments
pending), an in-order payload the file layer does not own, arriving while RECEIVING, ends the stale receive
(`FileTransferController::abandonReceive`: reported cancelled, its late frames dropped) - INV-FILE-START-ORDER-001's
rule for an in-order FILE_START, extended.
**Evidence:** `ConnectionAdaptive` `test_object_after_abandoned_file_is_delivered_whole` (FILE_START of transfer 7,
then a 3-fragment binary block whose fragments start 0x05 / 0x02 / 0x01): before, 0 of 29 bytes delivered and a
phantom receive left open; after, the block whole, "Transfer cancelled" once, no receive open. ctest 186/186
(Windows Release).

### BUG-CALLSIGN-CUT-TO-8 (FIXED 2026-12-10; WIRE BREAK; found with BUG-TNC-PORTABLE-CALL-REFUSED) — P2 (protocol, legal identification): every callsign was cut to 8 characters
**Root cause:** `sanitizeCallsign` stopped at `CALLSIGN_LEN` = 8, applied wherever a callsign enters the protocol
(`Connection::setLocalCallsign`, `connect`, the ARQ, the TNC bridge, `ultra_tnc --callsign`) and in the station-ID
packing (base 39 in 6 bytes, 8 characters). The station-ID frames are the legal identification: 8P/VE2ABC identified
as 8P/VE2AB - another station - and VA2MVR-15 as VA2MVR-1 (the same station on air as VA2MVR-1). The TNC accepted up
to 15 characters it then altered silently; the CONNECT's 10-byte ASCII field held 9.
**Fix:** INV-CALLSIGN-CODEC-001. One rule, `protocol::parseCallsign` (base 3-11 of A-Z 0-9 '/', SSID -0..-15), at every
entry, with a reason, never cut. On the air: call64 (8 bytes) in the CONNECT frames (36 -> 34 bytes, still 2 x R1/4 =
1 x R1/2: zero airtime) and an IDENT (seq + payload: zero airtime); call48 (base <= 9, SSID recovered from the source
hash) in a DISCONNECT / close ACK, or a marker and an IDENT keyed ahead of each copy for a 10-11 character base (one
control key-down, only those stations, only at the close; the close's timers count it). Hashes unchanged for every
callsign of <= 8 characters.
**Evidence:** `FrameV2` `test_callsign_codec` (parse refusals with reasons; call64 < 2^62, call48 and its marker < 2^48
with bytes 0-1 never 0xFFFF; CONNECT / CONNECT_ACK / CONNECT_NAK, IDENT, DISCONNECT / close ACK round trips at 8, 9, 10
and 11 characters with and without SSID, -0 vs none; SSID recovery; a 12-character base not cut). `Protocol` "An
11-character callsign with SSID": VP2V/VE2ABC-15 and W1AW connect, B knows its peer as VP2V/VE2ABC-15, the message
arrives from it, A's DISCONNECT keys behind its IDENT (B hears the full call), W1AW's close ACK names it, both close;
without the lead: "the long callsign's DISCONNECT went without its IDENT". `MonitorStation` "long callsigns" (real
audio): the CONNECT, CONNECT_ACK and IDENT show both full calls. `Callbook`, `TNCSession` (MYCALL VP2V/VE2ABC-15 OK
uncut; VP2V/VE2ABCD, W1AW-07, K1-A WRONG). ctest 186/186 (Windows Release).

### BUG-TNC-STAGING-WRITE-LOSES-UNIT (FIXED 2026-12-10; found with BUG-TNC-PORTABLE-CALL-REFUSED) — P3 (TNC): a bulk unit that could not be staged was lost
**Root cause:** `TNCSession` stages each bulk data unit (> the interactive size) as a temp file the modem reads at
transfer start. The flush wrote it only `if (out.good())` and then handed the path to `modem_.sendFile` regardless:
on a failed or short write (disk full, staging directory gone) the modem got a missing or partial file, the staging
was cleared and BUFFER fell as if sent - the host's bytes lost without an error.
**Fix:** the write is checked (`flush()` and `good()`); a failed one removes the partial file, keeps
`data_tx_buffer_` and returns - the refusal path's keep-and-retry at the next quiet-period flush. A test hook
(`setTxStagingDirForTesting`) points the staging at a chosen directory.
**Evidence:** `TNCSession` "a bulk unit whose staging write fails is kept and goes out later" (staging dir absent,
then created): before, the missing file was handed over at once; after, nothing is handed over, the 5000 bytes stay
staged, and once the directory exists the unit goes out as one file. ctest 186/186 (Windows Release).

### BUG-TNC-PORTABLE-CALL-REFUSED (FIXED 2026-12-10) — P3 (TNC): a portable callsign ('/') was refused
**Root cause:** the wire's callsign alphabet is `A-Z 0-9 / -` (`packCallsign48`, `sanitizeCallsign`,
`isValidCallsign`), and the GUI, the callbook and the TNC console all take '/'. The TNC's own `isValidCallsignToken`
took only letters and digits before the SSID: MYCALL VE3ABC/P and CONNECT ... VE3/W1AW answered WRONG, so a
portable operator could not use the TNC at all. Accepting it alone was not enough: each bulk data unit is staged in a
temp file named after MYCALL, where the '/' names a directory that does not exist; the write failed and the modem
was handed a missing file (the unit lost).
**Fix:** `isValidCallsignToken` takes '/' between two parts of the base (never at an end, never doubled); the staged
unit's name maps every character but letters, digits and '-' to '_'.
**Evidence:** `TNCSession` "MYCALL and CONNECT take a portable call's '/'" (WRONG before, OK after; /VE3ABC, VE3ABC/,
VE3//ABC still WRONG) and "a portable call's bulk unit stages to a real file" (with the validator fixed and the name
not, the staged file does not exist). The wire already round-trips VA2MVR/P (`FrameV2`: CONNECT, CONNECT_ACK, hash,
station ID). ctest 186/186 (Windows Release).
**Then:** the cut to 8 characters (VE3/W1ABC left as VE3/W1AB) is BUG-CALLSIGN-CUT-TO-8, fixed the same day.

### BUG-FILE-CANCEL-NAMES-NO-TRANSFER (FIXED 2026-12-10; found verifying BUG-QUEUED-FILE-DROPPED-SILENTLY) — P3 (protocol): a cancel's confirmation killed the next file
**Root cause:** FILE_CANCEL named no transfer, so a confirmation of an earlier cancel and a new cancel were the same
frame. A sends a file, cancels it, and submits the next file at once (it waits in the queue for the cancel's guard).
B's confirming FILE_CANCEL arrived: `handleFileCancel` counted A's queued file as an active transfer and killed it
(silently before BUG-QUEUED-FILE-DROPPED-SILENTLY, with a failure since). Acting only on a transfer in flight did not
help: the next file started and then died in flight to the same confirmation, and B's 5 s post-cancel drain dropped
its first frames and re-asserted the cancel against it.
**Fix:** FILE_CANCEL carries the cancelled transfer's id (`payload[0]`, the FILE_START / FILE_DATA id; 0 = unnamed,
an older peer, whose FILE_CANCEL acts as before on the transfer in flight). Cancel, re-asserts and confirmation name
it; a received cancel acts only on the transfer it names and never on the queued file; a FILE_START / FILE_DATA of
another transfer ends the drain and the re-assert at once. INV-FILE-CANCEL-ID-001. Not a wire break: an older peer
ignores the payload byte and sends 0.
**Evidence:** `Protocol` "Next file right after our cancel survives the peer's confirmation" (two stations): A's
results before "Transfer cancelled; Transfer cancelled", B received 0, B sent 2 FILE_CANCELs; after "Transfer
cancelled; ok", B received 1, 1 FILE_CANCEL. "Next file after a lost sender FILE_CANCEL" now submits the next file at
once (passes before and after: there the cancel is lost, so nothing drains or confirms). `ConnectionAdaptive`: a
FILE_CANCEL naming another transfer leaves the file in flight alone, naming it or none cancels it, our cancel names it
on the air; a peer cancel keeps the queued file queued. `FrameV2`: the id round-trips. ctest 186/186 (Windows Release).

### BUG-TNC-BW-OUTLIVES-HOST (FIXED 2026-12-10; follow-up of BUG-TNC-LISTEN-OUTLIVES-HOST) — P3 (TNC, headless): a host's BW500 outlived the host
**Root cause:** `TNCServer::resetSession` built a fresh `TNCSession` (2300 Hz) but never told the modem: a host that
said BW500 and left left the station at 500 Hz - its preferred waveform OFDM_NARROW - for every next host, which
never asked for it (and whose `CONNECTED ... 2300` the session reported from its own default).
**Fix:** `resetSession` returns the modem to the station's own bandwidth, `TNCSession::kDefaultBandwidthHz` (2300,
what `ultra_tnc` starts at; the session's default now names it). Only `ultra_tnc` runs a TNCServer (the GUI embeds
none), and its console sets no bandwidth, so there is nothing to re-apply.
**Evidence:** `TNCServer` "a host that leaves takes its BW500 with it": MYCALL, BW500, the host closes. Before: the
modem stays at 500; after: 2300. ctest 186/186 (Windows Release).

### BUG-TNC-DATA-CEILING-UNBOUNDED (FIXED 2026-12-10; found in the Windows bug sweep's TNC audit) — P3 (TNC): the data port's 64 KiB "ceiling" bounded nothing
**Root cause:** the server read the data socket whatever the session held. Past `kDataTxFlushSizeBytes` (64 KiB)
`TNCSession::handleDataBytes` flushed on EVERY chunk with no check that the modem could take it: the whole buffer
compressed, staged to a temp file, `sendFile` refused ("File transfer already in progress"), the file deleted - and
the buffer kept growing. Quadratic in the host's write, on the reactor thread (the command port stalls with it): a
host writing faster than the air link (no TCP backpressure: the server always read) - measured with compression on,
4 MiB to a busy modem: 787 refused attempts, ~2 GB staged to disk, 2.7 s of reactor; memory unbounded for any client.
**Fix:** backpressure. `TNCSession::acceptsDataBytes()` is false while a connected session's staging buffer is at
the ceiling; the server then polls the data socket without POLLIN and stops its read loop (a hang-up still reads once,
so a closed socket is seen). The ceiling flush is gone: the burst-worth flush already waits for a free modem, as the
tick's flush does. The rest of the host's write waits in TCP.
**Evidence:** `TNCServer` "a busy modem holds the data-port writer back" (4 MiB written while the modem is busy): before,
the TNC staged 4194304 bytes after 1009 refused staging attempts; after, 65536 bytes and 0 refused. Liveness: the
modem then frees up and every byte reaches it - 1009 units carry all 4194304 bytes in order, none lost or repeated
(5/5 runs). ctest 186/186 (Windows Release).

### BUG-TNC-LISTEN-OUTLIVES-HOST (FIXED 2026-12-10; found in the Windows bug sweep's TNC audit) — P2 (TNC, headless): a host's LISTEN ON outlived the host
**Root cause:** when the command client left (or was replaced), `TNCServer::evictCmdClient` aborted the session and
`resetSession` built a fresh `TNCSession` (not listening) but told the modem only `setMonitor(false)`: nothing said
`setListen(false)`, so the engine kept auto-accept and probe answers on. With no host attached the station kept
answering PINGs and accepting CONNECTs the new session ignores (a link carrying data to nobody); a next host that
never says LISTEN ON got a modem taking calls it is never told about (the BUG-TNC-ANSWERS-WHILE-NOT-LISTENING case)
and, if the modem was holding an orphaned call, its own CONNECT refused. The console build escaped it (it re-posts its
settings); headless hosts hit it on every exit.
**Fix:** `resetSession` tells the modem `setListen(false)`, the state a fresh session starts in (and the TNCBridge's
own default); the console still re-applies its LISTEN after it.
**Evidence:** `TNCServer` "a host that leaves takes its LISTEN ON with it": MYCALL, LISTEN ON, the host closes. Before:
the modem's last listen state stays ON; after: OFF. ctest 186/186 (Windows Release).
A host's BW500 persisted the same way: BUG-TNC-BW-OUTLIVES-HOST.

### BUG-TNC-OVERLONG-LINE-TAIL-RUNS (FIXED 2026-12-10; found in the Windows bug sweep's TNC audit) — P2 (TNC): the tail of an overlong command line ran as a command
**Root cause:** `TNCServer::processControlBytes` capped a command line at 4096 bytes by calling
`handleControlLine("")` (which answers nothing), clearing the buffer and dropping the byte that struck the limit -
and went on collecting: the rest of the line (the host's own text, e.g. a long SENDMSG body) became a new line that
ran at the CR. The host got no reply to its command and one to a fragment it never sent; a fragment starting with a
verb (DISCONNECT, ABORT, CONNECT ...) executed.
**Fix:** past the limit the server discards everything to the CR (`cmd_line_overflow_`, reset with the line buffer
on every client change) and answers the whole line with one WRONG.
**Evidence:** `TNCServer` "an overlong command line is refused whole, its tail never runs": a connected session sends
`SENDMSG` + 4088 bytes + `x` + `DISCONNECT`. Before: the reply was not WRONG (the tail ran); after: one WRONG, the
next VERSION gets its own reply, the modem's disconnect is never called. ctest 186/186 (Windows Release).

### BUG-STOP-TX-NAKS-OWN-PEER (FIXED 2026-12-10; found in the Windows bug sweep's session-lifecycle audit) — P2 (handshake, GUI): Stop TX on a half-open responder made it refuse its own peer
**Root cause:** `Connection::abortTxNow` (the GUI's Stop TX, `App::stopTxNow`) keeps a CONNECTED session
established but cleared `connect_ack_frame_` and `responder_handshake_wait_ms_` - a leftover from when the cached
CONNECT_ACK drove a timed re-send (b2d8e857), which Stop TX had to stop. The cache is now replayed only for the
peer's own CONNECT retry. Pressed while the responder's CONNECT_ACK was keyed, Stop TX also cut that ACK: the
initiator retried CONNECT, `handleConnect` found no cache and sent its own session's peer CONNECT_NAK ("busy").
The initiator gave up; the responder sat half-open until the 240 s timeout.
**Fix:** `abortTxNow` no longer clears them; every path that leaves the session clears them (`enterDisconnected`),
and authoritative peer traffic retires the cache as before.
**Evidence:** `ConnectionAdaptive` `test_stop_tx_keeps_cached_connect_ack_replay`: half-open responder, Stop TX,
the peer's CONNECT retry: before, a CONNECT_NAK; after, the cached CONNECT_ACK. ctest 186/186 (Windows Release).

### BUG-QUEUED-FILE-DROPPED-SILENTLY (FIXED 2026-12-10; found in the Windows bug sweep's session-lifecycle audit) — P3 (protocol, GUI/TNC): an accepted queued file could be dropped with no result
**Root cause:** `Connection::sendFile` returns true and queues the file (`queued_file_path_`) when the station
does not hold a clear data turn; a true return owes the caller a terminal file-sent result (the failed start
in `tryStartQueuedFileIfReady` pays it). Five other paths cleared the queue with no result: the local cancel
(`cancelFileTransfer`: with only a queued file `had_active_transfer` was false, so nothing was reported), the TX
abort (`abortTxNow`), the peer's FILE_CANCEL (`handleFileCancel`: our queued file alone made it act), the
session's end (`enterDisconnected`) and `reset()`. Reachable in a plain QSO: the IRS queues a file while the
peer sends, then either operator cancels. A TNC host matching completions in order (`TncBridge::file_kinds_`)
kept a stale entry until disconnect and paired the next file's result with the wrong kind.
**Fix:** `Connection::failQueuedFile(reason)` clears the queue and reports `on_file_sent_(false, reason)`; all
five paths call it, after the in-flight file's own result so completions stay in submission order. (The peer's
FILE_CANCEL no longer touches the queued file at all since BUG-FILE-CANCEL-NAMES-NO-TRANSFER.)
**Evidence:** `ConnectionAdaptive` `test_queued_file_dropped_reports_failure`: queued file, then each of the five
drops: 0 results before, exactly one failed result after. ctest 186/186 (Windows Release).

### BUG-DESCRIPTOR-CW-UNBOUNDED (FIXED 2026-12-10; found in the Windows bug sweep's off-air parsing audit) — P3 (robustness, INV-OFFAIR-001): a burst descriptor's codeword count was taken raw
**Root cause:** `ControlFrame::deserialize` refused a BURST_HEADER naming no wire data mode, but not one naming a
frame size no sender sends: `payload[1]` (codewords per frame, every sender sanitizes it to 1..16) went raw into
`pending_total_cw_` (`StreamingDecoder::applyBurstDescriptor`, which sizes the next frame) and `desc.hop_cw`, while
`setFixedFrameCodewords` clamped the same byte. A descriptor declaring 255 (anyone can transmit; the descriptor CRC
is integrity, not authenticity) made the receiver wait for a 255-codeword frame, longer than its 20 s ring.
**Fix:** `ControlFrame::deserialize` refuses a BURST_HEADER whose codeword count is outside
`[kMinFixedFrameCodewords, kMaxFixedFrameCodewords]`, as it refuses one naming no wire mode.
**Evidence:** CTest `BurstForgedDescriptor` (real encoder -> real decoder, clean channel): a forged descriptor, then
a QPSK R1/2 cw8 group of 3. Before: forged cw=255 and the group without its own descriptor (missed, or skipped by a
steady 500 Hz sender) -> pending frame 255 codewords, 0/3 frames; with cw=8 3/3. After: the forged descriptor
refused (0 consumed), 3/3 in all four arms. `FrameV2` pins 0 / 17 / 255 refused, 1 / 16 accepted.

### BUG-MONITOR-GATE-WINDOWS (FIXED 2026-12-10; found running the MC-DPSK join's gate) — P4 (tool, Windows): `tools/monitor_qso_gate.sh` could not score on Windows
**Root cause:** the script waited for the stations with `pgrep` (absent in Git Bash: `set -e` ended it after the QSO),
ran `build/ultra_replay` and `build/ultra` (MSVC: `build/Release`), and `make_replay_bundle.sh` ran `python3`.
**Fix:** BIN and Python found as `gui_qso_scenario.sh` finds them; the `pgrep` wait skipped where there is none (the
gate waits for the stations itself). macOS/Linux unchanged.
**Evidence:** `--score-only` on the two Windows MC-DPSK QSOs of BUG-MONITOR-MCDPSK-NO-JOIN: score tables, replays and
the intercepted file written.

### BUG-MONITOR-MCDPSK-NO-JOIN (FIXED 2026-12-10; open since 2026-12-07, the monitor's mid-QSO gate) — P3 (monitor): an MC-DPSK session was joined only by a frame that names the pair
**Symptom:** a monitor that tuned in on an MC-DPSK session showed almost none of its DATA: corpus cuts 0 of 115 DATA
frames after the cut, mixed-audio cuts 22 of 448 (only the control frames naming the pair, and what followed them).
A one-way file transfer acknowledges with tone ACKs, which carry no hash, so nothing ever named the pair.
**Root cause:** the seed solve (INV-MONITOR-SEED-001) covered compact OFDM DATA frames only. An MC-DPSK compact DATA
frame (INV-MCDPSK-FRAME-001) was decoded only by a receiver holding the session's addresses: the scout's MC-DPSK
decoder had none, so its compact path was off (`mcDpskCompactActive()` needed both hashes).
**Fix:** the same join by seed for MC-DPSK (INV-MONITOR-SEED-001, its MC-DPSK paragraph):
- `mcdpsk_frame::decodeSeedSearch` / `candidateFrameShape` / `rebuildFrame`: decode against the book's seeds, else
  solve a converged codeword's seed; a candidate must have VERSION_V2, a length that fits and a zero pad (the frame
  has no header CRC).
- `StreamingDecoder::decodeMcDpskCompactFrame`: the one place the first-frame, continuation and CFO-step-retry paths
  decode a compact frame. With the session's addresses it is the station's `mcdpsk_frame::decode`, unchanged; the
  search runs only with a seed book and no addresses (a monitor scout), counted by `mcDpskSeedSearchDecodes()`
  (0 on a station, asserted in CTest `MonitorStation_addresses`).
- One chirp carries one frame: its hypotheses' candidates are reported only when they agree on one seed, and that
  candidate fixes the burst's rung and geometry. Two defects this found on a recorded session: a candidate first frame
  left the listener at its configured rung (the burst's continuation frames were demodulated at the wrong one, lost),
  and each staging pass re-solved the same frame (4x the CPU). Now the first frame is final and the burst continues
  at the candidate's rung, past the two lost-first-frame tests a candidate answers (is this lock our burst at all).
- The book keeps every direction in the OFDM seed space (`ofdm_frame::ofdmSeedOfMcDpskSeed`), so a session's MC-DPSK
  and OFDM frames confirm each other; each waveform has its own 32-seed candidate hold, so one waveform's junk never
  evicts the other's real candidates.
- CPU bound (no Pi measurement): the live monitor solves only while its audio backlog is under 2 s
  (`MonitorRunner::kSeedSolveBacklogSamples`); past it a chirp is decoded against the known seeds only and the skip
  counted (`JoinStats::mcdpsk_solve_skipped`, `MonitorRunner::seedSolvesSkipped`, the prx stats line).
**Evidence (Windows):**
- GUI, `ULTRA_FORCE_WAVEFORM=MC_DPSK`, `tools/monitor_qso_gate.sh` (listen-only third station), 1 KB, the session ran
  DQPSK R1/4. Tuned in at 45 s (after the CONNECT_ACK, before the first DATA) - base 46796840 vs this fix on the same
  audio: AWGN -6 dB seed 61: 0 -> 17 of 17 DATA seqs, Good -6 dB seed 62: 0 -> 14 of 17 (the full follow also has 14:
  seqs 0, 1, 10 lost to fades). 0 unexplained, 0 misattributed, 0 unattributed frames; every late frame is one the
  full follow has (MONITOR_REF_AFTER_START_HELD 17/17, 15/15). Full follow unchanged: AWGN 17/17, the file EXACT.
- The recorded DQPSK GUI session (AWGN 0, seed 52) with its first 20 s (the handshake) cut: 0 -> 17 of 17 seqs and the
  file complete with the sender's CRC, from 2 candidates (seq 0, then seq 1 confirms).
- CPU per audio second (`prx --monitor`, process CPU time, one desktop core): full follow AWGN 0.333 -> 0.330, Good
  0.346 -> 0.356; tuned in at 45 s 0.206 -> 0.191, 0.205 -> 0.195 (a solved frame is final: no staging re-decodes).
- CTest `MonitorJoin` (codec, every rung: verified / candidate / rebuild / solve off / frame shape / seed mapping;
  noise 0, another session's 30 candidates all the frame sent), `MonitorStation_mcjoin` (end to end, the CPU bound:
  2 skips for 2 chirps, joins once allowed), `MonitorStation_addresses` (the station counter). Full ctest 185/185.
- Varied content (Mac's step (a)): a recorded DQPSK GUI session through `tools/mcdpsk_seed_junk`: the 6 DATA bursts
  solved the true seed at DQPSK cw4, 0 junk in the other 48 hypothesis decodes; 20 different 16-FSK-F frames at 10/20
  dB: 200 of 201 chirps solved at 16-FSK-F cw3, 0 converged in the 1,005 other-hypothesis decodes - the earlier x46 /
  x43 repeats were one frame's content.
**MEASURED 2026-12-10 (Windows, `tools/mcdpsk_seed_junk`: production MCDPSKWaveform at the session profile, every
first-frame hypothesis 16-FSK / 16-FSK-F / DQPSK x cw 3 / 4 after each chirp `detectSync` finds, turbo with
`solve_crc_seed`; AWGN -15..+20 dB in 3 kHz):** positive controls solve their own seed at the matching hypothesis only
(16-FSK cw3 120/140, 16-FSK-F cw3 720/840, DQPSK cw4 80/140). Junk inputs - PING + noise, CONNECT, an OFDM DATA frame,
PING + 10 tone ACKs: 0 converged in 20,160 hypothesis decodes (95 % bound 1.5e-4 per hypothesis); tone ACKs alone
trigger no chirp detection; PING + digital silence 0; PING + 1500 Hz carrier: DQPSK cw3 / cw4 converge
(deterministic, 1 of 1 each). The one structured junk source: a real 16-FSK-F frame read at the 16-FSK hypotheses
(100-trial run: cw3 46/793, cw4 43/793 converged, all at 10-20 dB, 2 seeds repeated x46 / x43: deterministic per frame content; 20-trial run 11 + 10).
Every junk convergence (112: 89 + 21 from the 16-FSK-F frames, 2 from the carrier) FAILED the local test (VERSION_V2 flag, length <= capacity, zero pad): 0 local-passing
junk candidates. CPU: 0.24 s per chirp for all 6 hypotheses on one desktop core (max 0.25 s, low SNR included: the
turbo's early stop), 1.7 % of the longest hypothesis frame's 14 s; a Pi not measured.

### BUG-GATE-RECORD-WINDOWS-NO-FILES (FIXED 2026-12-10; found recording sessions for BUG-PRX-NO-SESSION-OFDM-DATA) — P3 (tool, Windows): `gui_qso_scenario.sh --record` wrote no recording on Windows
**Root cause:** a station writes its `-rec` files (OUT/<station>_{rx,tx}.f32) in its clean exit. The gate stops the
stations with `stop_bin_processes ultra_gui`: `pkill` on macOS/Linux, a SIGTERM that SDL turns into SDL_QUIT (clean
exit); `Stop-Process -Force` on Windows, which terminates the process: no exit path, no recording, unflushed logs.
**Fix:** on Windows `ultra_gui` creates a manual-reset event `Local\ultra_gui_quit_<pid>` and its main loop tests it
once per frame with a zero timeout (a kernel object test: no IO, never waits; the render loop's isolation rule) and
ends the loop as SDL_QUIT does (`main_gui.cpp`). The gate sets each station's event, waits up to 20 s for it to exit,
then forces what is left. macOS/Linux unchanged.
**Evidence:** Windows, AWGN 20, 2 KB, `--record`: before, no `.f32` (Good 20 run of 2026-12-10); after, all four files
("Recording saved" in both logs), and `ultra prx --monitor OUT/bravo_rx.f32` decodes 8 of the 8 DATA frames bravo
delivered.

### BUG-PRX-NO-SESSION-OFDM-DATA (FIXED 2026-12-10) — P3 (tool): `ultra prx` decoded almost no session OFDM DATA
**Fix:** `ultra prx` without `-w` / `-m` / `-r` runs the monitor station (`MonitorStation`, the session follower `prx
--monitor` runs: a `ModemEngine` per followed direction, set up by the session events heard on the air) over the
recording after its rung receivers, and adds the frames only the monitor decoded (receiver `OFDM session`,
`OFDM-500 session`, `MC-DPSK session`); a frame a rung receiver also decoded within 4.5 s keeps the rung receiver's
line. The rung receivers are unchanged (CliLoopback's lone frames). One more defect on the way: prx set the process
flag `sync::preferChirpAcquisitionWithoutHandshake` (handshake-less receivers: group starts only on a chirp) for the
whole run; a monitor run under it lost every warm group sent without a chirp anchor (Good 20: 12 of 18 DATA frames,
not 18). prx now sets it around its rung receivers and clears it (`sync::restoreStructureAcquisition`) before the
monitor, which acquires as a station does.
**Evidence (Windows, GUI sessions recorded by OTASim's listen-only station, `gui_qso_scenario.sh --monitor-listener`,
`ultra prx OUT/monitor_rx.f32`; DATA frames = unique ARQ sequence numbers the receiving station delivered):**
wideband Good 20 seed 42, 8 KB (16QAM/8QAM): before 0 of 18, after 18 of 18 (+ the 2 resends, reported at their own
time); 500 Hz AWGN 20 seed 43, 4 KB: before 0 of 11, after 11 of 11; wideband ITU Moderate 15 seed 44, 4 KB (QPSK R2/3): before 0 of 12, after 12 of 12. Run time +14 s on the
54 s Good recording (3 min 25 s before: 19 rung receivers). CTest `CliLoopback` (new check `prx_default_monitor`:
the default runs the monitor and a frame the rung receivers decoded is reported once, under the rung).
**Original entry:**
`ultra prx` ("decode every frame") decoded 7 of 46 OFDM DATA frames on four corpus recordings (wideband Good 20 /
Good 5 / Moderate 15, 500 Hz AWGN 20: 1 / 6 / 0 / 0 of the stations' 12 / 20 / 8 / 6), all through the OFDM decoder
its MC-DPSK session receivers run beside theirs: they alone had the session addresses (a session's compact OFDM
frames seed their CRC from the two callsign hashes since 2026-11-12). Its OFDM receivers got the addresses and
PHY_MASK_V1 on 2026-12-07 (`src/main.cpp`, with `-s/-d`; a descriptor also sets the interleaver per group): still 7.
The cause: each receiver is joined to a connected session from the first sample, locks on the PING / handshake
chirps as OFDM anchors, and its state never follows the session's. A receiver driven by the events a listener can derive from the
air decodes them (replay with the journal cut to the connect pick, PHY mask and session state: 159 of 160 DATA
frames over 12 corpus sessions). Fix: `prx` becomes the monitor's session follower over a file
(`docs/MONITOR_MODE_DESIGN_2026_12_07.md`). The GUI's `--monitor-ofdm` developer flags joined the same way (removed
2026-12-07: the GUI's Monitor mode follows sessions like `prx --monitor`).
**UPDATE 2026-12-07:** `ultra prx --monitor` is that follower (`MonitorStation`, CHANGELOG "Monitor mode steps 1-2"):
264 of 279 corpus DATA frames from the two recordings of each case, the one-direction replay bound, 0 false. prx's
default receiver set is unchanged; close this when the default becomes the monitor (with the GUI / TNC monitor,
step 4). Step 4 (the GUI / TNC monitor) landed 2026-12-07 on the same `MonitorStation`; prx's default is still the
brute-force set (CTest `CliLoopback` runs it).

### BUG-AUDIO-INPUT-DEVICE-CROSS-THREAD (FIXED 2026-12-10; threading sweep) — P4: the capture device's id was closed and reopened on one thread while a session's end paused it on another
**Root cause:** `AudioEngine::input_device_` / `input_queue_mode_` were plain fields. The render thread closes and
reopens the capture device (the GUI's audio reset, `app.cpp` settings callback; its input recovery; `startRadioRx` /
`stopRadioRx`; ultra_tnc's start / stop on its main loop) and dequeues from it (`getRxSamples`, queue mode). The
station's quiesce hook (`StationFrontend::quiesce_input`, StationCore at a session's end, under the protocol mutex on
a decode / feed / tick thread) calls `pauseInput` / `drainInput` / `resumeInput`, which read the id and run a
two-step pause/resume on `capturing_` / `resume_capture_after_pause_`. Unordered: a quiesce racing a reopen could act
on the closed id or, as SDL2 reuses device slots, pause the newly opened device. The output device crosses no thread
(opened, started and stopped on the render / main loop only).
**Fix:** `AudioEngine::input_device_mutex_` (recursive: `openInput` closes first) around every use of the input
device and its mode, the pause/resume pair included. SDL's capture callback never takes it, so holding it across
`SDL_CloseAudioDevice` (which waits for that callback) cannot deadlock; the RX callback the capture thread could call
is unset everywhere.
**Cost:** `quiesce_input` runs under the protocol mutex; one that meets a render-thread reopen now waits out
`SDL_OpenAudioDevice` (~50-300 ms on CoreAudio) with that mutex held, stalling the decode thread holding it for as long.
Rare (a session's end during a device reset) and inside the 20 s receive ring; the price of ordering the two.
**Evidence:** code reading (no CTest opens an SDL device). `ultra_gui` / `ultra_tnc` build clean.

### BUG-TNC-SHUTDOWN-ORDER (FIXED 2026-12-10; threading sweep) — P3: at exit ultra_tnc closed its audio and the server's wakeup socket while the decode thread could still key or post
**Root cause:** `main` stops `server` -> `bridge` -> `station`, but the ModemEngine's decode thread lives until the
station's destructor joins it. Meanwhile a frame it decodes can still:
- key through `UltraTNCStation::queueTx` (a burst or tone ACK inside `onRxData`) while `stop()` on the main thread
  closes and resets `ota_audio_` (a `unique_ptr`: use-after-free) or the sound device, and clears `output_enabled_`
  (a plain bool StationCore's `tx_active` also reads on the decode thread);
- post a modem event to the server (`enqueueModemEvent` -> `wakeReactor`, unlocked read of `wakeup_write_fd_`) while
  the reactor, exiting, closes that socket in `closeServerFds` - a write to a closed descriptor the OS may already have
  handed to something else.
**Fix:** `UltraTNCStation::tx_gate_mutex_`: `queueTx` holds it for its whole body and refuses once `running_` is
false; `stop()` takes it before closing the audio, so it waits out a transmission in progress and turns away every
later one. `output_enabled_` is atomic. `TNCServer::wakeup_write_mutex_` orders `wakeReactor` against the pipe's
open and close. Lock order: protocol mutex -> TX gate -> `tx_state_mutex_` (leaf); the wakeup lock is a leaf.
**Evidence:** code reading (thread audit of the TNC host path; the decode thread's lifetime from ModemEngine's
destructor, the exit order in `main`). No CTest reaches the exit path under traffic; full ctest (TNC tests included)
passes.

### BUG-TNC-TX-STATE-CROSS-THREAD (FIXED 2026-12-10; threading sweep) — P3: ultra_tnc's TX bookkeeping and OTASim status were shared by three threads with no lock
**Root cause:** `UltraTNCStation::queueTx` (`tools/ultra_tnc.cpp`) runs on whichever thread keys: the main loop's
`ProtocolEngine::tick` (queued frames, sent outside the protocol mutex), a decode thread (a burst or tone ACK keyed
inside `onRxData`), and the TNC server's reactor thread - a host CONNECT / DISCONNECT keys from inside the command
(`TNCBridge::disconnect` -> `ProtocolEngine::disconnect` -> `Connection::disconnect` -> `handleTxFrame`, which calls
`on_tx_data_` directly when not deferred; `startConnect` -> the PING callback). Unlike the GUI (which posts
off-thread TX to its render thread, `applyStationTx`), the TNC keyed in place. Shared with no lock:
- `last_tx_audio_` / `tx_audio_seen_` (hardware path): written by `queueTx`, read and written by the main loop's
  `receiveBlankedWhileKeyed` under `input_audio_mutex_` only - the half-duplex receive blanking could read a torn or
  stale key-down time.
- `last_ota_text_` (a `std::string`), `last_ota_state_`, `ota_status_seen_` (`--sim-audio`): `reportOtaStatus` runs
  from the main loop every 20 ms and from `queueTx` when the OTASim backend is down - two concurrent string
  assignments can corrupt the heap.
- `noteTxQueued`: a load then a store on `tx_keyed_until_ms_`; two keying threads could lose a key-down extension.
**Fix:** `UltraTNCStation::tx_state_mutex_`, a leaf lock (nothing taken under it) around those fields and
`noteTxQueued`'s read-modify-write.
**Evidence:** code reading (thread audit of the TNC host path, both sides traced to their threads). No CTest reaches
`UltraTNCStation` (it lives in the tool's translation unit); the TNC scenario CTests run through it. Two shutdown-only
races the same audit found (`ota_audio_` reset and the server's wakeup fd closed while the decode thread can still
key or post) are separate (BUG-TNC-SHUTDOWN-ORDER).

### BUG-APP-TX-DRIVE-CROSS-THREAD (FIXED 2026-12-10; threading sweep) — P4: the software-ALC callbacks read the operator's TX drive while the settings window wrote it
**Root cause:** the settings window edits `App::settings_` in place on the render thread (`settings_window_.render(
settings_)`; the TX drive slider writes `settings_.tx_drive`). The software-ALC callbacks read that value as their
baseline on the protocol's threads (under its mutex: `resetSoftwareAlc` on a connection change, `handleDriveAdvisory`
on a tone ACK's drive advisory - decode, feed or tick thread). An unsynchronized float read (UB; on x86 it cannot tear,
so no wrong drive was seen). The TX queue's own read (`effectiveTxDriveForContext`) is not affected: off-thread TX is
posted to the render thread (`applyStationTx` -> `posted_tx_`).
**Fix:** `App::tx_drive_baseline_` (atomic), published by the render thread at load and after every settings draw;
the two ALC callbacks load it. Render-thread readers keep `settings_.tx_drive`.
**Evidence:** code reading (no CTest reaches `App`); `ultra_gui` builds clean.

### BUG-APP-FILE-STATS-CROSS-THREAD (FIXED 2026-12-10; threading sweep) — P3: the GUI's file-transfer clock and goodput were written on a decode thread and read by the render thread
**Root cause:** the GUI decodes asynchronously (`app.cpp`: `setSynchronousMode(false)`), and the protocol emits its
file callbacks on the thread that handed it the frame - a decode thread. `App`'s FileProgress / FileReceived /
FileSent callbacks wrote `last_effective_goodput_bps_`, `last_goodput_label_` (a `std::string`),
`last_received_file_`, the transfer clock (`file_transfer_start_time_`, `rx_transfer_clock_armed_`,
`last_progress_milestone_`) and the pending send (`pending_file_tx_path_`, a `std::string`, and its byte count). The
render thread reads the goodput and its label every frame (`App::render`, the stats line), arms the transfer clock at
an incoming burst (`renderOperateTab`) and sets the pending send (`startFileSend`). No lock: concurrent `std::string`
write and read (the labels fit the small-string buffer, so a use-after-free was unlikely; a torn label or clock
was not), and `startFileSend` stored the pending path only after `sendFile` returned.
**Fix:** `App::file_stats_mutex_`, a leaf lock around every access to those fields (never held across `protocol_`,
`appendRxLogLine` or the cancel drain); the callbacks take a snapshot under it and build their log lines after;
`startFileSend` records the pending send before `sendFile` and clears it if the send does not start.
**Evidence:** code reading (the GUI's async decode + the protocol's emit-on-caller-thread dispatch + the per-frame
render read). No CTest: `App` needs the SDL/ImGui front end. Full ctest unchanged (the GUI path is not under it);
`ultra_gui` builds clean.

### BUG-RX-COMPLETE-TIME-CROSS-THREAD (FIXED 2026-12-10; threading sweep) — P4: the last decode's time was a plain time_point shared by the decode threads and the keying thread
**Root cause:** `ModemEngine::last_rx_complete_time_` is written by the decode threads - the primary's and, under
dual-listen, the listener's - as they deliver frames (`deliverFrame`, `notePingHeard`, the core callbacks in
`modem_dual_listen.cpp`), and read on the TX path by whichever thread keys a frame (`postProcessTx` ->
`peerTxReleaseRemainingMs`, INV-TX-RELEASE-001: a peer whose VOX still holds its transmitter keyed stretches the
lead-in). No lock covered it: write-write between the two decode threads and write-read against the keying thread
(UB; on 64-bit hosts the value cannot tear in practice, so the lead-in was not seen wrong).
**Fix:** `std::atomic<std::chrono::steady_clock::time_point>` (lock-free, 8 bytes); the reader loads it relaxed, as
it does the carrier sense's own timestamps beside it.
**Evidence:** CTest `ResetFeedRaceRxTime` (`ULTRA_RESET_FEED_MODE=rxtime`, new): PINGs decode on the engine's decode
thread (each writes the time) while another thread keys CONNECT frames with a 400 ms peer release announced (each
reads it), ~4700 keyings. A sanitizer probe: MSVC passes before and after; fail-before not observed here. TSan on the
Mac pending.

### BUG-ENGINE-SESSION-FLAGS-CROSS-THREAD (FIXED 2026-12-10; threading sweep) — P4: the decode thread read the engine's connected flag while the session thread wrote it
**Root cause:** `ModemEngine::connected_` and `handshake_complete_` were plain bools. `setConnected` /
`setHandshakeComplete` write them on whichever thread moves the session (under `tx_mutex_` since
BUG-ENCODER-CROSS-THREAD), while the decode thread reads `connected_` outside that lock when it delivers a handshake
frame (`modem_dual_listen.cpp`: a CONNECT heard while not connected names the call's bandwidth,
`setCallNarrowband`), and the GUI polls `isConnected()` from the render thread. The decode thread's read is ordered
after a write by the decoder's ring mutex (the setter's decoder calls take it), but nothing orders it before the next
write: an unsynchronized pair (UB). Practical effect bounded: a CONNECT heard during a session edge could take the
bandwidth decision on either side of it.
**Fix:** both are `std::atomic<bool>`; their writers stay under `tx_mutex_`, so the TX path still sees a session
change as one step.
**Evidence:** CTest `ResetFeedRaceConnectRx` (`ULTRA_RESET_FEED_MODE=connectrx`, new): CONNECTs decode on the engine's
decode thread and, right after each delivery, another thread toggles connected + handshake. MSVC passes before and
after (4/4 delivered, 4 toggles); the arm is a sanitizer probe, and its fail-before was not observed here. TSan on
the Mac pending.

### BUG-TX-PLAN-FIELDS-CROSS-THREAD (FIXED 2026-12-10; threading sweep) — P2: a frame keyed during a waveform crossing went out on one waveform at the other's constellation
**Root cause:** BUG-ENCODER-CROSS-THREAD put the encoder and its session setters (`setConnected`, `setWaveformMode`,
`setDataMode`) under `ModemEngine::tx_mutex_`, but other writers of the fields the TX plan reads did not take it:
`crossConnectedWaveform` (the waveform follow's crossing: writes `data_modulation_`, `data_code_rate_` and `config_`,
then switches the waveform), `setHandshakeComplete`, `setConnectWaveform`, `setMCDPSKProfile`,
`transmitNextOnRobustWaveform`, `transmitNextLight`, `setBurstTransportRxEnabled`. The crossing runs from a protocol
callback (a decode thread or the tick, under the protocol's mutex); the tick's queued-frame send
(`ModemEngine::transmit`) runs outside that mutex. A frame planned between the crossing's data-mode write and its
waveform switch was keyed on the old waveform at the new waveform's constellation - an OFDM frame at 16-FSK-F, which no
receiver decodes.
**Fix:** those writers hold `tx_mutex_`; a transmit now sees the crossing before it or after it, never inside it.
**Evidence:** CTest `ResetFeedRaceCrossing` (`ULTRA_RESET_FEED_MODE=crossing`, new): one thread transmits as the tick
does while another crosses OFDM QPSK R1/2 <-> MC-DPSK 16-FSK-F R1/4. Before (MSVC Release): 3/3 FAIL, 326-374 of
~1100-1260 frames keyed on OFDM at 16-FSK-F. After: 3/3 PASS, 0 of ~1400-1800 frames across ~400-570 crossings.
(`ModemEngine::lastTxPlanForTesting` reports the plan each `transmit` keyed.) TSan on the Mac pending.

### BUG-BURST-GROUP-SIZE-CROSS-THREAD (FIXED 2026-12-09; threading sweep, found by TSan on toneack) — P3: the decoder's fallback burst group size was set off the decode thread
**Root cause:** `ModemEngine::setDataMode` (any thread that changes the session: the feeder in a tone CONNECT_ACK
callback, the main loop's tick, a decode thread delivering a frame) called `StreamingDecoder::setBurstGroupSize`,
which read `descriptor_group_size_locked_` and wrote `burst_group_size_` with no lock. Both are the decode thread's:
it sets the lock on a BURST_HEADER, clears it at every group end, and collects groups by the size (TSan, Mac, toneack
rep 3: the read in setBurstGroupSize against the write in processBuffer under the ring mutex). A bool and an int; no
crash path found: the size is sanitized, and a torn decision could at worst apply the fallback size to a group in flight
(phantom frames / misplaced deinterleaving, the failure the lock exists to stop).
**Fix:** requested/applied, as INV-DECODER-OWNER-001: `setBurstGroupSize` posts `req_burst_group_size_` under the ring
mutex; `applyPendingBurstGroupSizeLocked` applies it on the owner (at once when `ownerContextLocked()`, else at the
boundary right after `applyPendingActiveBurstDescriptorGeometryReset`), where the descriptor-lock rule is decided on
the thread that owns the lock. Every other decoder setter reached from `setDataMode` / `setConnected` /
`setWaveformMode` was checked: atomics, the ring mutex, or the CFO tracker's own lock.
**Evidence:** CTest `ResetFeedRaceGroupSize` (`ULTRA_RESET_FEED_MODE=groupsize`, new): the engine's decode thread
decodes descriptor-led 2-frame OFDM bursts, fed in real time, while a session thread calls `ModemEngine::setDataMode`
(~840 times over three bursts); then the thread stops and the last two bursts must deliver whole groups (3/3 PASS,
~20 s; the wait for them is bounded by work, 60 s ceiling, so a sanitizer-slowed decoder has the time it needs). On MSVC the arm passes before and after (no
TSan); its fail-before is the toneack TSan report. TSan of the new arm on the Mac pending.
Seen while writing it (not fixed, not proven harmful in a session): in a connected OFDM session every
`ModemEngine::setDataMode`, even to the mode in force, goes through `setConnectedOFDMMode` and rebuilds the decoder,
which loses a burst in flight (the arm loses every burst it races over).

### BUG-ENCODER-CROSS-THREAD (FIXED 2026-12-09; threading sweep) — P1: two threads used the TX encoder at once; a session change freed the waveform an encode was using
**Root cause:** `StreamingEncoder` has no thread of its own and no lock; `ModemEngine` let any thread use it. The
protocol keys a queued frame from the main loop OUTSIDE its mutex (`ProtocolEngine::tick`: `on_tx_data_` ->
`StationCore` -> `ModemEngine::transmit` -> `StreamingEncoder::setMode` / `setDataMode` / `encodeFrame`), while a
frame or tone ACK delivered on a decode or feeding thread runs the protocol under that mutex and, from inside it,
changes the session (`setConnected` / `setWaveformMode` / `setDataMode` -> `StreamingEncoder::setMode` /
`setOFDMConfig`, which call `createWaveform()` and replace `waveform_`) or keys a burst (`transmitBurst`). The
protocol's mutex orders those callers against each other, never against the tick's send. An encode on the main loop
could run on a waveform another thread had just freed.
**Fix:** `ModemEngine::tx_mutex_` (recursive), held by every `ModemEngine` function that touches the encoder or the
TX configuration it reads (the `transmit*` family and its steps, `setConnected`, `setWaveformMode`, `setDataMode`,
`setMcDpskSessionAddresses`, `setFixedFrameCodewords`, `setCarrierLdpcInterleaver`, `setOFDMConfig`,
`setMCDPSKConfig`, `setPaprReductionEnabled`, `forceNextFrameFullPreamble`, `applyControlBandwidth`,
`voxTriggerFill`). Lock order: protocol mutex -> TX mutex -> a decoder's ring mutex; nothing holding the TX mutex
calls the protocol, no thread takes it while holding a ring mutex, and only the destructor joins threads.
**Evidence:** CTest `ResetFeedRaceEncoder` (`ULTRA_RESET_FEED_MODE=encoder`, new): one thread transmits fixed data
frames as the tick does, another changes the session (waveform, data mode, CONNECTED off/on + handshake). Before, MSVC
Release: 3/3 crashed (0xC0000374 heap corruption, 0xC0000005 access violation; 8/8 crashed across the first probe
runs). After: 5/5 pass, ~600 frames encoded against ~100-300 session changes a run. TSan on the Mac pending.

### BUG-FILTER-CALLSIGN-CROSS-THREAD (FIXED 2026-12-09; threading sweep, code reading) — P2: the RX address filter's callsign was reassigned under the decode thread
**Root cause:** `ModemEngine::deliverFrame` runs on a decode thread (the decoder's frame callback, inside its pass) and
bound a reference to `filter_callsign_`, a `std::string`, to match every decoded frame's address.
`ModemEngine::setLocalCallsign` reassigns it at runtime from another thread: the GUI's settings (`App`, callsign
changed) on the render thread, the TNC host's MYCALL (`ultra_tnc`, `setLocalCallChangedCallback`). Both run the decode
thread asynchronously (`setSynchronousMode(false)`). A reassignment past the small-string buffer frees the buffer the
filter is reading: a use-after-free, the same class as the log prefix (BUG-LISTENER-SETTINGS-CROSS-THREAD).
**Fix:** `filter_callsign_` is an `AtomicLabel` (`include/ultra/log_prefix.hpp`, the log prefix's type, renamed for
both uses; `LogPrefix` is its alias): an atomic pointer to an interned, never-freed string; `deliverFrame` copies it
once per frame.
**Evidence:** code reading (writers and the decode-thread reader above). CTest `ResetFeedRaceCallsign`
(`ULTRA_RESET_FEED_MODE=callsign`, new): a host thread changes the callsign ~1900 times (to a value past the
small-string buffer and back) while the decode thread delivers PINGs; MSVC Release passes with and without the fix
(fail-before not observed); TSan verdict on the Mac pending.

### BUG-FORCED-PROFILE-MCDPSK-RUNG-UNPINNED (FIXED 2026-12-09; found in review 2026-12-06) — P4: a forced MC-DPSK profile still changed rung
**Root cause:** `Connection::rateAdaptationActive()` freezes the OFDM controllers under an operator's forced profile
(CONNECT fields, an environment force, `ULTRA_LOCK_RATE`), and `waveformFollowActive()` read the environment half of
it, but the MC-DPSK rung actuators read neither: the sender's timeout fallback (`maybeFallBackMcDpskRungOnTimeout`),
the receiver's rung command (`maybeObeyMcDpskRungCommand`) and the TURN_REQUEST retry step-down moved a forced DQPSK
session to 16-FSK-F / 16-FSK. A forced MC-DPSK measurement was not pinned.
**Decision (Mac, 2026-12-09):** the MC-DPSK survival moves yield to the operator's pin, as the OFDM ladder and the
follow do; a close retry keeps stepping down (control, the session is ending).
**Fix:** one predicate, `Connection::dataProfilePinned()` (adaptation off, the CONNECT-fields pin, an environment
force, `ULTRA_LOCK_RATE`), read by `rateAdaptationActive`, `waveformFollowActive` (which now also honours the
CONNECT-fields pin through it, as `waveform_follow_allowed_` already did), `applyMcDpskTxModulation` (every MC-DPSK
rung move), `maybeFallBackMcDpskRungOnTimeout` and the TURN_REQUEST retry's step.
**Evidence:** CTest `WaveformFollow` (`test_forced_mcdpsk_profile_holds_its_rung`): a DQPSK session, pinned and
unpinned, through the receiver's 16-FSK command, a silent timeout and a TURN_REQUEST retry into silence. Before: all
three pinned cases moved the rung; after: pinned holds DQPSK, unpinned steps as before.
### BUG-GENIE-TRACE-GLOBAL-RACE (FIXED 2026-12-09; Mac TSan, `ResetFeedRaceToneAck` rep 3) — P4: two decode threads wrote one process-wide diagnostic struct
**Root cause:** `ultra::genie::eqTrace()` (`src/ofdm/genie_tx_capture.hpp`) was one process-wide `EqTrace`, and every
OFDM decode path tags its `.site` unconditionally (11 sites in `streaming_ofdm_decode.cpp` and
`streaming_burst_interleave.cpp`), the tracer (`ULTRA_EQ_TRACE=1`) on or off. With dual-listen two decode threads run
those paths at once: TSan, the listener's `demodulateDataFrame` ("data-main") against the primary's
`runControlFirstOfdmPeek` ("ctrl-first-peek"). An aligned pointer store, harmless in practice, but undefined
behaviour, and it made `ResetFeedRaceToneAck` flaky under TSan. `passContext()` had the same shape (written per pass
when a diagnostic is armed).
**Fix:** both are `static thread_local`: a decode pass and its trace belong to the thread that runs it; the
environment is read once per thread and the trace ordinals count per thread.
**Evidence:** TSan `ResetFeedRaceToneAck` (Mac, pending x5); Windows full ctest 178/178.

### BUG-LISTENER-SETTINGS-CROSS-THREAD (FIXED 2026-12-09; Mac TSan, `ResetFeedRaceToneAck`) — P2: the engine re-applied its decoder settings to a running listener
**Root cause:** `ModemEngine::applyStoredDecoderSettings` runs on every session start (`setConnected` ->
`updateDualListen`) and every dual-listen role flip (`setWaveformMode`), on whatever thread made the call - the
feeder inside a tone CONNECT_ACK's callback, the protocol tick, the GUI. Its target is the listener, whose decode
thread is already running. The ownership change (INV-DECODER-OWNER-001) missed the members it writes:
`burst_transport_rx_`, `harq_buffer_`, `use_carrier_ldpc_interleaver_` (written under the ring mutex, read by the pass
without it), `real_time_audio_` (plain bool), and the log prefix: a `std::string` every thread of the decoder prints,
which a runtime callsign change reassigns (`App` settings -> `ModemEngine::setLogPrefix`). A reassigned string can
free the buffer a logging thread is reading: a crash risk. TSan (Mac): `ResetFeedRaceToneAck` 1 race,
`setBurstTransportRxEnabled` (feeder) vs `checkIfReadyToDecode` (the listener's thread), present on main.
**Fix:**
- `burst_transport_rx_`, `harq_buffer_`, `use_carrier_ldpc_interleaver_`: a requested copy under the ring mutex,
  applied by the owner at its boundary (`applyPendingModeLocked`). The decode thread's own carrier-LDPC call (the
  burst descriptor's flag) still takes effect at once.
- `real_time_audio_`: `std::atomic<bool>`.
- Log prefixes (`StreamingDecoder`, `SyncController`, `ModemEngine`): `LogPrefix` (`include/ultra/log_prefix.hpp`),
  an atomic pointer to an interned, never-freed string - any thread reads it, an assignment is one store.
- Already safe and unchanged: session addresses, the monitor CFO prior and rung ladder (atomics), the seed book
  (`monitor_mutex_`), the tone-ACK hooks (posted to the feeder, commit 8), `configureListener`'s setters.
**Evidence:** CTest `ResetFeedRaceListener` (`ULTRA_RESET_FEED_MODE=listener`, new): a session thread cycles
connect / role flip / end and changes the log prefix (past the small-string buffer), the HARQ buffer, the
carrier-LDPC flag and burst transport while both decoders run (~5500 cycles a run). MSVC Release does not crash
with or without the fix (3/3 each): the race verdict is TSan's (Mac, pending; before the fix `ResetFeedRaceToneAck`
reported it).

### BUG-CONNECTED-DATAMODE-OVERTAKEN (FIXED 2026-12-09; found building the monitor 2026-12-07) — P3: a connected OFDM receiver's data mode is overtaken by an older idle data-mode request
**Root cause:** the decoder has two request channels for its data mode: the connected OFDM mode
(`setConnectedOFDMMode`) and the descriptor channel (`pending_descriptor_*`), and the owner applies the connected
mode first at the top of `processBuffer` (`applyPendingConnectedOFDMMode`, then `applyPendingDescriptorDataMode`) -
unchanged by the ownership work. The descriptor channel has two writers: the session (`StreamingDecoder::setDataMode`,
which the engine calls with its idle profile - DBPSK R1/4 from its constructor under a non-default MC-DPSK config,
DQPSK R1/4 from `setConnected(false)`) and the decode thread's BURST_HEADER intercept. A session idle request that no
pass had consumed before the connect pick arrived was applied AFTER the pick and replaced it: the receiver ran QPSK
R1/4 ("Unsupported modulation 0, using QPSK") until a descriptor named the rung, and a lone first frame without a
descriptor was lost. Seen where no pass runs between the requests (the monitor, replay, synchronous receivers); a live
station consumes the idle request with the next audio chunk unless its input is quiesced across the turnaround.
**Fix:** requests apply in the order they were made. `setConnectedOFDMMode` drops a pending descriptor-channel change
the session posted before it (`pending_descriptor_from_air_ == false`); a change the intercept read off the air
(`pending_descriptor_from_air_ = true`, it names the group being received) still applies after the connected mode.
**Evidence:** CTest `ConnectedDataModeOrder` (new): a receiver set up in the station's order (CONNECTED, waveform,
PHY mask, then the pick QPSK R1/2) and one set up pick-first (`joinConnectedSession`), each fed a lone QPSK R1/2 data
frame with no descriptor. Before: the station-order receiver ran DBPSK R1/4 after its first pass and did not decode
the frame; after: both run the pick and decode it. Replay corpus and GUI A/B: Mac, pending.

### BUG-DECODER-MOD-GETTER-UNLOCKED (FIXED 2026-12-09; whole-codebase audit 2026-12-08, threading) — P4: the decoder's modulation/rate getters read the decode thread's fields without a lock
**Root cause:** `ModemEngine::getDecoderModulation` / `getDecoderCodeRate` read the primary decoder's plain
`current_modulation_` / `code_rate_` from the GUI's render thread (`app.cpp`, the RX panel), the monitor and replay,
while the decode thread writes them: at its boundary (`applyDataModeUnlocked`, `applyPendingConnectedOFDMMode`), in
rung trials (`setDecodeProfileLocked`) and inside one pass in the monitor rung ladder
(`recoverLoneFrameAtMonitorRungs`: a trial rung, then the restore). A formal data race, and the two fields were read
by two calls: a reader could pair one profile's modulation with another's rate. Display, monitor and replay only; no
TX or protocol decision reads them.
**Fix:** the owner publishes the pair as one word (`published_data_mode_`, `std::atomic<uint16_t>` = modulation << 8 |
rate, `StreamingDecoder::publishDataModeLocked`): after the boundary's applies, at the end of every pass (RAII, every
return: a rung trial and its restore inside a pass never show), and after `applyPendingConfigForTesting`. The getters
(`getModulation`, `getCodeRate`, the new `getDataMode` pair, `ModemEngine::getDecoderDataMode`) and the
constellation-modulation fallback read it; decode-thread reads keep the plain fields. The RX panel, the monitor and
replay read the pair with one call.
**Evidence:** CTest `ResetFeedRaceGetters` (`ULTRA_RESET_FEED_MODE=getters`): a connected OFDM receiver decodes
frames on its decode thread while a session thread alternates `setDataMode` QPSK R1/2 / 16QAM R2/3 every 7 ms and a
third thread polls the getters (~6x10^8 reads a run). Before (the same poll through the two old getters, MSVC
Release): torn pairs (16QAM R1/2, QPSK R2/3) in 2 of 3 runs; after: 0 of ~6x10^8 in 8 of 8 runs. TSan on the Mac:
pending.

### BUG-MCDPSK-TAIL-LOST-NO-ACK (FIXED 2026-12-09; found the same day in GUI logs, Mac) — P2: an MC-DPSK burst whose end-of-turn frame was lost was never acknowledged
**Root cause:** the receiver's ARQ answers a tone-ACK burst only at its end (`SelectiveRepeatARQ`, the tone-burst
plan: the message tail, a filled hole, a window's worth, or the decoder's end-of-turn frame,
`physical_turn_complete`), and keeps in-order frames before it silent - one keyup per turn, half-duplex ("a dropped
TAIL is recovered by the sender's RTO"). When the frame carrying `PHYSICAL_BURST_END` was lost, nothing answered the
frames that did decode: the sender waited out its timeout and resent the whole window. Mac GUI logs: 9 of ~60 runs
at Good -6/-2, behind a 300-1800 filter and at -10 dB; one -10 dB run waited 90 s for its first ACK.
**Fix:** `StreamingDecoder::finishMCDPSKCompactBurst` notes a connected MC-DPSK burst that delivered frames and none
that ended the turn, and releases the report once the burst's latest air end has passed (the slot it stopped at plus
the window's slots left, `maybeReleaseMcDpskTailReport` at the top of `processBuffer`, only while searching; a new
burst supersedes it): an exit on a slot read as noise may have misread a faded frame, and an ACK keyed before that
end could land on the sender's remaining frames. `ModemEngine::setMcDpskBurstTailLostCallback` ->
`ProtocolEngine::onMcDpskBurstTailLost` -> `Connection::noteMcDpskBurstTailLost` emits the turn's one ACK (the group
transaction of a turn's end: cumulative base, the hole bitmap), unless an ACK since already answered every DATA frame
delivered (`tone_ack_frames_since_ack_`).
**Evidence:** CTests `Protocol` (`test_burst_tail_lost_acknowledges_delivered_frames`: mid-burst frames get no ACK -
the mechanism; the report gets exactly one turn-complete ACK; a repeat or a report after a FINAL's ACK keys none) and
`DualListenEngine` (`checkBurstTailLost`: a real 16-FSK-F three-frame burst with its end-of-turn frame blanked
delivers 2 frames and reports once; with the frame present, no report). GUI A/B (Windows, main 2bd7eb63 vs fix,
`--channel good --snr-db -6 --cfo-hz 7.3 --file-kb 1`, seeds 41-46, concurrent pairs from separate binary folders),
receiver DATA frames whose next ACK came more than 15 s later: base 4 (34.5-45.5 s, seeds 41, 42, 44), fix 0; the fix
reported 6 lost tails, each ACKed at once. All 12 runs PASS; elapsed 2176 s base vs 2249 s fix (seed-to-seed fading
spread dominates; not a throughput claim).
**Sender side (same day):** the lost tail frame itself still waited for the sender's timeout - the ACK cannot mark a
frame above the highest received as a hole, and the MC-DPSK sender repaired in-flight frames on an ACK only in OFDM
(`repair_holes_on_ack = is_ofdm`). Each physical DATA round now records the seqs it carries for the first time (the
ARQ's next-seq watermark at its one monitor arm, `Connection::noteDataRoundArmed`); a tone ACK that acknowledges one
of them answers that round (`toneAckAnswersLastRound`), and only then does the next turn resend the round's
unacknowledged frames ahead of new data. A repeat of the ACK, an ACK of an earlier round, or one after an RTO-only
resend round (no new seqs) repairs nothing: a held or stale ACK cannot start a resend storm. CTest
`ConnectionAdaptive` (`test_mcdpsk_ack_answering_the_round_repairs_its_lost_tail`: fails before - the next round
carried only new data). GUI A/B (Windows, 3f842690 vs the repair, one pair at a time, 7.3 Hz, seeds 41-43; AWGN -3 /
Good -6 / AWGN -10 1 KB, Good 0 2 KB, AWGN 10 4 KB): 30/30 PASS; 4 frames repaired (2 runs), none a duplicate at the
receiver (every receiver duplicate in both arms follows a timeout resend); late ACKs (> 15 s) 0 in both arms. Clean
cells identical (AWGN -3 / -10 / 10: no repairs, no duplicates). Too few lost tails in 15 pairs for a throughput
claim. Mac, both commits against main f8f2762a (paired GUI, seeds 41-44): 40/40 PASS; ITU Good -6 dB 1602 -> 1194 s
(-25 %, every seed equal or faster), 5 tail ACKs and 8 repairs, ACKs later than 15 s 3 -> 0, sequence numbers received
twice 6 -> 2; Good 0 1651 -> 1625 s; AWGN -10 / -3 / 10 identical to the second. TNC sweep 33: 90/90 both, -1.3 %.

### BUG-MODEM-RESET-RACES-DECODE (FIXED 2026-12-09; open since 2026-12-08, whole-codebase audit, threading) — P2 (crash): a session-end reset on one thread races the modem's decode thread and the feed
`ModemEngine::setConnected` (and the decoder resets behind it) runs on whatever thread ends a session - the protocol
tick on the main loop (timeouts, the GUI operator's disconnect, ultra_tnc's tick), the decode thread for a received
frame - while the engine's own decode thread runs `processBuffer` and the feeding thread runs `feedAudio`
(`StreamingDecoder::feedAudio` feeds the tone-ACK monitor before its ring-buffer lock; `rx_decode_mutex_` is declared
and never used). PROVEN: CTest `ResetFeedRace` (`tests/test_reset_feed_race.cpp`, real PINGs fed at 10x real time,
`setConnected` toggled every 3 ms; Windows Release, 8 runs per arm): `ULTRA_RESET_FEED_MODE=sync` (synchronous decode,
resets between feeds on one thread - nothing concurrent) 0/8 crashes; `decode` (the engine's decode thread, resets on
the feeding thread - the main-loop pattern) 4/8 segmentation faults; default (resets on a thread of their own) 7/8.
TSan (Mac, 2026-12-08): sync 0 reports, decode 5-6, thread 0-1 (setConnected -> StreamingDecoder::reset / setMode
against processBuffer, searchForSync, planSyncSearch, the backstop, feedAudio). FIX (the decoder-ownership change):
docs/DECODER_OWNERSHIP_DESIGN_2026_12_08.md - the decode thread owns its applied state (mode, session, waveform,
decode state); setters write requested state under the ring mutex and the owner applies it at the top of each pass.
Commit 1 (setMode/setOFDMConfig/endCallBandwidth) took the crashes to 0/8 in every arm; commit 2 (reset() split,
atomic anchor flags, boundary generation, cursor re-apply, overflow post) passes all four arms 0/8 and full CTest.
TSan (Mac, 2026-12-09, 8c63aae5 on main 2bd7eb63, two runs per arm): sync, decode, thread, waveform 0 reports. The
fifth arm `toneack` (`ResetFeedRaceToneAck`, the session entered from the feeding thread by a tone CONNECT_ACK)
0/8 on Windows; under TSan it showed BUG-TONE-MONITOR-ARM-CROSS-THREAD (below, fixed on the same branch). TSan on
a99aa7f0 (commit 8): the monitor reports gone; one left in toneack, 2/2 runs - `reset()` clearing the light-sync
reject streak under M while the decode thread reads it outside M (`runSyncDetectors`). Commit 9 posts that clear
(and the same from `setMode()` / `expectFullOFDMAnchorOnce()`) for the owner, and leaves the warm-sync arrival
state to the owner's half of the reset. **Fixed:** TSan on commit 9 (5a2967dc): 0 reports in all five arms x 2 runs; GUI A/B 24/24 PASS, neutral; TNC
sweep 32 90/90 both (-0.3 %); replay IDENTICAL (CHANGELOG 2026-12-09). INV-DECODER-OWNER-001.

### BUG-TONE-MONITOR-ARM-CROSS-THREAD (FIXED 2026-12-09, found the same day; TSan on ResetFeedRaceToneAck, Mac) — P2: the tone-ACK monitor is armed and rewired from other threads while the feeder runs it
`ToneBurstAckMonitor` buffers and detects inside `StreamingDecoder::feedAudio` (the feeding thread: the GUI loop,
the TNC tick). `armToneBurstMonitor` / `rearmToneBurstMonitor` ran `arm()` on the caller's thread - the protocol's,
which in async mode is the decode thread delivering a PONG or a data burst's frames - writing `armed_`, the deadline
and the scan position while the feeder read and wrote them (TSan: 12-13 reports per run, `arm` against `feedAudio`
and `runDetectionPass`); the feeder's expiry could overwrite a fresh arm (a missed ACK). The decode thread read
`isArmed()` too (`streaming_ofdm_decode.cpp`, `streaming_sync_acquisition.cpp`), and the dual-listen role flip
(`ModemEngine::setWaveformMode` -> `applyStoredDecoderSettings`) re-installed the monitor's callback, acceptance
predicate and span provider on a decoder being fed. FIXED (commit 8 of the decoder-ownership change): the monitor
belongs to the feeder; arms and hooks are posted under a mutex of their own (an arm keeps the later deadline, a
re-arm replaces it, the deadline measured from the samples fed at the call) and applied at `feedAudio` entry, before
the append; other threads read the armed state and the detection count from atomics the feeder publishes. TSan: 0 reports on the toneack arm (2 of 2 runs).

### BUG-OFDM-FILTER-CHANNEL-UNMEASURED (fixed 2026-12-09; found tracing BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER) — P3: behind a narrow IF filter the receiver never commanded a rung
A wideband session behind a 300-1800 Hz IF filter entered OFDM QPSK R1/2. That rung cannot carry the filter: 27 of
the 59 carriers are removed. The receiver commanded no lower rung, because the rung command is gated on "the OFDM
channel has been measured", and that meant the LTS SNR estimator had reported. The estimator reports only above a
per-carrier S/N of 1, and the carriers on the filter's skirts ring past the cyclic prefix: every member's LTS-pair
noise read over half its signal (681 of 820 estimates refused). After two empty groups the follow crossed to 16-FSK.
Fix: a wire-proven group geometry, framed by a CRC-checked OFDM frame, counts as measured
(`connection_rate.cpp:207`). GUI, AWGN 20 dB behind 300-1800, 1 KB: the first empty group commands R1/4 and the
next decode 8/8; seeds 42 and 43 40 -> 250 bps; seed 41, whose members were not acquired, unchanged (CHANGELOG
2026-12-09).

### BUG-PING-SSB-FILTER-TRAINING-UNSEEN (FIXED 2026-12-09; open since 2026-12-08, found measuring the GUI gate's filter check) — P3: a PING behind an SSB filter narrower than its chirp is not answered
**Root cause (2026-12-09):** the PING check's noise arm (INV-PING-SPECTRAL-001) assumed one noise level in
every bin. Behind the filter the bins outside the passband hold only the rectangular correlators' leakage
from the passband - the same edge samples in every bin, so they move together: the OFDM LTS-pair test read
noise alone as an OFDM anchor (202 of 1000 filtered-noise windows), the excision's median fell among the
empty bins and excised the passband (10-30 bins), and the training went unseen.
**Fix:** each bin is read over the receiver's own noise in it, the carrier sense's learned per-bin floor
through the correlator's Dirichlet kernel (`ping_gap_spectral::binNoiseFor`); bins with no noise of their
own (outside the filter) are left out of every test, the others scaled to unit noise. The floor is the one
learned before the frame's up chirp (`StreamingDecoder::noiseFloorBeforeLocked`): the carrier sense learns a
weak frame into its floor while it plays (INV-PING-SPECTRAL-001 item 8).
**Evidence:** `ping_verdict_bench` through 300-2100 Hz, PINGs answered: AWGN -12..0 dB 14-18 -> 20/20, 20 m
bed 10-17 -> 19-20, ITU Good 11-18 -> 15-20 (= unfiltered); unfiltered cells within 1-2; CONNECTs after a
PONG called PINGs at 0 dB 0 -> 0 (the live-floor version: 11). GUI A/B through 300-2100 at -6 dB, seeds 41-45:
20 m bed PING retries 7 -> 0, connect ~40 s every seed (base 40-142), transfers 2/5 -> 3/5; ITU Good retries
3 -> 1. Through 300-1800 / 300-1500 (AWGN 20) the PING is answered first try (base: never a PONG); the CONNECT
after it is BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER. Replay corpus IDENTICAL, ctest 170/170 (CHANGELOG
2026-12-09).
**Symptom (2026-12-08):** a wideband caller behind a narrow IF filter at AWGN 20 never connected although the
receiver read a strong, clean chirp (900-2100 Hz: chirp_corr 0.72, gap_error 0; `train_visible=0`).
Measured (Windows, AWGN 20, seed 42, 4 KB): 300-2100 PASS; 300-1800, 300-1500, 900-2100 and 1250-1750 never
connected.

### BUG-NARROW-FIRST-ANCHOR-FALSE-FALLBACK (FIXED 2026-12-09; open since 2026-12-08, found in the tone CONNECT_ACK A/B) — P3 (500 Hz session start): the receiver's full-anchor wait accepts noise as DATA sync and loses the first group's chirp
**Root cause (2026-12-09):** half of the noise fallback locks read the group-start marker's sign. A marked
lock is sized as a whole burst member, skips the first-codeword LLR check and arms a descriptorless group:
the receiver spent a 4.6 s frame and a phantom group on noise. An unmarked noise lock costs half a preamble.
**Fix:** a fallback lock keeps the marker only when its score reaches what noise reaches once per hour of
searching, from the score's noise law over the geometry (0.70 at 500 Hz, 0.46 wideband;
`signal_policy::ltsPairNoiseThreshold`, INV-SYNC-STRUCT-007). Under it the marker is released and the frame
is judged as an unmarked one.
**Evidence:** the law against `detectDataSync` on in-band noise (`StreamingSignalPolicy`); replay corpus
IDENTICAL; GUI A/B 25 pairs (500 Hz AWGN 20 / ITU Good 10 behind a 500 Hz filter, wideband Good 5) 50/50 PASS,
500 Hz -2.2 %, ARQ timeouts 1 -> 0, 48 noise markers released. Neither arm lost a first group in 20 500 Hz runs
(the loss has become rare since 2026-12-08), so the A/B proves no cost, the law the mechanism (CHANGELOG
2026-12-09).
**Symptom:** a 500 Hz session's first data group is not decoded; the sender's ARQ timeout resends it
(+18-35 s). GUI 2026-12-08, 12 runs at AWGN 20 / ITU Good 10 behind a 500 Hz IF filter, 7.3 Hz / 0 Hz:
one per arm (base a16ae113 `nbgood10` seed 43; test 30d24d38 `nb20` seed 43), so not the tone CONNECT_ACK.
**Mechanism (logs):** after the connect the receiver waits for the full chirp+LTS anchor; each noise window
gives a weak warm-LTS DATA sync (corr 0.35-0.42), and after a streak of rejections the wait lowers its bar
(0.50 -> 0.44) and accepts one ("Full-anchor wait fell back to weak DATA sync"). Accepted while the real
chirp is on the air, the false sync consumes it (CW0 peek "likely false sync", then more fallbacks): the
dual chirp is never found and the group is lost. When the fallbacks land before the chirp arrives, the
chirp is still found (base `nb20` s43: 2 fallbacks, anchor at 34.6 s).
**Next:** a fallback taken while a full anchor is expected must not move the search past audio a chirp
search has not seen (or the chirp search runs first on the same window); measure the first-group loss rate
on 20+ seeds before and after.

### BUG-MONITOR-TONE-CONNECT-ACK (FIXED 2026-12-09; open since 2026-12-08, the tone CONNECT_ACK's GUI A/B) — P4 (monitor): a listen-only monitor did not decode a tone CONNECT_ACK
**Symptom:** the monitor followed tone-answered sessions on (OFDM descriptors; GUI 2026-12-08: 6/6 files CRC OK
wideband and 500 Hz) but showed no CONNECT_ACK and learned no connect pick. The responder appeared as `#xxxxxx` (or
`~CALL` from the callbook) until its first IDENT.
**Fix:** the monitor's follower waits for the tone as the initiator does: the call's CRC domain and band, the
widest-span floor, the initiator's longest window, restarted by each CONNECT retry heard. It follows a tone it
reads as the CONNECT_ACK frame it replaces (`v2::connectAckFrameOf`) and shows it with the pick
(INV-HANDSHAKE-TONE-ACK-001 rule 7; CHANGELOG 2026-12-09). The callsign still comes only from the IDENT: the
tone carries none.
**Test:** `MonitorStation_tone`, `MonitorStation_follower`. On 10 recorded calls, main vs the fix on the same
audio: 10/10 tone CONNECT_ACKs shown with their pick, every other event and intercepted file identical.

### BUG-CONNECT-ACK-TONE-STALE-STAIRCASE (FIXED 2026-12-09; found in the tone CONNECT_ACK's low-SNR GUI A/B, before main) — P2 (connect at the floor): a responder keyed its first tone CONNECT_ACK on the staircase's 25 ms start value, whatever the CONNECT read
**Symptom:** GUI gate, AWGN -10 dB, 7.3 Hz, 1 KB, seeds 42/43, main cc4cddf5 vs station-id 8e51c31e: the responder
heard the 16-FSK CONNECT retry (read -15.7 / -15.2 dB), keyed a tone CONNECT_ACK at **25 ms** symbols (850 ms), the
initiator never heard it (its window expired with no candidate, searched at the PONG's -7.35 Hz +- 4.8), and the
connect waited one more CONNECT, answered by the frame: connected at 69 / 67 s vs 41 / 41 s on main. Good -8 dB
seed 42 the same (124 vs 97 s); seed 43 heard its 25 ms tone (37 vs 41 s). All 8 runs PASS.
**Mechanism:** StationCore fed the tone-ACK staircase from the shared binding's `after_rx_data` hook, which runs
after `protocol.onRxData` - and the CONNECT_ACK is keyed inside `onRxData` (`sendConnectAck` -> the tone callback ->
`ToneAckStaircase::choose`). A responder's staircase had seen no frame of the call: source NONE, the 25 ms
baseline. (The burst-group path already fed it before `onBurstGroupReceived`, for the same reason.)
**Fix:** a `before_rx_data` hook in `ModemProtocolFrontendHooks`, called before `onRxData` and before
`onBurstGroupReceived`; StationCore feeds the staircase there (INV-TONE-ACK-006). At the floor the CONNECT's
reading now picks the 200 ms rung, a 6.8 s tone not shorter than the frame, so the frame goes, as on main; at
-4.9 dB the 50 ms tone. Side effect by design: an MC-DPSK ACK keyed inside `onRxData` (the turn's last frame)
reads that frame too (min(median, latest): only ever longer).
**Test:** `ConnectAckToneStation` (new): a StationCore station hears a tone-capable CONNECT at -3.5 dB in-band
(reads -4.9 dB, the 50 ms rung) and keys the 50 ms tone (91,200 samples); before the fix it keyed the 25 ms one
(50,400).

### BUG-TNC-QUIESCE-DEADLOCK (FIXED 2026-12-08; whole-codebase audit, threading) — P2 (TNC, hang): the session-end quiesce and the audio feed took the input mutex and the protocol mutex in opposite orders
ultra_tnc's `quiesce_input(true)` (BUG-TNC-SESSION-001) locked `input_audio_mutex_` inside StationCore's handling of an
ended session, which runs in the connection callback with the ProtocolEngine mutex held - on the decode thread when
a received frame ends the session. `tick()` holds `input_audio_mutex_` across `feedReceiver` -> `ModemEngine::feedAudio`
-> the tone-ACK monitor, whose acceptance predicate and detection callback take the protocol mutex. Decode thread:
protocol mutex -> input mutex; main loop: input mutex -> protocol mutex: both hang for good. Proof (before the fix):
CTest `TncLockOrder` (the engine's real lock: `abort` from PROBING runs the connection callback under the mutex; a
feeder holding the input mutex calls `isToneBurstAckCandidatePlausible`) - both threads still blocked after 5 s.
**FIXED (INV-LOCK-ORDER-FEED-001):** the quiesce never blocks: `InputQuiesceGate` (`src/tnc/input_quiesce_gate.hpp`) -
`quiesce_input(true)` marks the gate (and pauses the capture), `(false)` asks for a drain; `tick()` skips feeding while
quiesced and drains before its next feed, under its own input lock. `applyConnectionStateToModem` stays immediate (the
close grace's PONG, keyed in the same callback chain, needs the idle modem at once, INV-CLOSE-GRACE-PING-001).
`TncLockOrder` passes (no deadlock; the gate's skip/drain order). Left open, unproven: a feed already inside
`feedAudio` when a reset starts on another thread (the GUI has always had it) - to be proven with a stress test
first; an engine-level lock would recreate this inversion.

### BUG-GUI-DEFERRED-TX-CROSS-THREAD (FIXED 2026-12-08; whole-codebase audit, threading) — P2 (GUI, crash): the carrier-sense TX queue was pushed on the decode thread and popped on the render thread, unlocked
`App::deferred_tx_` (and the rest of `queueRealTxSamples`' state: `tx_end_time_`, the key-down bookkeeping, the audio
device calls) is documented "touched only on the main thread", but the station's `queue_tx` runs on whatever thread
the protocol callback runs on: a PING heard by the modem's decode thread (the GUI runs it asynchronously,
`app.cpp` `setSynchronousMode(false)`) is answered from that thread (ping callback -> `ProtocolEngine::onPingReceived`,
no TX deferral -> the PONG lambda -> `queue_tx`), and before a call `queueRealTxSamples` pushes onto `deferred_tx_`
whenever carrier sense holds a reply, while `render()`'s `flushDeferredTxIfReady` pops and clears it: a `std::deque`
modified on two threads with no lock. Proof (before the fix): CTest `StationTxThread` (the station run as the GUI
runs it) - the PONG's `queue_tx` ran on the decode thread.
**FIXED:** `queue_tx` may be called from any thread; App applies it on the main thread
(`src/gui/modem/main_thread_inbox.hpp` `MainThreadInbox`: a call on the main thread drains what was posted before it
and applies; a call from another thread is posted, in order, and `render()` drains it right before
`flushDeferredTxIfReady`). A posted request returns true; the only caller that reads the result logs it
(`submitToneAck`), and a refusal on the main thread is logged. `StationTxThread` asserts the PONG is asked for on the
decode thread and applied on the main one. GUI gate (Windows, Good 10 dB, CFO 7.3 Hz, 21 KB, seeds 1-4, concurrent
pairs, base 937d79db): 16/16 PASS; connect time A/A within +-0.04 s, A/B within +-0.05 s; goodput A/A deltas
+3.3/-7.6/+5.0/+25.7 %, A/B -0.8/+5.3/0.0/-1.8 % (inside the A/A spread); no refused posted TX.

### BUG-GATE-POLL-ABORT (FIXED 2026-12-08; found in the tone-ACK staircase GUI A/B) — P2 (test fidelity): the GUI gate died mid-transfer on one failed read of a live log
`tools/gui_qso_scenario.sh` polls the stations' logs every few seconds under `set -euo pipefail`. Every counter
tolerates a failed read (`count_pattern`: `grep ... || true`) except `count_unexpected_rate`, whose awk read was
unguarded: an exit 2 there (stderr discarded, so the cause is unknown; it does not reproduce on the logs after the
run) killed the script and its trap stopped both stations, a FAIL with `REASON=script_exit_rc2` and no modem fault.
Two of the 63 runs of the staircase race (both base-tree arms, AWGN -6/-8 dB) died so. **Fix:** the read is guarded
as the other counters are (counts nothing this poll; the next poll reads again), and its stderr and exit code are kept
in `$OUT/gate_read_errors.log`, so the next occurrence names its cause.

### BUG-TONE-ACK-LOWERED-FLOOR-INERT (FIXED 2026-12-08; found in review 2026-12-07) — P3: the in-flight-lowered tone-ACK floor was dropped by a fixed gate
`ToneBurstAckMonitor::refreshNoiseRatioFloor` lowers the detector's candidate floor to 1.5-2.2 with the frames in
flight (the false-ACK budget, `tone_ack_false_alarm.hpp`), but the monitor's decode gate compared the accepted
candidate's peak with the fixed `kCostasNoiseRatioFloor` (2.2): every candidate the lowered floor admitted was dropped,
uncounted. **Measured** (production monitor, 400-600 trials a cell, 7.3 Hz CFO, 4.8 Hz search), span 2 (an MC-DPSK
window, floor 1.5) with the fix against span 16 (floor 2.2): AWGN 100 ms -13/-12/-11 dB 57.8/84.5/96.0 % vs
39.0/71.7/93.3 %; 50 ms -10/-9/-8 dB 59.0/83.3/96.3 vs 37.0/70.8/93.2; 200 ms -16/-15/-14 dB 56.5/82.8/95.2 vs
40.0/72.0/91.2; ITU Good 100 ms -8/-6/-4 dB 81.3/90.7/95.2 vs 78.8/88.5/94.3: ~1 dB at the AWGN edges. **Fix:** the
gate compares with the detector's floor for this pass (`passesDecodeGates`, now a member). The false-ACK budget is the
one the floor was derived for (the H0 campaign of 2026-12-08 bounds the current detector under the 2026-11-22
model). See the CHANGELOG entry of 2026-12-08 (tone-ACK staircase).

### BUG-TNC-PORT-SHARED-ON-WINDOWS (FIXED 2026-12-08; found running the TncScenario ctests on Windows) — P2 (TNC host interface, Windows only): a second TNC "listened" on the ports a running one held
`TNCServer` set `SO_REUSEADDR` on its listeners. On POSIX that only allows a rebind over TIME_WAIT; on Windows it
lets another socket bind a port that is in active use. A second `ultra_tnc` on the same command port started and
printed `ultra_tnc listening on 127.0.0.1:18400 (data 18401)` while the first held it, and the host's connections went
to one of the two (in the repro all six went to the first; the second never heard its host). An operator with a
leftover `ultra_tnc` (a mail client that crashed, a TNC started by hand) gets no "port in use" error and a host talking
to the wrong TNC. `tools/tnc_scenario.py` relies on the bind failing ("ultra_tnc exits 1", retry with a fresh port), so
on Windows parallel runs shared ports: the TncScenario ctests failed 7/7 (`timeout waiting for reply to MYCALL`,
`ConnectionResetError`).
**FIXED:** on Windows the sockets use `SO_EXCLUSIVEADDRUSE` instead (`applySocketOptions`, `src/tnc/tnc_server.cpp`),
POSIX unchanged. CTest `TNCServer`: "a second server cannot take the ports a running one holds" (fails on Windows
without the fix) and "a restarted server rebinds the ports its predecessor closed with clients on" (passes with it:
the exclusive bind does not stop a TNC restarted right after its predecessor). Real mail client on Windows, two
sessions back to back, each starting a new `ultra_tnc` on 8300 / 8302: both connected and delivered, no TIME_WAIT left
on 8300-8303. Repro: two `ultra_tnc --sim-audio ... --port 18400` against one `ota_simulator serve`. Not changed:
OTASim's UDP audio socket (`audio_plane.cpp`) sets `SO_REUSEADDR` the same way - a developer tool, and the gates bind
port 0.

### BUG-TNC-SN-NEVER-POSTED (FIXED 2026-12-08; found driving a Windows mail client over `ultra_tnc`) — P2 (TNC host interface): the host never heard an SN line, so a client's session SNR read 0.0 dB
A mail client in P2P mode over `ultra_tnc` showed "Average SNR: 0.0 dB" on every session (AWGN / Good / Moderate / Poor 5-15 dB, 4 and 20 KB). Two gaps, either one
enough: (1) nothing called `TNCBridgeEventSink::postModemSNR` - the
bridge posted BITRATE and BUFFER but never SNR, so `TNCSession::onModemSNR` never ran; (2) `onModemSNR` emitted only
after `CHAT ON` (from the Phase-1 scaffold, no documented reason; `docs/TNC_INTERFACE.md` gives SN no gate), and the
client never sends CHAT - nor polls `SN` (its whole command set in the TNC log: MYCALL, LISTEN, BW2300, PUBLIC, P2P,
CWID, COMPRESSION, RETRIES, CONNECT, DISCONNECT). The `SN` query answered the protocol's last stored reading, which may
be a non-physical source.
**FIXED:** every decoded frame in a session reports the operator in-band SNR the GUI shows
(`selectOperatorSNRDisplay(getStats(), connected)`: OFDM's decode SNR, else the frame's physical in-band reading -
MC-DPSK's data-aided one; 3 kHz reference, no offset, without the GUI meter's display smoothing) from the TNC's
`after_rx_data` hook (`tools/ultra_tnc.cpp`) to `TNCBridge::reportOperatorSnr` (`tnc_bridge.cpp`), posted like BITRATE:
the same thread (the receive callback), `snapshotEventSink`, CONNECTED only, one line per 0.1 dB change, cleared at
DISCONNECTED and the peer's close. `onModemSNR` emits while CONNECTED whatever CHAT says. The `SN` query answers the
session's reported value. Real client, AWGN with 7.3 Hz CFO, 4 KB attachment, seed 42 (Windows): CHAT gate kept, 15 dB -
0 SN lines, client 0.0 dB; gate removed - 20 dB dial: 9 / 11 SN lines (13.2-19.5 dB), client Average SNR 17.2 / 17.8 dB;
10 dB dial: 8 / 9 lines (4.1-9.9), client 8.3 / 8.4 dB; all three transfers PASS byte-exact. CTests `TNCBridge` ("operator
SNR reaches the host as SN while CONNECTED...") and `TNCSession` ("SNR event emits while CONNECTED without CHAT ON").

### BUG-TONE-ACK-CROSS-RUNG-ALIAS (FIXED 2026-12-08; found measuring the noise-reference fix) — P2 (silent false ACK): a slower tone ACK read at a faster rung passed as a valid ACK
The Costas sweep scored a preamble by the energy at the pattern's tones only, so a slower ACK read at a faster
rung (at most three distinct tones under the four preamble reads) cleared any noise-referenced floor, and 1 in
4096 of its reads passed the 12-bit CRC; the monitor takes the first pass of its shortest-first rung scan, so the
alias landed while the real ACK was still on the air. Production monitor bench, 600 trials a point: Good 25 ms
2-8 dB, 2 wrong ACKs on main, 5 with the noise-reference fix alone, all 12 ms reads of the 25 ms ACK (seq 7 mask
0xA5A2 decoded as seq 1 at every SNR); AWGN 100 ms -10 dB, a 50 ms read decoded seq 26 for 24, inside the
predicate's window at 16 frames in flight. **Fix:** a CRC-passing candidate is accepted only with each Costas
symbol decided on its pattern tone (`DecodeAlignedResult::costas_intact`, INV-TONE-ACK-008). **Verified:** 0
wrong ACKs in ~9000 bench trials (main 3); CTest `slower_ack_never_passes_a_faster_rung` (0 intact preambles in
~63k reads over every rung pair, 64 payloads); CRC-passing noise decodes at F >= 1.4 fell 48 (main) -> 8. See the
CHANGELOG entry of 2026-12-08.

### BUG-TONE-ACK-NOISE-REF-CONTAMINATED (FIXED 2026-12-08; found tracing tone-ACK loss at 12/25 ms on AWGN) — P2: the tone-ACK noise reference read the ACK itself, losing ACKs 2-6 dB above their decode floor
The candidate floor's noise expectation was pooled over the sweep span (q25, censored at 6.9x); the ACK fills
most of the monitor's tail window, so a real ACK read its own reference 1.2-1.6x high and fell under the floor
(AWGN 2 dB: the 12 ms ACK heard 87.5 %). **Fix:** each candidate's expectation from cells its own ACK cannot
occupy (`candidateNoiseStatistic`: windows outside its 34 symbols with each window's strongest tone dropped, and
its preamble's far unlit tones; INV-TONE-ACK-004). **Verified:** monitor bench, main -> new: 12 ms AWGN -2 dB
26.5 -> 88.5 %, 50 ms -8 dB 37.5 -> 94 %, 100 ms -10 dB 63.7 -> 98.8 %, 200 ms -14 dB 51.7 -> 93.3 %, Good and
Moderate +4..+12 points at the edges; CTest `noise_reference_ignores_the_ack` (within 7 % of the injected noise
with the ACK at either end of the tail window). See the CHANGELOG entry of 2026-12-08.

### BUG-ENCODER-CONTROL-REBUILD-UAF (FIXED 2026-12-08; whole-codebase audit, threading) — P2 (crash): the control waveform was rebuilt on one thread while another encoded a PONG with it
`ModemEngine::applyControlBandwidth` called `StreamingEncoder::setNarrowbandControl`, which replaces the
`control_waveform_` unique_ptr (and, in MC-DPSK mode, `waveform_`) under `control_bandwidth_mutex_` only; the
encoders read them with no lock. The rebuild ran on the thread asking for the bandwidth: the decode thread for a
heard chirp of the other bandwidth (`setCallNarrowband`), the UI for the expert setting (`setNarrowbandControl`),
the main thread for its own PING. `transmitPong` (StationCore's PONG, keyed on the decode thread) takes no lock
before `encodePing`, so a rebuild elsewhere freed the waveform it was encoding with. (`transmitPing` takes that
mutex right before its encode, which ordered almost every PING against the rebuild - TSan on macOS reported
nothing for PINGs.) Proof (before the fix): CTest `EncoderRebuildRace` PONG case - Windows Release segmentation
fault 3/3 (the PING case passes).
**FIXED:** `setNarrowbandControl` only records the wanted bandwidth (an atomic); every encode entry
(`encodeFrame`, `encodeFrameLight`, `encodeBurstLight`, `encodePing`, `encodeFrameBytes`,
`encodeStandaloneFrameBytes`) applies it first (`applyPendingNarrowbandControl`), on the thread about to read the
waveforms. `EncoderRebuildRace`: 5/5 PASS, both cases.

### BUG-FILE-LOST-CANCEL-RECEIVER-STUCK (FIXED 2026-12-08; whole-codebase audit) — P2: a lost sender FILE_CANCEL with no next file leaves the receiver RECEIVING, and its own sends never get the turn
The sender's single FILE_CANCEL (no timer re-send: `armFileCancelReassertion` re-asserts only on stale peer DATA,
`connection_arq.cpp:548`) is lost and the sender sends no further file. The receiver stays RECEIVING the cancelled
transfer until the session ends (`connection_session.cpp:451` / `:1167`); `file_transfer_.isBusy()` keeps
`shouldRequestDataTurnOnAck` and `sendTurnRequestIfNeeded` (`connection_data.cpp:525`, `:631`) from asking for the
turn, so its own queued data waits. MEASURED (CTest `Protocol` harness, SimulatedChannel dropping the FILE_CANCEL,
a 32 KB file cancelled mid-transfer, then B `sendMessage`): B's message never reached A in 120 s, and B's host got no
failure report for the cancelled file. A next file from the sender clears it (BUG-FILE-LOST-CANCEL-DROPS-NEXT,
fixed: INV-FILE-START-ORDER-001). Also (from the code, not measured): with the peer fully silent, `tickPeerSilence` counts the receive as "peer owes data" and declares the
link lost past `peerSilentLinkLostMs()` (>= 180 s).
**FIXED:** a TURNOVER is the sender's statement that its stream is over - no station yields while SENDING a file
or with data in flight (`maybeYieldDataTurn`; the interactive first-turn yield needs an idle file layer; the
reasserted and orphaned-turn TURNOVERs come from a station without the turn, and both file-start paths require it,
`connection_data.cpp:932`, `:1112`/`:1130`). A TURNOVER that finds the file layer RECEIVING ends that receive
(`FileTransferController::abandonReceive`: "Transfer cancelled", recorded finished). To get it: the ACK-piggybacked
turn request (no airtime) is held back only by a local SENDING file; the standalone TURN_REQUEST (a turnaround) is
sent while RECEIVING only once no DATA came for `peerStoppedFeedingMs()` (the rung's ARQ retransmission timeout plus
`turnRequestHoldoffAfterDataMs()`; a live sender resends within its RTO). No timer re-send of FILE_CANCEL. CTest
`Protocol`: "Receiver recovers after a lost FILE_CANCEL with no next file" (B's message reaches A after 34 s
simulated, B's host told the file failed, session up; before: never within 120 s) and "Live file + receiver's queued
message: no mid-file TURN_REQUEST" (0 standalone requests mid-file, file intact, message delivered after).

### BUG-FILE-LOST-CANCEL-DROPS-NEXT (FIXED 2026-12-08; whole-codebase audit) — P1 (file transfer): after a lost sender FILE_CANCEL the next file was reported sent and never received
The receiver ignored every FILE_START while RECEIVING (`file_transfer.cpp` processFileStart returned before the id
check) and dropped chunks of another transfer id (still ACKed by the ARQ). The sender's cancel is one FILE_CANCEL:
its reassertion (`armFileCancelReassertion`) fires only on stale DATA from the peer, which a file receiver never
sends, and the next `sendFile` waits only for the local cancel guard. With that one frame lost, the receiver stayed
RECEIVING the cancelled transfer; every frame of the next one was ACKed and dropped; the sender reported it sent.
Proof (before the fix): CTest `Protocol` "Next file after a lost sender FILE_CANCEL is received" (SimulatedChannel
drops the FILE_CANCEL): `sent_ok=1 received_ok=0 cancels_tx=1`; `FileTransferController` reproduces it.
**FIXED (INV-FILE-START-ORDER-001):** an in-order FILE_START of an unfinished other transfer ends the one being
received (reported cancelled, recorded finished) and opens the new one; chunks of the new one that arrived first are
staged, not dropped. A FILE_START from the below-window salvage never opens or switches a receive
(`SelectiveRepeatARQ::lastRxWasBelowWindowSalvage`). No timer re-send of FILE_CANCEL: on a half-duplex link every
extra key-down costs a turn. Tests pass: the protocol case (`received_ok=1`), four `FileTransferController` cases, the
unchanged `SelectiveRepeat` below-window salvage case. Left open: BUG-FILE-LOST-CANCEL-RECEIVER-STUCK (no next file).

### BUG-TNC-PENDING-POP-AFTER-CLOSE (FIXED 2026-12-08; whole-codebase audit, threading) — P2 (TNC, crash): SENDMSG / SENDFILE popped an empty pending list when the session ended inside the call
`TNCBridge::sendMessage` / `sendNamedFile` and `RealProtocolEnginePort::sendFileOfKind` (`src/tnc/tnc_bridge.cpp`) push
their pending entry under the bridge's lock, call the engine unlocked, and `pop_back()` on refusal. The engine call
waits for the protocol mutex; if the session ends meanwhile on the decode thread (the peer's close delivered under
that mutex), `onConnectionChanged` clears `file_kinds_` and `failPendingExtensions` swaps the pending deques out, the
refused send then pops an EMPTY deque (UB). Proof (before the fix): CTest `TNCBridge` "a session ending inside
SENDMSG / SENDFILE leaves the pending lists sound" (the fake engine ends the session inside the call) - the test
binary died with a segmentation fault (exit 139, Windows Release).
**FIXED:** a refused SENDMSG erases its own entry by id if still there; SENDFILE (named and stream) pops only a
non-empty list (only the host thread pushes, so a non-empty list still ends with this call's entry). The test passes.
In that race the host can still see `MSG FAILED <id>` for an id it was never given (posted by the session end
inside the call): harmless. Not covered by a test: the `file_kinds_` site (needs a real ProtocolEngine).

### BUG-SALVAGE-FINAL-FLAG-LOST (FIXED 2026-12-08; whole-codebase audit) — P1 (file transfer, fade + rate change): an era-change salvage handed buffered FILE frames to the file layer with the wrong flags; a compressed file could then never finalize
`SelectiveRepeatARQ::discardRxStateForEpochAdoption` and the `setCodeRate` RX salvage deliver buffered (SACKed) FILE
slots before discarding them, but without loading each slot's flags into `last_rx_flags_` / `last_rx_more_data_`
(`advanceRXWindow` does); the Connection reads `lastRxHadMoreData()` inside the callback, so every salvaged slot went
up with the triggering frame's flags - a buffered FINAL chunk marked MORE_FRAG. A compressed file finalizes only on
FINAL seen with nothing pending (`checkAndFinalizeReceive`); the FINAL resend then arrives fully covered and the
duplicate branch returned before the finalize check. Result: every byte present, the receive never completes, the
sender reports the file sent. Proof (before the fix): CTest `SelectiveRepeat` "epoch adoption salvage delivers each
slot with its own flags" (`more=1` on the FINAL slot) and `FileTransferController` "compressed final seen only on a
covered resend finalizes" both failed.
**FIXED:** `deliverSalvagedSlot` loads the slot's flags / MORE_FRAG / type for its callback and restores the frame
being handled after; the covered-duplicate branch runs `checkAndFinalizeReceive` on a FINAL (the CRC and declared size
still decide). GUI A/B on Windows (6 pairs, base 937d79db vs fix, compressible 40 KB text, CFO 7.3 Hz, Moderate 15 and
Good 10 dB seeds 1-3): 12/12 PASS, goodput within -1.4..+5.4 %; the era salvage fired in 7 runs (2-4 FILE frames),
never with the FINAL chunk buffered - a no-regression check; the unit tests prove the fix.

### BUG-FAILED-FRAME-CFO-LATCH (FIXED 2026-12-08; found in the TNC A/B tsw22) — P3 (OFDM receive): a frame that failed its CRC moved the tracked CFO, and the retries were demodulated there
TNC `short`, AWGN 3 dB, seed 45 (tsw22, BRAVO's dual-listen OFDM decoder, true CFO +7.3 Hz): a lone full-anchor
DATA frame's chirp read 7.30 Hz; one LTS reading of -4.81 Hz (coherence 0.50, sigma 1.36 Hz: 3.5 sigma, inside the
phantom bound) corrected the uncertified prior to 3.42 Hz; the frame's own common-phase slope then read +4.22 +- 0.23
Hz (true CFO 7.64 Hz), but the feedback (`StreamingDecoder::feedBackOfdmPilotCfo`, streaming_ofdm_decode.cpp:2522)
stores `estimatedCFO()` - the LTS-corrected 3.42 Hz, clamped to a 2 Hz step: 5.30 Hz. The frame failed its CRC and
nothing took the step back: the burst path reconciles the tracker with the LDPC outcome
(`CFOTracker::applyBurstDecodeOutcome`: a 0/N group rolls back to the certified value or the session reference), the
classic lone-frame path does not. The next seven resends were acquired by frame structure at "known 5.3" (each read a
+1.8..+2.9 Hz residual) and rejected as false locks; the link was silent 66 s until the waveform follow crossed to
MC-DPSK (+160 s for the run). One latch in 848 station logs (tsw21/tsw22).
**UPDATE 2026-12-08 (the measurement link fixed):** a failed lone data frame with no LTS step is demodulated once
more at its pilots' common-phase slope reading, the LTS stage held, and only that CRC moves the CFO
(`frameCpeCfoHypothesisHz`, INV-CFO-007; measure_ack_fer AWGN 3 dB, 5.3 Hz held on 7.3: 3 -> 42 of 60 certified,
8 -> 45 uncertified). The incident's first frame read +2.00 +- 0.05 Hz over 28 symbols at 5.30 Hz: that hypothesis is
7.30 Hz. The walk link was then open: a frame whose retry also failed left its pilot walk in the tracker.
**FIXED 2026-12-08 (the walk link):** a connected OFDM frame that fails its CRC (after its retries) leaves the
tracker's value and established flag as its first pilot feedback found them (`noteFrameCfoWalkStart` /
`undoFailedFrameCfoWalk`, streaming_ofdm_decode.cpp:2979 / :2993; `CFOTracker::restoreWalk`, cfo_tracker.hpp:291) -
the lone-frame form of the 0/N group rollback. Audit of the TNC logs (true CFO known): on AWGN 3 / Good 5 / Good 10
dB every LTS correction that passed the significance test (9 of 9) moved the CFO 2-6 Hz away from the truth; on
Moderate/Poor 581 read real chirp phantoms (rms z 1.0). TNC A/B tsw24 (90 runs per arm against ce124fc5): 90/90 PASS
both, -0.3 %; the base arm's one latch (Good 5 dB, ALPHA -6.80 -> -8.80 -> -10.80 Hz over two failed frames, 7 later
frames acquired there) is that walk; the new arm drew no such reading (5 walks undone, all Poor 15 dB, neutral).
CTest `StreamingConfig` `test_failed_frame_leaves_cfo_tracker_as_found` (fails at 7.7 Hz without the fix).
**Watch:** the weak-LLR false-lock screen still drops a frame demodulated at a wrong held CFO before any retry (the
incident's resends: `|llr|_avg=0.51`); with both links fixed a failed frame no longer leaves a wrong CFO behind, and
the new arm of tsw24 (180 station logs) never held one more than 1 Hz off the truth, so the screen had nothing to
drop. Reopen if a wrong held CFO from another source (a chirp phantom at low SNR) meets it.

### BUG-TEARDOWN-ACK-SEQ-ONLY (FIXED 2026-12-08, latent; found fixing BUG-MONITOR-MISSED-DISCONNECT-NO-END) — P4 (station): a SACK at base 0xFFFF would read as the close's ACK
A selective ACK's seq is its cumulative base `rx_base - 1`: 0xFFFF while the receiver has nothing in order in its
epoch (`SelectiveRepeatARQ::sendSack`, selective_repeat_arq.cpp:1796), the same header as the DISCONNECT's ACK. The
station side tells them apart by header alone in six places: `Connection` in DISCONNECTING takes any ACK at
`DISCONNECT_SEQ` as "Disconnect complete" (connection_arq.cpp:491) and lets it in (`isAllowedDisconnectTeardownRx`,
connection_session.cpp:302); on TX, `Connection::isDisconnectTeardownWireFrame` (connection_session.cpp:295),
`ModemEngine::classifyTxFrame` `is_disconnect_teardown_ack` (modem_engine.cpp:331), `StationCore` and
`ProtocolEngine` `isDisconnectTeardownControlFrame` (station_core.cpp:32, protocol_engine.cpp:14) and
`expectsFullOFDMAnchorAfterTx` (connection.cpp:30, arms a full-anchor expectation) treat a SACK at 0xFFFF as a
teardown frame. Measured 2026-12-08: unreachable on the air today. A station sends a SACK as a control frame only
until its front end wires the tone-ACK transmitter (`Connection::setTransmitToneBurstAckCallback`; ready = false
until then, connection.cpp:299), and every front end does, in StationCore (station_core.cpp:130): the last full TNC
sweep (tsw19, 90 runs) sent 436 tone-burst ACKs and no SACK control frame; only a bare `Connection` in a unit run
(link control, 2026-12-06) sent control SACKs at base 65535, bitmap 0. (Line numbers above are from before the fix.)
**Fix:** one test reads the frame, `v2::isDisconnectTeardownFrame` (frame_v2.cpp:457): the DISCONNECT at the
sentinel, or an ACK there that `v2::isDisconnectAck` passes (payload all zero, as `makeAck` builds it; the monitor's
test since 2026-12-08). The closer's "Disconnect complete" reads `isDisconnectAck` (connection_arq.cpp:491); the
teardown quarantine both ways (`isAllowedDisconnectTeardownRx(frame_data)`, `isDisconnectTeardownWireFrame`,
connection_session.cpp:295-306), `ModemEngine::classifyTxFrame` (modem_engine.cpp:333), `StationCore` /
`ProtocolEngine` `isDisconnectTeardownControlFrame` (station_core.cpp:33, protocol_engine.cpp:15) and the
full-anchor expectation (connection.cpp:25-29) call it.
**Verified:** CTest `ConnectionAdaptive` (`test_sack_at_sentinel_base_is_not_the_close_ack`: a SACK at base 0xFFFF
neither completes a close nor passes the quarantine either way; the close's ACK completes it); see CHANGELOG
2026-12-08 for the suite, replay and TNC A/B.

### BUG-LOG-LABEL-ADDRESS-FILTER (FIXED 2026-12-08; found diagnosing BUG-MONITOR-INTERCEPT-GOOD5-COPY) — P3 (receive): a modem's log label was its receive address filter
`ModemEngine::deliverFrame` filtered on the live callsign (`setLocalCallsign`) and, when none was set, on the
LOG LABEL (`setLogPrefix`, unless it read "MODEM"): a receiver given a label to tell its logs apart dropped every
frame not addressed to that label. Naming the monitor's receivers `rx<id>` cut its Good 5 dB replay from 17 to 14
DATA frames. The GUI depended on it: app.cpp set the modem's label to the callsign and never set the modem's
callsign (its RX filter was the label); the TNC and the replay runner set both. BUG-CALLSIGN-FILTER (2026-06-08)
had made the live callsign win but kept the label fallback.
**Fix:** `deliverFrame` filters on `filter_callsign_` only (modem_rx_decode.cpp:20-25; none set: no filter); the
GUI sets the modem's callsign where it sets the label (app.cpp:483, :1009). Each monitor receiver logs as
`rx<id>` (monitor_station.cpp:616; the id only - a label may carry a callsign off the air).
**Verified:** 165/165 CTests; replay corpus IDENTICAL; the Good 5 dB monitor replay back to 17 frames with the
labels on; GUI three-station smoke (ALPHA, BRAVO, monitor) PASS.

### BUG-MONITOR-INTERCEPT-GOOD5-COPY (CLOSED 2026-12-08, not a defect: the monitor's own path; opened 2026-12-07, the interception gate's stress cases) — P3 (monitor): at ITU Good 5 dB the monitor copied under half of a file the station received whole
`monitor_qso_gate.sh --channel good --snr-db 5 --cfo-hz 7.3 --file-path <5345-byte text>` (wideband, the monitor
on a third path at the same SNR; run on the build before the off-air hardening, whose decode path is unchanged -
replay corpus IDENTICAL): the station PASSED both seeds (720 / 470 bps, QPSK R1/2) while the monitor's
`intercept` line read `incomplete heard=939/2435 holes=3` (seed 42) and `incomplete heard=1005/? holes=0` (seed
44: the last chunk never heard). The report is right - no partial file is ever shown CRC OK or saved - but the copy
is poor: the station's ARQ resends what IT missed, not what the monitor missed, so a group the monitor loses is
gone unless the station also lost it. Moderate 10 dB both seeds and every case of the gate table at Good 10 /
Moderate 15 / AWGN 20 / 500 Hz AWGN 20 / MC-DPSK -3 copied exactly. Not diagnosed: whether the monitor loses whole
groups (descriptor / structure acquisition, BUG-MONITOR-FOREIGN-DESCRIPTOR) or members a station decodes (its own
fade on an independent path is expected to cost some - a listener has no ARQ). Measure: per-group descriptor /
member decode on the monitor vs BRAVO in the same run (`monitor_score.txt`, the receivers' logs), several seeds.
Re-measured 2026-12-08 on the merged build (mid-QSO join: foreign burst groups dropped, the rung ladder;
0265346c), same cases: still incomplete - seed 42 `heard=671/2435 holes=2` (the monitor matched 5 of BRAVO's 17
DATA frames, 12 missed, and missed BRAVO's one control frame), seed 44 `heard=1072/? holes=1` (27 of 32 matched,
5 missed); 0 unexplained, 0 misattributed, nothing saved. So the foreign-group drop did not change it: seed 42
loses most of the burst on the monitor's own path.
**Diagnosis 2026-12-08 (closed).** The saved run (seed 42) replayed offline through the same `ultra prx --monitor`:
on BRAVO's received audio it copies the whole file, `crc-ok heard=2435/2435 holes=0`; on the monitor's own audio
the same 671/2435. So the decoder is not the gap: ALPHA's OFDM groups reached the monitor's path weaker - mean level
over the noise floor during the first OFDM group (seqs 3-10, QPSK R1/4) +7.5 dB at BRAVO, +2.3 dB at the monitor;
the later groups +5.1 / +3.6 and +8.1 / +3.7 dB (independent ITU Good fades, slow enough to cover a whole group).
On that audio all three receivers (the direction receiver and both scouts) failed the crossing group's anchor and
never framed its descriptor, and the R1/2 group after it read 3.1 dB broadband at the monitor (8.3 dB at BRAVO).
The session crossed MC-DPSK -> OFDM mid-file; the direction receiver follows such a crossing by dual-listen (on
BRAVO's audio it decoded all 8 members of the first OFDM group, shown under the scout that reported them first).
A listener has no ARQ: what the station's resends repair for the station is repaired for the monitor only where its
own path is open. The copy report stays honest (`incomplete`, nothing saved). Found on the way:
BUG-LOG-LABEL-ADDRESS-FILTER (the receivers' indistinguishable logs).



### BUG-MONITOR-MISSED-DISCONNECT-NO-END (FIXED 2026-12-08; `tnc_scenario.py --scenario monitor_late`) — P3 (monitor): a DISCONNECT the monitor missed left the session open until the link-loss bound
`tnc_scenario.py --scenario monitor_late --channel good --snr-db 10 --seed 43` failed (`CHARLIE: timeout (120 s)
waiting for MONITOR END`): the monitor decoded every DATA and control frame of the session but not ALPHA's
DISCONNECT (one frame on the monitor's own faded path, and a listener has no ARQ), then heard BRAVO's ACKs to it.
`SessionFollower::onFrame` ended a session on an ACK at `DISCONNECT_SEQ` only after it had heard the DISCONNECT
(`closing_`), so the session lasted until the link-loss bound (`SessionFollower::onTime`), minutes past the QSO's end.
**Fix:** the close's ACK between the session's two stations ends the session on its own
(monitor_station.cpp:471-485, reason `DISCONNECT acknowledged (the DISCONNECT itself not heard)`). A station sends
it only to echo a DISCONNECT it decoded (`Connection::handleDisconnect`, connection_handlers.cpp:812). The seq alone
does NOT identify it: a selective ACK carries its cumulative base `rx_base - 1`, 0xFFFF while its receiver has
nothing in order in the epoch (`SelectiveRepeatARQ::sendSack`, selective_repeat_arq.cpp:1796; a unit run sent three
with an empty bitmap), and ARQ sequence numbers wrap through 0xFFFF (selective_repeat_arq.cpp:390). The close's ACK
is `makeAck`'s, payload all zero; the SACK echoes its base in payload bytes 0-1 (`NackPayload::frame_seq`). New
`v2::isDisconnectAck` (frame_v2.cpp) reads that, and the monitor's heard frame carries it (`Heard::disconnect_ack`,
monitor_station.cpp:1297) for both of its close paths. An ACK to a station outside the session does not end it. The
stations' own teardown still reads the seq alone: BUG-TEARDOWN-ACK-SEQ-ONLY.
**Verified:** seed 43 PASS, `MONITOR END ... DISCONNECT acknowledged (the DISCONNECT itself not heard)` at 44 s
(was the 120 s timeout); monitor_late Good 10 seeds 42/44/45 and AWGN 10 seed 46 PASS; CTest MonitorStation_follower
(a SACK at base 0xFFFF ends no session, closing or not) and MonitorStation_seq (`isDisconnectAck` on the builders and
off the wire); replay corpus IDENTICAL.

### BUG-OFFAIR-TEXT-DISPLAY-INJECTION (FIXED 2026-12-07; the off-air hardening review) — P2 (security): text off the air reached terminals, logs and the TNC port as it was
A callsign in a CONNECT / CONNECT_ACK, a message, a file name are whatever the transmitting station put there; anyone
can transmit. They were printed raw: the logger (`include/ultra/logging.hpp` `log()`: `vfprintf` of the formatted
line), the GUI log file (`guiLog`), the GUI Message Log (`[RX <from>] <text>`, `[SYS] Connected to <info>`, the
incoming-call prompt), `ultra prx` stdout (`describeFrame`: the CONNECT's callsign and a DATA frame's payload), the
TNC command port (`CONNECTED` / `INCOMING` / `CANCELINCOMING` callsigns; `MSG RECEIVED` turned CR / LF into spaces
and kept the rest), the `ultra_tnc` console's terminal, diagnostics JSON (`jsonEscape` mapped C0 to '?' and kept DEL,
C1, bidi and invalid UTF-8). An ESC sequence drives the terminal tailing a log or running the console; a CR / LF
forges a log line or a TNC line (a callsign `X\nCONNECTED ...`); a bidi override shows `invoice<RLO>txt.exe` as
`invoiceexe.txt`. **FIXED 2026-12-07** (INV-OFFAIR-001): one escape for every sink, `include/ultra/display_safe.hpp`
(`displaySafe` one line, `displaySafeText` with line breaks, `displaySafeCallsign` A-Z 0-9 / - only): C0, DEL, bytes
that are not strict UTF-8 -> `\xNN`; C1, the format characters (bidi, zero-width, BOM, tags), U+2028/2029 ->
`\uXXXX`. The logger formats then escapes (plain ASCII passes as it is); `guiLog`, `appendRxLogLineNow`, the TNC
session's `onModemNotice` / `onModemMonitor`, the console's `print`, prx, the monitor's summaries and TNC MONITOR
fields, `jsonEscape` (now `\u` escapes, U+FFFD for bytes that are not UTF-8) use it. What goes on the wire, into
the address hashes and out of the TNC's data port is unchanged. Evidence: CTest `OffAirSafety` (escapes of every
class, idempotence, 2000 random strings one line with nothing unsafe left, callsign forgery as one token, JSON);
`OffAirFileFuzz` (every monitor summary display-safe under 30000 random frames).

### BUG-STATION-RX-DECOMPRESS-CAP (FIXED 2026-12-07; the off-air hardening review) — P3 (security): the station inflated a received file to twice its declared size, and held unbounded bytes ahead of a gap
`FileTransferController::checkAndFinalizeReceive` inflated a compressed file with `Compression::decompress(rx_data_,
rx_expected_size_ * 2)`: a stream that inflates past the size FILE_START declared allocated up to twice it (32 MiB at
the 16 MiB - 1 the 24-bit field allows) before the CRC failed it. Bytes past the declared size were kept (a compressed
transfer's chunks were not bounded by it at all), and `rx_pending_chunks_` (chunks ahead of a gap) had no bound: a
peer sending overlapping chunks at many offsets held as many copies. **FIXED 2026-12-07** (INV-OFFAIR-001): inflated
to exactly the declared size (`Compression::decompress` stops at its cap: its output buffer never grows past it), the
file must be that size; bytes at or past the declared size are dropped on arrival (a compressed stream is strictly
shorter: the sender compresses only when that shrinks the file), chunks ahead of a gap held to the size plus the
staging's 256 KiB slack (dropped past it, with a WARN), a declared size past `kFileTransferMaxBytes` refused (the
24-bit field cannot say more today; kept for any future layout). The monitor's reassembly applies the same bounds
(`MonitorTraffic::compressedOverrun`, one staged transfer a direction as at the station). Evidence: CTest
`OffAirFileFuzz` (deflate bombs declared 20000 bytes and 16 MiB - 1 fail at the cap, corrupt deflate, overlapping /
out-of-range / huge offsets, a final chunk past the size, 20000 random payloads: held bytes <= 2 x size + 256 KiB
throughout); CTest `FileTransferController` passes as it was; the GUI gate's 8 KB file transfer (CHANGELOG).

### BUG-STATION-RX-FILENAME-WEAK (FIXED 2026-12-07; found writing the monitor's sanitizer) — P3 (security): a station saved a received file under a name its peer chose, barely cleaned
`FileTransferController` (`sanitizeReceivedFilename`) replaced only `/`, `\`, `:` and bytes below 0x20 in the
FILE_START name: leading dots (`.bashrc` landed as a hidden file), Windows device names (`con.txt`, `COM1.log`),
trailing dots and spaces, DEL, bidi and zero-width characters and any length were kept. `uniqueReceivePath` picked a
free name at FILE_START with `exists()` and the file was created at finalize with a truncating `std::ofstream` -
minutes later on a slow rung: a file created under that name meanwhile was overwritten, and past 99999 suffixes
`<stem>_overflow<ext>` was overwritten every time. The TNC moved a received file into its receive directory with
`exists()` + `rename` (an overwrite on POSIX). Nothing was marked as downloaded. **FIXED 2026-12-07**
(INV-OFFAIR-001): one implementation for the station, the TNC and the monitor, `src/protocol/off_air_file.{hpp,cpp}`:
`sanitizeOffAirFileName` (an ASCII allowlist `[A-Za-z0-9._ -]`, one `_` per other character, the basename, dot and
space runs collapsed, no leading dot, dash or space, no trailing dot or space, device names prefixed, 100 bytes with the extension kept, "file"
when empty); `writeOffAirFile` (exclusive create, `_1`..`_1000`, never an overwrite, mode 0644, the platform's
quarantine mark: macOS `com.apple.quarantine`, Windows `Zone.Identifier` ZoneId=3; a failed write removes its file);
the TNC's move reads the staged file and writes it through the same writer. Executable and script types are flagged
(`executableFileType`) in the GUI's receive line and the Monitor window; nothing in the program opens a received
file. Evidence: CTest `OffAirSafety` (46 hostile names incl. bidi, C1, invalid UTF-8, device names, `<>"|?*`, space padding, a
244-byte UTF-8 name cut on a byte cap; 2000 random names all safe; the writer: exclusive, suffix, mode bits,
the quarantine xattr on macOS), `FileTransferController` (the collision case: `payload_1`, the old file intact),
`OffAirFileFuzz` (232 files the random stream completed under hostile names: each in the receive directory under
a safe name, each with the quarantine mark).

### BUG-MONITOR-FOREIGN-DESCRIPTOR (FIXED 2026-12-07; the mixed-audio gate) — P3 (monitor): a direction receiver adopted the other station's burst group
A burst descriptor carries no session identity (`kBurstDescriptorIdentity`, `frame_v2.hpp:974`: both hashes empty,
so INV-DESC-KNOWN-001 can pin them), so a monitor direction receiver decoded the OTHER station's descriptors and
took their declared group - a station never hears its own. Since the per-direction session CFO
(INV-MONITOR-CFO-001) that receiver no longer synced the foreign group's members (7 Hz away, certified prior), the
group never finalized, and its sender's next lone DATA frame was consumed as an unarmed member of it: gate
`wb_good10_bidi_cfo7` seed 48 (`--cfo-hz 7.3`, listener at 4.1 Hz), BRAVO's reply locked at -7.55 Hz with EVM 6.7 dB
("Structure lock past the declared group ..." then "[HEADNULL] sync-accepted frame consumed without decode attempt
(group not armed)").
**FIXED 2026-12-07:** when any receiver decodes a frame from station S, `MonitorStation::isolateSessionCfo` has every
followed receiver that does not hear S drop a burst group it holds (`StreamingDecoder::abandonBurstGroupForMonitor`,
the overflow path's burst reset as a monitor-only call; `ModemEngine::abandonBurstGroupForMonitor` covers both
dual-listen decoders): the descriptor it took was S's. The station path never calls it (replay corpus IDENTICAL).
Evidence (same audio, step-4 build vs this one): seed 48 BRAVO's reply 0/1 -> 1/1 (4 foreign groups dropped); of the
36 mixed-audio runs only this one and the two 500 Hz seeds of BUG-MONITOR-LONE-FRAME-NO-PICK changed (B>A 15/18 ->
18/18 in all), 0 unexplained, 0 misattributed; replay corpus IDENTICAL.

### BUG-MONITOR-LONE-FRAME-NO-PICK (FIXED 2026-12-07; the mixed-audio gate) — P3 (monitor): a missed CONNECT_ACK left lone DATA frames undecodable
The connect pick (modulation, rate, codewords) is only in the CONNECT_ACK. Burst groups declare their rung in the
descriptor, but a lone DATA frame (message traffic) does not; a monitor that lost the CONNECT_ACK to its own fade
demodulated it at QPSK R1/4 and decoded none: gate `nb_good10_bidi_cfo7` (500 Hz, Good 10 dB, two-way messages)
seeds 42 and 44, 0 of 4 and 0 of 1 DATA frames per direction.
Two causes, found in order: the frame was demodulated at the default rung, and - the reason the 500 Hz seeds stayed
at 0 after the ladder - it was never acquired: the frame-structure search tests the control grid and the data grid
in use, and QPSK R2/3 rides the 8-symbol grid (a trace showed the monitor's receiver searching through every one of
ALPHA's four frames at ~15 dB without a lock, while BRAVO locked each one on its data grid).
**FIXED 2026-12-07:** the rung ladder (monitor-only, `setMonitorRungLadder`; on for a receiver until the follower's
DataMode action, always on the scouts). Acquisition: the frame-structure search also tests every pilot grid of the
session ladder (`IWaveform::setStructureLadderPilotSpacings`, set by `StreamingDecoder::syncStructurePriorGridLocked`;
templates built as a coherent constellation; each grid one more template in the detector's union bound, so its
false-alarm budget holds). Decode (`StreamingDecoder::recoverLoneFrameAtMonitorRungs`): a receiver that has not heard
the pick re-demodulates a failed lone frame that has LTS evidence at the session ladder's rungs
(`coherentRungLocallyEnabled`, each at `receiverRateCommandCandidateCWCount`); rungs sharing a constellation, pilot
grid and frame length share one demodulation; a CRC decides; a rung that decodes stays in use. Bound per lone frame:
<= 7 demodulations (+1 restoring the rung in use when nothing decodes) and <= 7 turbo decodes wideband (plus the
lone-rate retry's same-grid lower rates), <= 10 at 500 Hz. A wideband sender on a fading channel may shorten its
frame (`recommendCWCountForFading`): such lone frames stay unrecovered.
Evidence (same audio, step-4 build vs this one): `nb_good10_bidi_cfo7` seed 42 0/4 + 0/1 -> 4/4 + 1/1, seed 44
0/4 + 0/1 -> 3/4 + 1/1 (ladder: 7 and 6 lone frames, 49 and 41 demodulations, 63 and 50 decodes, 3 and 3
recovered); the ladder alone (no ladder grids in the structure search) left both at 0 - the monitor's receivers
never acquired the frames (0 lone frames). Mixed-audio full follow A>B 487 -> 494 / 524, B>A 15 -> 18 / 18; corpus
gate 264 -> 275 of 281, 0 false; replay corpus IDENTICAL. CTest `MonitorStation` "ladder": a wideband 16QAM R2/3 and
a 500 Hz QPSK R2/3 lone frame at a receiver never told the pick (4 demodulations / 4 decodes and 6 / 8).

### BUG-MONITOR-CROSS-DIRECTION-CFO (FIXED 2026-12-07; the monitor's mixed-audio gate) — P3 (monitor): a direction receiver took the other station's CFO
A monitor's direction receiver hears both ends of the session; every CFO rule assumes a receiver hears only its
peer. On the gate (listener at its own dial: ALPHA -0.45 Hz, BRAVO -7.75 Hz) the other station's chirps voted in the
session reference, its control frames (v2, not address-seeded) decoded and certified their CFO through the
INV-CFO-007 step hypothesis, and every delivered frame moved the peer CFO: ALPHA's TURNOVER read +1.0 / -1.2 / -7.7 Hz,
BRAVO's reply -9.4 / -4.7 Hz, 17 of 136 two-way frames more than 1 Hz from their sender's offset.
**FIXED 2026-12-07:** `MonitorStation::isolateSessionCfo` (INV-MONITOR-CFO-001): a frame decoded from station S
checkpoints the session CFO state of the receiver that hears S and restores every other followed receiver to its
checkpoint (`ModemEngine::SessionCfoState`: each decoder slot's `CFOTracker::State` + the peer CFO). Evidence, same
audio before/after over 18 two-way runs: 17 -> 7 frames beyond 1 Hz (mean 0.55 -> 0.32 Hz), frames +1 / -1 (the -1 is
BUG-MONITOR-FOREIGN-DESCRIPTOR, open); 18 one-way runs identical; replay corpus IDENTICAL; corpus gate 264, 0 false.

### BUG-MONITOR-CONNECT-ACK-MISSED-NO-RECEIVER (FIXED 2026-12-07; the mixed-audio gate) — P3 (monitor): a missed CONNECT_ACK left the responder's frames without a receiver
The follower connected the initiator's receiver (the one that hears the responder) only on the CONNECT_ACK. Lost to
the monitor's own fade (500 Hz Good 10 dB: both seeds), it stayed CONNECTING for the whole session: the responder's
control frames decoded only in the other direction's receiver, which the CFO isolation then restored - BRAVO's
DISCONNECT on seed 42 was lost by the isolation.
**FIXED 2026-12-07:** `SessionFollower::onFrame` - the first frame past the handshake (it proves the CONNECT_ACK
went out and was decoded) connects that receiver as the CONNECT left the responder's: waveform, PHY mask, connected,
confirmed, the pick unknown (BUG-MONITOR-LONE-FRAME-NO-PICK, open). Evidence: CTest `MonitorStation` ("CONNECT_ACK
missed" cases); gate audio 500 Hz seed 42: BRAVO's DISCONNECT decoded in its own direction at -7.8 Hz.

### BUG-MANUAL-ACCEPT-DIVERGED (FIXED 2026-12-07; found in review) — P3: manual call accept answers differently from auto-accept
`Connection::acceptCall` (an operator accepting a parked call) has its own rung pick and CONNECT_ACK, drifted from
the auto-accept path (`handleConnect` -> `answerConnect`): no adaptive ladder or PAPR correction, MC-DPSK always DQPSK
R1/4; its CONNECT_ACK never sets the PHY_MASK_V1 capability although the responder already set
`phy_mask_v1_negotiated_` when it parked the call (the two ends then disagree on the interleaver: no OFDM DATA would
decode); a hash-only CONNECT is answered to the callsign "REMOTE" (`makeConnectAck(remote_call_)`, where the auto path
uses `makeConnectAckByHash`). Unreachable today: the protocol auto-accepts by default and the GUI never turns that off
(its "Incoming from X - Accept" prompt cannot appear; the gate's `--auto-accept` acts on nothing), and the TNC parks a
call on LISTEN OFF but never accepts one. Operator decision 2026-12-07: keep manual accept as a feature - an "Ask
before accepting calls" setting (GUI, and a TNC option), Accept running the auto-accept answer path itself.
**FIXED 2026-12-07:** the operator's accept runs the auto-accept answer itself
(`Connection::answerInboundConnect`), from a parked call (`ParkedCall`) answered at once inside the caller's
listening window (retry interval - 3 handshake frames, 5078 ms wideband) and otherwise on its next CONNECT;
reject is a CONNECT_NAK by hash; the GUI's "Ask before accepting calls" and the TNC's LISTEN ASK reach it
(CHANGELOG 2026-12-07). Found on the way: an answer keyed from inside `acceptCall` reached the GUI while
DISCONNECTED and the pre-connection carrier sense dropped it; the engine now keys it on its next tick, as an
automatic answer. Evidence: `test_protocol` manual-accept cases (same CONNECT_ACK fields as auto-accept, both
ends PHY_MASK_V1, hash addressing, window, expiry); GUI gate AWGN 20 seed 42 4 KB `--manual-accept` PASS 38 s
(auto 37 s), `--manual-accept=9000` PASS 63 s (answered on the retry), both ends PHY_MASK_V1, 16QAM R2/3,
file CRC OK.

### BUG-REACQUIRE-REARMS-AIR-CEILING (FIXED 2026-12-06; found in TNC sweep 13) — P3: a re-acquisition inside a turn whose end is known re-arms the ~11 s ceiling

A decoded member that says which of its turn's frames it is sets the receiver's air gate to the turn's
real end (INV-OFDM-FRAME-001, `streaming_ofdm_decode.cpp` "[POSITION] ... air gate set to its end"). When a
later member of the same turn fails (a fade), the warm cadence gives up and the frame-structure search
re-finds the burst at that member - "Group start acquired by frame structure", read as a full anchor - and
`armProvisionalBurstAirGate` (`streaming_sync_acquisition.cpp`) re-arms the descriptorless ceiling
(`maxWideOFDMPhysicalTurnAfterAnchorTrainingMs`, ~11 s) from there, discarding the known end. A half-duplex
peer cannot start a group before its own turn ends: that anchor is a member of the known turn. TNC sweep 13
(new arm), Good 5 dB seed 44 `short`, 900 B: frame 2 of 8 set the end at ~46.5 s; frame 6 faded at 45.6 s,
the re-acquisition re-armed 11.4 s, BRAVO's ACK (frames 2-5 held) was deferred to its deadline and DROPPED
("could no longer end before the sender's resend"); ALPHA resent all 8 frames at its RTO (57.8 s). The
transfer took 69 s (main, whose frame 6 decoded in that run, 19 s). Seen once in ~100 TNC runs and in no
GUI race case. **FIXED 2026-12-06:** the decoder keeps the end a member's position states (`position_turn_end_abs_`,
recorded at every classic-path member with a position, rewound with the ring and at mode changes);
`armProvisionalBurstAirGate` stops the ceiling there for an anchor before it, and forgets it at an anchor at
or after it (a new turn). Test `BurstStructureMemberAnchor` (`runReacquiredMemberKeepsKnownEndTrial`: six
compact members, the descriptor and member 0 lost, member 3 faded): the gate after the fade ran +10.9 s past
the turn's end, now +0.0 ms.

### BUG-LOCAL-CLOSE-DROPS-HELD-ACK (FIXED 2026-12-06) — P2: a station that closed right after the peer's data threw away its ACK for it

TNC sweep 13 (the carrier-sense merge vs main, paired), Good 5 dB seed 44 `both`: ALPHA decoded BRAVO's 110
bytes at 46.07 s; its group-boundary tone ACK was held ~0.1 s by the single-frame carrier sense (BRAVO's
burst tail still on the air), and in the same millisecond ALPHA's host sent DISCONNECT. `Connection::
disconnect` raised the teardown edge, and `StationCore::onTeardown` discards any held ACK (right for a
close the PEER started: a late data ACK would collide with its close retry). BRAVO never heard its data
delivered, kept resending it over ALPHA's DISCONNECT retries, and never heard the close: FAIL ("BRAVO:
timeout waiting for DISCONNECTED"). On main the energy CCA rarely held a group-boundary ACK, so the ACK
was queued before the teardown (BUFFER 0 at 47.8 s, close 67 s) - latent there, made common by the
carrier sense that hears the tail.
**FIXED 2026-12-06:** `Connection::LocalCloseCallback`, fired by a local `disconnect()` before the teardown
edge and the DISCONNECT; `StationCore::onLocalClose` sends a held group-boundary ACK (inbound group
complete: held only for the tail) ahead of the DISCONNECT, as main did; an ACK held for anything else, and
every held ACK at the peer's close, is discarded as before. Test `ConnectionAdaptive`
(`test_local_close_fires_before_teardown_and_disconnect`); the TNC case re-run on the fixed binary.

### BUG-TONE-ACK-NO-VOX-FILL (FIXED 2026-12-06) — P2: a VOX-keyed station's tone ACK lost its Costas header to the VOX attack

GUI race 2026-12-06, `--channel awgn --snr-db 10 --vox 50:500 --file-kb 8 --cfo-hz 7.3`: FAIL on main and on
the carrier-sense merge alike (no byte delivered in 522 s). The 2026-11-30 VOX fix (INV-TX-RELEASE-001) put a
trigger fill at the end of the lead-in of OFDM frames (`voxTriggerFill`) and of the connect
(`settlingLeadInFill`), so the VOX keys on the fill and its attack eats no payload; `transmitToneBurstAck`
called `postProcessTx` with no fill, so the attack ate the ACK's own first 50 ms - on the 12 ms rung (high SNR)
the whole 48 ms Costas header, and the sender never decoded an ACK.
**FIXED 2026-12-06:** `StreamingEncoder::encodeToneBurstAckWithLeadFill`: on a VOX-keyed station the lead-in
after the 30 ms relay floor carries the first symbol's tones, phase-continuous into the burst (5 ms
raised-cosine ramp-up). Test `StreamingDecoderToneBurstMonitor` (`test_tone_ack_vox_trigger_fill_survives_attack`):
12 ms rung, 50 ms attack - no fill 0 detections, with the fill 1 with the payload intact; 25 ms rung 1 / 1.
Proof: CHANGELOG 2026-12-06 "One carrier sense".

### BUG-SIM-DEADLINE-CAP (FIXED 2026-12-06) — P3: the gate's slow cases never started (OTASim capped its shutdown deadline at one hour)

`gui_qso_scenario.sh` starts `ota_simulator serve --shutdown-deadline-sec $((EXIT_AFTER + 120))`; the option
was parsed with a 3600 s maximum. A run whose ceiling passes ~58 min - Moderate 15 dB with 8 KB budgets 25 bps
near the class floor, ~4800 s - made the server reject its arguments and the gate FAIL with an empty summary
(GUI race 2026-12-06 `w_mod15`, both arms).
**FIXED 2026-12-06:** the cap is a day (86400 s). Older trees keep the hour: their slow cases need `--file-kb`
small enough to fit it.

### BUG-CLOSE-RETRY-BLIND-TO-TONE-ACK (FIXED 2026-12-06) — P3: a DISCONNECT retry keyed over the peer's tone ACK; MC-DPSK sessions had no carrier sense

TNC sweep 6, Good 5 dB seed 45 `bulk_then_short`: BRAVO's ANCHORED-BURST BACKSTOP re-confirm ACK went out
at 270.52 s, ALPHA's last (MC-DPSK) DISCONNECT copy at 270.93 s; BRAVO was keyed through its chirp and the
close failed. The retry's carrier sense was `channel_busy_query_` alone: energy CCA at 2x the floor's RMS
(+6 dB, busy from ~+5 dB in-band), consulted only in OFDM sessions (`carrierSenseActiveForTx`); a 5 dB tone
ACK raises the RMS ~2x - at the threshold, under it in a fade - and carries no chirp for the decoder
evidence. In MC-DPSK sessions nothing sensed the channel at all.
**FIXED 2026-12-06:** `SpectralCarrierSense` (INV-CS-SPECTRAL-001) in every mode beside the energy CCA: a
per-bin CFAR with the noise-law threshold; tone ACKs read busy to ~-10 dB in-band, within 40-80 ms of their
start. Test `SpectralCarrierSense`; proof in CHANGELOG 2026-12-06 "Carrier sense hears".

### BUG-CHIRP-TD-COARSE-GRID (FIXED 2026-12-06) — P3: the down-chirp search near a window's end ran a coarse time-domain correlation at the fixed 0.15

Found reading TNC sweep 6 logs (`ChirpSync: TD buf=43526` after an up chirp at 64474 of 120000). Buffers
under two templates went to a time-domain correlation on a 48-sample grid (the wideband chirp's peak is 20
samples to its first null) accepted at the fixed 0.15, which the FFT path had dropped for the
noise-referenced floor on 2026-11-22 (-10 dB PONGs). Only the down-chirp search hits it (an up chirp at
60000-67200 of the 120000 window). Usually the next window's FFT search caught the pair 100-200 ms later.
**FIXED 2026-12-06:** every chirp correlation runs `detectChirpTemplateFFT`; `ChirpCfar` case 6. Proof:
CHANGELOG 2026-12-06 "Every chirp search runs the FFT correlation".

### BUG-SYNC-CURSOR-ORIGIN-JUMP (FIXED 2026-12-06) — P2: the sync search skipped ~2.5 s of audio each time its cursor wrapped onto ring position 0

TNC sweep 5, AWGN 3 dB seed 44 `pingpong` (/tmp/tsw5_awgn3_s44/pingpong): BRAVO answered ALPHA's TURN_REQUEST
with a TURNOVER at once, and ALPHA's MC-DPSK primary never searched its chirp. Its cursor walked ALPHA's own
(blanked) transmission in 100 ms steps, reached ring position 0 of its full 50 s ring and stood at abs 50.0 s;
the TURNOVER began at 51.24 s. `SyncController::acquireSearchWindow` read `correlation_pos_ == 0` with
`total_fed_ >= capacity` as "not initialised" and moved the cursor to the write head (52.40 s): the next log
line shows the cursor at 115200 with 4320 samples unsearched. ALPHA heard nothing and re-sent the request
24 s later, stepping down to 16-FSK; the transfer then died of BUG-MCDPSK-CONTROL-STEP-SAME-PHY and
BUG-MCDPSK-STEPDOWN-KEEPS-WINDOW (below).
Since the first StreamingDecoder (1daf7a63). `reset()` rewinds the cursor and `total_fed_` together, so the
branch never met a fresh decoder: it fired only on a real wrap. A cursor that has only stepped since its reset
(an idle station's search, every 4800-sample step) lands on 0 once per 50 s of audio and dropped the
unsearched backlog there, ~2.5 s for the chirp search: a station waiting for a call was deaf ~5 % of the time.
Seen again in TNC sweep 6, Good 5 dB seed 45 `bulk_then_short` (/tmp/tsw6_good5_s45): a LOAD-SHED leaves the
cursor at the write head minus 2.6 s, so the wrap hits whenever that lands a multiple of 4800 samples short of
the origin. BRAVO's listener had just found the up-chirp of ALPHA's second DISCONNECT copy at the end of its
window; two steps later it jumped to live and never searched the pair (the close then failed).
**FIXED 2026-12-06:** the block is gone. `SyncControllerPhase`
(`test_cursor_at_the_ring_origin_searches_its_backlog`) puts the cursor at the origin of a full ring with
2.6 s unsearched and asserts the window starts there. Proof: CHANGELOG 2026-12-06 "The sync search no longer
skips audio when its cursor wraps".

### BUG-MCDPSK-CONTROL-STEP-SAME-PHY (FIXED 2026-12-06) — P2: R8 stepped a 16-FSK-F session to 16-FSK, a step that changes no control frame

Same run as BUG-SYNC-CURSOR-ORIGIN-JUMP. ALPHA's TURN_REQUEST retry stepped the MC-DPSK rung 16-FSK-F -> 16-FSK
(link-control R8). R8 exists to send the retried request on a more robust control frame, but 16-FSK-F is
16-FSK with half-length compact DATA frames: the control frame is the same (232704 samples both times; BRAVO
logged the 16-FSK request as decoded at 16-FSK-F). The step only moved the DATA that followed to frames twice
the length BRAVO expected - it learns that from a failed first frame, and arms its 16-FSK look-ahead only
after two. R5 (close retry) and R9 (first request) took the same step. **FIXED 2026-12-06:** all three step
to `connection_policy::mcDpskControlRungBelow`, the next rung whose control frame is another PHY (DQPSK ->
16-FSK-F; none from 16-FSK-F). `LinkControlPlan`, `WaveformFollow`. Proof: CHANGELOG 2026-12-06 "The sync
search no longer skips audio when its cursor wraps".

### BUG-MCDPSK-STEPDOWN-KEEPS-WINDOW (FIXED 2026-12-06) — P2: a TURN_REQUEST retry's rung step-down kept the old rung's ARQ window

Same run. R8's step set `data_modulation_` alone (`Connection::sendTurnRequestIfNeeded`): the ARQ geometry
stayed 16-FSK-F's, window 3 and a 45.4 s timeout. After the TURNOVER ALPHA sent 3-frame 16-FSK bursts (32.5 s).
The receiver derives the window from the rung it decodes (16-FSK: 1): BRAVO stopped its burst decode after 2
frames and, on later rounds, ACKed after frames 1 and 2 while ALPHA was still keyed. Every ACK was lost; ALPHA
resent the window 4 times and dropped the link at 296 s ("nothing heard from BRAVO for 181720 ms"). Every
other rung change (the receiver's command, the RTO step-down) goes through `applyMcDpskTxModulation`, which
re-derives the window and timeouts and refuses a rung that cannot carry the session block. **FIXED
2026-12-06:** the R8 step goes through it too (since BUG-MCDPSK-CONTROL-STEP-SAME-PHY R8 steps only DQPSK ->
16-FSK-F, whose windows differ at 4 codewords: 3 and 2). `WaveformFollow`
(`test_mcdpsk_turn_request_step_down_rederives_the_window`). Proof: as above.

### BUG-TEARDOWN-GATE-LIVELOCK (FIXED 2026-12-06) — P2: a closing station never resends its DISCONNECT while the peer resends DATA

TNC sweep 4, Good 5 dB seed 44 `both` (/tmp/tsw4_good5_s44/both). ALPHA had all of BRAVO's data, sent its
tone ACK and then its DISCONNECT (OFDM QPSK R1/4); both faded at BRAVO (EVM -0.3 dB, 4/4 CWs failed). BRAVO
kept resending its last DATA frame every 8.3 s (one 1.9 s singleton with a chirp). ALPHA's DISCONNECT retry
came due at +8 s and polled "channel/TX busy" for 14 s, until the close's last response window was gone and
the retry was suppressed: no copy after the first. Each resend's chirp re-armed ALPHA's provisional air gate
(`armProvisionalBurstAirGate`, a ceiling of the longest OFDM turn: 12 s + a descriptor). A teardown receiver
rejects every DATA frame ("Control-only RX: invalid control candidate rejected"), so no decoded structure
ever replaces the ceiling with the turn's real end. With the peer's resend cycle (8.3 s) shorter than the
ceiling the gate never runs out. BRAVO stayed CONNECTED. Fix: a rejected teardown candidate that is the
gate's own anchor bounds the gate to the frame it heads (one data frame at the session's codewords); carrier
sense still holds the retry while the peer keeps transmitting.
**FIXED 2026-12-06:** that fix, `StreamingDecoder::boundProvisionalBurstAirGateToFrame` (called from the
control-only rejection in `streaming_ofdm_decode.cpp`). `StreamingConfig` asserts the DATA frame's chirp arms
the gate and that it is over once the frame's air ends. Proof: CHANGELOG 2026-12-06 "A closing station's
retry is no longer held by a peer's resends".

### BUG-MCDPSK-REWIND-SHED (FIXED 2026-12-06, proof: see CHANGELOG) — was P2: the load-shed threw away the audio a failed MC-DPSK decode handed back

A failed MC-DPSK decode hands the search back just past its training (BUG-MCDPSK-FAILED-SPAN-SKIP), and a
failed lost-first-frame continuation hands it back to its first failed slot: "a burst that was not one
hides no chirp from the search". On real-time audio (every production decoder, `setRealTimeAudio(true)`)
the search's load-shed (BUG-DECODE-BACKLOG-COLLISIONS) caps the unsearched backlog at ~2.6 s and read
the rewound span as compute lag: it jumped the cursor to live minus 2.6 s and threw away everything the
decode had held - the stages (up to 7.1 s), the 16-FSK look-ahead (10.5 s), the continuation's slots. The
unit tests that pin the rewind (`runControlFrameAtListener`) fed audio without `setRealTimeAudio`, where
the shed never runs, and passed. Found in TNC sweep 3 (Good 5 dB s44 idle_turns, with
BUG-LISTENER-CONTINUES-FADED-ANCHOR): the listener's continuation ended 16 s after its lock, the search went
back to the lock, and the shed dropped it ~2.4 s behind live, past the robust DISCONNECT it had covered.
**Fix:** every MC-DPSK hand-back into a held span protects that span from the shed
(`SyncController::protectFromLoadShedUntilLocked`, the late-descriptor hold, now extend-only): the generic
decode tail (`frame_sync_abs + frame_len`, failed or decoded), the anchor drop
(`advancePastFalseOFDMLock`) and the continuation's failed end (`finishMCDPSKCompactBurst`, to
`mc_burst_next_abs_`). OFDM paths are unchanged. **Test:** `StreamingMCDPSK`: every listener case runs in
real time; the DISCONNECT behind an OFDM frame faded past its chirp decodes within 4 s of its end.
**BUG-HINT-FROM-REWIND (found by the replay corpus, fixed with it):** the walked-back span holds old chirps,
and a listener's chirp lock is a hint to the OFDM decoder. On `wb_dip0` (AWGN dip to 0 dB) the listener
walked back 7-10 s spans and hinted a chirp 9 s old; the OFDM decoder rebuilt a faded group from it (0/4,
decode lag 4.4 s) where 857045ea's shed had never found it. A lock older than its search's load-shed
horizon (`SyncController::search_backlog_cap_samples_`) sends no hint: outside a walked-back span no lock is
that old, so hints are as before.

### BUG-MCDPSK-FRAME-AFTER-SHORT-FRAME-LOST (FIXED 2026-12-06 by BUG-MCDPSK-REWIND-SHED) — was P3: a frame that arrives while the connected MC-DPSK decoder waits out a long look-ahead is load-shed

**UPDATE 2026-12-06 (triage):** STILL OPEN; one fact corrected. The load-shed hold
(`protectFromLoadShedUntilLocked`, `sync_controller.hpp:99`, shed at `sync_controller.cpp:416-468`) is
set only by a decoded OFDM descriptor (`streaming_ofdm_decode.cpp:1717/1730`,
BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP), not by an MC-DPSK frame-assembly wait. In a real session a
DISCONNECT rides the session rung and decodes at the control stage (only CONNECT / CONNECT_ACK /
CONNECT_NAK use the DBPSK handshake profile, `streaming_encoder.cpp:54-60`); the DBPSK DISCONNECT of the
repro is a `prx` artifact. Still exposed: a peer PING or a CONNECT / CONNECT_ACK replay heard during a
16-FSK session (`kMcDpskRungModulations` has no DBPSK, `connection_policy_rungs.hpp:43`). Next: hold the
shed while a decoder waits in SYNC_FOUND for its frame's samples.

Repro (`ultra prx`, synthetic): a DISCONNECT (or a PING) then, 0.8 s later, a compact 16-FSK DATA frame:
the 16-FSK session receiver never decodes the data, at 3 or 30 dB, any CFO. Mechanism (debug log):
the receiver syncs on the DISCONNECT's chirp, the staged slices (175104 samples) demodulate at the
session rungs and do not see a control header (the DISCONNECT is DBPSK on the handshake profile), so
it waits for the whole 16-FSK frame window (506880 samples, 10.56 s); then CW0 fails, the fixed
CONNECT path decodes the 1-CW DISCONNECT and the advance is correct (`min(175104, 92160)`, floor
before the data's chirp). But ~9 s of audio has piled up unsearched while it waited, and the search's
LOAD-SHED (`SyncController` searchForSync, BUG-DECODE-BACKLOG-COLLISIONS: cap the backlog at ~2.5 s,
"a radio that falls behind drops audio") discards the oldest 6.5 s - the data frame with it. The
shed is meant for compute lag; this backlog is a deliberate frame-assembly wait. Impact: needs a
frame from the same peer within ~10 s of a short frame with no transmission of ours in between
(every TX clears the receive buffer); not seen in a GUI session yet. Fix direction: a decode that
waited for samples hands the search the audio it held back (exempt it from the shed), or the
staged slice recognizes a control frame on its own profile so the decoder never waits the 16-FSK span.
**FIXED 2026-12-06** by BUG-MCDPSK-REWIND-SHED: a decoded MC-DPSK frame hands the search back at its own end
with the rest of the span it waited for protected from the shed. The repro rebuilt with the CLI (PING, 0.8 s,
a compact 16-FSK DATA frame, the 16-FSK session receiver `prx -w mcdpsk -s ALPHA -d BRAVO`): 857045ea
decodes the PING and loses the DATA at 30 and 3 dB (it reads a second "PING" at -1 dB off the frame's tail);
the fix decodes the DATA at both ("Hello after a ping, sixteen tones", SNR 8.7 / 3.7 dB).

### BUG-LISTENER-CONTINUES-FADED-ANCHOR (FIXED 2026-12-06, proof: see CHANGELOG) — was P2: a listener continued a faded OFDM frame as a burst and missed the DISCONNECT behind it

Introduced the same day by BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER's fix, which let a listener continue a
burst after a lost first frame "as a primary does", on the premise that an OFDM anchor's lock never reaches
that path. It does when the anchor fades past its chirp: TNC sweep 3, Good 5 dB s44 `idle_turns` (89/90),
BRAVO never saw the peer's DISCONNECT. ALPHA's two OFDM copies faded (EVM -0.9 / -8.2 dB at BRAVO's
primary); the listener dropped the first as an anchor (LTS pair z = 11.9 / 8.0) but not the second, failed
it through its stages as a weak MC-DPSK first frame (7.1 s), then continued it at 16-FSK-F's fixed
positions (window 3). The robust MC-DPSK copy 8.1 s later fell in slot 2 ("lost, agreement 0.53"), and
BUG-MCDPSK-REWIND-SHED dropped the hand-back. ALPHA timed out (394 s); BRAVO waited past the 60 s limit.
**Fix:** a decoder knows it is the dual-listen listener (`StreamingDecoder::setDualListenListener`, set by
`ModemEngine::configureListener` and the flip in `setWaveformMode`). There the lost-first-frame
continuation needs the lock's MC-DPSK training to show (`PingGapNoise::training_visible`, judged at the
first stage by `connectedLockIsOfdmAnchor`, tied to the lock's position): on the decoder of the waveform
the session is not using, a lock with neither an LTS pair nor MC-DPSK training is most likely a faded
OFDM anchor. The same test (`lockIsMcDpskFrameForThisRole`) gates the 16-FSK look-ahead's failure count on a
listener: the replay `wb_dip0` showed faded anchors arming the 10.5 s look-ahead through a 0 dB dip. A
primary is unchanged; the look-ahead stays on the listener for MC-DPSK locks. **Test:** as above, plus the
DISCONNECT behind three faded OFDM frames 1 s apart.

### BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER (FIXED 2026-12-06, proof: see CHANGELOG) — was P2: a dual-listen listener never decodes a 16-FSK frame

TNC sweep 2 (857045ea), AWGN 3 dB seed 44, `pingpong`: ALPHA's 40 B delivered, BRAVO's 25 B reply never
did (`timeout (240 s) waiting for turn1_B_25B: 0/25 B`). ALPHA had crossed up to OFDM as the sender (31.6 s,
BRAVO's command), so its MC-DPSK decoder was the dual-listen listener (ROBUST_MID: 16-FSK-F, 3 codewords).
BRAVO's TURN_REQUEST retry stepped its rung down 16-FSK-F -> 16-FSK (peer silent 39 s); after the TURNOVER it
sent its data at 16-FSK (11.8 s frames). The listener ran with the 16-FSK look-ahead off
(`setMfskLookaheadAllowed(false)`, BUG-LISTENER-MFSK-LOOKAHEAD-BLIND: "a sender leaving OFDM lands on
16-FSK-F, never on 16-FSK"), cut every copy at the 16-FSK-F span, held 8 matching copies for combining at
the wrong length, and never decoded one. The premise failed with the TURN_REQUEST step-down (R8, 2026-11-27).

**Fix:** the per-role switch is deleted. Its hazard - OFDM chirp locks counted as failed MC-DPSK first frames,
two of which armed a 10.5 s look-ahead - is gone: since 2026-12-06 an OFDM anchor's lock is dropped before the
first-frame stages (`connectedLockIsOfdmAnchor`), and a failed decode resumes past its training
(BUG-MCDPSK-FAILED-SPAN-SKIP). A listener now arms the look-ahead after two failed MC-DPSK first frames, as
a primary does. (It also continued a burst whose first frame was lost; a faded OFDM anchor reaches that
path, and since the same day it needs the lock's MC-DPSK training: BUG-LISTENER-CONTINUES-FADED-ANCHOR.)
**Test:** `StreamingMCDPSK`
(`16-FSK bursts at a 16FSK-F receiver`; the DISCONNECT behind 2 and 4 OFDM frames decodes with every OFDM
lock dropped, asserted).

### BUG-MCDPSK-FAST-RUNG-RATE-THROW (FIXED 2026-12-06) — was P2: a forced MC-DPSK rate of R1/2+ crashed the receiver

`tools/lowsnr_floor`'s 16-FSK R1/2 case aborted below -12 dB with `std::invalid_argument: turbo: N < K + 12`
(857045ea too). A compact frame carries the session's information block (`infoBytesFor(cw, rate)`); 16-FSK-F
sends it in half the air bits, so at a session rate of R1/2 or above its code rate reaches 1 and the turbo
codec throws. A failed first frame is re-demodulated at every other rung at the session rate
(`decodeMcDpskCompactFirstFrame`), so the 16-FSK-F hypothesis threw; the DATA combiner's table build
(`parityPositions`), the sender's encode and a rung switch to 16-FSK-F would too. Automatic sessions run the
ladder at R1/4 and never hit it; a forced rate (`ULTRA_FORCE_DATA_RATE`, or a CONNECT's forced profile) did,
uncaught on the decode thread. **Fix:** `fec::turbo::fits(info_bytes, air_bits)` and
`mcdpsk_frame::carries(cw, rate, mod)`, the one definition of which rungs exist at a rate: encode refuses,
decode fails, the combiner skips, `Connection::applyMcDpskTxModulation` stays at its rung (logged).
**Test:** `MCDPSKFrame` (16-FSK-F carries R1/4 and R1/3, not R1/2-R3/4; refused without a throw); the
lowsnr_floor case runs to the end (16-FSK R1/2 decodes 17/20 at -12 dB on the peak model).

### BUG-TOOLS-PEAK-MODEL-UNDONE (FIXED 2026-12-06) — was P3 (tools): three tools measured on the average-level TX model while claiming the peak model

`lowsnr_floor`, `mfsk_proto` and the floor arm of `peak_control_measure` scale each burst to the hardware
model's 0.5 PEAK (`normalizeTxBurstForHardware`), as `--tx-model hardware` does, then hand it to
`SimulatedChannel`, whose TX normalization (on by default) rescales every burst to the reference in-band
RMS - the old `--tx-model sim`. Every number from them was on the average-level scale, where a burst's PAPR
does not matter: a clip's power gain, a louder chirp and 16-FSK's constant-envelope PEP advantage all
vanished. That is why the tool said the h = 0 data clip costs MC-DPSK (BUG-MCDPSK-PEAK-CONTROL-NO-GAIN,
refuted by the GUI) and why the engine's lifted chirp looked 0.7 dB worse
(BUG-TOOLS-TX-CHAIN-NO-CHIRP-LIFT). **Fix:** the peak-model tools turn the normalization off
(`setTxBurstNormalizationEnabled(false)`), documented at the setter. `peak_control_measure --mcdpsk-snr`
keeps it on by design (its 'snr' is each frame's own SNR, the clip's distortion alone) and now says so; its
dead peak rescale is gone (results unchanged). **Measured on the peak scale** (`lowsnr_floor`, AWGN, 7.3 Hz,
20 trials, decoded at -14/-12/-10/-8/-6/-4/-2 dB): 16-FSK R1/4 8/20/20/..., 16-FSK-F 0/16/20/...; DBPSK R1/4
unclipped 0 everywhere, with the h = 0 clip 18/20 at -6; DQPSK unclipped 0, clipped 14/20 at -2 - the clip
is worth several dB on a peak-limited TX, as the GUI measured. Earlier relative results within these tools
that do not change a burst's PAPR stand; absolute floors from them are on the sim scale.

### BUG-TOOLS-TX-CHAIN-NO-CHIRP-LIFT (FIXED 2026-12-06) — was P3 (tools): hand-built TX chains miss INV-MCDPSK-CHIRP-PEAK-001

**FIXED 2026-12-06:** `tools/lowsnr_floor --connect` keys its PING and CONNECT through `ModemEngine::transmitPing` /
`transmit` (TX filter, control clip h = 6, chirp lift). Measured on the true peak model (BUG-TOOLS-PEAK-MODEL-UNDONE),
AWGN 7.3 Hz, 40 frames per cell, DBPSK CONNECT decoded at -4/-3/-2/-1/0 dB: engine 0/6/24/39/40, the old hand-built
frame 0/3/26/38/39, the hand-built frame with its chirp lifted by hand 0/3/28/39/39 - the same. The lift raises only
the chirp (+3.7 dB: it sat under the clipped payload's peak), so the payload level and the CONNECT decode are
unchanged; the "~4 dB pessimistic" estimate below was wrong. A first run that read the engine's frames 0.7 dB worse
(-7 dB: 6/60 vs 34/60) was the channel's average-level normalization pulling the payload down with the louder chirp
(BUG-TOOLS-PEAK-MODEL-UNDONE), not the receiver. `ota_simulator gen` keeps the bare encoder: its clips are for decode
inspection, where the chirp's level does not matter.

_Before:_
**UPDATE 2026-12-06 (triage):** still true, and one more tool: `tools/lowsnr_floor.cpp:78/86/241`
normalizes by hand and OTASim's `tools/ota_simulator/clip_gen.cpp:116-128` builds MC-DPSK clips with a
bare `StreamingEncoder` (no TX filter, clip or chirp lift). `ping_verdict_bench` and
`peak_control_measure` run the engine and are fine. Next: transmit through `ModemEngine::transmit*`.

Floor and measurement tools that encode with `StreamingEncoder` and normalize by hand (e.g.
`tools/lowsnr_floor.cpp`) instead of `ModemEngine::transmit*` do not lift the MC-DPSK chirp, so their
handshake floors are the pre-2026-12-01 ones (PING ~6 dB, DBPSK CONNECT ~4 dB pessimistic). Measure
handshake floors with `ultra ptx` / `prx` or the GUI gate until those tools run the engine's TX path.

### BUG-FORCE-DATA-MOD-QPSK-MCDPSK (FIXED 2026-12-06) — was P3 (test knob)

**UPDATE 2026-12-06 (triage):** unchanged: `ULTRA_FORCE_DATA_MOD` (`waveform_selection.hpp:418`)
overrides the modulation after the waveform was picked by SNR (`connection_handlers.cpp:322-356`,
`:437-441`), and `committedModulationFor` (2026-12-05) maps only OFDM requests
(`connection_policy_selection.hpp:28-30`). Fix: a coherent force selects OFDM, or MC-DPSK maps it to a
rung it carries.

- `ULTRA_FORCE_DATA_MOD=QPSK` in an MC-DPSK session yields "MC-DPSK QPSK" (a coherent modulation
  name on the differential waveform) instead of forcing OFDM QPSK; the force path does not pick the
  waveform. Do not use it for OFDM A/Bs until fixed.

**FIXED 2026-12-06:** `Connection::negotiateMode` takes the forced data modulation: the CONNECT's force,
else this station's `ULTRA_FORCE_DATA_MOD`, the same precedence as the rung. Where no waveform
preference stands (remote, local, narrowband) and both stations support the family, a coherent
constellation selects OFDM_CHIRP and DPSK / 16-FSK selects MC-DPSK; both the auto-accept and the
manual-accept paths pass it. CTest `Protocol` (`test_forced_modulation_selects_its_waveform`): QPSK
forced on a -2 dB link negotiates OFDM_CHIRP QPSK (it was MC-DPSK QPSK); DQPSK forced on a 20 dB link
negotiates MC-DPSK DQPSK.


### BUG-LISTENER-LOCKS-OFDM-CHIRP (FIXED 2026-12-06) — was P3: the dual-listen MC-DPSK decoder spends ~7 s on every OFDM chirp anchor, then sheds 4.9 s

**UPDATE 2026-12-06 (triage):** still not wired: `ping_gap_spectral::ltsPairStatistic`
(`ping_gap_spectral.hpp:171`) feeds only the idle PING verdict (`allow_ping_detection = !connected_ &&
mode_ == MC_DPSK`, `streaming_ofdm_decode.cpp:784`); the connected listener's staged path
(`decodeMcDpskFirstFrameStages`, `:2052-2134`) has no OFDM-anchor rejection. Next: end the listener's
sync when the LTS pair shows and the MC-DPSK training does not.

In an OFDM session the second (MC-DPSK) decoder takes the OFDM burst's dual chirp for an MC-DPSK
preamble (`MCDPSKWaveform: Chirp detected ... corr=0.770`), waits for a 2-CW CONNECT-sized span
(175104 samples), fails every decode (MC-DPSK, M-FSK handshake), and by then it is 4.9 s behind:
`searchForSync: LOAD-SHED 234k samples (4.9 s)`. Seen once per station in every TNC
`bulk_then_short` run (40/40 logs, every build). The OFDM decoder is separate and unaffected; the cost
is a 4.9 s window in which a robust (MC-DPSK) control frame from the peer would go unheard, plus the
CPU. Not changed: the listener needs a test that rejects an OFDM anchor (its chirp follows an OFDM LTS,
not MC-DPSK training) without losing a real robust frame. (2026-12-05: `ping_gap_spectral::ltsPairStatistic`
is that test - Rayleigh's test on the LTS pair at the training start, gated on the MC-DPSK training not
showing; the PING verdict uses it, BUG-PING-OFDM-ANCHOR. Not wired into the listener yet.)

**FIXED 2026-12-06:** `StreamingDecoder::connectedLockIsOfdmAnchor` runs the PING verdict's OFDM-anchor
test on a connected MC-DPSK decoder's first slice after a lock (the LTS pair present, the MC-DPSK
training not showing; INV-DUAL-LISTEN-001). An anchor is dropped (`advancePastFalseOFDMLock`, back to
search) instead of staging toward a CONNECT-sized span. CTest `StreamingMCDPSK`
(`runConnectedMcDpskDropsOfdmAnchor`): the listener-configured decoder drops the anchor's lock and decodes
a robust MC-DPSK ACK 1 s later. Without the drop the lock is not dropped; the robust frame still decodes
there, because the synchronous test never falls behind real time, which is what the 4.9 s shed needs.
The shed itself is measured on the TNC: TNC bulk_then_short at AWGN 10 and ITU Good 10, seeds 42/43 (8299427b against this): every run PASS in both arms. The listener's two sheds per run (one per station) went from 4.9-5.1 s to 0.5 s each (the first slice the verdict needs); 5-6 anchor locks dropped per run; run times equal (67-110 s against 68-104 s).


### BUG-NARROW-CONNECT-RETRY-WIDEBAND (FIXED 2026-12-06, 4153c7fe) — P2 (500 Hz connect): every 500 Hz CONNECT retry went out wideband, and a half-open 500 Hz responder could not hear one

Found in the TNC sweep on ea23b77d, ITU Good 5 dB seed 43, bw_switch. ALPHA called on 500 Hz. BRAVO
decoded the CONNECT at 11.9 s, answered, and entered the OFDM_NARROW session; ALPHA never decoded the
CONNECT_ACK. ALPHA's three retries (44.6, 97.8, 139.9 s) were each "the M-FSK handshake frame":
232 704 samples, against the 280 704-sample 500 Hz DBPSK CONNECT. BRAVO's narrowband chirp search
peaked at 0.08-0.14 through all of them, and ALPHA timed out at 180 s.

Two defects:
- **The retry left the call's bandwidth.** `StreamingEncoder::encodeFrame` judged and built the
  16-FSK frame on `mc_dpsk_config_`, the wideband profile, whatever profile the frame rode.
  `handshake_mfsk.hpp` says the 4-carrier 500 Hz profile fails the tone spacing and keeps DBPSK; the
  encoder never asked it. Since 2224ed1e (2026-11-22, v0.6.4) every CONNECT retry from a 500 Hz station
  has been a wideband chirp and wideband tones. Through a real 500 Hz IF filter it barely reaches the
  peer; without one, an idle peer answers the chirp it heard, wideband.
- **A half-open 500 Hz responder could not hear a retry anyway.** On wideband, OFDM and MC-DPSK share
  the chirp, so the session's decoders read a repeated CONNECT and the cached CONNECT_ACK is replayed
  (INV-HANDSHAKE-HALFOPEN-001). A 500 Hz session's anchor chirp is 500 ms and the 500 Hz handshake
  chirp 1 s: the session decoder never found it ("Down chirp NOT found", corr 0.106 on a clean retry in
  CTest CallBandwidth).

Fix:
- The encoder judges and builds the 16-FSK frame on its MC-DPSK waveform's profile, so a 500 Hz retry
  is the 500 Hz DBPSK CONNECT again; wideband frames are byte-identical.
- While a responder awaits confirmation (`Connection::awaitingConnectAckConfirmation`) on an OFDM_NARROW
  session, StationCore runs the modem's idle receiver beside the session (`ModemEngine::setHalfOpenReceive`,
  the close grace's receiver). It delivers a CONNECT it decodes, and the connection replays the ACK.

Test: CTest `CallBandwidth` (`connectRetryStaysOnTheCallBandwidth`). Measurement: TNC bw_switch, Good 5 dB, seeds 42-49 (a 500 Hz call, a message, close, then a wideband call),
A = ea23b77d against B = 4153c7fe: A 7/8 PASS (s43 half-open: 180 s timeout), B 8/8 PASS (s43
connects at 63.8 s on the replayed ACK). Total time per seed is 23-53 s shorter in B. Most of that
comes from the close-grace PING fix between the arms (the wideband call after the 500 Hz session),
not from this change. 500 Hz connect times are equal on 6 seeds. On s45, B's first CONNECT was the
short fast frame (the PONG read with margin) and failed; the 500 Hz retry connected at 67 s. A's first
CONNECT there was the robust frame (28 s). The fast-frame choice follows the PONG reading's fading,
not this change. GUI 500 Hz race (IF filter 1250-1750, 7.3 Hz, 2 KB, b528dd5f against 4153c7fe): 7/7 PASS both arms. Connect times are equal in 6 cases. No retry happened there; the half-open receiver started at the CONNECT_ACK and stopped at confirmation ("Half-open: idle receiver listening ... stopped"). In the 7th case (Good 5 s45), B's first CONNECT was the fast frame, which failed (63 s against 25 s). The fast-frame choice reads the operator SNR display at the PONG against 6 dB, which this change does not touch; the TNC A/B's s45 is the same draw. Goodput: Good 2 s42-44 B 160-170 against A 100-130 (RTOs 0 against 1-2); AWGN -3 equal; Good 5 s43 / s45 A ahead. Within the 500 Hz fading spread, not attributed.

### BUG-NARROW-CONNECT-RETRY-WIDEBAND-MFSK (FIXED 2026-12-06 as BUG-NARROW-CONNECT-RETRY-WIDEBAND, 4153c7fe; found in review 2026-12-01) — was P3: a narrowband station's CONNECT retry goes out as the WIDEBAND 16-FSK frame

**UPDATE 2026-12-06 (triage):** unchanged: the M-FSK retry is gated on
`handshake_mfsk::fits(mc_dpsk_config_)` and built from `configFor(mc_dpsk_config_)`
(`streaming_encoder.cpp:330/334`), the wideband config, under `setNarrowbandControl(true)`; it is armed
on every CONNECT retry (`modem_engine.cpp:356-364`). The fast first CONNECT (2026-12-04) uses the
narrowband waveform and is correct. Unmeasured: 0 of 72 500 Hz GUI runs needed a CONNECT retry
(BUG-NARROW-HANDSHAKE-AIRTIME-MODEL).

`StreamingEncoder::encodeFrame` gates the M-FSK handshake frame on `handshake_mfsk::fits(mc_dpsk_config_)`
and builds it from `handshake_mfsk::configFor(mc_dpsk_config_)`, the wideband config, even under
`setNarrowbandControl(true)` (whose waveforms use the narrowband preset). So a narrowband CONNECT
retry (and `ptx connect-fsk -w narrow`) is a wideband chirp + wideband 16-FSK frame, which a
narrowband receiver behind a 500 Hz filter cannot hear. Narrowband is negotiated only when asked for;
fix by gating on the control waveform's config (narrowband `fits()` is false: it keeps DBPSK).
**FIXED 2026-12-06:** the same defect, found again by the TNC sweep (Good 5 dB s43 bw_switch: a half-open
500 Hz call never connected) and fixed with the half-open 500 Hz responder in 4153c7fe; see
BUG-NARROW-CONNECT-RETRY-WIDEBAND.


### BUG-DECODER-WALL-CLOCK-GATES (FIXED 2026-12-06) — was P3 (replay determinism / fidelity): StreamingDecoder ends burst groups and skips chase copies on wall-clock time

**UPDATE 2026-12-06 (triage):** Unchanged at HEAD: the four gates still run on `steady_clock`
(`streaming_burst_interleave.cpp:302-313` group timeout, `:412-418` member idle, `:328-376`
`kBurstDrainWallBudgetMs`; `streaming_ofdm_decode.cpp:3575-3579` `kTurboHarqSameReceptionMs`);
`total_fed_` exists but none of them reads it. Next: move them onto the samples-fed clock and check the
replay corpus fingerprints stay identical.

`streaming_burst_interleave.cpp` times out an accumulating burst group (`elapsed > burst_timeout_ms`)
and ends a late-joined one (`member_idle_ms`) on `steady_clock`, and yields its member drain after
30 ms of wall time (`kBurstDrainWallBudgetMs`); `streaming_ofdm_decode.cpp` skips turbo chase combining
for a copy within 3000 ms of wall time of the previous one (`kTurboHarqSameReceptionMs`). Live, wall
time is audio time; `ultra_replay` feeds audio 15-25x faster, so the first two practically never fire
there, the chase window spans minutes of audio, and the drain yield depends on CPU speed. No
fingerprint differed between replay runs on the 2026-12-04 corpus (docs/REPLAY_CORPUS.md), but a
loaded or faster machine can move the drain yield or the chase window. Fix direction: one decoder
clock in samples fed (`total_fed_`), which live equals wall time and replay makes exact.

**FIXED 2026-12-06:** the decoder has one audio clock, `StreamingDecoder::audioClockSamples()`
(`lifetime_fed_`, samples ever fed, read under the ring mutex). The burst group timeout
(`burst_start_fed_`), the late-joined group's member silence (`late_join_last_frame_fed_`) and the turbo
chase-combining same-reception window (`turbo_harq_last_fed_`, 3000 ms of audio) run on it. Live it
advances with wall time from the same instants, so nothing changes there. Replay makes these gates exact
instead of rarely firing. Two waits stay on wall time because they are about the CPU and the feed, not the
audio: the drain's 30 ms yield (`kBurstDrainWallBudgetMs`) and `mcBurstAudioStalled` (a stopped feed is
exactly what the audio clock cannot see). Full `ctest -LE slow` 129/129; replay corpus IDENTICAL (no
bundle reaches the gates).


### BUG-PING-FIRST-CONTACT-NOISE-QUANTILE (FIXED 2026-12-06; logged as BUG-PING-NARROW-CALL-WINDOW-MISPLACED) — was P2: a 1e-3 noise window cost a first-contact PING cycle

`tools/tnc_scenario.py --scenario bw_switch --seed 45` (AWGN 10): BRAVO did not answer the first 500 Hz
PING (connect 40.5 s against 18.1 s on the other seeds). Logged as a misplaced window; traced on a
debug build to something else. The window was placed correctly, by the 500 Hz detector's own lock
(gap_error 1402 = the 7.3 Hz dial offset's chirp signature), and held only noise. Its four symbols'
p-values were 0.54 / 0.25 / 0.0016 / 0.0076 (X = 26.6 against the 1e-3 quantile 26.1): a 1e-3 noise
realization that recurs on every run of that seed (OTASim's seeded noise). The bench answered 300/300
500 Hz PINGs heard wideband at AWGN 6-15 and Good 10; the verdict met its design.
**Fix:** INV-PING-SPECTRAL-001 item 7. At first contact the DPSK threshold rises to the lower 1e-3
prediction bound of a payload of the frame's own level, estimated from the training's terms (seed 45:
76.5, training_x 103.3); the PING is answered at the window, connect 18.2 s. Bench matrix
(ping_verdict_bench, base 8d15059f / main 9c2a0db9 / fix; QRN, power line, AWGN, Good, Poor; wide,
narrow, narrow heard wide, before and after a PONG; PING, OFDM anchor, DBPSK, fast and 16-FSK CONNECT
frames, 20-30 trials per cell): 639 cells compared, 3 differ, all better (power line, narrow heard
wide, after a PONG, 6 dB: one PING and one CONNECT per 30 from a PONG to the right verdict). No cell
worse: no CONNECT at first contact is ever called a PING. bw_switch first 500 Hz PING answered 10/10.

### BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND (FIXED 2026-12-06, 1c83a4c5) — P2: a connected wideband MC-DPSK link stayed latched after a 1-4.8 Hz step

**GUI proof (2026-12-06, 1 KB, --cfo-hz 7.3, main 9c2a0db9 vs the fix):**
- **+4 Hz step at 40 s:**
  - AWGN 1: 230 s (5 RTOs) / 245 s (6) -> 152 / 152 s (0), equal to the no-step 150-152 s.
  - Good 0: 344 / 244 -> 283 / 234 s.
  - AWGN -10 (16-FSK): 242 / 242 s.
- **-4 Hz step, AWGN 1:** 294 s (9 RTOs) -> 150 s (0).
- **AWGN 3 + step (crosses to OFDM near the step), 5 runs:** even, 68-70 s, except one run per arm that lost the first OFDM burst after the crossing (new s42 102 s, old s45 168 s). That is the up-crossing corner case on both builds, not this fix.
- **No-step controls:**
  - AWGN 1 / 3: identical.
  - Good 0, seeds 42-45: 171 / 314 / 255 / 217 -> 265 / 351 / 301 / 217 s. The new code never ran in any of these runs (no hypothesis, no adoption), so the frame path was unchanged and this is Good 0's run-to-run spread.

**Symptom.** GUI gate, AWGN, 1 KB, `--cfo-hz 7.3 --cfo-step 40:11.3` vs no step (main 4388e0b5):
1 dB (DQPSK R1/4) 151 -> 228 s (1 RTO, seed 42) and 151 -> 274 s (2 RTOs, seed 43); -10 dB (16-FSK)
harmless. Every later chirp read 11.3 Hz and was replaced by the held 7.3 Hz (`CFO sanity: ...
diff=4.0 > 1.0, using known`); DQPSK burst frames were lost and the receiver dropped to 16-FSK-F.
**Cause.** The connected 1 Hz clamp (`limitConnectedCFODrift`) replaces any chirp more than 1 Hz from
the reference; the step rule and the MC-DPSK re-demodulation at a frame's own chirp acted only beyond
the 4.8 Hz phantom bound and only on the compact first frame; MC-DPSK has no LTS stage, and on air its
chirps lock below the 0.85 trust correlation the session median needs.
**Fix.** A connected MC-DPSK frame that fails at the held CFO is demodulated once more at its own
dual chirp's reading whenever the tracker did not take it (clamped or held); a CRC pass adopts the
step (`adoptDecodedStep`). Compact first frame, control frames and every burst continuation frame
(from its saved continuation state); the dual-listen listener runs the same code. The training's CFO
reading is not used (RMS error 1-2 Hz at AWGN 3..-3 dB). INV-CFO-007, CHANGELOG 2026-12-06.
**Evidence.** `tools/lowsnr_floor --held-cfo 7.3 --burst 3` (held 7.3 Hz, channel 7.3 + step, 12 seeds x 3-frame bursts per cell, base -> fix): DQPSK at AWGN -5 / -3 dB with a 2-4 Hz step 0 -> 12-13 and 1 -> 36 of 36 (no-step 11 / 36), ITU Good -3 / 0 dB 1-11 -> 15-17 and 12-19 -> 22-24 (no-step 13 / 21); DBPSK and 16-FSK-F decode through 2-6 Hz on AWGN in both arms with no hypothesis demodulated; no cell decoded fewer frames; no step: identical on AWGN, one phantom step adopted in 48 Good DQPSK trials. Replay corpus identical (32 bundles; no hypothesis fires in the mc_* bundles), CTest 133/133 incl. `MCDPSKCfoStep`. The GUI race is the operator's.

**History (the open entry, kept):**

**MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** AWGN, 1 KB, `--cfo-step 40:11.3` vs no step:
  - -10 dB (16-FSK): 241/242 s and 241/242 s, harmless.
  - 1 dB (DQPSK R1/4): 151 s -> 228 s (1 RTO) on seed 42 and 151 s -> 274 s (2 RTOs) on seed 43, +50-80 %.
  The bug is real on the coherent-ish MC-DPSK rungs: P4 -> P2. Fix direction as written: a failed frame is re-demodulated once at its own chirp reading, and only a CRC pass adopts the step (the OFDM rule, INV-CFO-007, e44be0f0).


**UPDATE 2026-12-06 (triage):** no code change since f75223c7 (`kMaxSyncCFODriftHz` 1 Hz,
`signal_policy.hpp:36`; `limitConnectedCFODrift` `:342-366`; `clampReference`, `cfo_tracker.cpp:15-30`).
NEEDS MEASUREMENT (the two arms still missing), each against a twin with no `--cfo-step`:
`tools/gui_qso_scenario.sh --channel awgn --snr-db -10 --file-kb 1 --cfo-hz 7.3 --cfo-step 40:11.3
--seed N` (16-FSK near its floor) and `--channel awgn --snr-db 1` (DQPSK), seeds 42-43; settled if the
step arms finish within the no-step twins' spread.

**Measured 2026-12-05.** GUI gate, 1 KB, `--cfo-hz 7.3 --cfo-step 40:11.3` against the same runs with no step, on 973163c7 and 3b35158c:
- AWGN -3 dB: 214 / 214 s with the step, 215 / 215 s without.
- ITU Good -3 dB (DQPSK R1/4): 261 / 260 s with the step, 447 / 262 s without (the 447 s arm crossed to OFDM on a fade).

The frames still decode: the 512-2048-sample differential symbols tolerate 4 Hz. The session stays at 7.3 Hz throughout ("was 7.3" on every frame), so it never adopts the step. At Good -3 dB the per-frame training readings after the step scatter from -3.6 to 17.0 Hz (two before the step: 6.1, 5.2), so no single reading could prove a step there. Still unmeasured: 16-FSK near its -10 dB floor, and larger steps inside the 4.8 Hz bound on DQPSK at higher SNR. Kept open at P4 for those.

Found while fixing BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION (code reading, not measured). On a connected
link `CFOTracker::seedFromChirp` clamps any chirp more than 1 Hz (`kMaxSyncCFODriftHz`) from the clamp
reference (`limitConnectedCFODrift`, connected => clamp at any correlation); the step rule and the
MC-DPSK compact-frame re-demodulation at the frame's own chirp (`decodeMcDpskCompactFirstFrame`) act
only BEYOND the 4.8 Hz wideband phantom bound. MC-DPSK has no LTS stage, so a step of 1-4.8 Hz is
corrected only when three chirps at the trust correlation (>= 0.85) outvote the old value in the
session median (`clampReference`); on air chirps lock at 0.36-0.6 (INV-CFO-007), so they never vote.
Cost unknown: at 4 Hz the phase drifts 15-61 deg per symbol on the 512-2048-sample MC-DPSK symbols
(`multi_carrier_dpsk_config.hpp`), which matters for DQPSK, less for DBPSK and 16-FSK. Next: measure (GUI `--cfo-step 40:11.3` at -3..3 dB, MC-DPSK rungs); the OFDM fix's
principle would apply - a FAILED frame whose own chirp reading the clamp rejected is demodulated once
at that reading, and only a CRC pass moves the CFO.

### BUG-RIG-LOW-CARRIERS-OUTSIDE-SSB-FILTER (CLOSED 2026-12-06, measured) — P3 (re-rated 2026-12-06): the wideband OFDM band starts below a common radio's passband

**MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** AWGN 20 and 25 dB, 10 KB, seeds 31/42, with no filter, `--rx-filter 350-2950` and `--rx-filter 300-2700`: all 12 runs give 2880-2890 bps. The filter costs nothing, because the per-carrier MI rate selection prices the low carriers. CLOSED.


**UPDATE 2026-12-06 (triage):** P2 -> P3 (re-rated 2026-12-06: the measured loss at AWGN 10-15 / Good 15
dB is gone with per-carrier rate selection, 2026-12-04). Still open: the dense rungs at AWGN 20+ dB
behind a filter, a realistic default gate filter (`RX_FILTER=""`, `tools/gui_qso_scenario.sh:44`) and
the 2.3 kHz geometry (none exists: `BandwidthMode` is WIDE / NARROW, `include/ultra/types.hpp:205-220`;
the TNC maps BW2300 and BW2750 both to AUTO, `tnc_bridge.cpp:1022-1026`). NEEDS MEASUREMENT:
`tools/gui_qso_scenario.sh --channel awgn --snr-db S --file-kb 10 --cfo-hz 7.3 --seed N` with no filter,
`--rx-filter 350-2950` and `--rx-filter 300-2700`, at S = 20 and 25, seeds 31 and 42: settled if the
filtered runs are within the runs' spread of the unfiltered ones (2026-12-01: 2900 -> 2360 bps at AWGN
20).

_Filed as:_ BUG-RIG-LOW-CARRIERS-OUTSIDE-SSB-FILTER (open, 2026-12-01) — P2: the wideband OFDM band
starts below a common radio's passband

Measured on an FT-891 in DATA-U, 3000 Hz width: receive passband 350-2950 Hz (-3 dB; -6 dB at
~250 Hz, -10 dB at ~175 Hz). The wideband OFDM occupies 140.6-2906 Hz, so its lowest 4-5 carriers
arrive 5-15 dB down, and a radio's TX filter likely cuts them too: power spent where nothing passes
and carriers the code must correct. The default gate has no radio filter (`--rx-filter` exists, off).
Next: measure a radio's TX passband at a usable SNR, then move or trim the band; give the gate a
realistic default filter.
Measured cost (GUI gate 2026-12-01, `--rx-filter`, 10 KB, CFO 7.3 Hz, seed 31, single runs; 59
carriers = production, 51 carriers = a 328-2719 Hz prototype on the same grid):

| filter | AWGN 20 dB (59 / 51) | AWGN 10 dB (59 / 51) | ITU Good 15 dB (59 / 51) |
|---|---|---|---|
| none | 2900 / 2750 | 1770 / 1550 | 1150 / 1070 |
| 300-2700 (2.4 kHz) | 2360 / 2700 | 1350 / 1500 | 1190 / 1040 |
| 350-2950 (FT-891 3 kHz) | 2360 / 2700 | 1360 / 1600 | 1000 / 1150 |
| 400-2600 (2.2 kHz) | 1420 / 2110 | 1300 / 1230 | 930 / 1000 |

Behind a 2.4-3 kHz filter the 59-carrier band loses 19-24 % on a clean channel and the narrower band
gets 11-18 % of it back; with no filter the narrower band costs 5-12 %; fading (single runs, +-15 %)
does not resolve either way. Decision 2026-12-01 (operator): keep 59 carriers for now. Design for
later: two geometries, a 2.3 kHz one (~49 carriers, ~375-2672 Hz, inside a 2.4 kHz filter with
margin) as the default or picked by measuring the link's passband, and the current 2.75 kHz one when
both radios pass it; the TNC already receives the host's BW2300 / BW2750 commands.
**Update 2026-12-05 (per-carrier rate selection, INV-RATE-EVM-004):** since 2026-12-04 the rate selector
counts each carrier by what it carries, so a filter costs only the carriers' share, not a slower rung.
GUI races 2026-12-04, 8 KB, seed 42, 59 carriers, time (s) none / FT-891 shape (352-2953) / 300-2700:
AWGN 15 dB 52 / 51 / 51; AWGN 10 dB 62-65 / 64-66 / 66; ITU Good 15 dB 73-75 / 73 / 74 - within the
runs' spread. The loss above is gone at these SNRs; the dense rungs at AWGN 20+ dB are not re-measured.
Measuring the actual radios: `tools/radio_passband.py` and `docs/RADIO_BENCH_CHECKLIST.md`. Still open
for the high-SNR case and the two-geometry design.

### BUG-DESC-LOSS-UNPROVEN-HOLD (CLOSED 2026-12-06, measured) — P3: a lost descriptor at AWGN 3 dB costs ~80 s on a 4 KB file

**MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** AWGN 3 dB, 4 KB, seeds 150-159: 10/10 PASS, 108-125 s (median 110, max 1.14x; one run with 4 RTOs). Settled by its own rule (no run over 1.3x the median). CLOSED.


**UPDATE 2026-12-06 (triage):** NEEDS MEASUREMENT. The `geometry-unproven-hold` verdict still exists
(`connection_rate.cpp:568-582`), but since 520c634d (2026-12-05, INV-DESC-RUNG-PRIOR-001) a group whose
descriptor was lost is decoded at the commanded rung, which removed the same signature on Good 20 s42
(95 -> 56 s). GUI cases: `tools/gui_qso_scenario.sh --channel awgn --snr-db 3 --file-kb 4 --cfo-hz 7.3
--seed N`, seeds 150-159 (1 run in 10 was slow): settled if no run exceeds ~1.3x the median; if one
does, replay its `-rec` to see why the CW0 retry passes while the header CRC fails.

GUI gate, AWGN 3 dB, 4 KB, 7.3 Hz CFO: about 1 run in 10 takes ~245 s instead of ~155 s. One group's
BURST_HEADER descriptor fails its header CRC after "Robust CW0: RETRY OK", a false chirp lock is rejected
and the search re-anchors, a second ANCHORED-BURST BACKSTOP fires, and that group's rate verdict arrives
~14 s late as `geometry-unproven-hold`; the link then holds QPSK R1/2 with retransmissions. Seen on
main-derived builds with and without the 2026-11-29 cleanup (revert build seed 155). Not root-caused.
Next: replay one slow run's RX audio (`-rec`) and see why the known-bits retry passes CW0 but the header
CRC fails.

### BUG-MCDPSK-PEAK-CONTROL-NO-GAIN (CLOSED 2026-12-06, measured) — P3: the h = 0 clip may buy MC-DPSK data bursts nothing

**MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** AWGN 0 and 1 dB, 2 KB, seeds 42-44, peak control on vs `ULTRA_PEAK_CONTROL=0`: on, every run took 245-247 s with 0 RTOs (DQPSK R1/4, 70 bps); off, 419-444 s with 9 RTOs each (40 bps). Peak control gains ~1.7x on MC-DPSK. CLOSED (refuted). The tool result that raised it was on the average-level scale (BUG-TOOLS-PEAK-MODEL-UNDONE); on the
peak scale the same tool agrees: DBPSK data frames decode 18/20 at -6 dB clipped, 0/20 unclipped.


**UPDATE 2026-12-06 (triage):** NEEDS MEASUREMENT, premise partly changed. Since 2026-12-01 the chirp is
lifted to the rest of the burst's peak (`liftMcDpskChirpToBurstPeak`, `modem_engine.cpp:807-830`), so
the chirp no longer sets the burst peak; the clip reference is still the whole active span's mean
envelope (`peak_control.cpp:170-187`). The session's MC-DPSK data rungs are 16-FSK / 16-FSK-F (never
clipped, `modem_engine.cpp:648`) and DQPSK (clipped on `mcDpsk8x1024Curve`); `tools/lowsnr_floor`, the
source of the DBPSK numbers, does not lift the chirp (BUG-TOOLS-TX-CHAIN-NO-CHIRP-LIFT).
`ULTRA_PEAK_CONTROL` still exists (`peak_control.cpp:212-214`). GUI cases, both stations with and
without `ULTRA_PEAK_CONTROL=0` in their environment: `tools/gui_qso_scenario.sh --channel awgn --snr-db
S --file-kb 2 --cfo-hz 7.3 --seed N`, S = 0 and 1 (sessions that stay on MC-DPSK DQPSK; discard a run
that crosses to OFDM, the switch also turns OFDM peak control off), seeds 42-44.

`tools/lowsnr_floor` (production encoder/decoder, peak-limited TX at 0.5, AWGN, 7.3 Hz, 10 trials, 3-4
codeword DBPSK R1/4 data frames): with ModemEngine's h = 0 data clip (`applyPeakControl`, MC-DPSK branch)
the frame decodes 8/10 at the gate's -6 dB and 0/10 at -8; unclipped 10/10 and 3/10. The data-aided reading
is the same either way (-5.6 dB at -6), so the clip did not raise the payload's average power. Suspect: the
clip's level reference is the whole span's mean envelope, which the chirp (amplitude 0.5, constant) and the
in-phase training symbols dominate, and the burst's peak after the clip is the chirp's, so the payload gains
little while it takes the clip's distortion. Not verified on the GUI gate (the 2026-11-21 A/B measured OFDM;
MC-DPSK at 0 dB "transferred" without an A/B). Next: GUI A/B `ULTRA_PEAK_CONTROL=0` vs default at an AWGN
-4..-6 dB MC-DPSK session, and the clip's reference over the payload span only. 16-FSK bursts are not clipped.

### BUG-LISTENER-DATA-AIDED-OVERREAD (CLOSED 2026-12-06, measured) — P3 (re-rated 2026-12-06): the dual-listen listener's first MC-DPSK frame reads an absurd data-aided SNR

**MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** Good 20 dB with a 0 dB dip at 32-150 s, 20 KB, seeds 42/45/46/47: the listener's MC-DPSK readings are noise locks at data_aided -6.8..-7.2 dB, routed to the training estimate (one -2.6 dB routed data-aided). No absurd over-read, all PASS at 223-231 s. CLOSED (not reproduced).


**UPDATE 2026-12-06 (triage):** P2 -> P3 (re-rated 2026-12-06: mitigated - an up-crossing needs a
physical reading in the burst). The threaded-reconfiguration candidate is mostly ruled out: the
decoder's MC-DPSK config, data mode and waveform swaps are all deferred to the decode thread
(`streaming_decoder.cpp:955-990`, `:1151-1189`, `:1360-1376`). Left: a frame held in SYNC_FOUND across a
crossing demodulated with the new configuration, and the first-frame retries
(`decodeMcDpskCompactFirstFrame`, `streaming_mcdpsk_decode.cpp:453-549`, now every rung + chirp CFO +
combining). NEEDS MEASUREMENT: `tools/gui_qso_scenario.sh --channel good --snr-db 20 --snr-profile
0:20,30:20,32:0,150:0,152:20 --file-kb 20 --cfo-hz 7.3 --seed N`, seeds 42, 45, 46, 47; read the
listener's first MC-DPSK frame (`data_aided` vs `training`, rung, stage).

_Filed as:_ BUG-LISTENER-DATA-AIDED-OVERREAD (open, 2026-11-12; mitigated) — P2: the dual-listen
listener's first MC-DPSK frame reads an absurd data-aided SNR

GUI, ITU Good 2-minute 0 dB dip, follow on: the first MC-DPSK frame the receiver's dual-listen
listener decodes after the peer crosses down (mid-dip) reported `data_aided` 40.2 dB (seeds 42,
45, 47) and 18.4 dB (seed 46) while the same frame's training estimate read -4.9..+5.5 dB. Only the
listener, only that first frame (in 342 routed data-aided readings tonight, the other large gaps
are frames straddling the channel's return, which is physical). Not reproduced offline: `ultra prx`
on MC-DPSK v2 frames at 0/6/12 dB AWGN with 7.3 Hz reads 0.2/6.3/12.5 dB; a dual-listen receiver
(ModemEngine, compact frames, four OFDM frames heard first) reads its first MC-DPSK frame at
-0.2..+20.8 dB on AWGN 0/6/20 dB and -5.4..+0.3 dB on ITU Good 0-3 dB (16 seeds), and -4.2..-6.2 dB
on Good 0 dB with +7.3 Hz after twelve OFDM frames 20 dB louder (10 seeds) - no over-read in the
synchronous harness. Remaining difference: the GUI's threaded decode, where the crossing reconfigures
the receiver (crossConnectedWaveform) while the listener's thread may be inside that frame. Candidates not yet ruled
out: the compact first-frame constellation retry (`decodeMcDpskCompactFirstFrame` re-demodulates at
the other constellation with the same waveform), the listener's demodulator state after a minute of
false MC-DPSK syncs on OFDM bursts. Mitigated: an up-crossing needs a physical reading in the burst
(2026-11-12), and the crossing's pool clear usually drops the reading.

### BUG-LATENT-CLASS-SPACING (CLOSED 2026-12-06, measured) — P3 (re-rated 2026-12-06)

**MEASURED 2026-12-06 (GUI, main 4388e0b5, --cfo-hz 7.3; outputs /tmp/nm_*):** Moderate 20 dB, 21 KB, seeds 42-46: 2370/2160/2280/2230/2290 bps (mean 2266) at 8QAM R2/3. No crater sequence; group deliveries are mostly 5/5, with isolated 3/5 and 6/8. The 2304 bps reference was on the average-level TX model; this is the peak-limited TX (~1 dB harder). CLOSED.


**UPDATE 2026-12-06 (triage):** P2 -> P3 (re-rated 2026-12-06), NEEDS MEASUREMENT. `ULTRA_FAST`,
`ULTRA_LATENT_ANCHORS` (64ec7c9d, R19/R18) and `ULTRA_RATE_EVM` (015752ee) are deleted; their stack is
production. The model limit stands: one theta per rung, Good-calibrated, per geometry only
(`latent_rate_controller.hpp:179-197`, 500 Hz `:252-268`). But the latent pick is now the fallback: the
per-carrier MI selector (INV-RATE-EVM-004, thresholds fitted over AWGN, Good, Moderate and IF filter
together) climbs, vetoes dead rungs and demotes a hold a lower rung out-delivers
(`connection_rate.cpp:374-458`), which is the Moderate@20 8PSK hold described here. Moderate 8PSK R2/3
also no longer has its error floor (BUG-MODERATE-8PSK-COHERENT-FLOOR, fixed). GUI cases:
`tools/gui_qso_scenario.sh --channel moderate --snr-db 20 --file-kb 21 --cfo-hz 7.3 --seed N`, seeds
42-46: settled if no run shows a crater sequence (repeated 8PSK R2/3 groups at 70-74 % delivery) and the
mean is at or above the 2026-11-09 2304 bps.

_Filed as:_ BUG-LATENT-CLASS-SPACING (open, 2026-11-08; MITIGATED 2026-11-09 within `ULTRA_FAST`) — P2

**2026-11-09 status.** Within the `ULTRA_FAST` stack the Moderate deficit is gone: Moderate@20
2304 bps with turbo (arm D) vs 1668 default and 1572 for the measured anchors alone (GUI gate,
5 seeds), because turbo recovers the dense rungs' Moderate losses and chirp-less group starts no
longer charge an anchor per loss. The underlying model limit stands for the anchors used alone.
The principled exit is the EVM domain: per-frame EVM decode thresholds are the SAME on Good and
Moderate (`docs/EVM_RATE_SELECTION_2026_11_08.md`), so a selector in that domain
(`ULTRA_RATE_EVM`) needs no class-aware table and no classifier.

The latent controller has ONE operating point x with ONE theta per rung, calibrated on ITU Good.
That absorbs a common offset between channel classes, not a class-dependent SPACING — and the
spacing is class-dependent: relative to QPSK R1/2, 8PSK R2/3 sits +7.4 dB on Good but +9.5 on
Moderate, 16QAM R2/3 +10.5 vs +14.0, with 17-31 % error floors on Moderate
(`docs/LATENT_ANCHOR_MEASUREMENT_2026_11_08.md`). With the measured set
(`ULTRA_LATENT_ANCHORS=measured`) the controller holds 8PSK R2/3 on Moderate@20 at 70-74 %
delivery: GUI −5.8 % mean, 5 craters vs 0. Fix direction: per-class thetas (the measured
Moderate column) selected by the coherence discriminator, or a failure-cost term (resend /
anchor / crater) in the objective — the frame model calls 8PSK R2/3 vs QPSK R3/4 a near-tie on
Moderate that the GUI does not.

### BUG-TONEACK-EPOCH-UNPROTECTED (FIXED 2026-12-06; WIRE CHANGE) — was P3: the tone-burst era echo was the only payload field outside CRC coverage

**Proof (2026-12-06):**
- **TNC** `cancel,reconnect,abort` PASS. Full ctest 141/141.
- **GUI A/B (old 4388e0b5 vs new):** even on every case:
  - AWGN 3: 83 / 83 s.
  - Good 5, s42 / s43 / s45 / s46: 88 / 83, 67 / 65, 69 / 71, 99 / 99 s.
  - Good 5, the epoch-bump seed s44 (three runs): 91 / 171, 103 / 107, 126 / 114 s. The 171 s run decoded nothing between 113 and 163 s, so no ACK was sent; the ACK CRC was not involved.
  - AWGN 20, Good 10, 500 Hz Good 10, AWGN -5 and Good -3: identical.
- **Replay:** the three bundles whose recorded ACKs echo epoch 1-2 change, as predicted.

### BUG-DISCONNECT-GRACE-DEAF-TO-PING (FIXED 2026-12-06) — was P2: after a remote DISCONNECT the responder ignored every PING for the whole close grace

**GUI A/B (2026-12-06, --cfo-hz 7.3, 1-4 KB, ea23b77d vs 00ca6d58)** of the first-PING listen-before-talk on every connect.
- **Connect times:** identical on AWGN 20, Good 10, 500 Hz AWGN 10, AWGN -10, the 80m QRN bed at 3 dB (3 seeds) and -6 dB, and 500 Hz QRN 6 dB. ITU Good -3 connected faster, 68.6 -> 35.8 s.
- **TNC, seed 45:** reconnect connect2 21.8 s; bw_switch connect_wide 16.8 s.
- **Unrelated:** that run's 500 Hz first PING was missed by the spectral PING verdict, a separate regression (BUG-PING-NARROW-CALL-WINDOW-MISPLACED).

**FIXED 2026-12-06** (CTests `CloseGracePing`, `ConnectionAdaptive`, `UltraGuiOtaClient`; INV-CLOSE-GRACE-PING-001,
INV-PING-LBT-001). While a close grace runs, a third decoder runs the idle receiver beside the session's
control-only ones; a PING with proven payload absence ends the grace and is answered as by an idle
station, on its own bandwidth; a repeated DISCONNECT is still re-acknowledged. A call's first PING now
listens before it keys, as its retries did (the redial's first PING was keyed over the responder's
proactive ACK copy). TNC proof (AWGN 10 dB, seeds 42/43/44, base -> fix): reconnect connect2
38.1/44.2/42.2 -> 21.8/18.5/21.9 s (connect1 11.3), bw_switch connect_wide 86.0/89.5/86.0 ->
16.7/16.7/16.7 s (connect_500 18.1); cancel, abort, noanswer, simultaneous, not_listening PASS; replay
corpus identical. What remains of a redial is the first PING's carrier-sense hold behind the peer's last
ACK copy (CHANGELOG). The 500 Hz grace's length (71.8 s) is the closer's 500 Hz retry schedule, filed
as BUG-NARROW-CLOSE-TIMED-ON-DATA-RTO. GUI proof pending (the GUI runs the same StationCore code).

_Filed as:_ BUG-DISCONNECT-GRACE-DEAF-TO-PING (2026-12-06) — P2 (a mail client that connects once per
exchange pays it every time)

- Symptom (`tools/tnc_scenario.py`, AWGN 10 dB, seed 42): wideband `reconnect` connect1 11.3 s, connect2
  44.1 s - BRAVO in its grace (`Re-sending disconnect ACK (proactive 1/2, 21639ms grace remaining)` at
  20.6 s) did not answer ALPHA's PING at 23.7 s, and answered the retry at 53.3 s. 500 Hz `bw_switch`:
  a 69 166 ms grace after the 500 Hz session; ALPHA's wideband PINGs at 41, 63 and 89 s unanswered,
  BRAVO left the teardown at 108.2 s, answered at 112 s; connect_wide 85 s.
- Root cause: the grace keeps the modem in control-only receive on the session's waveform
  (`StationCore::onTeardown` / `onConnectionChanged` -> `setControlOnlyReceive`), where no decoder
  detects a PING (`preparePingWindow`, `streaming_ofdm_decode.cpp:784`: disconnected MC-DPSK only), and
  `Connection::onPongReceived` answers only while DISCONNECTED (`connection_handlers.cpp:41-55`). Second
  cause, found in the fix's own proof: `Connection::connect` keyed the first PING without listening
  (`connection_session.cpp:58-63`), over the responder's second proactive ACK copy.

### BUG-TONEACK-EPOCH-UNPROTECTED (FIXED 2026-12-06; GUI proof pending; WIRE CHANGE) — was P3: the tone-burst era echo was the only payload field outside CRC coverage

**FIXED 2026-12-06** (CTests `ToneBurstAckPayload`, `ConnectionAdaptive`, `Protocol`). (1) The epoch bits
40-41 are in the CRC message in both spans (`tone_burst_payload.cpp`, `payloadCrc`): appended as its two
highest bits, in the form whose term vanishes at epoch 0, so an epoch-0 ACK keeps its old CRC field and
only an ACK echoing era 1-3 changes on the wire - a wire break for those ACKs only (an older build
rejects them as CRC failures and vice versa). (2) A file cancel no longer resets the epoch inside a
connection: `Connection::clearFileTransferArqState` calls `SelectiveRepeatARQ::resetForNewTransfer`
(window restarts at seq 0; a TX era that used any seq is bumped, since the restart re-uses them for other
content; the RX era stays the peer's), and `reset()` (era 0) is left to session boundaries. GUI proof
pending: a session whose move epoch bumps (a rate switch with frames in flight) still ACKs at normal
rate, and a file cancelled mid-transfer then a second transfer completes.

_Filed as:_ BUG-TONEACK-EPOCH-UNPROTECTED (open, 2026-07-24) — P3: the tone-burst era echo is the only payload field outside CRC coverage


**UPDATE 2026-12-06 (triage):** unchanged: the epoch bits 40-41 are outside the 30-bit CRC
(`tone_burst_constants.hpp:293-298`, `:355-363`); the `ULTRA_RX_RATE_CMD` clause is stale (the rung
command is always covered); no `epoch_bump_sample_`; `SelectiveRepeatARQ::reset()` still zeroes
`tx_epoch_` (`selective_repeat_arq.cpp:2381-2385`) and `clearFileTransferArqState()` still calls it
mid-connection on a file cancel (`connection_data.cpp:1185-1189`).

_Filed as:_ BUG-TONEACK-EPOCH-UNPROTECTED: the tone-burst era echo is the only payload field outside CRC
coverage

- Status: **OPEN — found 2026-07-24 during the F181 root-cause (not yet observed in the wild).**
- `tone_burst_constants.hpp` CRC-12 covers payload bits 0-25 + 38-39 (+42-43 under
  `ULTRA_RX_RATE_CMD`); bits **40-41 (`move_epoch`) are NOT covered**. They sit in Hamming
  block 3, so a double-bit error mis-corrects and can rewrite the era echo onto the
  sender's current `tx_epoch_` **with a valid CRC** — a stale ACK then passes the era gate.
- Related: `SelectiveRepeatARQ::reset()` zeroes `tx_epoch_` and restarts seqs at 0 under a
  DEBUG-only log, and `Connection::clearFileTransferArqState()` calls it MID-CONNECTION —
  a silent wrap-equivalent of the documented mod-4 residual.
- **Cheap fixes (neither needs new wire bits):** widen the CRC message to cover bits 40-41
  (lockstep both ends); and/or add monotone sample-index ACK freshness — `ToneBurstAckMonitor`
  already tracks `total_samples_fed_` and per-detection sample positions, so recording
  `epoch_bump_sample_` at every bump/reset and ignoring ACKs detected before it gives a
  PHYSICAL ordering that cannot alias, dominating any modulo counter (~10 lines, zero wire cost).
- Not urgent while the salvage is OFF (a stale ACK then costs at most a duplicate resend).

### BUG-HALF-OPEN-FALLBACK-STALE-MFSK (FIXED 2026-12-06) — was P3: the half-open CONNECT fallback never tried a 16-FSK CONNECT retry

**Proof (2026-12-06):** CTests (StreamingMCDPSK half-open DBPSK + 16-FSK retry, ConnectionAdaptive single replay, DualListenEngine).
- **GUI A/B on the low-SNR handshakes (MC-DPSK -5 / Good -3):** identical (241 / 261 s).
- **Good 5, seeds 43-46 (two runs of s44):** even.

**FIXED 2026-12-06** (CTests `StreamingMCDPSK`, `ConnectionAdaptive`, `DualListenEngine`). The fallback
(`StreamingDecoder::tryDecodePendingHandshakeMCDPSKConnect`) now reads both handshake framings over its
span, as the MC-DPSK decoders do: the fixed DBPSK CONNECT, then the 16-FSK handshake frame, demodulated on
its own MC-DPSK waveform (`decodeMCDPSKFrame` / `decodeFixedConnectFrame` / `decodeHandshakeMfskFrame` take
the demodulating waveform; `waveform_` is OFDM there) at its own profile, with the span's lifetime-clock
position for the 16-FSK copy combining. Measured first: on a half-open wideband ModemEngine the MC-DPSK
dual-listen listener already decodes a 16-FSK retry (1 delivery before the fix), so with the fallback
reading it too one transmission can arrive twice, seconds apart. The connection therefore replays its
cached CONNECT_ACK once per peer transmission: a duplicate CONNECT within half a CONNECT retry interval of
the last replay is the same transmission (`handleConnect`, `connect_ack_replayed_at_ms_`). This also
covers a DBPSK CONNECT heard by both decoders, which already replayed twice. GUI proof pending: a
half-open responder (lost CONNECT_ACK) whose initiator retries on 16-FSK, e.g. a fading low-SNR connect
with the logs showing "Half-open CONNECT recovered" or the listener's CONNECT and a single
"re-sending cached CONNECT_ACK" per retry.

_Filed as:_ BUG-HALF-OPEN-FALLBACK-STALE-MFSK (open, 2026-12-01; found in review; restated 2026-12-06) — P3: the half-open CONNECT fallback never tries a 16-FSK CONNECT retry


**UPDATE 2026-12-06 (triage):** mechanism restated from the code: the fallback
(`streaming_decoder.cpp:661-737`, only when connected on OFDM_CHIRP) demodulates on a local
`mc_waveform`, and `decodeHandshakeMfskFrame` returns at once when `waveform_` is not an
`MCDPSKWaveform` (`streaming_mcdpsk_decode.cpp:1126-1128`), which in this OFDM decoder it never is. So
the M-FSK attempt does not read a stale frame: it never runs, and the fallback (DBPSK only,
`streaming_sync_acquisition.cpp:1283`) cannot read a 16-FSK CONNECT retry, i.e. any retry after the
first on a weak link. Next: run the M-FSK attempt on the fallback's own waveform, or confirm the
dual-listen listener covers half-open retries.

_Filed as:_ BUG-HALF-OPEN-FALLBACK-STALE-MFSK (open, 2026-12-01; found in review) — P3: the half-open
CONNECT fallback's M-FSK attempt reads the previous frame

The half-open fallback (`streaming_decoder.cpp` ~850) demodulates its candidate on a local
`mc_waveform` but `decodeMCDPSKFrame` runs the M-FSK attempt on the member `waveform_`, i.e. on the
last frame that waveform processed, not the candidate. Harmless for combining (the stale copy is the
same stream position as a held copy and is not stored again), but the fallback never tries its own
span as 16-FSK.

### BUG-STICKY-NARROWBAND-DETECTION (FIXED 2026-12-06) — was P2: one genuine narrowband chirp made every later PING this engine heard narrowband

**Proof (2026-12-06):** a new TNC scenario, `tools/tnc_scenario.py --scenario bw_switch` (AWGN 10, seed 42), places a 500 Hz call and then a wideband call to one long-running BRAVO.
- Before (4388e0b5): the sessions ran OFDM-NARROW then OFDM-NARROW, and the scenario FAILs.
- After (9f707ed5): OFDM-NARROW then OFDM-CHIRP, PASS.
- The second connect still took ~85 s; that is BUG-DISCONNECT-GRACE-DEAF-TO-PING, not this bug.

**FIXED 2026-12-06** (CTest `CallBandwidth`; a GUI / TNC race is still to run, see below). The bandwidth
is now the CALL's, decided by each chirp heard and ended with the call, in the shared code (ModemEngine,
StreamingDecoder, StationCore), so GUI and TNC alike:
- the decoder reads every accepted lock's own bandwidth, both ways (`acceptDetectedSync`,
  `streaming_sync_acquisition.cpp`), and an idle decoder whose waveform a 500 Hz call switched to the
  narrowband MC-DPSK profile searches the WIDEBAND chirp as its dual-listen
  (`tryOtherBandwidthDualListenSync` / `tryWidebandDualListenSync`) - it was deaf to wideband callers;
- a call ends (`ModemEngine::endCall`: StationCore at every DISCONNECTED, `setConnected(false)`, `reset()`,
  our own PING; the decoder's `endCallBandwidth` also runs on a connection reset and a session's end in
  `setMode`): detection back to WIDE, the idle waveform back to wideband (parked for the decode thread);
- control frames go narrowband when the OPERATOR asks (`setNarrowbandControl`: the 500 Hz selection,
  a forced OFDM_NARROW, the TNC's BW500) or the CALL is narrowband (the PING / PONG and handshake frames
  heard while not connected); the TNC's `on_ping_heard` no longer sets the operator's flag;
- StationCore sets the protocol's OFDM_NARROW override per PING / PONG, both ways, while idle or probing.
GUI / TNC proof to run: a 500 Hz session then a wideband session against one long-running station.

_Filed as:_ BUG-STICKY-NARROWBAND-DETECTION (open, 2026-11-23 as "Sticky narrowband idle receiver"; re-rated P3 -> P2 2026-12-06) — P2: one genuine narrowband chirp makes every later PING this engine hears narrowband


**UPDATE 2026-12-06 (triage):** the code makes the latch permanent, not "until its next reset" as first
filed. `StreamingDecoder::acceptDetectedSync` sets `detected_bandwidth_ = NARROW` on a narrowband lock
(`streaming_sync_acquisition.cpp:922`) and the only assignment back to WIDE is guarded by
`detected_bandwidth_ != NARROW` (`:931`); nothing else in `streaming_decoder.cpp` (not `reset()`, not
the disconnect path) touches it, and the decoder object lives as long as the engine
(`modem_engine.cpp:69`). Every later PING the station hears then runs `setNarrowbandControl(true)` on
the encoder (`modem_dual_listen.cpp:139-141`; TNC `tools/ultra_tnc.cpp:761`) and StationCore sets the
protocol's OFDM_NARROW override (`station_core.cpp:170-172`; the override itself is session-scoped,
`connection_session.cpp:1127`, but it is set again on each PING). The encoder's narrowband control is
cleared only by the operator's bandwidth / expert settings (`app.cpp:1130/1156/3634`). So after one real
500 Hz caller, this station answers every later caller with narrowband control frames and an OFDM_NARROW
override until restart. And when no session follows the narrowband PING, the idle decoder also keeps the
narrowband MC-DPSK waveform it switched to (`streaming_sync_acquisition.cpp:925`; `setMode` rebuilds it
only on a waveform-mode change): the state BUG-FALSE-NARROWBAND-LOCK found deaf to every later wideband
PONG after a false lock. Found by reading the code, not measured end to end. Fix direction: clear
`detected_bandwidth_` on `reset()` / disconnect (and let a wideband lock set WIDE), with a CTest that
feeds a narrowband PING, then a wideband PING, to one ModemEngine and expects a wideband PONG.

Original entry (2026-11-23, in the TNC host-facing gaps list): "a genuine narrowband PING that never
becomes a session leaves an idle receiver on the narrowband chirp until its next reset (false locks are
gated since BUG-FALSE-NARROWBAND-LOCK, real ones are not undone)."

### Triage 2026-12-06: entries moved here from Active Issues

The entries from here down to BUG-PING-CLASSIFIER-CRASH were open, misfiled or stale in Active
Issues until the 2026-12-06 triage. Each one starts with its verdict and the evidence (commit,
CHANGELOG entry, file:line at 1b899659): **FIXED** (the code now does the right thing) or
**OBSOLETE** (the code path, knob or mechanism it describes was deleted or replaced). The original
text is kept below each verdict as history; its file:line references and knob names are those of its
own date.

### BUG-REPLAY-BARE-DECODER (FIXED 2026-12-04) — was P1 (tooling): `ultra_replay` decoded nothing of a current session

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-04, e81adb89): the runner drives a
synchronous `ModemEngine` (docs/REPLAY_CORPUS.md); CTest `Replay`.

The runner drove a bare `StreamingDecoder` configured by hand from the journal. Replaying a gate
session (AWGN 20, a clean 2 KB transfer) it produced zero frames: the PING was not classified (no
bare-chirp PING reception), the CONNECT failed (the decoder's own MC-DPSK default, `level8()` at 512
samples per symbol, where the engine runs 1024: the fixed CONNECT sized at 46080 samples, not 92160), and every OFDM codeword failed (no
carrier-LDPC interleaver - PHY_MASK_V1 is protocol-negotiated) while burst groups were never observed
(no burst-group callback). `ultra prx` (one ModemEngine per rung via `joinConnectedSession`) also
decodes only the PING and CONNECT of that audio; its receivers never switch the carrier-LDPC
interleaver on (cause not isolated). Fixed: the runner drives a synchronous
`ModemEngine` and applies the station's protocol actions to it as StationCore does
(docs/REPLAY_CORPUS.md); the replay's decode counts now equal the live stations' on the corpus.

### BUG-POSITION-GATE-RING-VS-ABS (FIXED 2026-12-02) — was P0 at low SNR: a burst whose data start sat in a fade was lost outright after a session's first 50 s

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-02): `search_start_abs` is what the
WARM position gate compares (`streaming_sync_acquisition.cpp`, `streaming_decoder.hpp`); CTest
`SyncControllerPhase`.

`StreamingDecoder::searchForSync` passed `detectConnectedLightSync` the search window's RING position
(`search_start`), and `SyncController::acceptLightSyncCandidate`'s WARM position gate compared it
with `next_expected_frame_sample_`, an ABSOLUTE sample count. The two agree only until the 2.4 M
sample (50 s) ring first wraps: in ~600 gate logs the gate ("WARM position-gated: processing
predicted frame") never fired past absolute sample 2,228,119 (46 s). After that, a burst whose
descriptor decoded (`Burst descriptor RX: group=4`) but whose data-group light LTS read below the
correlation floor in a fade (`warm-sync: no LTS in narrow expected window`) was abandoned: no group,
no ACK, and the sender waited out its retransmission timeout (~16 s). Measured at ITU Good 5 dB (4
seeds x 2 builds): of 83 timed-out rounds, the receiver had seen the burst in 69 (83 %). Fixed by
passing `search_start_abs` (the parameter is renamed `search_start_abs` in the controller API);
CTest `SyncControllerPhase` pins the gate at a session's 500th second. Results in the CHANGELOG.

### TNC host-facing gaps found 2026-11-23 — the fixed items (moved from Active Issues 2026-12-06)

**Moved from Active Issues 2026-12-06 (triage): each item below is FIXED as its own text says; the fixes
were re-checked in the code at 1b899659** (e.g. `peer_cfo_known_`, `cpe_cfo.hpp`,
`PayloadType::OBJECT_RESUME`, `notePeerTurnCompletedElsewhere`, `connect_defer_ms_` /
`handshakeChannelBusy`). BUG-CONTROL-CFO-CERT-PRECISION's two residuals (group certification without the
CPE test; the 3-sigma confirm band) stand as written; the CFO certificate rules have since changed again
(127d0048, e44be0f0). BUG-FIRST-OFDM-FRAME-LTS-CFO is OBSOLETE: not reproduced since 2026-11-26 (6/6),
and the path it was seen on was deleted or rewritten (the Hilbert pre-corrector, whose `pre_corr=` log
it quotes, d062c858 R16; the LTS residual correction, 127d0048 and e44be0f0). The GUI Good 3 dB, 2 KB
ceiling item is FIXED on the gate side: 97e64340 (2026-11-26) budgets MC-DPSK near the class floor
(`tools/gui_qso_scenario.sh:211-219`).

- **BUG-HANDSHAKE-CFO-SEED-STALE** (P1, FIXED 2026-11-25, see CHANGELOG): every session's CFO seed was
  the frame BEFORE the one that completed the handshake. setConnected seeds the decoders from
  `peer_cfo_hz_` inside the delivery of the CONNECT / CONNECT_ACK, and the engine saved each frame's CFO
  only after delivering it: the responder seeded from the PING, the initiator from the PONG. TNC ITU
  Good 15 dB: a 0.71-correlation PING read 5.95 Hz on a 7.30 Hz link and became the session's
  reference. Fix: the CFO is saved before delivery, from LDPC-verified frames only. CTest
  DualListenEngine (fails without the fix: 0.00 Hz held while a 7.30 Hz CONNECT is delivered).
- **BUG-SESSION-CFO-SINGLE-CHIRP** (P1, FIXED 2026-11-25, see CHANGELOG): an uncertified session's CFO
  reference was ONE chirp reading, defended by the 1 Hz connected clamp against every later chirp. A
  dual-chirp reading carries a multipath phantom in ~1 of 3 Moderate handshakes (2.4 Hz) and a few % of
  Good ones (1.3 Hz); the LTS significance test cannot see 1.3 Hz on a 2-symbol fading LTS, and every
  0/N group restored the phantom (INV-CFO-006). Same session as above: three 7.30 Hz anchors at corr
  0.88-0.98 rejected, no OFDM group decoded for 250 s. Fix: until a decoded group certifies the CFO, the
  clamp's reference is the median of the session's last 5 trusted chirps (corr >= 0.85).
  CTest StreamingSignalPolicy (phantom outvoted / clamped / weak lock ignored / certificate wins).
- **BUG-PEER-CFO-ZERO-SENTINEL** (P1, FIXED 2026-11-25, see CHANGELOG): a peer measured at |CFO| <= 0.01
  Hz was treated as never measured (`std::abs(peer_cfo_hz_) > 0.01f` at both seeding sites), so neither
  decoder got a session reference. Well-calibrated rigs sit within a fraction of a hertz of each other:
  this is the common case on air, hidden because every gate since 2026-11-08 runs at a 7.3 Hz dial. The
  dual-listen OFDM decoder then adopted one light-LTS sync's own CFO reading (corr 0.59 on fading, read
  1.9 Hz) and a control frame certified it (next entry). TNC ITU Good, dial 0 Hz, seeds 501-524: a
  wrong certificate (|CFO| 0.7-2.1 Hz) in 5/24 sessions at 15 dB (median 196 s vs 127 s) and 4/24 at
  8 dB, including 3 of the 5 failures; 0/48 with the CFO forced to the truth. Fix: an explicit
  `peer_cfo_known_` flag. CTest DualListenEngine (fails without the fix).
- **BUG-CONTROL-CFO-CERT-PRECISION** (P1, FIXED 2026-11-25, see CHANGELOG): a decoded connected OFDM
  control frame certified the CFO it was demodulated with, and a certified prior is never LTS-corrected.
  With the per-symbol pilot CFO tracker disabled that CFO is the prior itself, and CPE correction lets
  one R1/4 codeword decode ~2 Hz off. Seen (dial 0 Hz, ITU Good 15 dB seed 501): a 1.90 Hz prior
  certified while the frame's structure sync measured -1.89 Hz and its LTS -2.15 Hz; held for 83 frames.
  Fix: `src/ofdm/cpe_cfo.hpp` measures the frame's CFO from its common-phase trajectory (pilots vs the
  LTS snapshot, least-squares slope and its standard error); a significant reading corrects the
  certified value, and the frame certifies only when sigma_cpe <= max(sigma_LTS, 1 mHz) and the value
  is confirmed (applied, or the reading inside 3 sigma). Remaining:
  group certification (`applyBurstDecodeOutcome`) still certifies the tracked value without it (no
  wrong group certificate seen in 96 A/B sessions); and the confirm band is 3 sigma wide, so a reading
  just inside it confirms a prior up to ~3 sigma_cpe off (TNC Good 15 dB seed 506: CPE -0.71 +- 0.24 Hz,
  the 1.05 Hz prior of a 0 Hz link certified; 1 of 48 sessions). CTest LtsCfoUpdate §5.
  A/B REJECTED 2026-11-26: a certifying frame always applying its reading (closes the 3-sigma band)
  gave 5/24 wrong certificates at 8 dB vs 0 (readings with ~0.6 Hz sigma), paired time 0.86/0.84 vs
  0.87/0.84: no gain. The principled next step is an inverse-variance combination of prior and
  reading, which needs the prior's sigma in CFOTracker. Patch kept in `git stash` ("fix5 rejected").
- **BUG-OBJECT-REGRID-RESTARTS** (P1, FIXED 2026-11-26, see CHANGELOG): every waveform crossing /
  geometry change re-sent an in-flight text or binary object from byte 0 ("Re-queued 1 message object(s)
  for re-fragmentation"), and the move-epoch change made the receiver drop its partial prefix. At ITU
  Good 8 dB the link crosses every 30-40 s; a 900-byte TNC block (18 MC-DPSK fragments, ~15 s per 3)
  restarted at each crossing and never completed: the "323/1223 B" stall, 11 of 120 sessions in the
  2026-11-25 CFO A/B (TNC seed 504: ALPHA's BUFFER back to 900 at 180 s and 333 s). Files never had it
  (FILE_DATA carries offsets). Fix: PayloadType::OBJECT_RESUME {0x06, type, id, offset24} - the sender
  resumes from the fragments ARQ retired in order (`acked_fragment_count_`), the receiver keeps the
  prefix across the epoch change (`rx_resume_stash_`) and stitches at the offset; a resume without its
  prefix is discarded, never delivered. Wire change. CTest ConnectionAdaptive
  `test_binary_geometry_regrid_resumes_from_confirmed_prefix`.
- **BUG-FRAGMENT-ROUTED-AS-FILE** (P1, FIXED 2026-11-26, see CHANGELOG): `handleDataPayload` offered EVERY
  fragment to the file layer, so a middle fragment of a text/binary object whose first byte read 0x01-0x03
  was taken as FILE_START/DATA/BLOCK (staged as a pre-start chunk) and cut out of the object: the block
  was delivered short. ~1.2 % per fragment of random binary (~19 % of an 18-fragment block); ASCII never
  hits it. Fix: inside an object's reassembly (no file receiving) a fragment is content. The same CTest
  fails with the guard disabled.
- **BUG-LISTENER-GATE-HOLDS-MCDPSK-ACK** (P1, FIXED 2026-11-26, see CHANGELOG): in an MC-DPSK
  session every end-of-turn tone ACK was held up to its ~5.5 s deferral budget ("Tone ACK deferred up to
  5475 ms (group_complete=1 recent_rx=1 cca_busy=0 air_samples=238810)"). The dual-listen chirp hint
  hands each MC-DPSK burst's dual-chirp lock to the OFDM listener (`noteExternalChirpAnchor`), whose
  accepted full anchor arms a PROVISIONAL air gate (`armProvisionalBurstAirGate`: the longest OFDM turn
  after an anchor); only an OFDM decode clears it, and the engine's air-end is the max over both
  decoders. TNC ITU Good 8 dB seed 511: one-frame DQPSK rounds of 14.8 s (4.0 s burst, 2.2 s decode,
  ~5.5 s hold, 1.7 s ACK), 52 B per round; the 900 B block missed its 240 s step deadline (the second
  "323/1223 B" mechanism, after BUG-OBJECT-REGRID-RESTARTS). Fix: a frame that completes the peer's
  physical turn on one decoder drops the other decoder's provisional gate
  (`StreamingDecoder::notePeerTurnCompletedElsewhere`, called from `modem_dual_listen.cpp`; the
  backstop that gate's anchor armed is disarmed on the decode thread). An exact (descriptor/marker)
  air end is left alone. Half-duplex: a peer whose turn ended sends nothing until it hears the ACK or
  its timeout. CTest StreamingMcDpsk (listener pair: 202368 samples held at the turn's end, 0 after).
- **BUG-OFDM-PROBE-PUNISHES-MCDPSK-RUNG** (P1, FIXED 2026-11-25; throughput-neutral, see CHANGELOG): every failed
  up-crossing probe also reset the MC-DPSK rung ladder. With OFDM commanded, BRAVO's MC-DPSK decoder
  locks the peer's OFDM burst chirp (the same position the dual-listen OFDM decoder locks), fails to
  decode it at any constellation and reports an MC-DPSK frame lost at an unknown rung;
  `noteRxMcDpskFrameLost(-1)` counted it against the commanded rung - a DQPSK probe dropped back to
  16-FSK-F and the next probe's wait doubled (2 -> 4 -> 8 clean bursts). TNC ITU Good 8 dB seed 425
  short: 16-FSK-F for 400 s, five failed probes, 323/1223 B in 240 s. Fix: while this end has an
  up-crossing commanded (`rx_command_.upCommanded()`), an unattributed loss is no rung evidence.
  CTest WaveformFollow `test_ofdm_probe_does_not_punish_mcdpsk_rung` (fails without the fix).
- **BUG-FIRST-OFDM-FRAME-LTS-CFO** (P1, intermittent, pre-existing): on the first OFDM frame after the
  MC-DPSK handshake the LTS residual "corrects" the handshake's accurate dual-chirp CFO by ~1.2-1.3 Hz
  (AWGN 10 dB, true 7.3 Hz: 7.30 -> 8.64 in one run, 7.30 -> 6.11 in another, both logged
  `pre_corr=0.00 + residual=...` on a frame-structure-acquired anchor). At 6.11 Hz the QPSK R1/2 frame
  failed 0/8 twice, the sender's follow crossed to MC-DPSK and the session never confirmed (TNC
  `cancel` scenario). Not explained yet: a 2-symbol LTS should resolve far better than 1 Hz at 10 dB;
  suspect the structure anchor's timing (ramp_late) biasing the residual. Repro: tnc_scenario
  `cancel`, AWGN 10, seed 42 (intermittent).
  NOT REPRODUCED 2026-11-26 on 2f5d8174 (after the ff29f397 session-CFO fixes, incl. the stale
  handshake seed): `cancel` AWGN 10 seeds 42-47, 6/6 PASS, all 12 stations certified exactly +-7.30 Hz
  on their first OFDM frame (structure-sync readings of up to 1.5 Hz did not reach it). Reopen on recurrence.
- **BUG-SIMULTANEOUS-CALL-FADING** (P2, FIXED 2026-11-25, 95af57fa): the PING listen-before-talk fix (BUG-SIMULTANEOUS-PING-
  LOCKSTEP) does not cover every collision. TNC simultaneous, ITU Good 8 dB seed 402 (sweep 9): after
  aligning the two log clocks the rounds started 0.01, 0.73, 2.14, 0.2 and 0.07 s apart - two inside
  any carrier-sense latency, and the 0.73 / 0.2 s ones not held because BRAVO's CCA read rms 0.12
  against a 0.24 busy threshold during the faded PING. In the 2.14 s round (no overlap) BRAVO's chirp
  detector found only a broken pair (gap 15873 vs 28800, CFO -646 Hz, rejected): the start of
  ALPHA's PING fell in BRAVO's own transmit blanking. Needs: a CCA threshold derived from the noise
  statistics for a chirp's in-band power on fading, and either a longer randomized retry span or an
  explicit tie-break (e.g. callsign-ordered slots) once two PINGs collide.
  Second shape (sweep 15, Moderate 16 dB seed 414): after the first retries both stations HEARD each
  other's PING (the same chirp as a PONG) within 4.5 s and both sent a full CONNECT, which collided.
  Correction after reading the logs: the tie-break exists (handleConnect: the lower callsign keeps its
  attempt, the higher accepts), but neither CONNECT was ever decoded - the two 3.5-5 s MC-DPSK
  CONNECTs started 1-4 s apart on all ten retries and overlapped every time (half-duplex). 2026-11-25:
  CONNECT retries now listen before talking like PING retries (`connect_defer_ms_`, bounded by one
  retry interval); the deferring station hears the other's CONNECT and the tie-break settles it.
  CTest ConnectionAdaptive `test_connect_retry_listens_before_talking` (fails with the hold disabled).
  And the deeper cause, found the same night: the retries' carrier sense never heard the peer at all.
  `ModemEngine::channelBusyForTx` is energy CCA and OFDM-only (the peer sits at the noise floor on
  MC-DPSK), so during PROBING/CONNECTING it always read idle - the PING listen-before-talk of
  BUG-SIMULTANEOUS-PING-LOCKSTEP only ever waited for this station's own transmitter. The handshake
  retries now also treat a chirp the decoder locked within one CONNECT airtime as busy
  (`Connection::handshakeChannelBusy`, `setRxActivityQuery` -> `ModemEngine::rxSignalActive`, the F129
  level-independent decoder evidence). CTest `test_connect_retry_hears_the_peer_through_the_decoder`.
  TNC simultaneous: 20/20 across Moderate 16, Good 8, AWGN 3, Good 15 x seeds 402/414/416/503/504.
- **GUI ITU Good 3 dB, 2 KB: over the gate's 218 s ceiling** (P3, pre-existing): seeds 43-45, 2026-11-24,
  this morning's commit 4a6a7434 0/3 PASS, the overnight tree 1/3 (214 s). Either the gate's ceiling for
  that cell is too tight or the link is slower there than the floor table suggests; judge on many seeds.

### BUG-TNC-STATION-DRIFT (FIXED 2026-12-02) — was P1: ultra_tnc ran its own drifted copy of the GUI's station wiring

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-02, INV-STATION-CORE-001): both front
ends run `StationCore` (`gui/modem/station_core`).

Found while fixing BUG-TNC-PHY-MASK-NOT-WIRED, by reading ultra_tnc's protocol <-> modem wiring
line by line against the GUI's (app.cpp), which the gates measure. Besides the PHY mask, the TNC:
(1) never called `setBareChirpExpected`, so the decoder's noise-relative chirp-lock PING
classification stayed armed (its default) while CONNECTING and while waiting for the CONNECT after its
own PONG - a deeply faded CONNECT_ACK or CONNECT could be read as a PING and answered with a PONG
(the #27 half-open the GUI gates off); (2) kept a private OFDM config built from its startup data mode
(DQPSK) and pushed it to the encoder and primary decoder at connect, before the negotiated mode
arrived, then reset the modem after the disconnect (clearing the one-shot latch that sends the close
on the session's waveform); (3) deferred a tone ACK by its own rule (energy-busy counted only for an
incomplete group; the GUI defers on busy always); (4) did not restrict receive to control frames
during DISCONNECTING (only in the teardown phase); (5) fed the chirp correlation to the protocol as a
SYNC_QUALITY SNR on every PING; (6) never applied the protocol's connect waveform (harmless: the only
value it carries is MC-DPSK, the modem's default - the 16-FSK CONNECT retry is chosen elsewhere, and
the old TNC sent it: measured at AWGN -8 dB, old and new TNC connect identically, 37.7 s, on the
16-FSK retry). Each copy agreed with itself, so TNC<->TNC tests passed. Fixed by moving the GUI's wiring into `ultra::gui::StationCore` (`gui/modem/station_core`),
which both front ends now run (INV-STATION-CORE-001); the TNC keeps only its audio path, TCP host
and console. See the CHANGELOG entry of the same date for the measurements.

### BUG-TNC-PHY-MASK-NOT-WIRED (FIXED 2026-12-02) — was P1: a GUI and a TNC never decoded each other's OFDM data frames

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-02): the PHY_MASK_V1 callback lives in
the shared `wireModemToProtocol`; CTest `UltraGuiOtaClient` guards it.

Found with the new GUI<->TNC harness (`tools/gui_tnc_scenario.py`, AWGN 10 dB): the GUI's chat
messages reached the TNC 30-40 s apart instead of ~5 s, and the TNC logged every OFDM data frame from
the GUI as `Decode failed (cw_ok=0, cw_fail=4)` at an OFDM SNR of 6 dB - while GUI<->GUI and
TNC<->TNC sessions decoded the same frames at once. Every session fell back to MC-DPSK after two silent
OFDM rounds. Instrumented: the TNC's OFDM decoder had the right session addresses, rate, geometry and
2592 soft bits, and its turbo decoder ran 16 iterations without converging (a coding failure, not a
CRC one); the GUI failed the TNC's OFDM frames the same way. Root cause: when CONNECT_ACK negotiates
PHY_MASK_V1 (every session between current builds), the carrier-LDPC interleaver must be switched on
at both ends - it reorders every multi-codeword OFDM data frame's bits on the air (1-CW control frames
keep the legacy order, so TURNOVER/DISCONNECT always got through). Only the GUI's app.cpp registered
`setPhyMaskV1NegotiatedCallback`; ultra_tnc never did. Fixed by moving the callback into the shared
`wireModemToProtocol` (GUI and TNC bind identically; neither registers its own - guarded in CTest
`UltraGuiOtaClient`). After: the same GUI->TNC run delivers 3 messages at 9, 13 and 15 s after
connect (was 30, 70 and 78 s), the TNC's reply in 9 s (was 34 s), every OFDM decode OK, no fallback.
Wire note: a fixed TNC and an older TNC now disagree on OFDM data the same way (update both). The
infrastructure map called this interleaver "default-off, likely removal candidate" - wrong, corrected.
Side finding: the TNC also builds its OFDM config at connect from its startup data mode (DQPSK) before
the negotiated mode arrives (its main decoder's OFDM config stays DQPSK; harmless today because the
dual-listen listener decodes OFDM with the session's own config), see ultra_tnc.cpp setConnected.

### BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST (FIXED 2026-12-02, INV-MCDPSK-FRAME-001) — was P2: when a compact burst's FIRST frame fails, the burst's other frames are never demodulated

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-02, INV-MCDPSK-FRAME-001), as its
heading says.

A connected receiver starts the fixed-position burst continuation (INV-MCDPSK-FRAME-001) only after a
DECODED first frame (`deliverMcDpskCompactFirstFrame`; a failed first frame falls through to the v2 path,
whose `can_continue_mc_dpsk` needs `result.success`). A failure in the MIDDLE of a burst continues; a
failure at its START loses every frame after it, which neither decode alone nor reach the combiner
(INV-MCDPSK-DATA-COMBINE-001). GUI ITU Good -8 dB seed 12 (2026-12-02, combining A/B, both arms):
a 16-FSK-F burst whose first frame faded at 394 s (`CW0 decode failed`, `M-FSK handshake decode failed
too`) left the whole window lost until the timeout resend at 446 s. Bursts are one frame at 16-FSK
(window 1, AWGN -13 dB), so this costs most at the 16-FSK-F / DQPSK rungs (windows 2-3) on fading.
Fixed: a lost compact first frame (no rung, no v2 decode, a frame's energy, its own span under 0 dB
in-band) continues the burst at the session rung's fixed positions on the primary decoder; until a slot
decodes, the search would resume just past its training. Two traps found on the way: the last pass over
a lost first frame is the fixed-CONNECT attempt at the handshake's DBPSK profile (frame positions must
come from the saved session rung), and a strong foreign frame (an OFDM frame's dual chirp on the
MC-DPSK primary) must not open a continuation (StreamingMCDPSK DISCONNECT-behind-OFDM cases). Also
fixed: a lost first frame reached the rate controller twice (once per pass; idempotent there, but wrong).

### BUG-CFO-STEP-NEVER-FOLLOWED (FIXED 2026-12-01, INV-CFO-007) — was P1: a link whose frequency moved was never followed; every later frame was demodulated at the old CFO

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01, INV-CFO-007); extended 2026-12-05
by e44be0f0 (a CFO step is proven by the CRC of the frame that failed).

The chirp drift clamp latched the first established CFO: any later reading more than 1 Hz away was
replaced by it whenever the chirp's correlation was below kChirpTrustCorr (0.85) or the receiver was
connected, and only 0.85-correlation chirps vote in the session median. On air chirps lock at
0.36-0.6, so the first CFO was final. Found on air (20m, 2026-12-01): a web SDR's GPS clock
correction moved the link from +73 to -18 Hz mid-test (true CFO measured against the transmitted
16-FSK waveform: -18.0 Hz, score 60x the median); 30 consecutive chirps read -13.7 +- 0.2 Hz at
corr ~0.5, each was clamped to +73.2, and the 16-FSK / 16-FSK-F data decoded only once the recording
was cut after the step. Fixed: beyond the chirp's multipath phantom bound (4.8 Hz wideband) a
reading is a false peak or a real change - idle receivers take it, connected ones take it when the
next reading agrees (a CFO step: new session reference, certificate dropped), and a connected
MC-DPSK first frame that fails at the held CFO is re-demodulated at its own chirp's reading (a CRC
pass proves the step). The full 20m recording now decodes 16-FSK 2/2, 16-FSK-F 2/2 and OFDM QPSK
R1/4 at Bonaire (was 0 data frames). GUI gate (`--cfo-step`, new): AWGN 0 dB +73 -> -18 Hz during
the handshake: main never connected (FAIL), fixed PASS 222 s; AWGN 15 dB OFDM +7.3 -> -20 Hz
mid-transfer: main 481 s / 140 bps, fixed 113 s / 740 bps.

### BUG-CFO-ACQUISITION-50HZ (FIXED 2026-12-01, INV-CFO-008) — was P2: a link more than 50 Hz off never connected

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01, INV-CFO-008):
`sync/cfo_acquisition.hpp` sets the +-100 Hz / +-50 Hz range for every acquisition stage; still in code.

`streaming_frame_policy::kPingMaxChirpCfoHz` (50 Hz) rejects a PING whose dual chirp implies a larger
offset, and the tone ACK's no-prior search spans the same +-50 Hz (`kToneAckCfoAcquisitionHalfWidthHz`),
while the chirp detector itself accepts +-100 Hz (`MAX_REASONABLE_CFO_HZ`). On air (20m, 2026-12-01) a
web SDR heard us at +73 Hz (a 5.2 ppm receiver clock); rigs without a TCXO are specified at +-4-10
ppm, i.e. 57-140 Hz between two of them at 14 MHz and twice that on 10 m. GUI gate AWGN 0 dB at
+73 Hz: BRAVO logged `PING check PATH2 ... chirp_cfo=73.00 Hz (max=50 Hz)` for all 5 PINGs and never
answered (main and the INV-CFO-007 build alike). The range should follow the hardware (the radios'
reference tolerance x carrier frequency) and the false-alarm cost of a wider window (a false chirp
lock's CFO is spread over the detector's search span, so the window's width scales the false-PING
rate), with every acquisition stage (PING, tone ACK, MC-DPSK/OFDM data) on one constant.
Fixed: `sync/cfo_acquisition.hpp`, +-100 Hz wideband / +-50 Hz narrowband from the active chirp, for
the chirp sanity bound, the PING signature, the tone ACK's no-prior search and the MC-DPSK training
clamp. GUI AWGN 0 dB at -90 Hz: main FAIL, fixed PASS 153 s; `ack_noise_h0` at +-100 Hz: no
CRC-passing noise decode at z >= 1.9 in 30 armed hours.

### BUG-MCDPSK-CHIRP-UNDER-PEAK (FIXED 2026-12-01, INV-MCDPSK-CHIRP-PEAK-001) — was P1: every PING, PONG and CONNECT was acquired 4-6 dB later than the transmitter allowed

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01):
`ModemEngine::liftMcDpskChirpToBurstPeak` still in the TX chain.

On a peak-limited transmitter, an MC-DPSK burst's dual chirp rode 6.0 dB under a PING's peak and
3.7-4.0 dB under a DBPSK CONNECT's: the chirp is generated at 0.5 while the training symbols sum
every carrier in phase (peak 1.0). Found on air (a Caribbean station, FT-891 50 W): web SDR receivers at
950-3600 km detected the chirps at a true -11..-6 dB but never the frames; lab PING floor -12 dB
PEP-SNR. Fixed: the transmit chain lifts the chirp to the peak of the rest of the burst after the TX
filter and the clip (`ModemEngine::liftMcDpskChirpToBurstPeak`). PING floor now -18 dB (5/6).

### BUG-HANDSHAKE-RETRIES-NOT-COMBINED (FIXED 2026-12-01, INV-HANDSHAKE-COMBINE-001) — was P2: bit-identical 16-FSK handshake retries were decoded one at a time

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01, INV-HANDSHAKE-COMBINE-001): still
in code (CTest `MfskJointCombining`).

Up to nine 16-FSK CONNECT retries per attempt (and every CONNECT_ACK replay) carry the same bits, but
each was decoded alone (floor -11 dB). Fixed: the receiver demodulates the failed copies jointly
(-13 / -15 / -16 dB with 2 / 4 / 6-8 copies) and recognizes a retry of an already-decoded frame by
its PARITY tones, so a responder replays its CONNECT_ACK on every later copy. (A first version
compared all 162 tones and would have taken a call-back or a new caller's CONNECT for the old
frame: different frames between the same stations share 49-78 of them; caught in review.)

### BUG-PONG-ON-FAILED-CONNECT (FIXED 2026-12-01) — was P2: a weak CONNECT that failed to decode was answered with a PONG

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01): the M-FSK signature test
(`handshake_mfsk::signatureZ`) still gates the PING verdict; since 2026-12-05 the verdict is the
spectral window test (INV-PING-SPECTRAL-001).

The PING verdict reads a chirp with nothing decodable after it as a PING, so a responder PONGed every
failed CONNECT retry, and a caller could PONG a faded CONNECT_ACK. The GUI's guard (a 20 s window
after its PONG, `app.cpp` `setBareChirpExpected`) covered one retry interval at most (retries come
every 20-30 s) and the TNC never set it at all. Fixed in the decoder for every front end, for
16-FSK frames (the CONNECT retries and their CONNECT_ACKs, i.e. every handshake frame on a weak
link): a failed frame that carries the M-FSK handshake signature (`handshake_mfsk::signatureZ` >= 6,
~1e-6 on noise) is a handshake frame, not a PING. Below that (a real frame at -16 dB reads >= 6 three
times in four), and for a failed DBPSK frame (an attempt's first CONNECT), the PONG still goes out as
before.

### BUG-GATE-READS-OPERATOR-SETTINGS (FIXED 2026-12-01) — was P1 (test fidelity): `gui_qso_scenario.sh` stations read the operator's own GUI settings

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01): the gate runs each station with
its own empty `HOME` (`$OUT/gui_home`, `tools/gui_qso_scenario.sh`).

The simulated stations read `$HOME/.config/ultra/settings.ini`, so an operator's TX drive of 0.25
(set for a real radio) made every gate run 6 dB weaker than its `--snr-db` (calibrated on the 0.5
default); a run at "-13 dB" was really ~-18. Found when the gate's 16-FSK copies read the lab's -16..-20
dB signature. Fixed: the script runs both stations with their own empty `HOME` (`$OUT/gui_home`).
Gate numbers taken on 2026-12-01 between ~16:00 and ~19:30 UTC before this fix are 6 dB off.

### BUG-SIM-NO-IMPULSIVE-NOISE (FIXED 2026-12-01) — was P3: real band noise is impulsive, the simulator's was Gaussian only

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01, INV-RX-BLANKER-001):
`--noise-bed-wav` and the receive blanker (`src/dsp/impulse_blanker.hpp`) still in code.

20m in the Caribbean (FT-891, AGC off, 5 min): kurtosis 3.24, samples beyond 6 sigma 4000x the Gaussian
rate, ~10 beyond 10 sigma in 5 min. Every LLR assumes Gaussian noise, so an impulse makes confident
wrong bits. Fixed: the gate runs on recorded noise (`gui_qso_scenario.sh --channel real_hf_loop
--noise-bed-wav FILE`) and the receiver blanks impulses (INV-RX-BLANKER-001): 80m QRN 0 dB 269 -> 168 s,
8 dB +5 %, power line and Gaussian neutral. The medium crashes under the blanker's threshold remain;
see BUG-SNR-BLIND-TO-CRASHES.

### BUG-MFSK-HANDSHAKE-ATTEMPT-STALE-SPAN (FIXED 2026-12-01) — was P2: a responder already in a 16-FSK session could not re-read a CONNECT retry

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-01):
`MCDPSKWaveform::mfskSoftBitsOfLastFrame` keeps every frame's samples and reads only the handshake span.

Two defects in the M-FSK handshake attempt (`MCDPSKWaveform::mfskSoftBitsOfLastFrame`, since the M-FSK
handshake frame landed, 2224ed1e): (1) the waveform kept a frame's samples only when it was NOT
configured for M-FSK, so once a session ran at the 16-FSK rung (a half-open responder after its
CONNECT_ACK) the attempt re-read a stale earlier frame; (2) it demodulated the whole span the decoder
had waited for, a 16-FSK R1/4 session frame being 3x a handshake frame, so the observation held 486
symbols of frame plus noise. A duplicate CONNECT was never recognized there and the CONNECT_ACK never
replayed: GUI gate AWGN -15 dB, the responder recognized one retry and missed the next five, the
caller failed after 10 attempts with two ACK copies held. Fixed: the samples are kept for every
frame and the attempt reads only training + reference + the handshake frame's 162 symbols.

### BUG-GUI-AUDIO-OPEN-NO-ENDPOINT-STALL (FIXED 2026-11-30) — was P1: GUI froze ~16 s at startup with no recording device

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-30): `audio_device_policy.hpp` still
gates the default open; CTest `AudioDevicePolicy`.

With no active recording endpoint, SDL 2.32 WASAPI blocks 8.0 s in `SDL_OpenAudioDevice(NULL, capture)`
before failing; the GUI made that call twice from the render loop (INV-GUI-LOOP-001) and came up
OFFLINE. Fixed: `AudioEngine` skips a default open when SDL counts zero endpoints
(`audio_device_policy.hpp`), and the GUI starts RX by itself when a device is connected. Not covered: a
device unplugged between the count and the open still pays the 8 s once. CTest `AudioDevicePolicy`.

### BUG-HAMLIB-TELEMETRY-OPEN-FLOOD (FIXED 2026-11-30) — was P3: per-frame telemetry start flooded the Hamlib queue

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-30): CTest `HamlibRigDriver`.

The GUI calls `startTelemetry()` every frame until the rig opens; each call queued an `Open`, overflowing
the 4-deep queue during the first `rig_open` and, on a rig that cannot open, retrying `rig_open`
back-to-back past the worker's backoff. Fixed: a running worker makes `startTelemetry()` a no-op.
CTest `HamlibRigDriver` (fails without the fix).

### BUG-VOX-REPLY-IN-HANG (FIXED 2026-11-30, INV-TX-RELEASE-001) — was P1: VOX-keyed radios could not hold a session

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-30, INV-TX-RELEASE-001).

Answers started ~150 ms after the peer's audio, inside a VOX radio's VOX delay (it stays keyed and
deaf). GUI file transfer failed at 500 ms VOX, and lost 22 % at 200 ms; TNC message exchanges failed.
The VOX key-up delay also clipped the start of short light-preamble frames. Fixed: the release is
announced in CONNECT / CONNECT_ACK and every transmission waits it out; a VOX station puts settling
symbols in its lead-in. Untested on real VOX radios: the simulator's 30 ms attack is an assumption.

### BUG-WIN-BUNDLE-NO-ZLIB (FIXED 2026-11-30) — was P1: Windows ultra_gui/ultra_tnc did not start on a clean machine (GitHub #39)

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-30):
`packaging/check_windows_imports.py` runs in the bundle script.

The 0.6.3 to 0.6.4.2 Windows zips have no `libz.dll`, which both programs import through gRPC. vcpkg's
zlib 1.4 renamed its DLL, and the bundle script listed `z.dll` and skipped missing files. Fixed: the script
copies `libz.dll` too, and `packaging/check_windows_imports.py` fails the package on any unresolved import.

### BUG-TURN-REQUEST-RETRY-WINDOW-RTO (FIXED 2026-11-30) — was P2: a lost TURN_REQUEST after a bulk waited 45 s for its retry

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-30): `hasPerFrameCountTimeouts` /
`robustControlRoundTripMs` (`connection_session.cpp`).

`Connection::turnRequestRetransmitMs` took the max with `arq_.ackTimeoutForFrameCount(1)`, added for
MC-DPSK (whose ARQ has a per-frame-count timeout table). Wideband OFDM installs no table, so the
"one-frame" timeout was the whole window's: 24.4 s at window 8, 44.8 s at window 16 after a bulk. A
lost TURN_REQUEST cost 61.6 s for a 30-byte reply (TNC `bulk_then_short`, ITU Good 15 dB, seed 10293).
Fixed: the term applies only where the timeout is per-frame-count (`hasPerFrameCountTimeouts`) or off
wideband OFDM. Shortening the interval exposed a second defect the long one hid: a retry on the
robust waveform (MC-DPSK, 4.9 s on the air, answered on MC-DPSK) was retried every 8.4 s, over every
TURNOVER, and the turn never changed (same seed: FAIL at 240 s, 43 tokens keyed). The retry after a
robust request now waits `robustControlRoundTripMs` (~22 s for 16-FSK-F). CTest
`test_turn_request_retry_intervals` (WaveformFollow) fails with that pricing off.

### BUG-SHORT-FRAME-FADE-LOSS (FIXED 2026-11-30, INV-LONE-RATE-001) — was P3: a lone short-message frame is lost ~10 % of the time at ITU Good 15 dB

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-30, INV-LONE-RATE-001), as its own last
paragraph says.

TNC `bulk_then_short`, ITU Good 15 dB, 7.3 Hz, 20 seeds x 2 builds: the first (and only) DATA frame of
a short message fails in 9 of 80 turns, all 8 codewords, and each loss costs the ~8.7 s ARQ timeout
plus a resend (a 10 s message becomes 20-30 s). The frame rides the session rung the bulk left behind
(QPSK R2/3 or R3/4; LTS in-band 6-10 dB on the failures), and it is 8 codewords for a 41-byte message
(~85 % padding), so a more robust code for a lone frame would cost little airtime. Not yet changed:
the rung is shared with the burst path and the frame length with the compact layout. (A first reading
blamed the shortened post-TURNOVER hold; the loss rate is the same with the 1.4 s hold, 5/40 vs 4/40.)
Light turn tokens build (2026-11-30, 20 seeds): 5 of 40 turns, the same. Example (seed 53813): the
receiver acquires the frame (structure rho 0.73), LTS in-band 12.8 dB in a dip, EVM 7.7 dB, all 8 QPSK
R3/4 codewords fail. Those 8 codewords hold 486 bytes at R3/4 and 162 at R1/4: the message fits at
R1/4 in the same airtime with ~9 dB more margin (EVM threshold ~-1 vs ~8 dB). Proposed: a lone frame
whose payload fits a lower rate in the session's frame length is sent at the lowest rate that fits;
the descriptor already declares mod/rate/cw per group (`BurstHeaderInfo`, the receiver decodes from
the declared parameters). To settle first: the receiver's descriptor mode-switch path
(`tryDescriptorModeSwitch`) must not read such a frame as a session rate change, and the rate
controller must not score it.

Fixed: a lone frame is coded at the lowest rate on the session's pilot grid that holds it, and the
receiver tries those rates (CHANGELOG 2026-11-30). 20 seeds: turns over 15 s 5/40 -> 1/40. The one left
was at QPSK R1/2, the floor of its grid.

### BUG-HARNESS-BURST-CHUNK-STALE (open, 2026-11-12) — P3, measurement tooling: `measure_ack_fer --config burst_chunk` recovers nothing

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-29, dbad9617): the harness defaulted to
the cross-frame burst interleave, under which no PHYSICAL_BURST_END tail was stamped and the decoder
abandoned the unproven group; dbad9617 deleted the interleave paths. Re-checked 2026-12-06 on this
build: `measure_ack_fer --config burst_chunk --seed 7 --group 8 --n 4`, AWGN 25 dB QPSK R1/2 32/32
frames (was 0/32), AWGN 20 dB 8PSK R2/3 and 16QAM R2/3 32/32. The knobs it names (`ULTRA_FAST`,
`ULTRA_BURST_ACQ`, `ULTRA_DATA_FEC`) were deleted 2026-12-04.

`burst_chunk` builds a marked group of frames with no burst descriptor and no CRC physical tail.
The decoder abandons such a group by design ("Unproven burst marker abandoned (declared span
contained no CRC physical tail): 8 process-valid slice(s)"), so every chunk reads 0 frames
recovered: 25 dB AWGN QPSK R1/2, 4 chunks x 8 frames, 0/32 with the default stack, with
`ULTRA_FAST=0`, with `ULTRA_BURST_ACQ=chirp` and with `ULTRA_DATA_FEC=ldpc` alike. Burst-level
FER cannot be measured offline until the tool sends bursts through the production path
(descriptor + frames + tail as `ModemEngine::transmitBurst` makes them; the tools rule: run the
modem as the GUI does).
**2026-12-05: no longer reproduces** (re-check before closing): `burst_chunk` recovers 48/48 at Good
20 dB, 8PSK R2/3 cw12, seed 7, 6 bursts of 8, with the default light head and with
`ULTRA_MEASURE_BURST_FULL_ANCHOR=1` (the tool now compares against the PHYSICAL_BURST_END-stamped
wire copy, `preparePhysicalBurstFrames`); BUG-DESC-LOST-MEMBERS-AT-OLD-RUNG used it (`--rx-mod`).

### BUG-HANDSHAKE-DBPSK-AT-HIGH-SNR (open, 2026-11-12) — P3, efficiency: CONNECT and CONNECT_ACK always go at DBPSK R1/4

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-04, 619753b9, INV-HANDSHAKE-FAST-001),
by a different route than proposed: when the PONG reads >= 6 dB the initiator's first CONNECT is one
R1/2 codeword on DBPSK (half the symbols, `modem_engine.cpp:696-700`), CONNECT_ACK / NAK mirror it
(`peer_handshake_fast_`, `:359-363`), and every unconnected receiver tries the one-codeword span
(`peekMcDpskFirstCodeword`, `decodeFastHandshakeStage`, `streaming_ofdm_decode.cpp:2261-2290,
2518-2521`). Connect 14.4 -> 11.0 s wideband (CHANGELOG 2026-12-04 "fast first CONNECT"); CTest
`FastHandshake`.

GUI AWGN 20 dB, seed 44: the modem's handshake takes 14.4 s from the PING (7.03 s) to the decoded
CONNECT_ACK (21.41 s): PING and PONG 1.39 s each, CONNECT and CONNECT_ACK 4.85 s each (DBPSK R1/4,
2 codewords, sized for the -6 dB floor), turnarounds and decode latency the rest. The PONG has
already measured the link (21 dB here). DQPSK would halve the data part of both connect frames
(3456 -> 1728 ms each; the 1392 ms chirp preamble + training stays): ~3.5 s per connection, a
quarter of the handshake, wherever the PONG reading clears the DBPSK -> DQPSK step
(6.02 dB, the margin test's own number) plus its uncertainty. Needs: the initiator picks the
CONNECT constellation from the PONG's SNR, the responder its CONNECT_ACK's from the CONNECT's, and
an unconnected receiver re-demodulates a failed fixed CONNECT at the other constellation (today
`retryMcDpskFirstFrameConstellation` runs only when connected). The handshake is the one path
nothing works without: behind a knob, with the handshake CTests and a GUI sweep from -6 to 25 dB.

### BUG-TAIL-DEMOTE-VIA-MODE-CHANGE (FIXED 2026-11-12, tryDescriptorModeSwitch counts the re-queued bytes) — was P3: at a file's tail the receiver's demote goes through MODE_CHANGE and retries into the trough

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-12), as its own text says
(`WaveformFollow` `test_tail_demote_commits_by_descriptor`).

`tryDescriptorModeSwitch` refuses when the file's unsent bytes fit in one chunk or every chunk is
already in flight (`remaining_bytes <= chunk_bytes`); the receiver authority's DOWN command then
falls back to `requestModeChange`. GUI, ITU Good 40 s QSB, seeds 45/46, both follow arms at HEAD:
at 142.4 s, as the second trough began, "RX-AUTHORITY obey 16QAM R2/3 -> 8PSK R2/3 via MODE_CHANGE",
then three 10 s retries into the trough (only those runs had MODE_CHANGE retries at all; the escapes
no longer fire). The exchange cannot land in a trough and is answered at the first retry after the
channel returns (a few seconds lost per trough). Direction: let a demote regrid the in-flight frames
by descriptor at the tail as well (the move-epoch abort already re-queues them), or hold the
command while the round draws no ACK.

**Cause and fix (2026-11-12).** `transferred_bytes` is the chunking offset, not the acknowledged
one, so at the tail (all chunks out) the switch saw 0 bytes left and refused before its >= 2-frame
check. GUI QSB seed 44 on the burst-tail build lost 43 s to it (8PSK -> QPSK demote at 237.8 s,
answered at 280.7 s after four retries into a trough; 285-296 s vs 221-225 s on earlier builds where
the tail missed the trough). The check now counts the unchunked bytes plus the in-flight bytes the
commit's move-epoch regrid re-queues. Test: `WaveformFollow` `test_tail_demote_commits_by_descriptor`
(a MODE_CHANGE without the fix).

### BUG-CHIRP-SEARCH-SEGV (open, 2026-11-11; P1 -> P2 2026-11-12 after a 132-run soak) — decode-thread SIGSEGV in the chirp search

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-11, 92ad9435): the two crash reports
this entry cites (`ultra_gui-2026-11-11-084958.ips`, `-105718.ips`) were root-caused the same day as
BUG-MCDPSK-CONFIG-SWAP-SIGSEGV (Fixed Bugs): the DECODER's `setMCDPSKConfig` replaced `waveform_` under
`MCDPSKWaveform::detectSync`, so "two distinct objects" was wrong. Today `setMCDPSKConfig` stores a
pending config applied on the decode thread (`streaming_decoder.cpp:1151-1155`, `:565`), `setMode`
retires the old waveform (`:974-976`, 79fe2874) and `setDataMode` is deferred (`:1360-1376`); `initFFT`
keeps its atomic flag; 132-run soak with no crash (2026-11-12). c96d8084 (2026-12-05) deleted only the
demodulator's unused internal chirp search. Residual of the same pattern: `setOFDMConfig` still assigns
`waveform_` inline (`streaming_decoder.cpp:1209-1221`), reachable only on a non-connected OFDM decoder
(it returns early in MC-DPSK mode); the safe hardening is to retire the old waveform there as `setMode`
does. The Pi 5 soak named below was never run.
**Residual closed 2026-12-06:** `setOFDMConfig` now builds the new waveform, then parks the replaced one
in `retired_waveforms_` for the decode thread to free (setMode's deferred reclamation, 79fe2874) instead
of destroying it under a running search. CTest `StreamingConfig`
(`test_ofdm_config_retires_the_replaced_waveform`: the replaced waveform is parked and alive after the
swap - failed before - and a decode thread searches while the main thread reconfigures 150 times).

Two GUI crashes (ips 2026-11-11 08:49 and 10:57, a single-decoder build): the decode thread in
`ChirpSync::detectChirpTemplateFFT` (MC-DPSK `detectSync`) faulted at address 0 while the main thread
built a new MC-DPSK waveform for the encoder (MC-DPSK rate fallback -> `ModemEngine::setMCDPSKConfig`).
The two objects are distinct; the shared path is not identified. Hardened: `initFFT`'s
double-checked flag is now an acquire/release atomic (a plain bool let ARM see it before the template
data, which reads a null vector at address 0 exactly). 2026-11-12: a ThreadSanitizer sweep of the
engine (BUG-DECODER-THREAD-RACES) fixed the frame interleaver's lazily built static tables - two
threads resizing the same vectors corrupt the heap, which can fault anywhere later, the chirp search
included - and five other cross-thread races; the stress test is now race-free. No recurrence in the
follow matrix since; keep open until a soak shows none.

**Soak 2026-11-12:** 132 GUI scenario runs (264 `ultra_gui` processes, ITU Good dips/QSB, AWGN 20/25,
Good 20; follow on and off) since the last crash report (21:09, the constellation race, fixed in
94d0fa4): no crash. Downgraded to P2 (likely one of the races fixed above: the `initFFT` flag or the interleaver tables); close after the
rig soak (Pi 5, real audio: different thread timing and ARM memory ordering).

### BUG-CONNECT-PICK-LOW-SNR-FADING (OBSOLETE 2026-12-06; opened 2026-11-10) — was P2: OFDM picked at Good@4-6 from a "selection SNR" 6-9 dB above the measured CONNECT

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE** (premise superseded by measurement). The Good
OFDM floor this entry judged against (8 dB) is gone: the 2026-12-02 crossover campaign (forced OFDM vs
forced MC-DPSK, GUI, 54 runs) measured OFDM ahead of MC-DPSK on ITU Good from below 2 dB (4 dB 421 / 593
s, 6 dB 362 / 335 s) and set the floors on the selection SNR itself (`kOFDMEntryFloorGoodMeasuredDb`
2.0, `waveform_selection.hpp:67`; derivation in CHANGELOG 2026-12-02 "OFDM entry floors re-measured"),
so the selection's offset from the CONNECT reading is part of the calibration. Entering OFDM at Good 4-6
dB is now the measured choice. The follow side of the same zone stays open as
BUG-FOLLOW-UPCROSS-FADING-COINFLIP and BUG-FOLLOW-ENTRY-TWO-SCALES.

_Filed as:_ BUG-CONNECT-PICK-LOW-SNR-FADING (open, 2026-11-10) — P2: OFDM picked at Good@4-6 from a
"selection SNR" 6-9 dB above the measured CONNECT

**What.** On the GUI gate at ITU Good 4-6 dB the responder's entry pick selected OFDM QPSK
R1/4-R1/2 while the CONNECT's own data-aided SNR read 0.1-3.6 dB: `Adaptive ladder selected
OFDM_CHIRP (SNR=2.0 sel=8.1 (mcdpsk_in_band), ...)`, `SNR=0.1 sel=9.9`, `SNR=-0.9 sel=8.1`
(old and new builds alike). OFDM then runs at an effective SNR near or below its floor and the
transfer is a coin flip: passes at 150-640 bps, or stalls (BUG-CFO-REVOKE-TO-ZERO when the first
descriptor is lost). `sel` is `connectSelectionSnrDb` (connection_policy.hpp, fade basis and
physical-SNR terms); which term lifts it this far is not yet analysed.

**Next.** Log the terms of `connectSelectionSnrDb` at the pick and compare with the OFDM SNR the
data then actually sees, across Good 4-10 dB seeds.

**Update 2026-11-11.** Two terms lift it. With no physical SNR measurement the fade basis stood
uncapped, up to +11 dB (fixed: BUG-CONNECT-BOOST-NO-EVIDENCE). With one, the cap allows up to
physical mean + 2 dB: `SNR=2.0 sel=8.1` is a 6.1 dB physical mean plus that margin, enough for the
Good OFDM floor (8) at a dial of 4-6 dB. That second case remains open; the margin is on the
optimistic side of the physical measurement.

**Update 2026-11-12.** Same lift on the MC-DPSK side: ITU Good 0 dB seed 47, `SNR=1.9 sel=7.2` picked
MC-DPSK Robust (DQPSK, 4 codewords) for a 0 dB channel; with its CONNECT_ACK lost it exposed
BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK (fixed), which turned a bad pick into a failed connection.
The same selection SNR drives follow up-crossings: ITU Good +5 dB seed 46 (2 KB), "sel 8.5 dB;
reading 2.9, physical 6.5 dB x3 -> COMMAND OFDM" crossed a 5 dB session up to OFDM (Good floor 8),
which failed and crossed back (331 s vs 136 s for the arm that held the crossing); seed 44 entered
OFDM at `SNR=4.0 sel=8.3` and, before BUG-LISTENER-WAITS-FOR-CONFIRMATION was fixed, died. The
physical estimate read ~1.5 dB over the dial here and the cap adds 2 dB: the selection is an upper
bound where the decision wants a lower one. Changing it moves every OFDM entry and crossing - for
review, with a Good 4-10 dB sweep.

### BUG-NARROW-NO-PEAK-CONTROL (FIXED 2026-12-02, default on) — P2: narrowband OFDM data keyed down at ~12 dB PAPR

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-02; unconditional since 2026-12-04 when
`ULTRA_NARROW_PEAK_CONTROL` was deleted, 015752ee).

`ModemEngine::applyPeakControl` returns unless the waveform is `OFDM_CHIRP` ("narrowband keeps its
linear TX (its curve is not measured)"), so every OFDM_NARROW data burst reaches a peak-limited
transmitter at its raw crest: 11.8 (8PSK R2/3) - 12.7 dB (QPSK R3/4) PAPR (`measure_ack_fer
--waveform narrow --geometry production --tx-peak 0.5`, `MEASURE_PRINT_FRAME_LEN=1`). The production
peak control with the narrowband band edges brings it to 7.1 / 7.7 dB (`--peak-control`): ~4.5 dB of
average power at the same PEP, about two narrowband rungs. Not enabled yet: the wideband headroom curve
(`wideband5PassCurve`, 59 carriers) is not the 21-carrier one. First measurement at a 0.5 peak, AWGN
10 dB, 30 frames: linear, every 8PSK R2/3 and 16QAM R3/4 frame failed to sync; clipped, 29/30 and
25/30 decoded. GUI A/B (11 cases, adaptation on both arms): +14 % total (AWGN 6 dB +56 %, Good 10
+60 %, Moderate 15 +42 %, Moderate 20 +26 %, Good 20 +17 %, none lower than 10 bps): ON by default,
`ULTRA_NARROW_PEAK_CONTROL=0` off. Every narrowband threshold
(`kNarrowCoherentLadder`) was measured on `measure_ack_fer`'s average-level channel, which never
saw the 12 dB crest: until 2026-12-02 `SimulatedChannel` re-leveled every burst to the reference
average even under `--tx-peak` (now off under it).

### BUG-NARROW-SINGLETON-RESEND-UNANSWERED (FIXED 2026-12-03, moved 2026-12-06) — was P1 on 500 Hz: a lone resend after a lost ACK went unanswered for a minute

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-03): every lone 500 Hz data frame
leaves padded to a two-frame group (`Connection::appendSilentSingletonDescriptorPad`,
`connection_arq.cpp:1130-1167`, the narrow case `:1153-1155`, on the flush `:1329` and RTO `:1600`
paths; `silentSingletonCarriesDescriptor`, `connection_policy_arq.hpp:550-560`). CTests
`ConnectionPolicy`, `ConnectionAdaptive` `test_silent_singleton_resend_carries_descriptor`. GUI: the
shipped-defaults 500 Hz A/B (docs/NARROWBAND_500HZ_2026_12_02.md §7d) padded 7 lone rounds on Moderate
20 with no stall or FAIL. Stale in the text: "no structure acquisition on 500 Hz" (500 Hz groups go
chirp-less with structure acquisition since 2026-12-03).

_Filed as:_ BUG-NARROW-SINGLETON-RESEND-UNANSWERED (fixed in source 2026-12-03, GUI re-check pending) —
P1 on 500 Hz: a lone resend after a lost ACK went unanswered for a minute

GUI 2026-12-03, 500 Hz (2 x 8-codeword frames), ITU Good 15 seed 43, fixed rung: 150 bps where the same
configuration ran 400. Two stalls of 60 and 77 s, each after a one-frame burst: the receiver decoded the
frame and sent its tone ACK, the sender's monitor missed that ACK (a fade), and the sender resent the frame
alone three times on its 17.5 s timeout. Each resend (full chirp + LTS, no descriptor) reached a WARM
receiver, which locked on its LTS as a light group-start marker, accumulated for a second member and
abandoned the "burst" (`Unproven burst marker abandoned ... no descriptor/CRC tail; no group callback/
synchronous ACK emitted`): no ACK, so no recovery until a resend happened to sync differently. With
two frames per burst the window is blocked by one hole twice as often, so lone resends are common.

The same run's climb-only arm (Moderate 15, 150 bps against 290): one frame resent alone after a NACK and
then on five timeouts, 70 s - so a FIRST lone frame fails too: the 500 Hz receiver is WARM after nearly
every group (it waits for the next group's light LTS; no structure acquisition on 500 Hz).

Fix: (1) the wideband rule that a one-frame round after a silent round carries a descriptor
(`silentSingletonCarriesDescriptor`, BUG-LATENT-CRATER-ONE-RUNG: padded to two frames with the
addressed-away pad frame) covers every OFDM burst transport, and on a link with no down-crossing
(500 Hz) the bottom rung too; (2) on 500 Hz EVERY lone data frame is padded
(`appendSilentSingletonDescriptorPad`), so the receiver takes it through the descriptor path. Cost: one
pad frame per lone round (~1 round in 8 at 15 % FER). Better use of that slot, later: a second copy of
the frame (time diversity on a flat fade) instead of the pad.

### BUG-SWITCH-SINGLETON-NO-DESCRIPTOR (FIXED 2026-12-03, moved 2026-12-06) — was P1: a rung switch riding a one-frame burst deadlocked the transfer

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-03): `rung_switch_unconfirmed_` set at
`commitLocalModeSwitch` (`connection_rate.cpp:2040-2041`), cleared on ACK progress for a post-switch
burst (`:1337-1340`); `unconfirmedRungSingletonCarriesDescriptor` (`connection_policy_arq.hpp:568-572`)
applied in the pad function on both paths; CTest `ConnectionPolicy`. Every 500 Hz climb in the
2026-12-03 GUI A/Bs ran with it, no deadlock. `ULTRA_NARROW_RATE_ADAPT` (deleted 015752ee) and "the
window's four frames" (now two 8-codeword frames per burst) are stale.

_Filed as:_ BUG-SWITCH-SINGLETON-NO-DESCRIPTOR (fixed in source 2026-12-03, GUI re-check pending) — P1:
a rung switch riding a one-frame burst deadlocked the transfer

GUI 2026-12-03, 500 Hz (`ULTRA_NARROW_RATE_ADAPT=1`), ITU Good 15 dB seed 46: the receiver commanded
16QAM R2/3 -> 8PSK R2/3 in an ACK that acknowledged three of the window's four frames. The sender
committed the switch (`tryDescriptorModeSwitch`: the file still held many frames), but the selective-
repeat window [base, base+4) held only the lost base frame, and 16QAM R2/3 and 8PSK R2/3 carry the same
R2/3 payload, so no regrid re-queued anything: the next burst was ONE frame. A one-frame burst carries
no BURST_HEADER (`encodeBurstLight`), so the switch was never announced; the receiver decoded the lone
8PSK frame at 16QAM R2/3, failed, and every resend was again that one frame - nothing delivered for
14 minutes (FAIL at the 900 s limit). The commit guard counted the file's remaining bytes, not the next
burst's frames.

Fix: after `commitLocalModeSwitch` the rung is UNCONFIRMED until an ACK with progress answers a burst
sent after the commit (its frames were on the new rung, so the peer decoded them there,
`Connection::noteArqRoundOutcome`); until then a one-frame data burst is padded to two with the
addressed-away pad frame, so the descriptor rides it
(`connection_policy::unconfirmedRungSingletonCarriesDescriptor`, applied in
`appendSilentSingletonDescriptorPad` on both the flush and the RTO paths). Every OFDM burst transport;
on wideband a cross-modulation switch usually regrids, which re-queues frames, so the singleton is
rarer there. CTest `ConnectionPolicy`.

### BUG-NARROW-ROBUST-DOPPLER-STILL-EVM (FIXED in source 2026-12-04, per-frame Doppler estimate) — P3: on a still 500 Hz channel the robust 1 Hz Doppler prior costs dense frames ~1.5 dB of EVM

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-04); unconditional since 015752ee
deleted `ULTRA_WIENER_DOPPLER_EST`.

The robust Wiener prior (1 Hz / 2 ms, BUG-WIENER-PRIOR-TOO-NARROW) is right for fading at both
bandwidths, but a 500 Hz carrier's pilots are 373 ms apart, where a 1 Hz Jakes prior calls them nearly
uncorrelated (J0(2.34) = 0.04): a still channel loses its time averaging. GUI 500 Hz AWGN 20 dB: 32QAM
frame EVMs 16.6-17.8 dB against 17.3-19.4 with the old 0.5 Hz / 1 ms prior; 64QAM R2/3 was never
certified (790 -> 710 bps on 8 KB). Decoding itself is unchanged (measure_ack_fer AWGN 20 64QAM R2/3
96/100 under every prior). The 500 Hz grid gives no per-frame LTS selectivity reading, and the Doppler
coherence verdict (the confident-Good override) does not run on 500 Hz.
Tried and reverted: a per-frame Doppler prior from the frame's |H| motion (0.1 Hz when within a 1 dB
dip) - |H| is blind to a residual-CFO phase rotation, and wideband AWGN 17 dB 16QAM R3/4 fell from 89 to
63 decoded frames of 100. Measured split (500 Hz Moderate 22 dB 16QAM R3/4, decoded of 100): 0.1 Hz /
1 ms 26, 0.5 / 1 ms 78, 1.0 / 1 ms 77, 0.5 / 2 ms 87, 1.0 / 2 ms 92.
**Fixed** as that: each frame's effective Doppler from the real part of its pilots' complex lag-1
correlation, inverted through Jakes, x2, within [0.1, 1] Hz (`ULTRA_WIENER_DOPPLER_EST`, default on).
GUI 500 Hz AWGN 20 710 -> 800 bps (64QAM R2/3 again); decoding unchanged at every measured point.

### BUG-WIENER-PRIOR-TOO-NARROW (FIXED in source 2026-12-03) — P1 on fading: the channel estimator's frequency prior was narrower than the ITU channels it was meant for

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-03), as its text says; CTest
`OFDMWienerInterpolator`.

**Symptom.** Wideband ITU Poor 15 dB decoded 46 of 100 QPSK R1/2 frames (measure_ack_fer); GUI Poor
15 dB ran 390-460 bps with 4-16 ACK timeouts; 500 Hz Moderate 22 dB 16QAM R3/4 lost 22 % of frames.

**Cause.** The Wiener interpolator's correlation model is a uniform delay profile (frequency
correlation sinc(pi df T)) and Jakes Doppler. Its default was T = 1 ms, 0.5 Hz ("Moderate-HF"), and a
confident Good Doppler verdict switched it to 0.1 Hz / 0.5 ms. The ITU-R F.1487 channels are TWO equal
paths tau apart, whose frequency correlation is cos(pi df tau): equal curvature at df = 0 needs a
uniform profile ~sqrt(3) tau wide. So 1 ms under-models ITU Moderate (tau 1 ms) and badly ITU Poor (tau
2 ms), and 0.5 ms under-models ITU Good (tau 0.5 ms; two-path MSE 0.020 against 0.008 at 1 ms). A prior
narrower than the channel smooths across a channel that moves - a bias no averaging recovers.

**Fix.** Robust default 2 ms / 1 Hz (ITU Poor, the harshest supported channel; also the wideband CP);
per frame, when the LTS frequency-selectivity reading shows no Moderate/Poor ripple (FLAT_OR_GOOD /
GOOD), 1 ms; the confident-Good override 0.1 Hz / 1 ms. measure_ack_fer (100 frames a point, old ->
new): wideband Poor 15 QPSK R1/2 46 -> 88, Moderate 18 16QAM R2/3 25 -> 41, Good 14 QPSK R3/4 72 -> 74,
AWGN 17 16QAM R3/4 85 -> 89; 500 Hz Moderate 22 16QAM R3/4 78 -> 92 (no LTS selectivity reading on 500 Hz:
robust 2 ms). CTest `WienerInterpolator` (two-path MSE), `EVMSnrCalibration` (AWGN 16QAM 20 dB -1.9 dB).

### BUG-NARROW-HANDSHAKE-AIRTIME-MODEL (FIXED in source 2026-12-03) — P2 on 500 Hz: the handshake timers priced a narrowband CONNECT as a wideband one

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-03), as its text says.

**Found** reading the handshake path for a shorter CONNECT. `Connection::connectControlFrameAirtimeMs`
(the base of the initiator's CONNECT_ACK wait and retry interval, 4 x airtime; the listen-before-talk
window; the responder's fail-safe) built the CONNECT from `config_.mc_dpsk_num_carriers` = 8 and the
wideband 1.2 s chirp preamble: ~5.05 s. Nothing ever set the narrowband profile into the protocol
(`ProtocolEngine::setMCDPSKConfig` has no caller). A 500 Hz CONNECT is 4 carriers and a 2.2 s preamble:
446592 samples = 9.3 s (GUI log). The CONNECT_ACK wait (>= 20.2 s plus jitter) ended ~0.8 s after a
prompt ACK arrived (CONNECT -> CONNECT_ACK measured 19.4 s): any listen-before-talk deferral at the
responder would have keyed the initiator's retry over the incoming ACK. 0 of 72 500 Hz GUI runs hit a
retry (the jitter covered the margin on quiet simulated channels).

**Fix.** A narrowband session (forced `OFDM_NARROW`, or `narrowband_override_` from a heard narrowband
chirp) prices the narrowband preset: `kNarrowMCDPSKControlCarriers` 4, `kNarrowMCDPSKControlSamplesPerSymbol`
1024, `kNarrowMCDPSKDualChirpPreambleMs` 2200 (test-pinned to `mc_dpsk_presets::narrowband()`);
`mcDpskBurstAirtimeMs` takes the preamble. Narrow airtime 9.5 s, retry wait ~38 s; wideband unchanged.

### BUG-NARROW-CLIMB-TAIL-HOLD-WIDE-GROUP (FIXED 2026-12-03, moved 2026-12-06) — was P2 on 500 Hz: every climb was refused in the second half of a file

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-03):
`authorityClimbHasSufficientPayload` prices OFDM_NARROW as `narrowOFDMBurstFrames(physical_cw)`
(`connection_rate.cpp:854-865`); since 2026-12-04 a tail that cannot fill the commanded rung climbs
part-way (`maybeObeyAuthorityCommand`, `:1035-1068`, CTest `ConnectionAdaptive`
`test_authority_climb_prices_the_real_file_tail`, wideband only). The GUI A/B named as running was done
(CHANGELOG 2026-12-03 night: climbs to 32QAM R2/3 within 8 KB, 0 ACK timeouts).

_Filed as:_ BUG-NARROW-CLIMB-TAIL-HOLD-WIDE-GROUP (fixed in source 2026-12-03, GUI A/B running) — P2 on
500 Hz: every climb was refused in the second half of a file

**Symptom.** GUI 500 Hz AWGN 20 dB, 8 KB: the receiver commanded 16QAM R3/4 on three groups in a row
(92-113 s) and the sender stayed on 8PSK R2/3, logging `RX-AUTHORITY tail hold 8PSK R2/3 -> 16QAM R3/4
(5 prospective target frame(s) < post-ACK target group 10)`.

**Cause.** `Connection::authorityClimbHasSufficientPayload` refuses a climb when the file's remaining
bytes cannot fill one target-rung group (a short tail would pay the switch's full anchor for a partial
group). It priced that group with the WIDEBAND budget (`wideOFDMBurstFrameBudget`: window and airtime
ceiling, 10 frames here). A 500 Hz burst is `narrowOFDMBurstFrames(cw)` = 2 frames, so every 500 Hz climb
(the climb-only adaptation on main, 2026-12-03, and the steady-channel dense rungs) was refused once fewer
than 10 frames remained: the second half of an 8 KB file, all of a 4 KB one.

**Fix.** OFDM_NARROW prices the target group as `narrowOFDMBurstFrames(physical_cw)`.

### BUG-NARROW-NO-ADAPT (FIXED 2026-12-03, moved 2026-12-06; opened 2026-11-10) — was P2: a narrowband session keeps its connect-time rate

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-03; unconditional since 2026-12-04): a
500 Hz session adapts. `ofdmRateLadderActive` is true for OFDM_NARROW (`connection_rate.cpp:60-63`) and
gates `rateAdaptationActive` and `tryDescriptorModeSwitch` (`:1968-1971`); the command is climb-only
(`flatFadingRungCommand`) under `narrowRungCap(steady)` - 8PSK R2/3 while the channel fades, 64QAM R3/4
while it holds still (`connection_policy_rungs.hpp:128-141`); the latent controller uses its 500 Hz link
model (`LatentLinkGeometry`, `latent_rate_controller.hpp:251-285`). `ULTRA_RATE_ADAPT` (8fe92b8f),
`ULTRA_NARROW_RATE_ADAPT` and `ULTRA_NARROW_RUNG_CAP` (015752ee) are deleted. Measured: GUI A/Bs
2026-12-03 (CHANGELOG; docs/NARROWBAND_500HZ_2026_12_02.md). What is left belongs elsewhere: the 8PSK
R2/3 ceiling on fading (an open ceiling lost on Good 15 and Moderate), the connect pick behind a filter
(BUG-NARROW-CONNECT-PICK-SCATTER), the Moderate 16QAM floor (BUG-NARROW-PILOT-REVISIT).

_Filed as:_ BUG-NARROW-NO-ADAPT (open, 2026-11-10) — P2: a narrowband session keeps its connect-time
rate

Rate adaptation (latent/EVM controller, descriptor mode switch, retransmission pacing) is wideband-only
(`connection.cpp` `rateAdaptationActive`, `tryDescriptorModeSwitch`, `retxPacingScopeActive`), and the
connect-time fading index cannot see a flat fade, so the narrowband ladder is one conservative column
capped at 8PSK R2/3 (`kNarrowCoherentLadder`). Measured headroom it leaves: 16QAM R3/4 holds on AWGN
from 18 dB and wins goodput on Good from 21 dB (not on Moderate). `ULTRA_RATE_ADAPT=1` enables the
wideband machinery on any OFDM mode; it is not validated on narrowband.

**Measured 2026-11-12 (GUI, forced narrowband, 6 KB, seeds 44/45): `ULTRA_RATE_ADAPT=1` is no fix.**
Fixed 8PSK R2/3 against the knob: AWGN 22 dB 143/144 s against 240/240 s; ITU Good 22 dB 144/143
against 242/242; ITU Moderate 20 dB 143/152 against 263/240 (450 bps against 220-240). The
knob makes `entryRateCapsApply` true, so the receiver authority's measured-entry probe sends the
first group at QPSK R1/2 - and nothing climbs from there: the authority's commands reach the sender
through the descriptor switch (`tryDescriptorModeSwitch`), which is wideband-only, and narrowband
keeps the MODE_CHANGE exchange (2.2 s anchors each way). A narrowband ladder needs its own command
path (descriptor switch on the narrowband burst, whose every burst already carries an anchor).

**2026-12-02: implemented behind `ULTRA_NARROW_RATE_ADAPT=1` (default off, A/B pending)** - the receiver
authority prices narrowband rungs with narrowband timing and commands them through the tone ACK; the
descriptor switch and its adoption accept OFDM_NARROW (`Connection::ofdmRateLadderActive`). A
single-carrier 500 Hz PHY is being benched as the longer-term replacement (`tools/sc_narrow_bench`).

GUI A/B 2026-12-02 (same binary both arms, 6 KB, `ULTRA_FORCE_WAVEFORM=OFDM_NARROW`, `--rx-filter
1250-1750`, command capped at 8PSK R2/3; off -> on, bps): AWGN 20 380 -> 460 and 260 -> 440, AWGN 15
110 -> 450, AWGN 10 110 -> 400, Moderate 20 240 -> 330, Good 20 340 -> 320 and 360 -> 360, **Good 15
370 -> 230**. Total +38 %. The Good 15 loss: the first 8PSK R2/3 group lost 2 of 4 frames in a fade and
the latent controller went 8PSK R2/3 -> QPSK R1/2 on that one observation (x_p25 16.5, obs=1), then
settled at QPSK R2/3/R3/4 while the fixed arm held 8PSK R2/3 through its fades. The latent anchors
(`latent_rate_controller.hpp`) are WIDEBAND measurements, where a fade takes part of 59 carriers; a
500 Hz channel fades flat (no frequency diversity), so the same mean reading means a different frame
loss. Next: narrowband anchors measured on the narrowband geometry (and more Good seeds before any
default flip).

**Plan (not started).** The prize, from the measured narrowband curves above `kNarrowCoherentLadder`:
on AWGN/Good, 16QAM R3/4 and 32QAM R2/3 hold at 20 dB (32QAM R2/3 3.33 bits per carrier against
8PSK R2/3's 2: ~450 -> ~750 bps); on Moderate the ladder stays at 8PSK R2/3 (16QAM fails at any SNR
measured). Steps: (1) `tryDescriptorModeSwitch` accepts OFDM_NARROW - every narrowband burst
carries a chirp anchor and the descriptor, so a descriptor-committed rung is as safe as on
wideband; the receiver applies it inside the narrowband geometry (`applyOfdmGeometryFor`); (2) the
receiver authority and the EVM selector price rungs with narrowband frame timing
(`narrowOFDMFrameTiming` in the `RungGeometryTable`) and a narrowband rung set (the EVM thresholds
are per rung, not per geometry - re-check on narrowband frames); (3) default it for narrowband only
after a GUI campaign (forced narrowband, AWGN/Good/Moderate 12-25 dB, with and without
`--rx-filter 1250-1750`, n >= 3 seeds) beats the fixed column everywhere.

**2026-12-03: narrowband link model.** Multi-seed A/B with peak control on in both arms (cap 8PSK R2/3):
fading level to -16 % (Good 15 four seeds 320/380/440/340 -> 290/380/440/300, Moderate 20 320 -> 270),
the whole gain the AWGN rescue of a bad connect pick (110 -> 440). Raising the cap to 64QAM R3/4 (both
arms adapting): AWGN 20 +21-41 % (to 550-570 bps, stopped at 16QAM R3/4), fading 0 to -7 %. Two causes,
both fixed in source (`docs/NARROWBAND_500HZ_2026_12_02.md` §5):
1. The latent controller's link model was the wideband one. Re-measured on 500 Hz (every rung, ITU
   Good, production TX, 6 seeds x 16 frames x 15 SNRs): slope 0.29 /dB against 0.41 - a flat fade is
   an outage curve - so one lost frame in four says less about the channel. `LatentLinkGeometry`
   selects the 500 Hz table for an OFDM_NARROW session (`latentNarrowThetaForRung`,
   `kLatentSlopePerDbNarrow`). The GUI's Good 15 trace replays exactly on the wideband model (8PSK R2/3
   -> QPSK R3/4 after one 3/4 group, x_p25 17.5) and holds 8PSK R2/3 on the 500 Hz one (CTest
   `LatentRateController`).
2. With that fixed, the EVM selector's hold-must-pay rule demoted on the FIRST group instead (GUI,
   Good 15 seed 43: one 3/4 group priced 8PSK R2/3 at P 0.71 against QPSK R3/4's 0.90). One 500 Hz
   group is one fade realization; a window demotion against the posterior on a flat-fading link now
   waits for two groups, the bar a multi-rung climb already had (`EvmRateSelector::demotionReady`).
   Wideband unchanged.

### BUG-IDLE-PING-FROM-OFDM-CHIRP (FIXED 2026-12-05, moved 2026-12-06; opened 2026-11-10) — was P3: an idle receiver reports the chirp of a short OFDM frame as a PING

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-12-05, 31fa085f + 5095400d,
BUG-PING-OFDM-ANCHOR): the PING verdict refuses a window whose training reads as an OFDM LTS pair
(`ltsPairStatistic`, `ping_gap_spectral.hpp:171`, used `:453-458`;
`streaming_frame_policy.hpp:249-254`). CTest `PingGapSpectral` end-to-end sends exactly this case - one
OFDM_CHIRP QPSK R1/2 frame (chirp + LTS + data) then 4.5 s of silence into an idle ModemEngine at 6 / 10
dB and receive gains -40 / 0 / +10 dB - and requires 0 PINGs
(`tests/test_ping_gap_spectral.cpp:507-570`; passed 2026-12-06 on this build). Below ~0 dB the accepted
limit of BUG-PING-OFDM-ANCHOR applies.

_Filed as:_ BUG-IDLE-PING-FROM-OFDM-CHIRP (open, 2026-11-10) — P3: an idle receiver reports the chirp of
a short OFDM frame as a PING

A PING is a bare dual chirp, and every chirp-preambled OFDM frame opens with one. An idle
MC-DPSK receiver that hears a short OFDM frame followed by silence (a `ptx` frame, a recording)
reports a PING at that chirp (PATH1 ratio 0.269 on a clean 16QAM frame). In a session the idle
receiver is not listening during OFDM data, so it only shows in offline decoding; `ultra prx`
leaves such a PING out of its report when a decoded OFDM frame starts at it.

### BUG-EVM-FULL-CHASES-WINDOW (CLOSED 2026-12-04: the FULL mode was deleted) — P3, experimental knob only

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE** (closed 2026-12-04, as its heading says:
`ULTRA_RATE_EVM` and its FULL mode deleted, 015752ee).

**Closed 2026-12-04** without a fix: `ULTRA_RATE_EVM` was deleted with its `=1` FULL experiment and `=0`
off (operator decision: defaults are the only path); the climb, which this bug never affected, is the only
mode. A future selector that decides every rung needs the longer memory described below.

`ULTRA_RATE_EVM=1` (the effective-SNR selector deciding every rung) measured Good@20 -11..-15 %
against the latent controller on the GUI gate although its per-rung forecasts are calibrated on
average (8PSK R2/3 0.92 -> 0.97 realized, 16QAM R2/3 0.80 -> 0.73). It climbs right after a strong
spell of its 20-frame (~35 s) window, and the next group is on average worse — regression to the
mean, i.e. the window is short against Good's slow fade epochs. The shipped use is `=climb`
(an upward move only when the higher rung is predicted to decode >= 90 % of recent frames). A fix
for FULL needs a longer memory or a posterior over the EVM distribution, not a shorter window.

### BUG-MODERATE-8PSK-COHERENT-FLOOR (FIXED, re-measured 2026-12-06; opened 2026-11-08) — was P2: the remaining Moderate limit

**Moved from Active Issues 2026-12-06 (triage): FIXED** (superseded by the estimator work of
2026-12-03/04 - robust two-sided Wiener priors, BUG-WIENER-PRIOR-TOO-NARROW; one LLR model, R14 - and
turbo data frames). Re-measured 2026-12-06 on this build, burst path (`measure_ack_fer --config
burst_chunk --channel moderate --mod qam8 --rate r2_3 --n 16`, groups of 8, seeds 1-3): 20 dB 365 / 384
frames (FER 4.9 %), 26 dB 384 / 384 (0 %); this entry measured 30.6 % / 15.3 % on LDPC 12-codeword
frames. Stale comment to refresh: `latent_rate_controller.hpp:161-164` still cites the 17-31 % Moderate
floors.

_Filed as:_ BUG-MODERATE-8PSK-COHERENT-FLOOR (open, 2026-11-08) — P2, the REAL remaining Moderate limit

With the CFO-estimation bug fixed (BUG-LTS-CFO-SEED-GATE below), `measure_ack_fer` (production
geometry, 3 seeds × 48) on ITU Moderate gives 8PSK R2/3 30.6 % / 15.3 % FER at 20 / 26 dB — the
same as with the sync CFO forced to the true value (29.2 % / 14.6 %), so this residue is NOT a
CFO error. QPSK R1/2 is 0.0 % there. Candidates: coherent channel tracking at 0.5 Hz Doppler on a
tighter constellation (8PSK margin 22.5°), and the measured-noise LLR model. The differential
stage (plan Stage 3) must now be justified against THIS number, not against the retracted QPSK
"floor".

### BUG-HARNESS-003: measure_ack_fer first-frame failure + non-production geometry (FIXED 2026-11-08, opt-in)

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-11-08), as its heading says.

- **First-frame failure (constant 1/run).** On a fresh decoder the harness fed the burst from
  sample 0; the connected-OFDM anchor wait arms inside the first 100 ms chunk and moves the
  search floor to the arming point (`corr_pos=4800`), so the up-chirp at sample 0 is never
  searched and the frame decodes from a mistimed data sync. A real receiver always hears band
  noise before a burst (INV-SIM-AWGN-001). FIX: `--preroll-ms N` feeds N ms of channel noise
  before every burst (300 used). Default 0 keeps historical invocations comparable.
- **Geometry.** Every historical `measure_ack_fer` FER (incl. `FADING_ANCHOR_MEASUREMENT`)
  used 4-CW frames and LONG CP; production is cw8 (QPSK) / cw12 (8PSK) / cw16 (16QAM) and
  MEDIUM CP. `--geometry production` sets both from `recommendCWCount`. At production geometry
  with the pre-roll, 8PSK R2/3 Good @20 measures 5.6-6.9 % FER (the old table said 16 %).
- **Paired A/B.** `--fixed-budget 1` pumps the full sample budget every trial so two arms see
  identical channel samples. Default `--mod` is now `qpsk` (the old `dqpsk` default silently
  measured coherent QPSK).

### BUG-TURNOVER-GRANT-LOST-IN-REQUESTER-ECHO (FIXED 2026-11-30, moved 2026-12-06; opened 2026-08-05) — was P2, LATENCY (IONOS rig)

**Moved from Active Issues 2026-12-06 (triage): FIXED** (root cause removed 2026-11-30, 8772a16c,
CHANGELOG "Light turn tokens; TURN_REQUEST retries priced by their waveform"). A first-try TURN_REQUEST
and the TURNOVER that answers it ride the 0.21 s light preamble unconditionally on wideband OFDM
(`light_turn_token`, `modem_engine.cpp:335-336`); retries, narrowband and MC-DPSK keep the full anchor.
Every knob below is gone: `ULTRA_LIGHT_TURN_TOKENS` (frozen 2026-11-29, then made the only path
2026-11-30), `ULTRA_TURNOVER_REPEAT` (d6580c7e), `ULTRA_WARM_TURNAROUND_OFF` (f3818be2). Sim evidence
(CHANGELOG 2026-11-30): 76 of 79 tokens landed, a turn change 2.7 s. Not re-run: the contended IONOS
case (both ends `--half-duplex --auto-send-file`). The "superseded lead" is resolved by construction
(`dataTurnControlGuardMs` adds the anchor airtime, `connection_session.cpp:634-640`;
`turnRequestRetransmitMs` budgets both legs, `:672-706`). Stale line refs below: `handleTurnRequest` is
`connection_handlers.cpp:921`, `setRxMuted` `app.cpp:3296`, the RX gate `audio_engine.cpp:431`.
docs/REMOVAL_BACKLOG.md R13 (blocked "until the handover is fixed") can now be re-evaluated.

_Filed as:_ BUG-TURNOVER-GRANT-LOST-IN-REQUESTER-ECHO (open, 2026-08-05) — P2, LATENCY (IONOS rig)

**Symptom.** The DATA-turn handover stalls for ~46 s on a healthy link. The requester
re-sends `TURN_REQUEST` up to a dozen times while the grantor answers every one — the grants
simply do not land.

**Measured (IONOS Mac↔Pi5, bidirectional 10 KB file run, 2026-08-05, both ends on `1fdd15c`):**

| Direction | Sent | Received | Loss |
|---|---|---|---|
| Mac→Pi5 `TURN_REQUEST` | 11 | 8 | 27% |
| Pi5→Mac `TURNOVER` | 8 | **1** | **87.5%** |

This is NOT a weak path: Pi5→Mac *file data* completed CRC-clean at 0.91 kbps in the same
session, and Pi5→Mac control frames (MODE_CHANGE, DISCONNECT) decoded fine. Only the grant
is being lost, and only in this exchange.

### ROOT CAUSE FOUND AND FIXED (2026-08-07): turn tokens carried a full dual-chirp anchor

**The turn-negotiation frames were 6.7x larger than they needed to be**, and that — not any
timing constant — is why the grant could not fit in the requester's listening window.

Measured, same 20-byte frame, same link:

| preamble | samples | airtime |
|---|---|---|
| full (dual chirp) | 67,680 | **1.41 s** |
| light (LTS only) | 10,080 | **0.21 s** |

Two full-anchored frames per exchange occupy **2.82 s of a 4.33 s retry cycle (~65%)**. At
0.21 s the same exchange occupies ~10% and the collision window stops existing.

**Why they were full-anchored.** `is_turn_control` (modem_engine.cpp) bundled TURNOVER and
TURN_REQUEST with the burst-coordination tokens, justified as "don't depend on warm sync
across a half-duplex turnaround". That is CORRECT for `GROUP_ACK` — it crosses a turnaround
after an ~11 s data burst, so the peer is genuinely cold, and the code records the measurement
(light correlates ~0.88, rejected by the 0.90 gate). It does NOT hold for the negotiation
pair: they are exchanged every ~4 s DURING a negotiation against a peer that decoded one of
our frames seconds ago, and unlike MODE_CHANGE they change no geometry, so the peer's sync
remains valid by construction.

**Fix:** `ULTRA_LIGHT_TURN_TOKENS` splits the negotiation pair out on the real distinction —
is the peer warm, and does this frame move the geometry — rather than on "is it a link-state
token". GROUP_ACK/GROUP_NACK/DISCONNECT/teardown-ACK/FILE_CANCEL/MODE_CHANGE keep the full
anchor, deliberately.

**Interleaved A/B, 4 pairs, one binary (`1d82205`) with the knob as the only variable:**

| | LIGHT | FULL |
|---|---|---|
| handover landed | **4/4** | 1/4 |
| handover time | **16 s mean** | 102 s |
| requests needed | **16** | 258 |
| grants sent → landed | 10 → 4 (**40%**) | 67 → 1 (1.5%) |
| **return transfer completed** | **4/4** | **1/4** |

Every pair individually better. FULL pair 1 sent 149 requests for zero grants; LIGHT pair 1
completed in 16 s after 4. Preamble asserted from the log (light 26/full 0 vs light 0/full
325), so an inert knob could not masquerade as a null result. n=8 confirmation in progress
before the default flips.

### SUPERSEDED LEAD: `currentControlFrameAirtimeMs()` under-reports by ~6x

`Connection::currentControlFrameAirtimeMs()` returns `wideOFDMFrameTiming(...).ack_ms` — the
**tone-burst ACK** duration, ~240 ms — for every waveform mode. But a CONTROL frame
(TURN_REQUEST / TURNOVER / MODE_CHANGE) is a full-preamble frame, measured on the rig at
**67,680 samples = 1.41 s**.

So every turn-timing quantity built on it is sized against the wrong thing:
`turnRequestHoldoffAfterDataMs()` and `turnRequestRetransmitMs()` both consume it, and both
therefore budget ~240 ms where the channel is actually occupied for ~1.41 s.

This was found by accident: a fix that added "one more control-frame airtime" to the retry
moved the measured gap only **+0.24 s** instead of the predicted **+1.41 s**. The discrepancy
IS the finding.

**Why it is not fixed here.** The function has several consumers beyond the turn path, so
changing what it returns re-times ACK/holdoff logic elsewhere. That needs a measurement this
rig cannot deliver at n=4 in one session (see the A/B record below), and a wrong global
re-timing is worse than the bug.

**Do this next, in order:** (1) confirm the intended semantics — is `ack_ms` deliberate for
"how long until the peer can reply", with control-frame occupancy a separate quantity? (2) if
it is genuinely wrong, add a distinct `currentControlFrameOccupancyMs()` rather than changing
`ack_ms`'s meaning under existing consumers. (3) re-derive the turn holdoff/retry on the new
quantity and A/B with n>=8 per arm.

### ATTEMPTED FIX 2 (2026-08-07): budget both legs of the exchange — UNSUPPORTED, reverted

`turnRequestRetransmitMs()` budgeted our request's airtime but not the grant's return leg.
The reasoning is sound in principle — on half-duplex you are DEAF while transmitting, so
re-asking before the reply can arrive destroys it — but it did not survive measurement.

Interleaved A/B, 4 pairs, both binaries swapped on BOTH ends and verified by commit each run:

| arm | handover landed | return transfer | requests | retry gap |
|---|---|---|---|---|
| BASE `d1f9961` | **3/4** (mean 77 s) | **2/4** | 97 | 4.33 s |
| FIX `0a8e990` | **1/4** (mean 100 s) | **1/4** | 231 | 4.44 s |

Leans negative on both metrics. At n=4 binary this is NOT significant (Fisher p≈0.49), so the
correct word is **unsupported**, not "harmful" — but it does not ship, and the change was
nearly inert anyway (+0.24 s) for the airtime reason above. Reverted in `df966c8`.

### MECHANISM — FOURTH READING (2026-08-06), WRONG: "the requester is NOT LOOKING"

**RETRACTED.** This was a LOG-THROTTLE ARTIFACT. Both `searchForSync: RMS skip` and
`searchForSync: RUNNING correlation` are emitted under `if (++count % 10 == 1)`
(`sync_controller.cpp`), so the "2 correlations in 50 s" I measured was really ~20 — the
normal ~2.5 s cadence. The receiver was searching correctly all along. Counting throttled log
lines as events is the specific error; check for a `% N` guard before treating any log count
as an event count.

Measured in the requester's own log across a 50 s handover window:

| | |
|---|---|
| sync correlations actually RUN | **2** (19.6 s apart) |
| skipped — buffer `unsearched < min=120000` (2.5 s) | 18 |
| skipped — `RMS < 0.040` | 21 |
| `LOAD-SHED` (audio DISCARDED to stay within 2.6 s of live) | 1 |
| TURN_REQUEST transmitted every | **3.87 s**, metronomic |

And the single grant that landed did so **4.7 s after the only successful search**:
`searchForSync: audio=128.68s, search=27.2ms, found=1, corr=0.532` → `RX << TURNOVER`.

**The grant is not destroyed on the air and the requester is not merely deaf while keyed
(TX duty is only ~39%: a TURN_REQUEST is 67,680 samples = 1.41 s, plus ~200 ms lead-in/tail,
every 3.87 s). It arrives into a buffer the receiver searches roughly once every 20 seconds.**

Three independent measurements agree, and unlike the earlier readings this one rests on
counting rather than on a physical story that can be misread.

**Consequence: BOTH protocol-timing fixes are wrong.** Re-sending the grant sooner
(`ULTRA_TURNOVER_REPEAT`, built and reverted) and delaying it until the requester is back in
RX are both answers to a *receiver-scheduling* problem. The real question is why the sync
search is gated so hard during a turn negotiation — the two gates are the 2.5 s accumulation
minimum and the 0.040 RMS floor, plus load-shed discarding audio to stay near-live.

**Investigate next (do NOT patch blind — this is the fourth hypothesis in this entry):**
whether the RMS gate is computed over a window dominated by idle noise, so a 1.41 s grant
inside a mostly-quiet buffer averages below 0.040 and is skipped unsearched.

### SUPERSEDED reading (2026-08-06): "the requester is DEAF while transmitting"

The "requester decodes its own TURN_REQUEST ~2 s later" reading below is **WRONG** and the
echo-tail mechanism built on it is **RETRACTED**. A station cannot hear itself: `startTx()`
does `setRxMuted(true)` + `stopCapture()` + `clearRxBuffer()` (`app.cpp` ~4010), and the RX
callback is gated on `!rx_muted_` (`audio_engine.cpp:453`), so during TX no samples reach the
decoder at all. The warm-turnaround comment states it outright: *"the audio side already
prevents echo."* Those `OFDM control TURN_REQUEST decoded` lines are genuine off-air frames
FROM THE PEER — they carry measured CFO (`-0.21 Hz`) and EVM (`6.3 dB, 329 carriers`), which
you do not get from a signal you never received.

**What is actually happening.** Roles verified from both logs (iter 1): MAC `TX TURN_REQUEST=29`,
`RX<<TURNOVER=1`; PI5 `RX<<TURN_REQUEST=16`, `TX TURNOVER=1` plus 15 re-asserts. So the loss is
real (16 grants sent, 1 arrived) but the cause is:

> **The requester is DEAF while it transmits, and the grantor replies instantly on decode.**
> `handleTurnRequest` calls `transmitFrame(turnover)` synchronously, so the grant flies back
> toward a station that is still keyed — or still switching back to RX. It is not destroyed in
> flight; it arrives while nobody is listening.

**This changes which fix is correct.**
- REPEATING the grant does not address it — repeats keep landing in the same deaf windows, and
  a repeat that fires while the peer is transmitting is INTERFERENCE. Exactly what the
  `ULTRA_TURNOVER_REPEAT` A/B measured: grants landed sooner, transfers completed less.
- DELAYING the grant until the requester is plausibly back in RX addresses the actual cause.
  The delay is NOT a guessed constant: it is the requester's control-frame airtime plus the
  T/R turnaround, both derivable from geometry already in scope
  (`currentControlFrameAirtimeMs`, `dataTurnControlGuardMs`, and the configured
  `ULTRA_TX_LEADIN_MS`/`TAIL_MS`).

The earlier ranking in this entry (delay = "band-aid", repeat = "reasonable stopgap") is
INVERTED by this correction.

**Superseded hypothesis, kept for the record:** The grant is
transmitted with ZERO turnaround delay — `handleTurnRequest()`
(`connection_handlers.cpp:1007-1018`) calls `transmitFrame(turnover)` synchronously on
receipt. Meanwhile the requester decodes its OWN `TURN_REQUEST` **2.00–2.14 s** after
transmitting it (measured, 5 consecutive samples: 2.14/2.10/2.00/2.14/2.03 s), i.e. its own
emission is still coming back off the channel. The grant therefore arrives inside the window
where the requester's own transmission occupies the medium and the decoder. The protocol
layer correctly ignores the self-addressed echo (dst=peer), so this is not a framing bug —
it is a half-duplex TIMING bug: **we answer into the other station's own echo tail.**

Note the asymmetry is self-consistent: `TURN_REQUEST` is sent from an idle channel (73%
success) while `TURNOVER` is sent into the tail of the request that triggered it (12.5%).

**Why it self-heals eventually.** `TURNOVER` is fire-and-forget — there is no grant ACK and
no grant retransmit timer. Recovery relies entirely on the requester's `TURN_REQUEST` retry
(~4.3 s apart), so each lost grant costs a full T/R cycle. With 87.5% grant loss that is
~46 s of dead air before the roles swap.

**Fix direction (do NOT patch blind — one rig run only).** Delay the grant by at least the
requester's echo/turnaround window before transmitting, or give `TURNOVER` its own
retransmit/ack discipline instead of leaning on the requester's retry. The guard machinery
already exists (`armDataTurnTxGuard`/`dataTurnControlGuardMs`) but currently gates the
grantor's DATA, not the grant frame itself. Any change here affects EVERY QSO's turnaround,
so it needs its own paired rig measurement (n≥8 per the rig A/B discipline), not a one-shot.

**Not a regression.** Independent of BUG-MESSAGE-LOST-ON-FORCED-DEMOTE; the turn path was
untouched by that fix. Evidence: `/tmp/mac_run2_full.log`, `/tmp/pi5_run2_full.log`.

### CONFIRMED n=8 UNDER CONTENTION (2026-08-06) — and it CAUSES failed transfers

Contended campaign, 8 iterations, both ends `--half-duplex --auto-send-file`, both binaries
verified at `9aea693`:

| iter | Pi5→Mac | Mac→Pi5 | grants TX | grants RX | req TX | handover |
|---|---|---|---|---|---|---|
| 1 | ok | ok | 16 | 1 | 29 | 111.4 s |
| 2 | ok | ok | 14 | 1 | 22 | 93.1 s |
| 3 | ok | ok | 7 | 1 | 12 | 45.5 s |
| **4** | ok | **FAIL** | 29 | **0** | 119 | **never** |
| 5 | ok | ok | 8 | 1 | 14 | 58.5 s |
| **6** | ok | **FAIL** | 26 | 1 | 41 | **175.8 s** |
| 7 | ok | ok | 15 | 1 | 28 | 119.3 s |
| 8 | ok | ok | 6 | 1 | 10 | 41.5 s |

**121 grants transmitted, 7 decoded — 94% never arrive.** This reproduces the original single-run
figure (87.5%) closely, so the earlier scope-correction below was right that it needs
CONTENTION, and wrong to leave the magnitude in doubt.

**It is not merely slow — it costs transfers.** The direction needing no handover delivered
**8/8**; the direction requiring one delivered **6/8**. Both failures are the grant path:
iteration 4 never completed a handover despite 29 grants and 119 requests, and iteration 6
spent 175.8 s on it and ran out of transfer window. Handover cost 41–176 s whenever it worked.

Note `grants RX = 1` is expected by construction (one handover per run), so the meaningful
statistics are grants-sent-per-completed-handover and latency — not the raw ratio alone.

### ATTEMPTED FIX (2026-08-06): `ULTRA_TURNOVER_REPEAT` — mechanism WINS, outcome LOSES. STAYS DEFAULT-OFF.

Sender-side re-assert of an unacknowledged grant (commit `7432650`). Interleaved A/B, 3 pairs,
both ends verified at `55cb3ff`, knob on the GRANTOR:

| arm | grants → landed | re-asserts | requests | handover (mean) | **return transfer** |
|---|---|---|---|---|---|
| OFF | 42 → 2 | 0 | 59 | 43.5 s | **2/3** |
| ON | 22 → 5 | 15 | 14 | **19.1 s** | **1/3** |

Every mechanism metric improved — handover 2.3× faster, landed 3/3 vs 2/3, 4× fewer requests.
**The end-to-end outcome got worse**, so it does not ship.

**Why, and it is visible in the data, not inferred:** ON pair 2 recorded `grants_rx = 3`. The
requester DECODED THREE GRANTS. It needs one. The extra re-asserts arrived after it had
already taken the turn and begun transmitting — so on a half-duplex channel the grantor was
transmitting ON TOP OF the peer's data.

**The flaw is the stop condition, not the idea.** `yielded_data_turn_waiting_for_peer_data_`
clears only when peer DATA is DECODED, which lags seconds behind the peer keying up. So the
re-assert window stays open through the exact period the peer is transmitting. The fix wins
the handover and then corrupts the transfer it just enabled. (The commit's own comment
predicted a fairness-reset side-effect here; the real harm is worse than predicted — it is
interference, not just fairness accounting.)

**Next iteration, if pursued:** gate the repeat on "no peer ENERGY on channel" (carrier sense /
any decoded frame from the peer, control included) rather than "no peer DATA decoded". The
codebase already has a CCA/idle notion (`CCA: rms=… quiet_thresh=… idle=`) that is much faster
than a DATA decode. Without that, more re-asserts simply buy more interference.

**Caveat: n=3 per arm is WEAK** for the outcome column (2/3 vs 1/3 is one run). What is NOT
weak is the harm mechanism — `grants_rx=3` is direct evidence of re-asserts landing after the
turn was taken, independent of the outcome counts.

### MECHANISM TEST (2026-08-06) — the receiver-side hypothesis is REFUTED

Two candidate causes were in play: (a) the grant is destroyed on air by the requester's own
signal tail, or (b) the grant arrives but the requester's decoder is busy with its own echo
and sheds audio. Discriminator: `ULTRA_WARM_TURNAROUND_OFF=1` on the REQUESTER restores the
pre-TX echo-clear, changing ONLY the receiver's workload, not the air.

| arm | self-decoded own TURN_REQUEST | grants TX→RX | handover | return transfer |
|---|---|---|---|---|
| echo-clear restored | **0–1** | 54 → **0** | **never** | **0/2** |
| default | 25, 10 | 39 → 2 | 63–150 s | 1/2 |

The echo-clear did what it claims — self-decodes went 25 → 0 — and the handover got **strictly
worse**: not one grant landed, and the return transfer never happened in either run. So (b) is
refuted; the requester decoding its own emission is not what loses the grant.

The likely reason it HURTS is already documented elsewhere: the pre-TX echo-clear wipes
warm-sync state, so the receiver must cold-acquire and misses the grant entirely. Which yields
a second, independent finding worth keeping:

**`ULTRA_WARM_TURNAROUND_OFF=1` is ACTIVELY HARMFUL to DATA-turn handover.** Do not reach for
it as a diagnostic knob on this path.

Note also the request direction is throttled, not lost: with 118 requests transmitted the
grantor still only re-asserted ~26 times, because `handleTurnRequest` arms
`turn_request_holdoff_ms_` + the control TX guard on each re-assert.

### SCOPE CORRECTION (2026-08-05) — does not reproduce when the link is IDLE

The 87.5% figure above is ONE run, and a follow-up run did not reproduce it. In a clean
message+reply scenario on the same pair, the handover completed in **~7 s after 2 requests**:

```
[45.117] TX TURN_REQUEST      [49.417] TX TURN_REQUEST
[51.921] RX << TURNOVER seq=0        -> reply delivered, rx_messages=1
```

So this is NOT a general handover failure, and the entry as first written overstated it. The
distinguishing condition in the failing run was CONTENTION: both stations held a queued file,
the ladder was thrashing (MODE_CHANGE R1/2<->R2/3, and a `peer_snr=-10.0` decision), and the
channel was busy — versus a 14-byte reply on an otherwise idle link here. Any retest must
reproduce the CONTENDED case (both ends `--half-duplex --auto-send-file`), not the idle one.

Also corrected: two earlier runs where "the reply never arrived" were a TEST-CONFIG artifact,
not evidence for this bug — `--auto-disconnect-after` was short enough that the initiator tore
the link down before the responder could take its turn. Bidirectional messaging is confirmed
WORKING on the rig (message out 4.8 s, reply back by 55 s).

The `Full-anchor wait rejected DATA fallback` streak (300 rejections, streak 294) seen
alongside is the IDLE receiver spinning with nothing to decode after the exchange completed —
not a stalled transfer. Do not read it as a stall signature without checking whether work was
actually outstanding.

### BUG-MESSAGE-LOST-ON-FORCED-DEMOTE — FIXED 2026-08-05 (see Fixed Bugs) — kept here for the two dead ends

**Moved from Active Issues 2026-12-06 (triage): FIXED** 2026-08-05 (its summary is in the 2026-08-05
line further down Fixed Bugs); this is the dead-ends record, kept. Re-checked:
`PayloadType::TEXT_MESSAGE_OBJECT` with an object id (`file_transfer.hpp:34/52`), the depth-8 delivered
set (`connection.hpp:1061-1062`), 2 regrids (`kMaxMessageGeometryRegridAttempts`); since extended by
`BINARY_OBJECT` and `OBJECT_RESUME` (2026-11-26).

**Symptom.** An application message in flight is destroyed when a MANDATORY geometry
escape (receiver-commanded or stuck-frame demote) changes the data geometry. The operator
sees `FAIL #N failed`; the payload is never delivered.

```
[103.868][WARN] Connection: Abandoning active message/binary operation before geometry
                change QPSK R1/2 -> QPSK R1/4
[103.868][INFO] SR-ARQ: Aborted pending TX state
[103.930][INFO] [GUI] FAIL #1 failed
```

**Reproduce.** `tools/gui_qso_scenario.sh --channel good --snr-db 20 --seed 23
--message-only --message ProjectUltra --message-count 3 --message-vary-len
--reply-message "roger" --exit-after 400` (and `--channel poor --snr-db 20 --seed 3
--message Relay --message-count 3`). NOTE: these are NOT deterministic — a code change
shifts the timeline enough that the same seed may not meet the same fade, so absence of
the failure in one run proves nothing.

**Frequency.** 2 of 10 GUI scenarios in the 2026-08-05 matrix, including on **Good@20 —
a clean channel**. Adaptive demotes are routine on HF, so this is not an edge case.

**Why it is deliberate, and why it is still safe.** `applyDataMode()` fails the object
rather than serializing an old-sized fragment at the new capacity, because the fixed-frame
helper would silently TRUNCATE it and the sender would report delivery for bytes never
placed on wire. Explicit failure is strictly better than that. Ordinary adaptive moves are
already held by `hasGeometryBoundDataOperation()`; only mandatory escapes reach this path.

### DO NOT re-attempt these two fixes — both were tried and measured 2026-08-05

1. **Sender-side resume (re-fragment at the new geometry) DUPLICATES MESSAGES.** The record
   is still "active" in two different situations — mid-flight, AND fully on the wire awaiting
   ACK. In the second case the peer has already reassembled and delivered the object, so a
   resend puts the same report on the operator screen twice. MEASURED: matrix rows m3 and m4
   produced `msg_rx > msg_tx`, with message `#2` delivered twice, both copies complete:
   `rx = #1 / #2 / #2 / #3`. A duplicate delivered message is a corrupt message stream —
   worse than the loss this was meant to fix.
2. **Narrowing the resume to "fragments still unsent" does not work either.** That gate stops
   the duplicate but also stops firing in the case that matters, because *submitted-but-
   unacked* IS the ambiguous state and it is the common one. Unacked does not mean unreceived:
   in m4 the ACK was simply still in flight.

**The real constraint.** This is the classic ARQ ambiguity — the sender cannot determine
whether the receiver holds the object. No sender-side heuristic resolves it.

**Correct fix (not yet implemented).** Receiver-side duplicate suppression keyed on logical
object identity, so a resend is idempotent. `Connection` RX reassembly currently tracks only
`rx_reassembly_buffer_ / _active_ / _binary_ / _epoch_` — there is no object identity and no
delivered-set, so this needs an identity on the wire. That also closes the residual
"submitted-but-unacked" ambiguity generally, not just for this escape.

**Interim behaviour: keep the explicit failure.** It loses a message but does not corrupt the
stream. Do not trade it for a duplicate.

### Fix design (2026-08-05, ready to implement — no deployed peers, so the wire is free)

Make the RESEND IDEMPOTENT so the sender no longer has to guess:

1. Stamp each logical message object with a rolling **object ID**.
2. Receiver keeps the last ~8 delivered IDs.
3. On reassembly completion, drop an object whose ID was already delivered.
4. Re-enable the sender-side resume (written and reverted 2026-08-05; the diff shape is in
   that session's transcript). With dedup in place a wrong guess costs nothing, so the
   ambiguity that blocks approach 1 above stops mattering.

**Two design facts already established — do not re-derive:**

- **Do NOT grow `DataFrame::HEADER_SIZE`.** It feeds `FIXED_FRAME_OVERHEAD`, CONNECT frame
  sizing (`protocol_engine.cpp:530,561`) and the RX framer (`:577,581`), so a header byte
  ripples into control frames and payload-capacity math for no benefit.
- **A 1-bit generation toggle is NOT sufficient**, tempting as it looks. Rule "new object
  toggles, resume keeps" handles resumes, but fails when an object is never delivered:
  last delivered gen=0, message B (gen=1) is lost entirely, message C (gen=1->0) arrives and
  is dropped as a duplicate. That is silent message loss — the original bug, reintroduced.

**Therefore:** put a multi-bit ID (a byte is ample) in the **message-object payload prefix**,
which only the message/binary reassembly path parses. Control frames, file transfer, and the
fixed-frame capacity math stay untouched.

**Verification required:** `ctest`; `tools/message_gui_matrix.sh` green with
`msg_tx == msg_rx == msg_delivered` on every row (watch for `msg_rx > msg_tx`, the duplicate
signature); plus a deterministic forced-demote regression, since the matrix's m3/m4 rows do
not reproduce reliably.

**IMPLEMENTED 2026-08-05 exactly as designed above** — `PayloadType::TEXT_MESSAGE_OBJECT`
(`0x04`), a per-session rolling object id, a depth-8 receiver delivered-set, and the
re-enabled sender re-grid bounded at 2 attempts. Details and verification in Fixed Bugs.
The two dead ends above are retained deliberately: they are the reason the fix is
receiver-side, and re-deriving them costs a measured GUI matrix each.

### EXPERIMENT-PSDR-ACQUISITION-DIVERSITY (OBSOLETE 2026-12-06; opened 2026-08-04) — the knob and its path were deleted

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: `ULTRA_PARTIAL_SACK_DESCRIPTOR_REPAIR` and
its repair path were deleted in 8fe92b8f (2026-11-29; MODEM_INFRASTRUCTURE_MAP.md REMOVED). The lesson
stands (a descriptor-less group needs a second acquisition chance; found again at 500 Hz,
BUG-NARROW-DESCLESS-ACQ-FADING).

_Filed as:_ EXPERIMENT-PSDR-ACQUISITION-DIVERSITY (open, 2026-08-04) — DEFAULT-OFF, REDESIGN

`ULTRA_PARTIAL_SACK_DESCRIPTOR_REPAIR=1` removes the second full DATA chirp after a
robust BURST_HEADER. Its exact-identity ARQ gate is correct, but a missed descriptor then
leaves a light-only DATA group with no independent acquisition opportunity. Pair 9 ON
lost the complete callback for such an engaged repair after a 1/8 partial and paid seven
timeout retransmissions; the otherwise void pair 1 ON repeated the shape after 3/6.

The completed eight-pair MPG@20 result was a wash (+1.468%, `p=0.8289`; log effect
-0.119%) despite 61 engagements mechanically removing 73.2 seconds. One valid OFF arm
also lost a full-anchored callback, so the two enabled events are not a causal failure-rate
estimate. They are sufficient to reject the claim that descriptor-only repair is an
unconditional acquisition-safe optimization.

Keep the knob strict default-OFF. A successor must either preserve a second acquisition
opportunity when the descriptor is lost, or fail closed after severe partial delivery.
Do not promote or rerun this exact design; see `IONOS_MPG20_CAMPAIGN_2026_08_04.md`.

### BUG-DISCONNECT-WAVEFORM-SWAP-SIGSEGV (FIXED 2026-07-29 in 79fe287: deferred waveform reclamation; title corrected 2026-11-12) — was P2

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-29, 79fe2874), as its heading says:
`setMode` retires the old waveform (`streaming_decoder.cpp:974-976`) and frees it on the decode thread
(`:576-581`). Residual of the same pattern: `setOFDMConfig` (`:1209-1221`, see BUG-CHIRP-SEARCH-SEGV;
closed 2026-12-06, it parks the replaced waveform too).

**Symptom.** `ultra_gui` segfaults in the RX decode thread during DISCONNECT teardown.
Crash report `~/Library/Logs/DiagnosticReports/ultra_gui-2026-07-28-220448.ips`:

```
EXC_BAD_ACCESS / SIGSEGV   KERN_INVALID_ADDRESS at 0x0
  ultra::HilbertTransform::process              <- null dereference
  ultra::OFDMChirpWaveform::detectDataSync
  ultra::sync::SyncController::detectFullAnchorFallback
  ultra::gui::StreamingDecoder::searchForSync
  ultra::gui::StreamingDecoder::processBuffer
  ultra::gui::ModemEngine::rxDecodeLoop         <- RX decode thread
```

**Mechanism.** Same class as the documented §14.36 race (`streaming_ofdm_decode.cpp`:
*"swapped modulator_/demodulator_/chirp_sync_ while other paths still held references —
SIGSEGV in HilbertTransform::process"*) but a **different trigger**: the disconnect-time mode
switch, not a descriptor switch. The rig log ends:

```
[365.935] Disconnect timeout, forcing disconnect
[365.935] Disconnected from PI5
[365.956] [StreamingEncoder] Mode changed to MC-DPSK     <- waveform swapped
   ... crash 23 s later, decode thread still inside searchForSync()
```

**Scope, stated accurately — do not overstate this:**
- The transfer had **COMPLETED** (1.42 kbps, 26 groups, file received). **No data was lost.**
- It occurred in the `ULTRA_COMMANDED_GEOMETRY=0` arm, so that feature is not implicated.
- 1 occurrence in 8 rig transfers.
- **BUT** in the real GUI a disconnect does not quit the app, so this would crash a live
  station on disconnect. User-facing, which is why it is filed rather than ignored.

### ✅ ROOT CAUSE FOUND 2026-07-29 (by code audit, after the statistics said "unresolved")

**`StreamingDecoder::setMode()` swaps the waveform INLINE while the RX decode thread is using
it.** `src/gui/modem/streaming_decoder.cpp:729-758`:

```cpp
void StreamingDecoder::setMode(protocol::WaveformMode mode, bool connected) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    ...
    if (waveform_mode_changed) {
        waveform_ = WaveformFactory::createMCDPSK(mc_dpsk_config_);   // <-- destroys the
    }                                                                //     object in use
```

The disconnect path calls it from the protocol/GUI thread (`modem_mode.cpp:222-231`:
`reset()` → `setMode(MC_DPSK,false)` → `setDataMode(DQPSK,R1_4)`), while:

```
protocol/GUI thread                   RX decode thread (rxDecodeLoop)
setMode(MC_DPSK,false)                searchForSync()
  lock(ring_.buffer_mutex_)             detectFullAnchorFallback(waveform_, ...)
  waveform_ = createMCDPSK(...)           waveform->detectDataSync(...)   <-- NO LOCK HELD
  ^ unique_ptr assign DESTROYS it           HilbertTransform::process()   <-- freed memory
```

`detectFullAnchorFallback` (`sync_controller.cpp:793`) calls through a raw `IWaveform*`
**without holding `buffer_mutex_`**. That mutex guards the ring buffer, not the waveform
pointer — so it provides no protection here at all. Classic use-after-free; the null deref at
`0x0` is the destroyed object's vtable/member.

**⇒ This is PRE-EXISTING.** Both `setMode` and the disconnect path that calls it are
long-standing. Tonight's work is NOT implicated, which supersedes the statistical
"unresolved" below (kept for the record, and as a reminder that 1-in-8 could not have
settled it either way — the code audit did).

**FIX DIRECTION.** The codebase already has the correct pattern: defer the swap to the decode
thread, exactly like the connected-OFDM path does
(`setConnectedOFDMMode` → `pending_connected_ofdm_change_` → `applyPendingConnectedOFDMMode()`
at the top of the next `processBuffer`, `streaming_decoder.cpp:604/1000`). The §14.36 comment
exists because doing it inline caused this same crash before. Do NOT instead take
`buffer_mutex_` across `detectDataSync` — that would serialise the decode thread against audio
ingest and risk stalls. **Also audit `setDataMode` and `reset()` on the same path for the same
inline-swap hazard.**

---

**Original statistical attribution (superseded by the root cause above):**

| arm | runs | crashes |
|---|---|---|
| clean HEAD `808942a`, RIG (both ends clean) | 8 | **0** |
| clean HEAD `808942a`, SIM (`gui_qso` good@20) | 8 | **0** |
| dirty tree, RIG | 8 | **1** |

0/8 vs 1/8 is **one event — below the resolving power of this sample.** The decision rule was
written down before the data was collected, specifically so it could not be rationalised after
the fact. At a ~12% rate, separating the arms needs roughly **24 runs each** (~2 h rig time per
arm). Worth spending only if it recurs.

Note the only prior crash report the code cites (`ultra_gui-2026-05-28-000112.ips`) has been
rotated away, so "only one report on this machine" does NOT prove the signature is new.

**Next diagnostic step (cheap, do this before more rig time):** the disconnect path calls
`setDataMode`/mode-switch from the protocol thread while `rxDecodeLoop` is inside
`searchForSync()`. Audit whether that switch honours the same deferral discipline the descriptor
path uses (`pending_descriptor_*` applied at the top of the next `processBuffer`) — §14.36 exists
precisely because doing it inline swaps the waveform under live references. If the disconnect
path swaps inline, that is the bug and it needs no statistics.

### BUG-BURST-STALE-GEOMETRY (FIXED/OBSOLETE, moved 2026-12-06): a missed switch-descriptor made the receiver slice the whole group with the previous rung's geometry

**Moved from Active Issues 2026-12-06 (triage): FIXED** (defect A) and **OBSOLETE** (defect B). (A) The
truncation guard is unconditional (`streaming_ofdm_decode.cpp:666`, `:700-728`). (B) The
commanded-geometry route - the `ULTRA_COMMANDED_GEOMETRY` knob, `learned_rung_geometry_`,
`commanded_rung_idx_`, the BI0/BI1 and Z=81 paths - was deleted 2026-11-29 (f3818be2, 4ed42084) and
2026-12-04 (Z=81 plumbing), and is superseded by the commanded-rung prior (520c634d,
INV-DESC-RUNG-PRIOR-001: a group whose descriptor was lost is tried at the rung its receiver commanded;
CTest `DescriptorlessRungPrior`). `tests/test_burst_stale_geometry.cpp` survives for (A). Every line
reference below is stale.

_Filed as:_ BUG-BURST-STALE-GEOMETRY: a missed switch-descriptor makes the receiver slice the whole
group with the PREVIOUS rung's geometry — group destroyed (0 CWs on every frame) AND the ack keyed into
the sender's own transmission (~28 s dead air)

- **STATUS: ✅ DEFECT (A) FIXED unconditionally; broad defect (B) recovery is
  DEFAULT-OFF since 2026-07-29. A narrow same-rung Z81 recovery is default-active
  for BI0 only, covering the two wire-learned long file profiles as of
  2026-08-04. It covers both a surviving marked head and a later strong classic
  member after the descriptor plus marked head were lost, but never invents `N`:
  only a CRC-valid physical tail closes the turn. BI1 fails closed when its
  descriptor—and therefore `N`—is lost. Fresh IONOS validation of the later-member
  arm is pending.**
  See CHANGELOG 2026-07-28. Two things this entry got WRONG, both corrected below in place:
  1. **It is TWO independent defects, not one.** (A) an ALIGNMENT/TRUNCATION defect produces
     the TIMEOUT and is NOT fixed by the commanded-geometry work; (B) the stale geometry
     destroys the group. (A) is fixed; (B) has a safe narrow BI0 recovery while
     broad reconstruction remains opt-in. §"Mechanism" below only described (B).
  2. **Line refs had drifted** (corrected in the text): the arm site is
     `streaming_ofdm_decode.cpp:1536` not 1533 (1533 is `descriptor_group_size_locked_`), the
     descriptor set-site is **878** not 762, and the mid-burst gate is **1204** not 1013.
  A live interleaved MPG@20 run exposed the remaining structural boundary: without
  the descriptor, BI1 cannot know physical `N` before deinterleaving. The N7 sender /
  stale-N8 receiver case declared air-end 2.382 s early and forced seven RTO
  retransmissions. A pre-deployment review then caught the inverse BI0 hazard:
  stale N7 could stop before a real N8 tail. Descriptorless BI0 now treats configured
  `N` as no boundary, searches to the sender-policy ceiling, and authorizes a callback
  only at a CRC-valid tail. The conservative half-duplex interlock is published in
  the arm transaction itself (not after member 2). `tests/test_burst_stale_geometry.cpp`
  pins both N directions, the tail-corrupt fail-closed case, and the arm-time span.
- **DEFECT (A) — ALIGNMENT/TRUNCATION, the one that causes the TIMEOUT (added 2026-07-28).**
  `checkIfReadyToDecode` (`streaming_sync_acquisition.cpp`) releases the group-start frame once
  `available` clears the requirement IT computed. `available` only grows, so reaching
  `frame_len = std::min(frame_len, available)` in `decodeCurrentFrame` with a short `frame_len`
  means the REQUIREMENT GREW between the two calls — silent truncation. Live causes: the
  deferred `applyPendingConnectedOFDMMode`/`applyPendingDescriptorDataMode` run at the TOP of
  the processBuffer iteration that decodes, i.e. after the SYNC_FOUND iteration that gated on
  the old profile; and `setFixedFrameCodewords` is a plain int written from the GUI thread.
  `burst_next_pos_` AND `burst_data_start_abs_` both derive from `frame_len`, so the whole
  group lands early and `refreshBurstAirEnd()` inherits it. On the capture the head window was
  processed TWICE 9 ms apart (t=137.634/137.643, identical `training_start=21313`), the group
  counted 5 frames while consuming ~4 frame-times of air and finished 1.24 s early.
  **`burst_min_block_` itself was CORRECT (59360 both sides — cw is airtime-normalizing by
  design, `connection_policy.hpp`), so (A) is NOT a geometry error.**
  FIX: never arm a burst group from a truncated frame — defer to SYNC_FOUND and retry.
- **Root-caused 2026-07-28 from a two-station DEBUG capture** (operator-caught
  "full receiver timeout, not acking anything, 2-3 in a row"). Rig MPG@20,
  `/tmp/dbg/{mac,pi5}.log`. Clocks aligned sender+4.75 s = receiver, pinned by
  three independent ACK arrivals at the sender (4.78/4.78/4.71) — **not inferred
  from timing**.
- **Mechanism.** A group's frame geometry arrives in its BURST_HEADER
  descriptor, carried by a control frame behind the full dual-chirp anchor
  (the sender arms one for every DESC-SWITCH, F163). If the receiver misses
  that anchor and takes the connected DATA-sync fallback
  (`sync_controller.cpp:830`), it never decodes the descriptor, and
  `streaming_ofdm_decode.cpp:1536` (was cited as 1533; 1533 is
  `descriptor_group_size_locked_ = false`) arms accumulation from the **latched**
  count:
  `burst_min_block_ = getMinSamplesForCWCount(fixed_frame_codewords_)`.
  Nothing checks that a descriptor for THIS group was ever received.
- **Measured instance.** Receiver (rate authority) commanded 8PSK R2/3 →
  QPSK R3/4 at t=134.25; sender obeyed at 129.87 (`Fixed frame CW count set
  to 8`) and keyed 5 frames / 422080 samples = 8.79 s. Receiver missed the
  anchor (`Down chirp NOT found`, up-chirp WAS at corr=0.671), took the data
  fallback at corr=0.95, sliced 8-CW frames as **12-CW** → `FAILED (0/12 CWs)`
  ×5 with LTS in-band SNR **14.1 dB** (not a fade). Short slices exhausted the
  group **1.9 s before the sender stopped transmitting**; the no-progress ack
  was keyed at sender-clock 137.02 inside key-down [130.1, 138.9].
  **The sender's own audio-activity log has a 27 s hole (129.5→156.5)** —
  direct proof the ack never arrived. Sender ate the full **17.5 s RTO**
  (`zero-progress ARQ round 1 (rto)`), resent, and the SAME frames decoded
  **5/5 q=0.96** once the descriptor was finally read. **28.2 s between useful
  acks; 17.6 s of airtime delivered zero bytes.**
- **Why all three half-duplex guards failed at once** (this is the important
  part — no single check is missing):
  1. **F176 geometry air-gate** — `refreshBurstAirEnd()` computes
     `burst_data_start_abs_ + N*burst_min_block_` from the SAME stale
     `fixed_frame_codewords_`, so it published a short air-end; and it is
     **zeroed at finalize** (`streaming_burst_interleave.cpp:1236`), so a
     *premature* finalize disarms the very gate meant to catch it.
  2. **CCA `channelBusyForTx()`** — read `idle=1` at t=141.57 mid-burst: the
     channel was in a genuine ~7 dB fade trough (rms 0.077 vs thresh 0.152).
     Energy carrier-sense cannot be the interlock here (already documented at
     app.cpp:745).
  3. **`rxSignalActive(1600)`** — anchored on SYNC events, and a burst group is
     sliced from one sync, so it was 4.3 s stale by ack time.
  The deferred-ack path fired **once in the whole 287 s run**, and not here.
- **Frequency / cost.** Missed-descriptor groups vs zero-decode groups across
  4 captured runs: debug 2/2, xfer_1 0/0, xfer_2 0/0, xfer_3 3/2. Both debug
  failures land immediately after a `DESC-SWITCH`. ~35 s of a 287 s transfer
  ≈ **12%**. NOT strictly 1:1 — xfer_3 burst#26 missed its descriptor and still
  decoded 5/5, which fits: a missed descriptor is harmless when the geometry
  did not actually change.
- **FIX DIRECTION — and two traps that make the obvious patches WRONG:**
  - ❌ *"Refuse to arm without a descriptor."* Strictly removes the corrupted
    slice, but **does not fix the stall** (sender still RTOs), and it **kills a
    load-bearing behaviour**: a failed 0/N group deliberately still emits a
    no-progress tone-ack = the fast NACK that
    `BUG-ANCHOR-WAIT-NO-ACK-STALL` was fixed to provide. Burst#21 in the same
    run was also geometry-broken but its ack landed AFTER key-down (receiver was
    running behind) → sender resent immediately, ~9 s not ~28 s. Refusing to arm
    would convert those cheap cases into full RTOs.
  - ❌ *"Publish a maximally-conservative air-end when geometry is unknown."*
    The deferred-ack deadline **DROPS** the ack if air still appears to be
    arriving (F127, app.cpp:2966) — an over-large air-end manufactures dropped
    acks, i.e. worse.
  - ❌ *"Single-chirp anchor fallback"* (the up-chirp WAS detected at corr=0.671
    when the down-chirp match failed) — **WITHDRAWN 2026-07-28, operator-caught:
    this breaks low-SNR sync.** The dual chirp does two irreplaceable jobs.
    (a) *CFO/timing decoupling*: slope = 2400 Hz / 500 ms = 4800 Hz/s →
    **10 samples per Hz** (matches the log's `cfo_to_samples=10.0`). The SUM of
    up/down positions gives timing with CFO cancelled; the DIFFERENCE gives CFO.
    One chirp collapses both into one unknown — ±3 samples at connected warm CFO
    (±0.3 Hz), but ±500 samples at acquisition (±50 Hz). (b) *False-alarm
    rejection — the decisive one.* Measured on this run: accepted dual-verified
    syncs n=108 **mean corr 0.894, min 0.587**; up-found/down-MISSING n=27
    **mean corr 0.848, max 0.965**. The distributions overlap almost entirely —
    an up-chirp at 0.965 had NO valid down-chirp. **Correlation magnitude is not
    a discriminator; the gap test is the whole discriminator.** Any single-chirp
    threshold rejecting the 0.965 false peaks also throws away real 0.587
    anchors. The burst#10 up-chirp at 0.671 sits BELOW the failed-test mean and
    was most likely a fade false peak, not the real anchor.
  - ❌ *"Announce the next group's geometry one group early"* (extend the
    `BURST_FLAG_NEXT_LIGHT_ANCHOR` next-group pattern). Two blockers:
    `ControlFrame::PAYLOAD_SIZE = 6` is fully consumed by the descriptor
    (`payload[0..5]`), and more fundamentally **the sender cannot know the next
    rung** — the switch is TRIGGERED by the receiver's ACK rate_hint
    (`detected group_seq=36` → `Code rate changed` → `RX-AUTHORITY obey`, all
    within 10 ms). There is no lookahead to carry.
  - ✅ **USE THE COMMANDED GEOMETRY (recommended; operator-simplified).** The
    receiver IS the rate authority — it issued `rate_hint=4` at t=134.25 and so
    knew the sender's next geometry BEFORE the sender did. On a missed
    descriptor it should slice with **its own commanded rung**, not the latched
    one. The single ambiguity is whether the sender HEARD the command (the
    command rides in the tone-burst ack; if that ack was lost the sender never
    switched and is resending the OLD geometry — applying the commanded rung
    there would mirror the bug). That is directly observable from arrival
    cadence, and **the discriminator + threshold already exist in the code**
    (`kTimeoutBatchGapSamples = 15 s`, streaming_ofdm_decode.cpp, justified
    in-comment as steady-state ≤ ~11.5 s vs ack-RTO ≥ ~19 s):
      * missed descriptor + steady-state gap → **use the commanded rung**
      * missed descriptor + post-RTO gap → sender never heard it → keep latched
    **Measured separation on this run: steady-state groups 7.00-13.33 s (n=24)
    vs post-RTO resends 19.43/20.01 s (n=2) — disjoint, 15 s sits between.**
    Both failing groups (#10 at 8.53 s, #21 at 10.75 s) were STEADY-STATE, i.e.
    the sender had switched and the commanded geometry was correct — **both
    would have been fixed.** No wire change, no second decode, no new constant,
    and it touches neither the chirp anchor nor the ack gate.
    (Superseded a two-hypothesis decode-both-and-pick-by-LDPC-parity design —
    unnecessary hedging against an ambiguity that is already observable.)
- **✅ IMPLEMENTED 2026-07-28, then scoped 2026-07-29/2026-08-04.** The separate
  defect (A) guard is unconditional. Broad commanded-rung reconstruction is
  default-OFF after its live engagement/null-control findings. The exact
  same-rung 8PSK R2/3 cw4/Z81 and QPSK R3/4 cw3/Z81 restoration is default-active
  only for BI0 and only after that geometry has already been learned from a decoded
  descriptor; it retains the authority, declined, identity, and cadence gates.
  BI0 proves exact physical `N` from the CRC-protected tail, never from stale
  configured count; its search and half-duplex air-end interlock use a conservative
  sender-policy ceiling. BI1 fails closed until an independently decodable outer
  `N`/tail signal exists. The three ❌
  routes each have a
  demonstrated regression or a broken premise and stay rejected. Sites:
  `ofdm_link_adaptation.hpp` (pure geometry query), `ofdm_chirp_waveform.cpp`
  (delegates to it + a latent `initComponents` z-reassert fix),
  `streaming_decode_policy.hpp` (knob + the ONE 15 s cadence constant),
  `streaming_decoder.hpp` (`commanded_rung_idx_`, `learned_rung_geometry_`,
  `last_group_start_abs_`), `streaming_ofdm_decode.cpp` (resolver + truncation guard
  + marker arm + descriptor learn), `streaming_sync_acquisition.cpp` (readiness
  mirror), `streaming_burst_interleave.cpp` (late-join cadence stamp),
  `modem_engine.cpp` (ack snoop). Gate: `tests/test_burst_stale_geometry.cpp`.
  **Rig validation still owed** (interleaved MPG@20 A/B).
- **⚠ THE PREMISE NEEDED TWO MORE GATES — "we commanded X" is NOT "the sender is at
  X" (adversarial review, 2026-07-28).** The ✅ route above states the single
  ambiguity is whether the sender HEARD the command. That is wrong: it may hear it and
  still not obey. `Connection::maybeObeyAuthorityCommand` declines a standing command
  on FIVE paths — `!rateAdaptationActive()` (`ULTRA_LOCK_RATE`); `mode_change_pending_`;
  a locally-disabled rung SNAPPED to a different index; an **UP command deferred to a
  clean send boundary** while its TX window drains, which explicitly does *not* arm
  dedup ("the re-carried command must retry") so it can stand un-adopted for many
  groups while the receiver re-stamps it on every ack; and `tryDescriptorModeSwitch`
  falling back to the legacy MODE_CHANGE round trip. Arming an un-adopted command
  measured **5/5 → 0/5** on an otherwise healthy group in-tree, i.e. the fix
  destroying exactly the case this entry documents as harmless (xfer_3 burst#26).
  Two gates, both derived from the sender's own obey logic, not tuned:
  **DEMOTE-ONLY** (the sender defers only `isFasterMode`; a demote obeys immediately,
  and the measured failure 8PSK R2/3 → QPSK R3/4 is a demote) and **DECLINED** (a
  decoded descriptor announcing a rung ≠ the standing command is direct wire evidence
  of non-adoption). Pinned by trials (C) and (D) of the gate test.
- **Review findings REJECTED, with reasons** (do not re-file):
  * *"`burst_min_block_` from the learned cw can be wrong because the sender's
    coherence walk moves cw within a rung."* Real mechanism, but a wrong cw degrades
    to exactly today's failure (wrong stride, group destroyed) and self-corrects at the
    next decoded descriptor; the reviewer's demonstration of it was actually the
    un-adopted-rung case, now gated. Deriving cw instead of learning it needs the
    sender's fading-index input, which the receiver does not have.
  * *"Publish the commanded rung at RF emission, not at ack encode."* Real (the ack can
    be parked ≤12 s in a single lossy slot). Not worth the plumbing: a dropped ack ⇒
    sender RTO ⇒ the cadence guard fires; an overwritten ack ⇒ the newer one carries the
    same-or-newer command and we store latest-wins; any residue is caught by DECLINED.
  * *"Narrow guard (A) away from `PendingCodewords`."* Rejected — that IS the
    descriptor-declared group start, i.e. where the guard is most needed. The stall
    concern is answered instead by bounding the hold on PROGRESS.
  * *"The `initComponents` z re-assert is not inert at z=81."* Kept. It is a strict
    no-op at the default z=27, and at z=81 the OLD behaviour was incoherent by
    construction (the waveform said 81 while its own demodulator said 648).
- **IMPLEMENTATION NOTES (2026-07-28 — path mapped; the "blocker" DISSOLVED, see
  the ⚠ item).** Do not re-derive these:
  - *Getting the commanded rung to the decoder needs NO protocol-layer change.*
    The tone-burst ack carries it and is built by the StreamingEncoder
    (`ToneBurstAck encoded: ... rate_hint=4`); encoder and decoder are both owned
    by ModemEngine. Full index = `rate_hint | (rung_cmd << 3)`
    (connection.cpp:445-446), → `coherentRungFromIndex()` → mod/rate.
  - *Do NOT try to derive cw/frame from the rung.* It is not rate-derived
    (8PSK R2/3→12, QPSK R3/4→8, QPSK R2/3→8) and the real derivation is
    `applyDataMode`'s `new_cw` parameter deep in the connection layer. Instead
    **learn the table from descriptors already received** — the decoder sees
    `cw/frame`+`lifting_z` per rung on the wire. Verified sufficient for both
    failures: QPSK R3/4→8 CW was learned at t=53.7 (failure at 137.6) and
    QPSK R2/3→8 CW at t=73.8 (failure at 260.2). No entry → fall back to today.
  - *Existing RX-side adoption hook*: `Connection::onDescriptorModeChange(mod,
    rate, cw_per_frame)` (connection.cpp:6011) already runs the RX subset of a
    mode change (window/timers/chunk capacity) — a synthesized geometry should
    call it too, or the receiver keeps the old ARQ window.
  - ⚠ **"OPEN BLOCKER" — DISSOLVED 2026-07-28, it was not real.**
    `getMinSamplesForCWCount` is closed-form in scalars and its ONLY live-object
    read (`getSamplesPerSymbol()`) is INVARIANT across the profile change being
    predicted: `configure()` rewrites only modulation / code_rate / use_pilots /
    pilot_spacing, and `initComponents()` rebuilds the modulator from the
    unchanged fft_size / cp_mode / symbol_guard. So an explicit-params query
    (`ofdm_link_adaptation::minSamplesForCWCountExplicit`) needs no live object,
    no deferred `configure()`, and cannot reach `HilbertTransform::process`.
    **The REAL blocker was different and bigger:** the stale call has THREE
    consumers per group (the readiness mirror in `checkIfReadyToDecode`, the
    slice length `full_frame_samples`/`frame_len` in `decodeCurrentFrame`, and
    `burst_min_block_` at the marker) and the first two run BEFORE the marker
    block — so fixing only `burst_min_block_` (the line this entry cites)
    misaligns the whole group. All three now resolve one tuple. Also: frame 1 is
    necessarily demodulated with the OLD profile, so its soft bits must be pushed
    as a zero-LLR ERASURE of the correct width or the burst deinterleave throws
    and the whole group is dropped. Original text kept below for the record:
  - ⚠ (original) **reconfigure ordering.** The descriptor path cannot apply a
    mod/rate change inline: it sets `pending_descriptor_mod_/rate_` and DEFERS
    `configure()` to the top of the next `processBuffer` because doing it inline
    swapped `modulator_/demodulator_/chirp_sync_` under live references →
    **SIGSEGV in HilbertTransform::process** (ultra_gui-2026-05-28-000112.ips,
    streaming_ofdm_decode.cpp:~838). That deferral is safe for a real descriptor
    (it is its own frame, so the switch lands before the marker frame), but the
    synthesized case IS the marker frame: `burst_min_block_ =
    getMinSamplesForCWCount(fixed_frame_codewords_)` (line 1533) needs the NEW
    profile at arm time, and `getMinSamplesForCWCount(int)` reads the configured
    profile internally — there is no explicit-params overload. Resolve by adding
    a pure geometry query (cw + mod + rate + z → samples) that does not touch the
    live waveform objects, THEN arm. Partially applying the geometry here — new
    cw with the old profile — would reproduce this very bug from the other side.

### BUG-ANCHOR-WAIT-NO-ACK-STALL (OBSOLETE 2026-12-06; opened 2026-07-14): marginal-SNR bursts rejected in full-anchor-wait emitted no ACK

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: the keepalive knobs (`ULTRA_KEEPALIVE_ACK`,
`_MS`) were deleted in 8fe92b8f (2026-11-29), and the connected group-start search is the
frame-structure detector since R15 (2026-12-04): the "Full-anchor wait rejected DATA fallback" path
(`sync_controller.cpp:780-785`) now runs only during handshake confirmation, for an announced 500 Hz
chirp and in handshake-less receivers. The 44 s RTO / window-16 numbers are stale. A missed group start
that leaves the receiver silent until the RTO would be a new entry.

_Filed as:_ BUG-ANCHOR-WAIT-NO-ACK-STALL: marginal-SNR bursts rejected in full-anchor-wait emit NO ACK →
sender 44 s RTO stall (THE marginal-SNR throughput lever, quantified ~+30%)

- **Discovered/quantified 2026-07-14 (operator-caught "we didn't even ACK at
  SNR 25"; MPG@25 natural batch F279-F283).** The receiver, while in
  full-anchor-wait, runs a light DATA sync on each incoming burst. At marginal
  SNR the burst-head correlations arrive at **0.15-0.32**, below the
  weak_accept floor (~0.44-0.45, `signal_policy.hpp` evaluateLightSyncCandidate
  :262-278 requires corr ≥ max(weak_floor 0.45, min_confidence-0.08)). So the
  burst is REJECTED (`Full-anchor wait rejected DATA fallback`,
  sync_controller.cpp:817), in streaks of 2-5. A rejected burst never reaches
  group-decode → **NO ACK is emitted** → the sender waits its full RTO
  (**44.68 s** at window-16, burst airtime 21.5 s × 2) before resending as a
  full-anchor burst the receiver finally accepts.
- **Cost (measured):** each stall ≈ 44 s dead air. MPG@25 batch: goodput
  inversely tracks CW-fails/stalls — F283 clean (4 fails) = **2.81 kbps** vs
  rough F281 (1015 fails) = 1.38; mean 2.16. Eliminating the stall lifts the
  mean toward the ~2.8 clean-epoch ceiling ≈ **+30% at this SNR** — bigger than
  any PAPR/QAM lever. Forensics: ~/Documents/ultra_forensics/{F283_mac,nat25_pi5}.log.
- **KEY (the elegant fix): even a FAILED (0/N) decoded group still emits a
  tone-burst ACK with the cumulative base UNCHANGED** ("no progress, resend") —
  which breaks the 44 s silence and gets an immediate resend. So the receiver
  does NOT need to decode the weak burst; it only needs to NOT be silent.
- **Status (2026-07-14): v1 SHIPPED (keepalive ACK, ULTRA_KEEPALIVE_ACK default
  off, fc75b5b+). Mechanism confirmed on rig (fires 1-2×/transfer on the
  stall), safe (ctest clean, cannot cause fails), but the 25 s threshold
  catches the stall late and the A/B was epoch-noise-dominated (inconclusive,
  faint positive in the one clean pair). NEXT = v2: ULTRA_KEEPALIVE_ACK_MS
  ≈ 8-10 s (safe — routes through listen-before-ACK, mid-burst fire is
  deferred; catches the stall ~15 s earlier) + many-pair rig A/B; then flip
  default-on. See CHANGELOG 2026-07-14.**
- **Fix approaches (protocol/sync path, rig-validate; ACK
  contract has regressed before, build carefully):**
  1. ACK-LIVENESS ACCEPT: when a burst is rejected in full-anchor-wait but
     light_found with clear energy (corr above a low floor, e.g. 0.15 — a real
     burst, weak sync), still let it into the decode path so a group-ACK (even
     0/N) is emitted. Risk: false-lock on noise / misaligning the next real
     sync — bound with an energy floor + the correct-base 0/N ACK is harmless.
  2. IMMEDIATE ANCHOR-NACK: on reject-with-energy, send a bare "resend full
     anchor" tone NACK immediately (needs a group-less NACK tone type). Cleaner
     semantically, more protocol surface.
  3. RTO CAP for the anchor-reject case: the receiver knows instantly it can't
     sync; the sender shouldn't wait 44 s. (Blunt; approach 1 is better.)
- Related: [[project_turnaround_rxq_defeats_warmsync]] (warm-sync defeat /
  echo-clear), the ACK-contract family.

### BUG-FILE-CRC-MISMATCH: complete 51200/51200 file assembled with WRONG CONTENT (P0)

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-05): no bit-flip salvage
(`frame_v2.cpp:1695`); CRC32 table corrected (`file_transfer.cpp:35/57`).

- Status: **FIXED 2026-07-05 late evening.** Root-caused by 3-agent forensics (write-map + code audit + adversarial verify) over the preserved run; rig gate LIFTED.
- Mechanism (confirmed, single event in all logs): the LDPC false-positive BIT-FLIP SALVAGE (frame_v2.cpp Case 2). Under status.allSuccess() every CW is a VALID codeword, so the true error is a codeword DIFFERENCE (>= d_min, tens of bits) — a 1-bit "repair" can never be genuine there. The salvage searched ~5k bit positions for a 16-bit CRC syndrome match (~7.8% collision odds vs garbage), hit one at t=38.4 ("FALSE POSITIVE RECOVERED (1-bit flip frame byte 584 bit 3)"), and delivered a corrupted 616-byte chunk (file[616:1232), seq=2) that was ACKed and never resent. Receiver assembly was proven flawless (78 chunks, perfect tiling, all era boundaries exact ACK-edge requeues).
- Fix: ALL bit-flip salvage removed (1-bit, CRC-bit, 2-bit-suspect, Case-1 header search) — completes the 2026-03-15 removal of the 3/4-bit searches that had already caused file corruption (the 1-bit search was wrongly exempted as "exact"). The min-sum re-decode fallback KEPT (it can converge to the TRUE codeword; full frame CRC gates it). Detected false positives now fail the frame; ARQ resends.
- BONUS FIND, also fixed: the vendored CRC32 table had TWO corrupted entries (111: 0xDD0D7A9B->0xDD0D7CC9, 245: 0xCDD706B3->0xCDD70693 — independently re-derived from the polynomial). The file "CRC32" was non-polynomial (linearity broken, burst-detection guarantees void) but self-consistent between stations, so transfers verified — and it still caught this corruption. Wire note: both ends rebuild together.
- Validation: gate run PASS CRC-clean, 0 false-positive events; full ctest green. Prior PASSes confirmed genuinely clean (the gate CRC-checks every run; this was the only false-positive event in any preserved log).
- Evidence preserved: `/tmp/campaign_3000/PRESERVED_crc_mismatch_run/` (gate run good@20 s42, RX-AUTHORITY + anchor-CFO-fix v1 build). `FileTransfer: CRC mismatch (got=CC1983F9 expected=BFD6400B, size=51200/51200)` at t=268.7 — full size, wrong bytes, every fabrication guard silent.
- Run context (suspect factors, unproven): 5 authority mode moves + 8 crater'd groups + requeue-rewinds; heterogeneous chunk sizes across rate changes writing overlapping offsets is the prime suspect class (BUG-FILE-REQUEUE-OFFSET's sibling: content, not resume-point). Frame-CRC-passing constellation corruption is considered implausible (would need many simultaneous CRC collisions). HARQ cross-era combining is second suspect (soft_combine_harq_.clear() coverage on descriptor-committed moves).
- Investigation entry point: reconstruct the file's wrong byte ranges (diff against qam16_50KB.bin), map to chunk offsets/eras, find which transmission wrote them.

### BUG-ANCHOR-CFO-KILL: connected full-chirp re-anchor CFO seeding killed 25% of full-anchor groups at 16QAM (0/N, all frames)

**Moved from Active Issues 2026-12-06 (triage): FIXED** (committed a1d3104b, 2026-07-05): outcome-owned
certification lives in `CFOTracker::certifyWarm` / `applyBurstDecodeOutcome`
(`cfo_tracker.hpp:101-130`); `revokeWarm` was deleted as dead (991e9b06); the certificate rules changed
again in e44be0f0.

- Status: **FIX v2 IN TREE 2026-07-05 (uncommitted), gate validation in progress.** Root-caused by 3-agent forensics over 4 gate runs (61 FULL groups: 15 fail vs 19 LIGHT: 0 fail; causal A/B sticky-G13 vs climb-G13 same trough; the one LTS-refine firing flipped a failing group to 5/5 iters=1).
- Mechanism: the full-anchor path seeds the whole group's CFO from the chirp gap estimate (sigma 0.3-1.15 Hz phantoms under fading) instead of the warm pilot-tracked value (<0.1 Hz); the drift clamp has a sub-1 Hz blind spot; the LTS residual refine is structurally gated off on fading (cv>=0.20); the poisoned burst_cfo_ rotates every frame -> 16QAM (~10 deg margin) dies group-wide with confident-but-rotated LLRs.
- Fix v1 (warm-keep alone) FAILED its gate run: the noisy chirp was accidentally load-bearing as the tracker's re-center — burst-frame pilot ingest runs BEFORE any LDPC verdict, so crater stretches walk the tracker (measured -0.10 -> +0.29) and v1 removed the only correction. Fix v2 adds outcome-owned certification: a delivered group certifies the warm value (certifyWarm), a 0/N group revokes it (revokeWarm) -> next full anchor re-centers from the chirp. Cold/idle/PING/MC-DPSK/narrow unchanged.
- Residual (separate lever): ~13% of full-anchor groups die to genuine deep nulls under cross-frame interleave (class A) — no CFO fix touches those.

### BUG-TONEACK-FABRICATION: phantom tone-ACK detection fabricated cumulative delivery of 6 undelivered frames — silent 3.7KB file hole + 9.5-min zombie stall (F116)

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-05): all four layers present
(`tone_burst_ack_monitor.cpp:327`, `selective_repeat_arq.cpp:1584`, `connection_data.cpp:1497-1504`,
CTest `ArqToneburstFabrication`).

- Status: **FIXED 2026-07-05 (4-layer, unconditional — data integrity, no knob).** Root-caused from F116 rig forensics + 5-agent adversarial verification (workflow wf_1e79fe9e).
- Failure shape: rig 50KB transfer died with receiver FileTransfer stuck at `expected=34944` while BOTH ARQ ends stayed "consistent" — sender fully ACKed → "payload drained" → 900s-grace auto-disconnect; receiver kept ACKing everything it saw. Bytes 34944..38688 (exactly the crater'd 8PSK group) were never retransmitted by anyone. No error surfaced anywhere.
- Trigger: ToneBurstAckMonitor false positive on STALE AUDIO. The post-detection `consume_until` omitted `tail_base` (window-relative offset used as buffer-relative) → the decoded burst stayed re-scannable; a later cadence tick re-decoded the peer's old 12ms ACK at the 50ms rung (duration aliasing) and fluked Costas+Hamming+CRC-12 (1/4096/candidate) into `group_seq=5/type=NACK/mask=0x7E02` — 60k samples BEHIND the previous detection. The {12,25,50,100}ms multi-rung scan (2026-06-15) is the false-positive surface.
- Amplification: `SelectiveRepeatARQ::onToneBurstAck` nearest-mapped the 6-bit value onto the seq space → base=69, a seq NEVER SENT (nothing consulted `tx_next_seq_`); freshness guard passed (13 ≤ window+1); the cumulative walk retired all 6 in-flight slots firing `on_send_complete(true)` each → FileTransfer ledger popped irreversibly → every later `requeuePendingChunks()` resumed at 38688, past the hole. `tx_base` also advanced PAST `tx_next` (split window) so every real ack afterwards read as stale.
- Fix (all unconditional):
  1. `tone_burst_ack_monitor.cpp` — consume coordinates fixed (`tail_base + offset + needed`) + stream-MONOTONICITY guard (a detection at/behind the previous one is a stale-audio re-decode → dropped, WARN).
  2. `selective_repeat_arq.cpp onToneBurstAck` — SUPPORT-CONSTRAINED decode: an ack can only reference `[tx_base-1, tx_next-1]`; span ≤ window+1 < 64 ⇒ the 6-bit decode is unique inside the support; outside = prior probability zero → DROP as ack-loss (RTO recovers). Never nearest-map.
  3. `connection.cpp onToneBurstAck` — Nack-TYPED detections consumed whole before the ARQ/rate-controller/drive-advisory (nothing on the unified path emits type=Nack; the WAITING-REBASE voice's group_seq is a different sequence space).
  4. `handleAckFrame` — never-sent guard on the shared ack path (covers corrupt control-frame SACKs too) + structural invariant `tx_base != tx_next` in the cumulative walk. New stat `fabricated_acks_dropped`.
- Regression: `tests/test_arq_toneburst_fabrication.cpp` (4/4: exact F116 repro, 64-value property sweep, control-path fabrication, legit-ack preservation).
- Residual: a corrupt control-frame SACK could still phantom-retire WITHIN the sent window (needs an LDPC+frame-CRC fluke — astronomically rarer than the tone path).

### BUG-FALSE-COMPLETION-FAMILY (STRUCTURALLY CLOSED 2026-07-07 — F218 completion gate): chunk-count completion drifted three separate ways; the ARQ is now the ground truth

**Moved from Active Issues 2026-12-06 (triage): FIXED** (structurally, 2026-07-07): the completion gate
(`setCompletionGate`, `connection.cpp:161-162`; `file_transfer.cpp:267-290`).

- Status: **BELT LANDED (F218, third family member).** F218: sender declared
  "Transfer complete (1.43 kbps)" on an ack that retired only thru seq 89 with
  **10 frames in flight** (salvage OFF — a different count leak than F181),
  went idle, receiver stranded at 93 % rcvd / 88 % assembled. Evidence:
  ~/Documents/ultra_forensics/F218_{mac,pi5}.log.
- **Structural fix:** `FileTransferController::maybeCompleteSend()` +
  completion gate injected by the Connection (`arq_.getTxInFlightBytes()==0`).
  The chunk ledger can say done, but completion DEFERS while any frame is in
  flight — state stays SENDING, RTOs keep retransmitting the holes, and the
  gate re-checks on every retiring ack (handleArqTxBaseAdvanced). Every count
  drift in this family is now non-fatal by construction.
- **Open (low prio):** the specific F218 count leak (which path over-counted
  chunks_acked_ / under-counted sent across the 16QAM re-encodes) — forensic
  from the preserved logs; the gate contains it regardless.

### BUG-SACK-DURABILITY-RESIDUAL (DEFUSED 2026-07-07; root-cause narrowed): F181 reproduced the sender-complete/receiver-stranded wedge WITH the F168 deliver-before-discard fix active — a third loss path exists

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-24): never-shrink insert in both maps
(`file_transfer.cpp:614-623`, `:680-684`); `ULTRA_SACK_SALVAGE` deleted in 8fe92b8f, so the sender-side
skip no longer exists.

- Status: **OPEN — observed 2026-07-07 F181 (final batch, MPG@20).** Sender
  "Transfer complete 1.37 kbps" (salvaged ranges [1824,3048) at t=82); receiver
  logged ZERO file-progress marks in 900+ s (contiguous prefix stuck < 25 %)
  and died on the scenario timeout. The two patched discard sites (epoch
  adoption + RX setCodeRate) log salvages — 13 epoch/salvage-class lines
  present — yet the low-offset bytes never reached the receiver's file prefix.
- **Suspects (unverified):** (a) a THIRD RX-slot discard path (full arq reset?
  partial-slot clear?) that drops buffered FILE payloads unlogged; (b) sender
  slots marked `acked` by a STALE-EPOCH SACK (epoch-echo gating hole) so the
  salvage skipped ranges the receiver NEVER confirmed in the new era; (c) the
  salvage delivered but FILE_START/offset bookkeeping rejected the write.
- **Evidence preserved:** ~/Documents/ultra_forensics/F181_{mac,pi5}.log.
- **DEFUSED (same night):** forensics narrowed it — the sender skipped
  [0,456) (the file's FIRST chunk) on a SACK mark for a frame the receiver
  PROVABLY never had (prefix pinned at 0; receiver spent that era ack-silent/
  UNANCHORED, so it could not have SACKed anything → the mark was
  era-corrupted/phantom). The sender-side skip now defaults OFF
  (`ULTRA_SACK_SALVAGE=1` re-enables for measurement); SACKed ranges are
  re-sent and the receiver dedups by offset — the stranded-file class is
  structurally closed. Receiver-side deliver-before-discard stays (pure
  benefit; the rate-change site now logs its salvages for forensic parity).
- **ROOT-CAUSED + FIXED 2026-07-24 — it was NOT a phantom mark.** Forensics over
  F181_{mac,pi5}.log + code settled all three suspects:
  - **(b) phantom/era-aliased SACK mark — REFUTED for F181.** Only 3 epoch bumps
    (0→1→2→3), no mod-4 revisit; the deciding ACK carried epoch 0 == `tx_epoch_` 0
    nine seconds BEFORE the first bump (so it passed the era gate legitimately), and
    it came from the seq-verified bitmap loop, not the cumulative walk (which
    executed zero iterations). The mark was CORRECT.
  - **(a) receiver destroyed legitimately-SACKed bytes — CONFIRMED, this is the
    destroyer.** `file_transfer.cpp` wrote both receive maps with a bare
    `map[offset] = Bytes(...)`. `chunk_size_` changes on every mid-stream rate/mod
    move, so the same byte offset re-arrives SHORTER on the new grid and the
    assignment destroyed the longer copy's tail: a 456 B chunk at offset 0 was
    replaced by era-1's re-gridded 408 B chunk ⇒ `[408,456)` ceased to exist ⇒ 103
    chunks stranded behind a 48-byte hole. **This was LIVE on the default path** (no
    knob) — the salvage only made it permanent by skipping the re-send.
  - **(c) FILE_START/offset bookkeeping — REFUTED as cause; it is the exposure.** The
    missing FILE_START only ROUTED the bytes into the staging map; the contiguous-edge
    rule then stranded everything behind the hole.
  - **FIX:** NEVER-SHRINK insert in both maps (offsets are absolute into one immutable
    `tx_data_`, so the longest entry at an offset is a strict superset — keep it);
    receiver byte coverage is now MONOTONE. Plus the missing slot-identity guard in the
    ARQ cumulative walk. Regressions
    `test_receiver_coverage_never_shrinks_on_regrid_out_of_order` +
    `test_prestart_staging_coverage_never_shrinks_on_regrid` reproduce the stranding
    (fail-before/pass-after proven). See docs/CHANGELOG.md 2026-07-24.
- **`ULTRA_SACK_SALVAGE` stays DEFAULT-OFF — structural, not caution.** A sender-local
  decision to PERMANENTLY never send a byte needs evidence that is byte-domain,
  monotone and era-independent. `slot.acked` is frame-domain, era-relative (2-bit echo)
  and retractable by the receiver's own discard paths; the only monotone byte-domain
  evidence the sender holds locally is the cumulative retirement point, which IS the
  requeue resume offset — so gating the salvage on trustworthy local evidence makes it a
  no-op. Safety requires receiver-authored byte-domain evidence on the wire, and the
  tone-burst payload is SATURATED at 44/44 bits (+1 bit ⇒ 5 Hamming blocks ⇒ 30→38
  symbols ⇒ +27% ACK airtime, lockstep break) for a ~1 s/transfer prize. Not worth it;
  the stranded-file class is closed on the receiver side instead.

### BUG-ALC-NOISE-REF-CONTAMINATED (FIXED 2026-07-25): the RX level meter measured SIGNAL as noise and pinned a false LOW, ramping TX drive into compression

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-25): `floor_noise_rms` reference
(`streaming_burst_interleave.cpp:1198-1212`), idle-noise feed gated on `!rxSignalActiveWithin(12000)`
(`streaming_sync_acquisition.cpp:1399-1402`).

- Status: **FIXED 2026-07-25.** Two independent defects; the meter was wrong, the rig levels were fine.
- **Symptom (rig, MPG@20, xfer_1):** `[ALC-RX] headroom_db` sat at **-4.4 dB** (median) — signal
  apparently BELOW the noise floor — for 18 of 25 groups, producing a permanent `verdict=LOW`.
- **The signal was never the problem.** `data_rms` held rock-steady at 0.073-0.085, `cf_db`
  11.0-11.3 (healthy crest factor, no clipping), `peak` ~0.30. Only the NOISE reference moved:
  it ratcheted `0.0295 -> 0.0826 -> 0.0699 -> 0.1380` and LATCHED at 0.1380.
- **The arithmetic that settles it:** at `data_rms = 0.0824` on a 20 dB S:N channel, true noise
  is `0.0824/10 = 0.0082`. The meter used **0.1380 — +24.5 dB above anything the dial can
  physically produce.** That is not a channel; it is signal. Cross-check on the same transfer:
  LTS usable SNR 10.6-18.5 dB and decision-directed EVM median 9.9 dB, both healthy. The ALC was
  the only meter claiming a fault.
- **Defect 1 — wrong statistic.** `streaming_burst_interleave.cpp` used
  `IdleNoiseSNREstimator::Snapshot::normalized_noise_rms`, which is literally THE MOST RECENT
  window: one contaminated window becomes the reference instantly and persists. The estimator
  already computes `floor_noise_rms` (min over the last `kFloorWindowCount`=15 windows) — the
  correct statistic, because contamination can only ADD power and so can never pull a minimum
  down. Now consumed; the latest-window value is still logged alongside so contamination stays
  visible in a rig trace.
- **Defect 2 — contaminated input.** `streaming_sync_acquisition.cpp:891` fed the raw
  `search_buffer` into `observeIdleNoiseCandidate()` on the branch taken when the sync search
  found NO frame. Mid-transfer that does NOT mean the air is quiet: the buffer can hold this
  station's own tone-burst ACK tail, the multipath echo of the burst just received, or a burst
  the search failed to lock. Now gated on `!rxSignalActiveWithin(12 s)` — decoder EVIDENCE of
  quiet, covering a full burst cycle. (The sibling call site was already guarded in spirit: its
  comment warns "a prefix can contain an undetected earlier transmission's tail, which would
  over-read the floor".)
- **Why it mattered on real hardware:** the false LOW drives the sender's software-ALC to ramp
  `tx_drive` 0.500 -> 0.700 (**+2.9 dB**). On IONOS that is merely useless (an S:N machine — the
  noise tracks the drive, so measured EVM moved 11.04 -> 11.00 dB, i.e. ZERO gain), but on a real
  radio it pushes the PA into ALC compression and actively degrades the link. Latent hardware bug.
- **VERIFIED live on the rig after the fix:** noise reference **0.0302** (stable, was 0.1380
  latched), headroom **+8.4..+9.0 dB** (was -4.4), `data_rms`/`cf_db`/`peak` unchanged —
  confirming the signal was always healthy. Transfer 51200 B CRC-clean, 1.67 kbps, md5 match.
  Full ctest 88/88.
- **Residual (not fixed here):** the verdict still prints LOW because `alcLowHeadroomDb()` sits
  above ~9 dB. That is now an HONEST reading of genuinely modest headroom rather than a
  fabricated one; whether that threshold is correctly placed is a separate open question.

### BUG-COHERENCE-ESTIMATOR-STARVED (FIXED 2026-07-25): the Good/Moderate discriminator fed ZERO snapshots on the burst path since 2026-07-06

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-25): `(result.success ||
channel_evidence_ok)` (`streaming_sync_acquisition.cpp:203-205`). Its "blind CV fallback" is now the
12996a09 session index.

- Status: **FIXED 2026-07-25.** Root cause of the modem having no working channel-class
  discriminator — the estimator was never broken, it was STARVED.
- **Regression:** commit `1820987` (2026-07-06, "F142 census fixes") changed the single
  `addSnapshot` call site (`streaming_sync_acquisition.cpp:158`) from
  `if (std::isfinite(lts_mag) ...)` to `if (result.success && std::isfinite(lts_mag) ...)`.
  The F142 intent was correct (tone/false-lock snapshots with across-carrier CV ~3 had
  poisoned the score and pinned the ladder at R1/4 on a 24 dB link). But on the BURST path —
  the wideband file path — `populateDecodeMetrics` is handed a freshly default-constructed
  `DecodeResult` as a metrics TEMPLATE, built BEFORE the LDPC verdict exists, so
  `result.success` is **false by construction**. Net: ZERO snapshots on the only path that
  carries file data ⇒ `score_n_ == 0` ⇒ `coherenceScore()` returned a literal `0.0f` and
  `valid()` stayed false ⇒ `coherenceAdjustedFadingIndex` silently fell back to the blind CV
  for EVERY rate decision. Rig confirmation: **157/157** RX-AUTHORITY verdicts read exactly
  `coh=0.00` on BOTH MPG and MPM.
- **Measurement caveat worth remembering:** an earlier read of "coh mean 0.243, max 1.00" was a
  LOG-FIELD COLLISION — `channel_equalizer_lts.cpp:441` logs an unrelated CFO correlation as
  `coh=%.2f`. Always filter to the `RX-AUTHORITY verdict` line when reading the class input.
- **FIX:** `populateDecodeMetrics` takes an explicit `channel_evidence_ok` (defaults false, so
  unchanged call sites keep today's behaviour); the burst path passes its REAL per-frame
  verdict. The gate became `(result.success || channel_evidence_ok)` — F142's contract is
  intact (evidence still only from a successful decode), the burst path can now say so.
- **VERIFIED end-to-end on the faithful gate** (`gui_qso_scenario.sh`, 21 KB, seed 42):
  | channel | score | verdict | doppler | result |
  |---|---|---|---|---|
  | `--channel good` | **+0.606** | **[GOOD]** ✓ | 0.070 Hz (true Good ≈0.05 RMS) | PASS 2360 bps |
  | `--channel moderate` | **−0.285** | **[MODERATE/POOR]** ✓ | 0.000 Hz | PASS 830 bps |
  A 0.89 separation with the correct label on both, snapshots accumulating (24, 25 — was 0).
- **Note on `coherenceArea`:** a Stage-B change to route the CLASS decision through
  `coherenceArea()` was built and then REVERTED the same day. Independent re-simulation put it
  at d′≈3.0 with a **12.5% Moderate-read-as-Good** rate (the over-commit direction) vs the
  lag-1 score's d′≈8.5 — and the live Good-channel run above logged `area=-0.461 [MOD/POOR]`
  on a genuinely Good channel, confirming the misread empirically. The estimator header's claim
  that the area is "the radio-agnostic discriminator" is NOT supported; do not re-wire it
  without new evidence. Its ground-truth unit test feeds synthetic snapshots DIRECTLY, so it
  passes regardless of the production feed — it proves the maths, not the plumbing.
- Related and still open: [[BUG-FADING-INDEX-BLIND]] — the blind CV remains the FALLBACK
  whenever coherence is not yet valid (first ~31 frames), so a faster first-frame discriminator
  (demeaned |H|² frequency autocorrelation, d′≈11.4 at SNR 20 and available from frame 1) is
  still the right upgrade.

### BUG-FADING-INDEX-BLIND (OBSOLETE 2026-12-06; opened 2026-07-25): the fading index could not distinguish Good from Moderate

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE** as written. The across-carrier CV of |H| this
entry measured was replaced on 2026-12-05 (12996a09, CHANGELOG "the OFDM fading index needs no noise
model..."): the index is now the lag-1 autocovariance with the link's static response left out
(`src/ofdm/fading_index.hpp`), and by design it carries no Good/Moderate information
(`waveform_selection.hpp:90-95`); that axis is the Doppler-coherence verdict
(`coherenceAdjustedFadingIndex`, `connection_policy_channel.hpp:92-102`). The rung is chosen by the
receiver authority (latent controller + MI selector, no channel class, `connection_rate.cpp:186-232`),
so the anchor-column over-commit no longer drives craters. Residual, measured harmless: the connect-time
MC-DPSK index reads Moderate at 0.54-0.61, below `kFadingGoodMax` 0.76, so the 14 dB Moderate entry
floor rarely applies - and a Moderate session started on OFDM at 8-12 dB did as well as one started on
MC-DPSK (CHANGELOG 2026-12-04 "measured, no change: the wideband Moderate OFDM entry floor").

_Filed as:_ BUG-FADING-INDEX-BLIND: the fading index cannot distinguish Good from Moderate — it measures
the wrong physical quantity, so the Moderate/Poor anchor columns are effectively unreachable

- Status: **OPEN — measured 2026-07-25 on the IONOS rig against GROUND TRUTH.** Operator
  confirmed the dial setting; the IONOS manual (`docs/references/teensy_ionos_hf_manual_rev_2.03.pdf`,
  Fig 1/2 channel table) gives the physical parameters:
  WGN 0 Hz/0 ms · **MPG 0.1 Hz/0.5 ms (Good)** · **MPM 0.5 Hz/1 ms (Moderate)** ·
  MPP 1 Hz/2 ms · MPD 2 Hz/4 ms (spread is 2σ Doppler).
  So MPG→MPM is **5× Doppler and 2× delay spread** — the two channels the class boundary exists to separate.
- **MEASURED — the estimator does not separate them, and the sign is BACKWARDS:**

  | basis | MPG@20 (Good) | MPM@20 (Moderate) |
  |---|---|---|
  | fade-averaged (used by the RX-authority verdict) | mean 0.354, max 0.48, n=91 | mean ~0.35, n=88 |
  | single-frame (`LTS fading index`) | mean 0.686, **sd 0.875**, max 3.38, n=1309 | mean 0.526, sd 0.636, max 3.15, n=281 |

- **Root cause (`src/ofdm/channel_equalizer_lts.cpp:838-851`):** the index is the
  **across-carrier coefficient of variation of |H|** within one LTS observation
  (`raw_cv2 = var/mean²`, noise-corrected, `fading_index = sqrt(corrected_cv2)`).
  That is a *variance* statistic, and for a Rayleigh (Watterson) channel it converges to a
  CONSTANT — `CV = √(2−π/2)/√(π/2) = 0.5227` — **independent of delay spread and Doppler**.
  It answers "is this Rayleigh?", not "how dispersive / how fast". Every multipath mode is
  Rayleigh, so every multipath mode returns the same number. Single-frame values reaching
  3.38 (6× the physical ceiling) are estimator NOISE, not channel — sd is 1.27× the mean,
  consistent with the existing hygiene note that ">1.5 is a tone/noise snapshot, not a channel".
- **Consequence (this is the expensive part):** `selectCoherentOFDM` picks its anchor
  COLUMN by fading class. With the class pinned to GOOD on every multipath channel, the
  Moderate and Poor columns are effectively dead and the ladder uses Good-column rungs on a
  genuinely Moderate channel = systematic over-commitment. This is a standing crater source,
  independent of the +8.70 SNR offset. It also explains the anchor-skip gate's recorded
  puzzle ("the IONOS rig DISPROVED a PREDICTED coherence label: a Moderate channel read
  clean-Good for a whole ~60 s transfer") — that was NOT non-stationarity, it was this.
- **Note on `kFadingGoodMax` = 0.76** (raised from 0.65 on 2026-07-14 as the Good/Moderate
  ML midpoint): that change correctly killed the FALSE-Moderate flips coming from the noisy
  single-frame tail, and should stay. But the class centers it derives from
  (`kFadingCenterGood` 0.62, `kFadingCenterModerate` 0.90) both sit ABOVE the 0.523 Rayleigh
  asymptote, so on the fade-averaged basis the boundary can never be crossed. Raising the
  boundary was right; the underlying metric is the problem.
- **FIX DIRECTION — measure correlation STRUCTURE, not variance** (both are constant-free and
  radio-agnostic; we already hold per-frame `H` estimates from LTS + pilots):
  1. **Doppler / coherence TIME** — correlate frame *t*'s `H` vector with frame *t+1*'s.
     Frames are 1.27 s apart; MPG's Tc ≈ 3-4 s stays correlated while MPM's ≈ 0.6-0.9 s
     decorrelates. This is the **5×** axis — the cleanest separation and nearly free.
  2. **Delay spread / coherence BANDWIDTH** — correlate `H(f)` against `H(f+Δf)` and find the
     Δf where |corr| falls to 0.5. MPG ≈ 318 Hz vs MPM ≈ 159 Hz (6.8 vs 3.4 carriers per Bc
     at 46.9 Hz spacing) — a clean **2×**.
- **Also validates a design choice:** the group-size gate (`ULTRA_BURST_ESC_STREAK`,
  2026-07-24) was deliberately keyed on the delivery-driven clean-group streak rather than
  the fading index. Had it used fading, it would have been a compile-time TRUE. Any future
  channel-class gate must not trust this metric until it is replaced.

### BUG-SYNC-CURSOR-AHEAD: the sync cursor can run PAST live audio; the distance calc aliases that into a phantom ~50 s backlog, and the decoder fabricates a PING from zero-filled memory — FIXED 2026-07-30

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-30): the `unsearched <= total_fed_`
invariant (`sync_controller.cpp:390-413`) and `buffer_invalid` (`streaming_frame_policy.hpp:214/294`,
threshold now 1e-7) are in code; the source clamp became a defer / exact replay
(`deferSyncBeyondLiveAudio`, `streaming_sync_acquisition.cpp:873-910`).

**Symptom.** On the Pi 5 rig a handshake deadlocked for 420 s. The receiver's log claimed
the sync search had fallen far behind the antenna:

    [27.285] searchForSync: LOAD-SHED 2187129 samples (45.6 s) - search fell behind live

...when only 2.6 s of audio had EVER been fed to that decoder.

**The search had NOT fallen behind. It was 1.8 s AHEAD.** The 45.6 s figure is
`capacity - lead`, not a measurement. Forced reconstruction, no fitted parameters:
shed 2,187,129 + backlog_cap 124,800 = 2,311,929 = 2,400,000 - 88,071, i.e. a correlation
cursor 88,071 samples (1.835 s) past the write head.

**Three defects, each independently sufficient to keep the bug alive.**

1. **Unvalidated modular distance.** `sync_controller.cpp` computed
   `unsearched = write_pos_ >= correlation_pos_ ? diff : capacity - correlation_pos_ + write_pos_`.
   The else-branch is correct ONLY if the ring wrapped. When the cursor is instead merely
   AHEAD of live it returns a near-full buffer. The same open-coded distance appears in the
   readiness gate (`streaming_sync_acquisition.cpp`), which is how the decoder was allowed to
   slice memory it had never written.

2. **Two cursors from one expression, one clamped.** `streaming_ofdm_decode.cpp:915-916`:
   `correlation_pos_ = wrapRingIndexLocked(sync_position_ + min_frame)` (wrap only) sits one
   line above `setSearchFloorLocked(frame_sync_abs + min_frame)`, which has ALWAYS clamped to
   `total_fed_` (`sync_ring_buffer.cpp:68-73`). Only one of the pair was guarded.
   `sync_position_` itself can legitimately point past the searched window: it is a
   TRAINING-START offset (`mc_dpsk_waveform.cpp:136-141` adds chirp + gap to a peak bounded
   only by `window_len - chirp_len`, `chirp_sync.hpp:642-643`), giving a maximum of 124,800
   for a 120,000-sample window. The SEARCH_BACKTRACK cushion normally absorbs it; on a COLD
   ring (every pre-TX `reset()` rewinds and zero-fills, `streaming_decoder.cpp:1343-1393`) the
   first search runs with `search_start = 0` and no cushion at all.

3. **Digital silence read as PING evidence.** `evaluatePingFrame` forced `ratio = 0.0` when
   `training_rms <= kMinTrainingRMSForPingRatio` (0.001), and `ping_by_silence = ratio <
   0.5` — so the ONE observation that proves the buffer is invalid was the STRONGEST possible
   evidence of a valid PING. A live RX path cannot produce ~0.0 (measured floor 0.009-0.011;
   the gate's genuine PING reads train_RMS=0.3346). The rig logged
   `PING detected ... ratio=0.000 chirp_corr=0.837` — a real chirp lock with a fabricated
   payload verdict — which then set a search floor walling off the genuine CONNECT_ACK for
   2.5 s.

**Causal chain to the deadlock.** cold ring -> no backtrack cushion -> detector offset past
live -> readiness gate defeated by the same modular bug -> decode reads zeroes -> phantom
PING -> unclamped cursor parks in the future -> alias detonates the shed -> search blind 2.5 s
-> CONNECT_ACK missed -> responder's rescue retry disarmed by an unrelated false
`Accepted OFDM DATA sync (corr=0.59)` -> permanent half-open, 420 s.

**Fixes (all default-ON; correctness, not tuning).**
- `sync_controller.cpp` — invariant `unsearched <= total_fed_`. You cannot have more
  unsearched data than you have ever received; the invariant holds under every wrap state and
  needs no knowledge of which writer misbehaved, so it catches the whole family. Violation
  logs ERROR and re-anchors the cursor to the write head.
- `streaming_sync_acquisition.cpp` — clamp `sync_position_` at its SOURCE. 15+ downstream
  `correlation_pos_` writers are all of the form `sync_position_ + <len>`, so a source that
  can never exceed live audio cannot produce a cursor in the future. One edit, not 26.
- `streaming_frame_policy.hpp` — `buffer_invalid` when `training_rms <= 0.001`; suppresses
  `ping_by_silence`, `ping_by_chirp_lock` AND `is_ping`. Suppressing the silence path alone is
  insufficient: the chirp-lock route reaches the same verdict because zero `data_rms`
  trivially clears `kPingChirpLockMaxDataRMS` (0.16). Keyed on TRAINING rms specifically so
  the low-SNR PING path (#70), which accepts weak payloads via `data_rms`/PATH2, is unaffected.

**Verification.** `test_streaming_frame_policy` 47/47 — replays the rig's exact inputs
(zero-filled slice, chirp_corr 0.837, no LDPC attempt) and requires no ping verdict by EITHER
route, plus a genuine low-level PING that must still detect, plus the threshold boundary.
One pre-existing assertion was CORRECTED: it required `evaluatePingRMS(nullptr, 0)` to
classify as a PING — the same defect in miniature. Safe to change: that wrapper has no
production callers (verified by grep); the only production entry is
`streaming_ofdm_decode.cpp:843`. Full suite 99/99. Faithful gate
`gui_qso_scenario.sh --channel good --snr-db 20` PASS, 2350 bps, CRC ok, and neither new
guard fired spuriously.

**Handshake-chain closure (2026-08-03).** The final half-open link in that causal
chain is now repaired without reviving the collision-prone timer. Accepted OFDM
sync no longer confirms or clears the cached CONNECT_ACK; empty/all-failed groups
are non-authoritative. The responder keeps only a cache for reactive replay after
a decoded duplicate CONNECT. A connected wide-OFDM responder also makes one
bounded fixed-DBPSK MC-DPSK decode from the retained raw ring when a true expected
full anchor arrives, then silently tears down the false OFDM group and restores
the pre-half-open SNR/EVM/fading baseline. Focused regressions cover two successive
lost replay ACKs; fresh IONOS transfer validation remains pending.

**Audit provenance.** 65-agent adversarial audit, 15 findings confirmed / 44 refuted; the
load-bearing file:line claims were re-verified by hand before acting.

---

### BUG-POSTTX-ACK-MISS: tone monitor tail-window sweep never scans audio deeper than ~520ms into a single feedAudio append — the first ACK after our own key-down (capture-resume backlog) is captured, fed, and never scanned (~19s RTO each, 2/run F76-F77)

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-05): the gapless sweep is unconditional
(`gapless_armed_sweep = true`, `streaming_decoder.cpp:136`; knob frozen ON in f3818be2).

- Status: **FIXED 2026-07-05 (ULTRA_ACK_MONITOR_GAPLESS, DEFAULT-ON since 6340f51+flip; =0 opts out).** Root cause: all cadence passes triggered inside one feedAudio(count) call scan the SAME end-anchored window (tail_base = buffer end - window); a chunk larger than a bin's tail window leaves a permanent blind hole (12ms bin window ≈ 25k samples). Fade and staircase-bin mismatch REFUTED by capture ledger (tone arrived rms 0.033-0.091, all ACKs symbol_ms=12).
- Fix: gapless armed sweep — per-bin window extends to cover everything since the scan high-water mark + one burst of context (gapless by induction; hw jumps to buffer end per pass; end-straddling tones re-covered next pass). Plus permanent forensics: arm log INFO, armed-window-EXPIRED-undetected INFO (fed_in_window/max_chunk/passes classifies any future miss), monitor-level detection INFO chained in front of the production callback.
- Validation: 10-run rig batch F78-F87 — ~280 ack exchanges, 0 misses, 0 expired-undetected (was 2/run); every RTO classified genuine fade. Sim parity (1960 PASS), tone-burst tests 5/5.

### BUG-ACKLISTEN-TONE-FALSELOCK: the sender's warm data-sync detector S&C-false-locks on the PEER'S TONE-BURST ACK during ACK-listen — garbage decode + blind re-search races the tone monitor for the same samples; the rig loses the race (missed ACK -> ~28s RTO stall / demote spirals)

**Moved from Active Issues 2026-12-06 (triage): FIXED**: `ULTRA_ACKLISTEN_SUPPRESS_OFDM` frozen ON in
f3818be2; the suppression is unconditional (`streaming_sync_acquisition.cpp:443-445`).

- Status: **FIXED 2026-07-05 (knob ULTRA_ACKLISTEN_SUPPRESS_OFDM, default-OFF, in the standing campaign config; 7752d60 — sync_controller.cpp guards in detectConnectedLightSync + detectFullAnchorFallback).**
- **CORRECTS the BUG-SELF-ECHO-REANCHOR-STALL attribution below** (2026-07-05 forensics, F73/F74 + three-way proof): the corr 0.9x locks during ACK-listen are NOT self-echo — (a) the OTASim server EXCLUDES self-audio by construction (`ota_channel_core/mixer.cpp:40-42` skips blocks whose station_id == receiver); (b) a solo-station control (one GUI alone on OTASim, PING into the void) heard NOTHING; (c) on the rig, capture is STOPPED during our own TX (app.cpp:3360-3364 setRxMuted + stopCapture) — recording our own burst is physically impossible. The locks are the peer's 4-FSK tone ACK: its periodic carrier lead-in + repeated FSK symbols score ~0.9+ on the Schmidl-Cox metric while the LTS matched filter stays ~0.1 — the sc-high/mf-low signature on EVERY such lock, sim and rig; in sim the locks land exactly on the ack-repeat copy (+376ms). A threshold cannot gate this (0.94 > every decayed threshold, incl. the full-anchor-wait 0.52 gate it slipped in F74) — only unconditional suppress-while-armed works. The dual-chirp path stays live (a tone cannot fake the up+down pair at the 28800-sample gap), so full-anchor control frames still acquire during the window; reject streaks / §16.4 untouched.
- Validation: OTASim A/B seed42 good@20 tone-locks 50->0, 0 resends, PASS 1990 (baseline 1730). Rig F75: first ACK 9.9s (F74: 28.5s + wasted resend + demote-to-R1/2), ACK cadence 9.56s metronomic, 0 timeout-resends, 0 craters, **2.62 kbps all-time rig record** (single cell ±25-30%; the mechanism metrics are the proof). Multi-seed validation queued.
- The earlier ULTRA_ECHO_REANCHOR_GATE (bfe5676) suppressed one downstream *reaction* (the 0-CW re-anchor) to the same tone-locks — mechanism mislabeled, suppression directionally right (+17% F65-F68). Both guards stack; bfe5676's log line still says "SELF-ECHO" (rename queued).
- Related F73 lesson (ULTRA_ENTRY_QAM16_SNR, 20f6006, default-OFF): cold 16QAM connect entry decodes marginal (quality 0.35, no warm estimate) — its slow decode widened this race and collapsed the ladder to R1/4. Keep entry at QPSK; the climb warms the equalizer.

### BUG-SELF-ECHO-REANCHOR-STALL: sender decodes its own burst echo during ACK-listen, re-anchors, and MISSES the receiver's crater-demote tone-ACK -> 2x-RTO collapse (~36s) instead of a ~3.5s demote

**Moved from Active Issues 2026-12-06 (triage): FIXED**: `ULTRA_ECHO_REANCHOR_GATE` frozen ON in
f3818be2 (`streaming_ofdm_decode.cpp:3176`). The comment and log there still describe the refuted
self-echo mechanism (rename never done).

- Status: **FIXED 2026-07-04 (knob ULTRA_ECHO_REANCHOR_GATE, default-ON; streaming_ofdm_decode.cpp self-echo guard).** Root-caused by forensic wrp84o66o (high confidence, clocks aligned Mac=Pi5+22.48s). **2026-07-05 MECHANISM CORRECTION: the "own burst echo" attribution was WRONG — see BUG-ACKLISTEN-TONE-FALSELOCK above (the signal was the peer's tone ACK; self-echo is physically excluded on both benches). The fix keyed on the right state (monitor armed) and remains valid.**
- **THE 2.50->1.44 GAP.** F3 (morning 2.50) and afternoon runs deliver the SAME clean groups/craters/signal-level; the only difference is per-group cadence (10.2 vs 15.8 s/group). Steady state is 9.4s (fine); the gap is occasional 30-36s STALLS. Mechanism: a 16QAM R2/3 group genuinely craters on a deep fade (thin-margin payload dies, QPSK R1/4 header survives corr 0.99). The receiver immediately sends the crater-demote command (kRungCmdDownHard) on its tone-ACK — the fast path that resolves craters in ~3.5s (F4/F6/F7/F10/F11). BUT the sender never hears it: its RX path is decoding its OWN transmitted burst echoing back (self-echo, corr 0.96-0.98 at sample positions inside its just-transmitted span), each 0-CW fail re-arms expect_full_ofdm_anchor_ -> a 120000-sample blind search that consumes the RX path -> the tone-ACK is missed -> 2x18s RTO + collapse-escape = 36s.
- **Fix:** while tone_burst_monitor_.isArmed() (= we are the data-sender in post-burst ACK-listen; the peer emits ONLY a tone-ACK then), suppress the destructive full-chirp re-anchor on a 0-CW OFDM "decode". A genuine receiver decoding real peer OFDM never arms the monitor, so its legitimate crater re-anchoring is untouched. Sender-local, no wire change. Expected: 36s -> ~4-10s; most afternoon runs jump from ~1.4 toward the 16QAM ceiling.
- Not to be confused with BUG-BURST-HEADNULL-DROP (a fade nulls the group HEAD -> clean frames 2..N dropped; separate, still open).

### BUG-RESPONDER-HANDSHAKE-NEVER-CONFIRMS: responder handshake_confirmed_ only flipped in the CLASSIC frame path — a descriptor-era burst-only session never confirms, so the modem TX-routes every classic control frame via the handshake last-RX-waveform mirror = 3.1 s MC-DPSK DBPSK (operator saw "MC-DPSK at the end of the run")

**Moved from Active Issues 2026-12-06 (triage): FIXED** (2026-07-04): `maybeConfirmResponderHandshake`
(`connection_session.cpp:549`), called on the first burst frame and the classic frame
(`connection_arq.cpp:191-193`, `:420-422`).

- Status: **FIXED 2026-07-04** — confirm extracted to maybeConfirmResponderHandshake, now also fired on the first delivered burst group (equally hard evidence the initiator heard our CONNECT_ACK). Legacy runs confirmed via the initiator first MODE_CHANGE side effect (OFF-arm log: confirm@77s); full-descriptor runs confirmed only at DISCONNECT (@294s). Exposed by Phase 1/2 eliminating classic control frames by design.

### BUG-STAIRCASE-SNAPSHOT-INPUT (FIXED, moved 2026-12-06): the tone-ACK staircase read a single last-frame SNR cache write

**Moved from Active Issues 2026-12-06 (triage): FIXED**: the staircase is no longer a single last-frame
cache - median of the last 5 SNR readings min'd with the latest, in-band sources only, non-finite
skipped, median measured fading (`ToneAckStaircase`, `tone_ack_staircase.hpp:61-108`; unified
2026-11-12, measured-channel cap 2026-11-26, expected-airtime fading column 2026-12-02).

_Filed as:_ BUG-STAIRCASE-SNAPSHOT-INPUT: the tone-ACK staircase reads a single last-frame SNR cache
write — no validity gate (a total-erasure slot at noise-floor RMS with 100% zero soft bits still lands
in the cache), no fade averaging, no rung clamp

- Status: **ACTIVE, deferred (2026-07-04 forensics link 2).** The detonator (phantom frame from the DESC-SWITCH group-size clobber) and the trap (monitor buffer < 100ms rung) are both FIXED 2026-07-04, which de-fangs this for the observed incident class; the input remains unprincipled. Fix direction: gate cache writes on frame validity (zero-soft-bit/noise-RMS slots are not measurements) + fade-averaged/median statistic over kept frames (aligns with task #58) + clamp emitted rungs to the sender-decodable set.

### BUG-UNANCHORED-SILENCE-ESCAPE (FIXED, moved 2026-12-06): a lost EPOCH_REBASE head frame made the receiver ACK-silent and the sender demoted a working rate

**Moved from Active Issues 2026-12-06 (triage): FIXED**: the WAITING-REBASE voice is unconditional since
2026-11-25 (CHANGELOG "ULTRA_RX_RATE_CMD removed"; `connection_arq.cpp:204-232`,
`connection_data.cpp:1360-1370`, `:1480`).

_Filed as:_ BUG-UNANCHORED-SILENCE-ESCAPE: a lost EPOCH_REBASE head frame makes the receiver by-design
ACK-SILENT while it keeps DELIVERING data → the sender's zero-progress collapse-escape reads the silence
as a forward-link crater → MANUFACTURED demote of a working rate + forced re-delivery

- Status: **FIX IMPLEMENTED 2026-07-04 (WAITING-REBASE voice: rung_cmd=3 under ULTRA_RX_RATE_CMD — unanchored receiver voices per group; sender resets zero-progress evidence + standalone era-base resend; design \x{a7}5.3). Validation: build+ctest+sim, then rig batch.**
  forensics, HIGH confidence, no rerun needed). Fix in progress.**
- Mechanism (E1, IONOS MPG@20, clocks aligned Mac=Pi5+16.93s): after the demote-1 epoch
  rewind, the epoch-1 EPOCH_REBASE frame (seq 33, head-of-burst = the most fade-exposed
  slot: acquisition marker-timing retries logged) never decoded across 3 rounds. The
  receiver adopted epoch 1 UNANCHORED → deliberate ack-silence
  (`selective_repeat_arq.cpp` interregnum rules) while still SALVAGING frames 34-37 every
  round — receiver rx_base=38 (everything delivered) vs sender acked=33. Two ACK-less RTO
  rounds → collapse-escape demoted working R2/3 → R1/2 (+ another full stop-and-wait
  exchange + re-delivery). ~83 s of a 600 s window burned. Same signature in D1 (base 15
  vs rewind 10) and D3 (four cycles, two 4-retry exhaustions).
- Fix direction (ranked by the adjudicator): give the unanchored receiver a VOICE on the
  4-FSK tone plane (rung_cmd reserved value 3 = "waiting-rebase" under `ULTRA_RX_RATE_CMD`)
  → sender resends the era-base frame instead of counting zero rounds; escape policy
  becomes reverse-path-aware (silence-while-unanchored ≠ forward crater).

### BUG-MC-RETRY-SPURIOUS (FIXED, moved 2026-12-06): the MODE_CHANGE retry timer fired while copy #1 was already ACKed

**Moved from Active Issues 2026-12-06 (triage): FIXED**: all three fixes in code - the retry clock holds
while keyed (`setTxActiveProvider`, `connection.cpp:763-771`), receiver (seq, mod, rate) dedup with one
re-ACK (`connection_handlers.cpp:785-806`), stale CCA-deferred TX purge
(`App::purgeStaleDeferredDataTx`, `app.cpp:3007-3043`); the WAITING-REBASE voice is unconditional; ACK
repeats are 1.

_Filed as:_ BUG-MC-RETRY-SPURIOUS: MODE_CHANGE retry timer is anchored at REQUEST time, but the frame
rides the TAIL of the sender's own bundled key-down (~10.6 s) → the 18.2 s deadline structurally loses
to the real 21-30 s pipeline → EVERY trough exchange retries even though copy #1 was ACKed

- Status: **ACTIVE (proven on E1 demotes 1+2, D1, D3 — all observed cycles 21.07/21.27/30.37 s
  vs 18.2 s timer; the winning MC-ACK had fully ARRIVED 1.9-3.0 s before each retry fired —
  the sender's own RX decode pipeline surfaces control decodes only after key-up).
  ALL FOUR FIXES IMPLEMENTED 2026-07-04:** (1) TX-hold retry clock (setTxActiveProvider — deadline holds while keyed), (3) receiver same-(seq,mod,rate) dedup single-re-ACK, (4) stale CCA-deferred data-TX purge on mode commit, plus (2) the waiting-rebase voice above. Validation: build+ctest+sim, then rig batch.
  carried the frame (evidence-driven), not at request time. Related receiver-side wart:
  `handleModeChange` has NO same-seq dedup — every duplicate copy re-applies + re-notifies
  + emits a fresh fading-aware 3-copy ACK set (the operator-visible dup [MODE] lines).
- Also caught in the same forensics: a stale CCA-deferred TX burst rendered at the OLD
  rate/epoch pre-commit was flushed post-commit → 9.0 s of undecodable airtime (fix:
  drop/re-render deferred audio on mode/epoch commit).

### BUG-ARQ-SEQ-COLLISION (FIXED, moved 2026-12-06): a rate-change abort under one-way ACK loss re-chunked different bytes under retired seq numbers

**Moved from Active Issues 2026-12-06 (triage): FIXED**: move-epoch and below-window FILE salvage run
unconditionally since 8fe92b8f (2026-11-29; `tx_epoch_`, `selective_repeat_arq.hpp:611`; stale-epoch
gate `selective_repeat_arq.cpp:928`; salvage `:836-855`). Not done and not needed for the hole: rx_base
in MODE_CHANGE_ACK; the receiver-confirmed completion handshake is CLAUDE.md Known Limitation 4.

_Filed as:_ BUG-ARQ-SEQ-COLLISION: rate-change abort under ONE-WAY ACK loss re-chunks DIFFERENT file
bytes under seq numbers the receiver already retired → receiver's seq-keyed dedup destroys them before
the offset-idempotent file layer can see them → permanent byte hole + sender false-complete + receiver
stranded

- Status: **STRUCTURAL FIX IMPLEMENTED 2026-07-03 (knob-gated `ULTRA_ARQ_MOVE_EPOCH`,
  default OFF = byte-identical; edits-only/UNVALIDATED — no build/ctest/gate run yet;
  rig-validation-pending with BOTH stations knob-ON — WIRE/SEMANTICS-BREAKING when ON,
  lockstep, no capability negotiation this increment).** Interim receiver-side salvage
  (`ULTRA_BELOW_WINDOW_FILE_SALVAGE`, now DEFAULT-ON, 9/9 rig field engagements) stays as
  belt-and-braces. Root-caused from rig W16 (IONOS MPG@20, Pi5 sender → Mac receiver,
  50 KB) by multi-agent forensics + adversarial verify, 2026-07-03.
- **Downstream dependency (2026-07-03):** the descriptor-committed mode switch
  (`ULTRA_DESCRIPTOR_MODE_SWITCH` Phase 1, docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md)
  HARD-DEPENDS on this epoch machinery for its Phase-2 ESCAPE (mid-window) commit path —
  until `ULTRA_ARQ_MOVE_EPOCH` rig-validates, escape drops stay on the legacy MODE_CHANGE
  exchange even with the descriptor-switch knob ON (Phase 1 = clean-boundary commits only,
  which need no epoch: an empty window has nothing to abort).
- **Structural fix (move-epoch) — what landed (unit-test-edited, unvalidated):**
  - **Epoch state:** two independent per-direction 2-bit (mod-4) counters in
    `SelectiveRepeatARQ`. `tx_epoch_` bumps exactly when `setCodeRate`'s TX-abort branch
    rewinds `tx_next_seq_` (the collision precondition; `setFixedFrameCodewords` →
    `abortPendingTx` abandons seqs FORWARD — no re-use, no bump). `rx_epoch_` is adopted
    from the wire (a receiver with nothing in flight never bumps locally).
  - **Wire (all bits are 0 when OFF = byte-identical):** DATA flags bits 6-7 carry the
    epoch (formerly the never-implemented rate-in-flags bits) and `EPOCH_REBASE` = the
    formerly never-implemented ENCRYPTED bit 0x08, stamped on any DATA frame created
    while its seq == the sender's window base ("nothing un-retired below me in this
    era" — invariant holds for the frame's life; baked into the serialized bytes so RTO
    resends re-carry it). ACK echo: v2 SACK bitmap bits 16-17 (window bitmap occupies
    bits 0-15 with MAX_WINDOW=16; bits 24-31 must stay clear of the `decodeSackBitmap`
    legacy-8-bit shim — that's why NOT bits 30-31); tone-burst ACK payload bits 40-41
    (the former Hamming zero-pad — still transmitted, so airtime is unchanged at 34
    symbols; deliberately NOT CRC-covered, else the knob-OFF CRC would change — a
    Hamming-miscorrected epoch fails SAFE: the ACK is ignored = ACK-lost = RTO resend).
  - **Sender gate:** `handleAckFrame` extracts+strips the echo and IGNORES any ACK whose
    epoch != `tx_epoch_` (log `stale-epoch ACK ignored`, stat `stale_epoch_acks_ignored`,
    phy-diag `reason=stale_epoch`; returns before the dedup signature and §RETX-PACING
    progress sentinel). This kills W16 kill-arm 2 (the out-of-window SACK crediting
    phantom chunks) AND structurally cures the review-flagged below-base zombie-TX wart
    (a late stale ACK can no longer advance tx_base past the rewound tx_next).
  - **Receiver adoption (the risky part — NOT naive re-anchor-to-incoming-seq):** on a
    DATA frame with epoch != `rx_epoch_` (serial half-duplex channel ⇒ any change is a
    newer era), adopt + discard all rx slots/pending-ack state, then anchor ONLY on an
    `EPOCH_REBASE` frame (`rx_base_seq_` = its seq — cumulative claims below it name
    only sender-retired seqs, zero fabrication). A rebase-less adoption (era head lost)
    enters an ACK-SILENT unanchored interregnum: no window bookkeeping, ALL acks
    suppressed (any cumulative claim from the old rx_base would fabricate delivery of
    new-era seqs = the phantom-retire disease), FILE payloads salvage-delivered
    (offset-idempotent), TEXT dropped (resent after anchor — in order, no dupes); the
    sender's RTO resends base-first and the rebase frame anchors us. Naive
    re-anchor-to-first-heard-seq was rejected: under head loss it makes the next
    cumulative ACK claim the lost head frames → sender retires them → their bytes
    permanently unresendable — recreating the hole. This kills W16 kill-arm 1 for ALL
    payload types (the salvage only covered FILE).
  - **Files:** `selective_repeat_arq.{hpp,cpp}` (state machine — full spec in the hpp
    MOVE-EPOCH block comment), `frame_v2.hpp` (`Flags::EPOCH_MASK/EPOCH_SHIFT/
    EPOCH_REBASE`, `epochFrom/ToFlags`), `arq_interface.hpp` (stat),
    `tone_burst_constants.hpp`/`tone_burst_payload.{hpp,cpp}` (bits 40-41),
    `connection.cpp` (tone-ACK emit/consume plumb). Unit tests:
    `test_selective_repeat` (`test_move_epoch_*`: bump+stamp on abort; the W16
    below-window regrid delivered as TEXT — proving epoch, not salvage; stale-epoch ACK
    ignored + fresh retires; unanchored ack-silence → late-rebase anchor; knob-off
    byte-identical) + `test_tone_burst_ack_payload` (epoch roundtrip/clamp + CRC-field
    invariance proof).
  - **Residuals (documented, accepted):** mod-4 wrap — 4 TX aborts with ZERO frames
    decoded in between return to the same epoch (falls back to today's salvage
    behavior); adoption only from COMPLETE DATA frames (stale/foreign-era partials and
    unanchored partials are dropped; DATA_REPAIR-sourced partials are epoch-exempt —
    synthesized flags — and cross-era merges are frame-CRC-rejected); NACK frames carry
    no epoch (GROUP_ACK/GROUP_NACK, removed 2026-12-05, did not either; they trigger retransmits, never retirement —
    a stale NACK costs at worst one duplicate resend); a rebase frame that exhausts
    max_retries kills the transfer exactly as an undecodable frame does today (no new
    failure mode); MODE_CHANGE ACKs are intercepted by the Connection before the ARQ
    and carry no epoch.
- **Mechanism (the full chain):**
  1. During a 16QAM R2/3 epoch the receiver DELIVERED seqs 69-77 (384 B/chunk grid),
     advancing its `rx_base_seq_` to 78 — but the sender heard NONE of the ACKs (one-way
     ACK loss: data direction alive, ACK direction dead). Sender base stayed 69.
  2. The collapse-escape's rate-change abort rewound the sender to its OWN stale base:
     `SelectiveRepeatARQ::setCodeRate` does `tx_next_seq_ = tx_base_seq_`
     (`selective_repeat_arq.cpp:~76`), and `FileTransferController::requeuePendingChunks`
     resumed at the (now exact, post-BUG-FILE-REQUEUE-OFFSET) sender-ledger offset 30576 —
     re-chunking bytes 30576+ on the NEW QPSK R3/4 grid (456 B/chunk) under the SAME
     seqs 69-77.
  3. New-69..77 covered bytes [30576, 34680) but the receiver's ARQ dedups BY SEQ, not by
     byte: the frames died at the below-window drop (`selective_repeat_arq.cpp` `handleDataFrame`
     out-of-window branch, ~:645-675) BEFORE reaching the offset-idempotent file layer —
     whose straddle-merge (`file_transfer.cpp` `processFileData`, ~:612-621) was built
     exactly for regrid resends and never ran. Old-69..77 covered only [30576, 34032)
     (9×384), so bytes [34032, 34680) — exactly 9×(456−384) = **648 B** — existed ONLY in
     the destroyed frames.
  4. Each below-window frame triggered an out-of-window SACK carrying cumulative base 78;
     the sender (hearing ACKs again by then) interpreted it as delivery of new-69..77 →
     the phantom chunks retired forever (`onChunkAcked`), never resendable.
  5. Ghost transfer: everything from seq 78 (offset 34680+) was received AND ACKed but
     buffered out-of-order behind the 648 B hole (~16.5 KB); contiguous edge frozen at
     34032 (66.5%). Sender declared "Transfer complete" (identity-blind counter equality,
     `file_transfer.cpp` `onChunkAcked` — no receiver confirmation; sibling:
     BUG-FILE-ACK-IDENTITY), idled out the 600 s grace, disconnected; receiver stranded
     237 s then "Transfer cancelled".
- **Precondition:** `rx_base > tx_base` at a rate-change abort — i.e. the data direction
  working while the ACK direction is dead, exactly the asymmetric failure the rig exhibits
  (W15 shows the same one-way signature without a rate change → RTO grind instead of a hole).
- **W16 evidence** (`/tmp/campaign_3000/pi5_W16_gui.log` (P) /
  `rig_W16_failed_mac_gui.log` (M), Pi5 clock = Mac − ~6 s; full forensics in the
  2026-07-03 W16 workflow output): P304.097 "Re-queued 9 pending chunks after ARQ abort
  (acked=69, resume_offset=30576)" + "SR-ARQ: Code rate changed, aborted 9 unACKed
  in-flight TX slots (cleared 0 SACKed); rewound TX seq to 69"; M320.205 "SR-ARQ: DATA
  seq=69..73 outside window [78, 94)" and M332.767 "seq=74..77 outside window [78, 94)";
  P397.334 "[FILE] Transfer complete (362.8s, 1.13 kbps)" (false complete); M648.694
  "[FILE] Transfer cancelled". Chunk-grid arithmetic exact: 22×456 + 6×384 = 12336 and
  (30576−12336)/40 = 456.
- **Why the earlier W16 escape (t=132) was benign:** that 16QAM epoch had failed BOTH
  directions (Mac logged 0/8-CW decode failures at 116-162), so `tx_base == rx_base == 29`
  at the abort (P161.263 "acked=29, resume_offset=12336") — same seqs re-covered the same
  bytes, no collision. The bug arms ONLY on one-way ACK loss.
- **Relation to prior work:**
  - BUG-FILE-REQUEUE-OFFSET (FIXED 2026-07-02): fixed the SENDER-side resume arithmetic
    (offset ledger). W16 proves the requeue is still destructive when the RECEIVER's base
    is ahead — the ledger resume is exact w.r.t. the sender's knowledge, but the sender's
    knowledge is stale by construction under one-way ACK loss. Same gate-bypassing
    escape-drop path (the clean-boundary gate cannot help: the escape fires with frames in
    flight BY DESIGN).
  - The review-flagged **stale-ACK epoch hazard** (2026-07-02-late adversarial review of
    the requeue fix): ACKs are epoch-blind — an ACK formed against the OLD chunk grid (or
    an out-of-window SACK carrying an advanced base) is credited by the post-abort sender
    against NEW-grid chunks carrying different bytes. W16 is the live confirmation of that
    hazard. The verify also found the abort leaves `tx_next_seq_` below an ack-advanced
    `tx_base_seq_` (`handleAckFrame`'s cumulative advance, `selective_repeat_arq.cpp:~863-885`,
    never re-clamps it) → 4 below-base zombie transmissions observed on air (the M332
    reject group).
  - 2026-06-09 verdict vindicated: gate-less escape-drop (abort-coordinated requeue) is
    unsafe; this is the rig proof.
- **STRUCTURAL fix direction (IMPLEMENTED 2026-07-03 as `ULTRA_ARQ_MOVE_EPOCH` — see the
  Status block above; kept for the record):** a **move-epoch** counter
  carried on DATA frames and echoed in ACKs, bumped at every rate/mod-change abort, so a
  stale-epoch ACK can never retire new-content seqs (the sender ignores ACKs whose epoch
  predates its current grid; the receiver's out-of-window SACK for old-epoch frames is
  then harmless). Complementary candidates from the forensics (still OPEN): carry the receiver's
  `rx_base_seq_` + contiguous byte offset in the MODE_CHANGE_ACK (which demonstrably DOES
  arrive — it triggers the abort) and resync the sender to the RECEIVER's state; and the
  receiver-confirmed completion handshake (DATA_END, CLAUDE.md Known Limitation 4) so a
  false sender-complete is detected and hole-repaired by byte offset while airtime remains
  (W16 had 244 s of idle grace and needed ~120-150 s).
- **Interim salvage (landed 2026-07-03, default OFF, rig-validation-pending):**
  `ULTRA_BELOW_WINDOW_FILE_SALVAGE=1` — receiver-side only: in the ARQ's below-window drop
  path, a frame whose payload decodes to FILE_START/FILE_DATA (`PayloadType`,
  `file_transfer.hpp`) is handed up the SAME delivery callback in-order frames use
  (Connection `handleDataPayload` → `file_transfer_.processPayload`) BEFORE the (unchanged)
  out-of-window SACK; the file layer's offset dedup + straddle-merge make double delivery
  safe by construction. NEVER salvages other payload types (messages are seq-deduped only —
  re-delivery would duplicate them) and never far-future seqs (strict half-space
  below-window test). Converts W16's 648 B hole into a delivered straddle-merge chunk: the
  contiguous edge advances, the ghost 16.5 KB drains, the receiver finalizes. Log grep:
  `SALVAGE below-window FILE frame`. Unit-tested in `test_selective_repeat`
  (`test_below_window_file_salvage`: knob-on FILE_DATA/FILE_START salvaged + SACK
  unchanged, TEXT never, far-future never, knob-off byte-identical drop).

### BUG-BURST-HEADNULL-DROP (FIXED, moved 2026-12-06): a group-head fade null dropped the clean frames behind it

**Moved from Active Issues 2026-12-06 (triage): FIXED**: a clean member after a lost head is no longer
consumed silently - `handleUnarmedBurstGroupMember` (`streaming_ofdm_decode.cpp:1239-1243`, `:1854`)
late-joins the group with the head erased (`lateJoinBurstAccumulation`,
`streaming_burst_interleave.cpp:549`, 9465d00e), else counts `[HEADNULL]` and NACKs once the declared
group is spent (`:1872-1898`); compact frames give a descriptor-less group its N (INV-OFDM-FRAME-001).

_Filed as:_ BUG-BURST-HEADNULL-DROP: group-head fade null → clean mid-group frames silently dropped (no
decode attempt, no counter, no ACK credit) → whole-group RTO saga

- Status: **OPEN — root-caused in code + reproduced in logs (2026-07-01 audit, adversarially verified).** Found via `fable_analysis/09_WHY_STUCK_AT_2000_2026_07_01.md` §3.2.
- **What:** burst accumulation is marker-gated — only the group-start frame (negated-LTS marker) can enter accumulation (`streaming_ofdm_decode.cpp:~1090` marker check, `:1271` entry). When a fade null covers the group head (LTS + frame 1), frames 2..N arrive clean (observed corr 0.95-0.96, LTS SNR 26.7-27.0 dB), are sync-accepted (`accepted connected DATA sync fallback`), fail the 1-CW control-first peek, and are consumed by the **log-less** mid-burst re-search (`streaming_ofdm_decode.cpp:1042-1052`): no 8-CW decode attempt, no counter, no partial-ACK credit. Each occurrence costs a full sender RTO (~24.5 s) + a whole-group resend (~8 s). Observed: Good@20 seed-42 stock run lost 83 s on one group (3 resend attempts; ~20 s of clean 27 dB frames received and discarded) = ~23% of the transfer.
- **Why the silent path exists (do NOT naively fall through):** the legacy control→data profile fall-through double-demod **poisoned the burst's shared coherent channel estimate** (§14.24/§14.25, comment at `streaming_ofdm_decode.cpp:1021-1029`); the gate was also narrowed for BUG-TNC-B2F-001. A fix must re-demodulate from the ring at the data profile (fresh estimate), not fall through.
- **Fix path:** (1) FREE: add a counter/log for "sync-accepted data-profile frame consumed without decode attempt" (today it is invisible). (2) The descriptor already gives the receiver the group geometry — enter accumulation from ANY group-member sync with the head erasure-marked, converting the saga into a 1-frame nack. (3) Interim mitigation is the RX group-timeout fast-NACK, which requires the BURST_HEADER *and* ≥1 decoded data frame — the head-null case defeats it.

### BUG-ACK-STAIRCASE-FADE-BIN: SNR-adaptive fast tone-ACK never engages on fading channels — **FIXED (b85c0e1, 2026-07-01) — this entry was STALE; occupancy verified 2026-07-03**

**Moved from Active Issues 2026-12-06 (triage): FIXED**, as its heading says; the edge constant it cites
is now `kAck12msFadingEdgeDb` 8 dB + 2 dB margin (`tone_burst_constants.hpp:183/197`), followed up by
BUG-ACK-12MS-EDGE-ON-FADING.

- Status: **FIXED + GATE-VERIFIED.** The fix landed in b85c0e1 ("revive the SNR-adaptive ACK
  staircase (feed + edge)"): per-group broadband SNR feed (the cache had been FROZEN at the
  handshake MC-DPSK reading for whole transfers) + the fading-conditioned fast edge
  (`kFastAckEdgeFadingDb=16.0` vs AWGN 18.0, `tone_burst_constants.hpp` `symbolMsForSNR`).
  The staleness was found by the 2026-07-03 campaign Phase-0 audit. Occupancy measured on the
  2026-07-02 5-cell gate: g42 = 28/30 fast (12 ms), g43 = 35/38, g7 = 24/33, AWGN = 17/17 —
  the fast rung engages on fading. Residual: the 100 ms rung fires in trough sagas at RTO
  cadence (g7: 5×2700 ms), which is detection-safety-correct behavior, not this bug.
- History (kept for the record): the §15.5 staircase picked 12 ms at ≥18 dB but was fed
  fade-effective SNR (~16-17 at Good@20) AND a frozen cache → 0% fast occupancy everywhere
  incl. 30/30 rig ACKs at 675 ms. Same disease family as #74/#58 (fade-aware measurement vs
  AWGN-calibrated threshold) plus a dead feed. NOTE 2026-07-03: the tone-burst payload widened
  32→40 bits (16-bit SACK mask) — ACK airtimes are now 408/850/1700/3400/6800 ms per rung.

### BUG-CONNECT-SNR-VARIANCE (OBSOLETE 2026-12-06): the connect-time SNR was a single 170 ms snapshot on a ~4 s-fade channel

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: everything it built ships unconditionally -
`ULTRA_CONNECT_DATA_AIDED_SNR` (frozen ON, f3818be2), `ULTRA_CONNECT_SNR_POOL` and
`ULTRA_WIRE_SNR_FRESH` (frozen ON, 8fe92b8f), the defer (`ULTRA_CONNECT_PICK_DEFER`, frozen OFF and
deleted, 8fe92b8f); `ConnectSnrPool` is `connection_policy_connect_snr.hpp:89`. The CONNECT is no longer
4 codewords (2 R1/4, or 1 R1/2 fast). The rig spread bench was never recorded; the entry floors were
re-measured on the selection SNR (2026-12-02). Remaining pick concerns:
BUG-FOLLOW-UPCROSS-FADING-COINFLIP, BUG-FOLLOW-ENTRY-TWO-SCALES, BUG-CONNECT-POOL-DOUBLE-INSERT.

_Filed as:_ BUG-CONNECT-SNR-VARIANCE (#58 completion): the connect-time SNR is a single 170 ms snapshot
on a ~4 s-fade channel → ~10 dB pick-to-pick spread; the +2 dB basis correction fixes the BIAS, not the
VARIANCE

- Status: **FIX IMPLEMENTED (increment 2, 2026-07-02, default-ON) — pending rig
  connect-spread re-measure.** The designed data-aided estimator LANDED
  (`updateDataAidedSNREstimate`, `multi_carrier_dpsk.hpp`; routed in
  `populateDecodeMetrics` via `ULTRA_CONNECT_DATA_AIDED_SNR`, default-ON, `=0` opts out;
  decode-then-measure — routed only when the frame's LDPC decode succeeded, else the
  training snapshot). Differential-level (unit-phasor chord error vs the config-driven
  DBPSK/DQPSK constellation, ~0.2 s block averaging ≪ Tc), so it needs NO static channel
  reconstruction and is drift-immune across the multi-second frame. Calibration derived,
  not tuned: magnitude normalization cancels the differential +3.01 dB; geometry-computed
  non-orthogonal-carrier ICI (−29 dB/carrier @8×1024, matches measured excess) subtracted;
  (k−2)/k inverse-chi-square block correction; +0.5 dB measured residual. GATED in
  test_mcdpsk_snr_calibration: AWGN within 1 dB at 0/5/10/15/20/25 dB (measured
  +0.5/−0.1/−0.1/−0.0/+0.4/+0.1). Both values logged per frame
  (`MC-DPSK SNR: training=X data_aided=Y (routed=...)`) for the rig spread comparison.
- Rig MPG@20 evidence (one evening, 6 connects): snapshots
  18.2 / 17.0 / 14.6 / 14.5 / 12.4 / **8.4** while the chirp-quality proxy read 22-27
  throughout. The 8.4 connect survived to OFDM only by 0.4 dB (sel=10.4 vs Good floor 10) and
  picked **QPSK R1/2** — half throughput on a channel that carries R2/3. Deeper dips than the
  +2 average penalty WILL occasionally cross into the MC-DPSK branch (the residual coin-flip).
- **Root cause was architectural, not the estimator** (AWGN-accurate to 30 dB,
  test_mcdpsk_snr_calibration): `updateTrainingSNREstimate` measures ONLY the ~170 ms training
  preamble = one fade state (Tc ≈ 4.2 s at Good); the CONNECT frame's 4 CWs span ~7.1 s ≈
  1.7 Tc and are fully decoded before the pick → the whole-frame estimate is fade-AVERAGED
  by construction at zero handshake latency.
- **Increment 3 IMPLEMENTED (2026-07-03, UNVALIDATED — edits-only session, all three knobs
  default-OFF/byte-identical):** the VARIANCE fix proper. Rig campaign data (12 connects at
  dial MPG@20) showed the increment-2 estimator still yields per-connect readings 3.9-17.9
  (σ 3.15) — one fade sample per pick; W3's lone 3.9 trough reading bought a ~90 bps DBPSK
  session (~20× mis-pick). Landed: `ConnectSnrPool` (pure-header ring, cap 8, population =
  data-aided MCDPSK + tagged OFDM_BROADBAND; decorrelation-clustered dB-mean, Tc from the
  trough-pacing derivation chain) behind `ULTRA_CONNECT_SNR_POOL` (entry pick + CONNECT_ACK
  byte + window-16/file-block gates); `ULTRA_CONNECT_PICK_DEFER` (N_eff==1 fading sub-OFDM
  pick withholds CONNECT_ACK once → the initiator's CONNECT retry supplies a decorrelated
  second reading); `ULTRA_WIRE_SNR_FRESH` (MODE_CHANGE embeds gate at 3·Tc, else the −10
  sentinel = wire byte 0 = the receiver's existing "n/a" rendering — fixes the W2 stale-wire
  signature: 3.2 dB shipped 31 s stale, 16.5/22.0 frozen 40-300 s). Companion knob-free GUI
  fix: `MODE_CHANGE:` line labels `wire_peer` vs `local_measured` (responder connect line was
  a mislabeled LOCAL reading). Composition unchanged: +5 basis and the Moderate saturation
  bound apply ONCE, downstream of the aggregation (`test_connect_snr_pool_*` gates this).
- **Increment 4 IMPLEMENTED (2026-07-03, BUG-CONNECT-FADING-VARIANCE — the FADING side of
  the same disease; rides `ULTRA_CONNECT_SNR_POOL`, no new knob):** the entry pick classified
  the channel from a SINGLE CONNECT frame's `fading_index` while the SNR beside it was pooled.
  Screenshot bug (dial-20 Good): one 0.66 reading → Moderate (boundary 0.65) → QPSK R1/4 on an
  R2/3 channel. Rig ledger (48 dial-MPG@20 entries, docs/CONNECT_ENTRY_CALIBRATION_2026_07_03.md):
  single-frame fading 0.24-0.74 (σ 0.129), **false-Moderate 18.8%** (8/9 of those entered R1/4)
  → projected 7.8%/4.1% at N_eff=2/3. Landed: fading rides each pooled reading
  (`ConnectSnrReading.fading_index`, fed from `setChannelQuality`), `clusteredFadingIndex`
  (same Tc clusters, mean of cluster means — bounded statistic, mean not median),
  `rateSelectionFadingIndex()` feeds all entry-pick fading consumers at
  handleConnect/acceptCall/negotiateMode incl. the defer predicate and the CONNECT_ACK
  fading byte; non-entry `fading_index_` uses untouched. ctest green
  (`test_connect_fading_pool_aggregate`), build clean; same rig validation gate as inc 3.
- **Remaining (do NOT close yet):** (1) knob-off byte-identical gui_qso gate,
  then the knobs-ON 5-cell sim gate and low-SNR safety cells (good@8, MPM@8); (2) the rig
  MPG@20 ≥10-connect bench — pass criteria: 0 sub-OFDM entries, effective spread ≤ ~6 dB,
  per-connect σ ≤ 2.2 (√2 tightening), **0 false-Moderate entries at Good**, W2 staleness
  signature absent, ≤1 extra CONNECT cycle on deferred picks; (3) re-evaluate the +5
  `connectSelectionSnrDb` basis after the rig re-measure (the 48-entry ledger says mean
  offset −7.6 dB, SNR-dependent — deliberately untouched in increments 2, 3 AND 4).

### BUG-QAM16-RIG-LEVEL-BUDGET — CLOSED 2026-07-02 (final): there is NO hidden level deficit anywhere on the bench; the IONOS dial is the only SNR lever. 16QAM at MPG@20 is trough-limited physics; it opens at dial ~22+ (matches the sim crossover)

**Moved from Active Issues 2026-12-06 (triage): CLOSED** 2026-07-02, as its heading says.
`ULTRA_SOFTWARE_ALC` still exists; `ULTRA_COHERENT_PAPR_DB` is deleted (f3818be2).

- **Every gain lever measured, all dead:** (1) TX drive walk +4.6 dB digital (software-ALC, live)
  arrived as −0.8 dB at the Mac — the IONOS normalizes its input; (2) Mac input volume 60→90:
  the noise FLOOR scaled +9.0 dB with the gain — the floor is the IONOS's own calibrated output
  noise, not ADC self-noise, so RX gain moves signal and noise together. The bench delivers
  exactly what the dial says. The earlier "raise CH-OUT / +4-5 dB level" advice is RETRACTED —
  measurably wrong. The ladder's QPSK R2/3 pick at MPG@20 is the bench's true optimum (~1.7 kbps).
- **To test 16QAM on this bench: turn the SNR dial** to MPG@22-24 (sim crossover data: Good@22 =
  2710/2150/2050 for 16QAM R2/3). The software-ALC remains correct and valuable for REAL radios
  (no box normalizes your level there); it is proven mechanically end-to-end on the rig.
- **FIX IN VALIDATION (2026-07-02, software-ALC — CHANGELOG entry of same date):** the "level
  lever" is now CLOSED-LOOP instead of operator-manual. Receiver measures per-burst data-RMS
  over chain noise + crest factor (`[ALC-RX]` / `LEVEL ADVISORY:` log lines, thresholds
  `ULTRA_ALC_LOW_DB`=12 / `ULTRA_ALC_CLIP_CF_DB`=6.5); a 2-bit drive advisory rides the
  tone-burst ACK (bits [30..31], **WIRE-BREAKING — lockstep builds only**); sender walks
  tx_drive +0.5 dB/−2 dB within [baseline, 0.85] on connected OFDM data bursts only
  (`ULTRA_SOFTWARE_ALC=0` disables the loop). Sim-proven no-op at reference levels (gate PASS,
  zero `ALC:` moves). **PENDING: rig A/B** — expect the loop to walk 0.5→~0.85 (+4.6 dB) at
  MPG@20, lifting arriving data SNR from ~6-7 dB toward the ~11-12 dB the 16QAM rungs need;
  then re-run the 16QAM ladder. Grep `ALC: tx_drive` (sender) + `\[ALC-RX\]` (receiver).
- Status: **DIAGNOSED via wire capture + rung falsification (overnight 07-02).** The Mac-input
  ffmpeg captures (paired QPSK vs 16QAM forced runs, MPG@20) show IDENTICAL level structure for
  both mods: data segments ~0.077-0.079 RMS, anchors ~0.16-0.18, noise floor ~0.037 → the data
  arrives at only **~6-7 dB broadband wire SNR**, while anchors ride 6-7 dB hotter (per-burst
  PEAK normalization: OFDM crest ~14.3 dB eats average power). No 16QAM-specific TX defect.
- **Rung falsification:** 16QAM R1/2 (4-5 dB more margin than R2/3, sim-clean 5/5 at Good@18)
  ALSO fails to complete on the rig — decode is **bimodal** (13 groups 8/8 flawless, 13 groups
  0/8 dead at median 22.7 dB effective): the fade TROUGHS at this wire level kill any dense
  constellation whole-group; the crests pass 16QAM perfectly. QPSK's phase-only margins bridge
  the troughs. 16QAM transfers PROGRESS (~26 KB of clean groups in 480 s) but can't finish at
  ~50% group loss.
- **Dead end tested + reverted same night:** coherent-OFDM PAPR soft-clip (recover average power
  under peak normalization). Sim A/B: EVM cost >> benefit for 16QAM at every depth (9 dB target:
  181 vs 30 deint-fails, hard FAIL; 12 dB: 78 fails, 2210->1320). `ULTRA_COHERENT_PAPR_DB`
  ships default-0 (off) as an experiment knob only.
- **The fix is a LEVEL lever, not code:** ~+4-5 dB of arriving data SNR moves the troughs above
  16QAM R1/2's floor (tx_drive 0.5->~0.8 and/or IONOS CH-gain re-staging — needs the operator at
  the IONOS CF/level panel per the 2026-06-15 calibration method; peaks must stay under the
  1800 mVpp input clip). Alternates if level can't move: cw16 (raises per-bit efficiency, same
  trough problem), fade-phase-aware scheduling (research). The prior ANCHOR-COLLAPSE observation
  (07-01 afternoon: corr 0.95->0.2) did NOT reproduce in any of 6 subsequent 16QAM runs — kept
  below as historical until seen again.

### BUG-QAM16-RIG-ANCHOR-COLLAPSE (OBSOLETE 2026-12-06; opened 2026-07-01): 16QAM bursts stopped being acquired on the real rig

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: not reproduced in 6 forced-16QAM rig runs
after 2026-07-01, and the acquisition path it describes is gone from the data path - connected group
starts are found by the frame-structure detector (R15, 2026-12-04), warm groups carry no chirp, and peak
control is on by default. Reopen if a current-build forced-16QAM rig run shows the correlation collapse.

_Filed as:_ BUG-QAM16-RIG-ANCHOR-COLLAPSE: 16QAM bursts stop being ACQUIRED on the real rig (sync corr
0.95 → 0.2) while their PHY decodes clean — root cause NOT isolated

- Status: **OPEN — observed 2026-07-01 on IONOS MPG@20 (Mac↔Pi5, HEAD a81725d), forced 16QAM R2/3.** The transfer decoded 9+ groups cleanly (**77/77 deinterleave SUCCESS, 0 FAILED — zero fade-damage tax**), then fell into a persistent no-delivery saga: 117 nack + 74 timeout retx, no completion in 480 s. Sender escalates full-anchor resends; receiver pinned in `Full-anchor wait rejected DATA fallback (corr=0.34 < 0.50)`.
- **The discriminating signature:** same channel, minutes apart — QPSK R3/4 run sync-corr modes 0.92-0.99 (delivered 1.62 kbps clean); 16QAM run corr modes **0.16-0.29**. The constellation doesn't fail; the *acquisition* of its bursts does. Burst-erasure gate hits: 0.
- **Candidate mechanisms (untested):** (a) TX-side PAPR — 16QAM+cross-frame-interleave raises burst crest factor → per-burst hardware normalization lowers average power → the in-burst anchor chirp sinks toward the RX noise floor (the 2026-06-16 IONOS "high-PAPR data below the anchor" mechanism; `ULTRA_SIM_PAPR_PENALTY` exists because OTASim cannot exhibit this); (b) RX-side — decode/search backlog during the saga (#56 class) + the full-anchor-wait rejection threshold locking the pair into mutual starvation.
- **Discriminating experiment:** paired QPSK-vs-16QAM rig runs logging the Pi5 per-burst normalization factor (AUDIO category) and the Mac chirp-segment RMS/corr per burst; if 16QAM's normalization factor is materially lower, it's (a) — mitigations: anchor power boost within the normalization budget, PAPR reduction (clip/tone-reserve) on the data symbols, or descriptor-profile robustness. If not, instrument the full-anchor-wait state residency.
- **Impact:** blocks the entire 16QAM-on-hardware path (the only route to 3000 bps) regardless of the sim-side damage work. Sim CANNOT reproduce (fidelity gap — document per SIMULATOR FIDELITY rules). See `fable_analysis/09_WHY_STUCK_AT_2000_2026_07_01.md` §4.

### BUG-ACK-TIMEOUT-DOUBLECOUNT: unified burst ACK deadline counted burst airtime ~twice (+ phantom reanchor term) → every timeout saga paid ~8-10 s extra dead air — **CLOSED IN CODE by the 2026-07-02 RTO re-derivation (register reconciled 2026-07-03)**

**Moved from Active Issues 2026-12-06 (triage): CLOSED** 2026-07-02, as its heading says (the code now
sits in `connection_policy_arq.hpp:390-425`).

- Status: **CLOSED in code — register was stale.** The 2026-07-02 `unifiedBurstAckTimeoutMs`
  re-derivation (`connection_policy.hpp` ~1002-1053, comment: "RE-DERIVED 2026-07-02 (closes
  BUG-ACK-TIMEOUT-DOUBLECOUNT)") replaced the double-counting `physical_sack_hold_ms =
  max(configured window-hold, burstAirtime+30)` term with a receiver-response envelope derived
  from the SAME formula family as the receiver's group-timeout fast-NACK (rig-calibrated: 124
  groups across 4 MPG@20 transfers measured the clean-path group-end→SACK hold at 0-1 ms);
  `configured_sack_delay_ms` is deliberately no longer consumed on the burst path. This entry
  had stayed OPEN with pre-07-02 line numbers while the code claimed the fix — reconciled while
  landing the retx trough-pacing design (its §6.4), which deliberately adds ZERO deferral on
  the RTO path at Good so nothing in pacing depends on the RTO's exact length (a later RTO
  tightening makes pacing MORE valuable, not less).
- **Floor rule still binds (do not cut below):** the deadline back-stops the receiver's
  wall-clock group-timeout fast-NACK (`streaming_decoder.hpp:877` `BURST_TIMEOUT_MS_BASE` —
  its 8000 ms wall-clock floor is itself a tracked adaptivity item, NOT changed by pacing)
  and rig worst-case turnaround (~5.8 s post-burst latency; #56 RXQ backlog). The 2026-06-19
  premature-resend incident is the regression class to avoid. **Move both timers together.**

### BUG-MCDPSK-ACK-COLLISION (FIXED, moved 2026-12-06): a tone-burst partial SACK fired inside an MC-DPSK window burst

**Moved from Active Issues 2026-12-06 (triage): FIXED**: the partial-SACK hold is scaled to the MC-DPSK
frame airtime (`setToneBurstPartialSackDelayMs`, `connection_policy_arq.hpp:521-523`, applied
`connection_arq.cpp:922`); the hole-SACK repeat guard it blames is moot (ACK repeat count is 1 in every
mode); MC-DPSK ACKs go at the end of the turn with listen-before-ACK (INV-TONE-ACK-005).

_Filed as:_ BUG-MCDPSK-ACK-COLLISION: tone-burst partial-SACK fires < one MC-DPSK frame airtime →
half-duplex collision livelock — **FIX IMPLEMENTED (2026-06-30), pending lossy-rig validation**

- Status: **ROOT-CAUSED + REPRODUCED on the live IONOS rig + FIX IMPLEMENTED + ctest-clean (OFDM byte-identical). Pending: lossy-channel rig A/B (the faithful gate runs clean → no holes → can't exercise it; also confounded by BUG-MCDPSK-FILE-COMPLETION which blocks *completion* regardless).** Surfaced once #74 let MC-DPSK connect + transfer at low SNR (rig MPG@8, DQPSK R1/4, window=5).
- **Fix (implemented):** the real mechanism is the tone-burst PARTIAL (hole-bearing) SACK sliding timer (`selective_repeat_arq.cpp` ~622), hardcoded to `kToneBurstPartialSackDelayMs = 1500 ms` — correct for OFDM (short frames) but < one MC-DPSK frame airtime (3691 ms), so it fired while the sender was still transmitting a trailing failed frame. Made it configurable (`setToneBurstPartialSackDelayMs`, default 1500 → OFDM byte-identical) and the Connection scales it to `max(1500, timing.data_ms + 1000)` ≈ 4.7 s for MC-DPSK so the SACK lands in the inter-burst gap and the sender does a FAST retransmit instead of a timeout whole-window resend. Carrier-sense (defer until the channel is heard idle) is the fully radio-correct generalization + would also cover the rare multi-trailing-hole case; this airtime-scaled guard is the targeted fix.
- **What:** on a hole (a frame in the window fails to decode), the transfer livelocks: the SENDER retransmits the whole window on its 31.6 s RTO (`cause=timeout`, NEVER on a NACK), the RECEIVER keeps re-sending the same SACK (`group_seq=35 frame_mask=0x02`), they collide forever → 10/10 retries → DISCONNECT. The clean path (no holes) works fine — groups advance every ~21 s. Only the REPAIR path collides.
- **Trace (rig, MPG@8):** Pi5 (sender) TX bursts at 408.3 / 439.8 / 471.4 s (each 896256 samples ≈ **18.7 s**, period ~31.5 s); Mac (receiver) ACKs at 420.6 / 452.0 / 483.6 s (period ~31.5 s). Every ACK lands ~12 s INSIDE a sender burst → sender mid-TX (deaf) → never hears the NACK → times out → resends → next ACK lands in that burst too. Both ends on the same ~31.5 s period, phase-offset to collide.
- **Root cause:** `selective_repeat_arq.cpp:1747` — `guard_half_duplex_repeat = (bitmap == 0) && !sack_has_final`. The half-duplex peer-burst guard is DELIBERATELY disabled for hole-bearing SACKs (`bitmap != 0`) so repair feedback is "prompt." Correct for OFDM (short bursts → sender stops & listens fast), WRONG for MC-DPSK: the window burst is ~18.7 s so the "prompt" NACK fires straight into the sender's transmission. The RTO was made rate-agnostic (`computeMCDPSKAckTimeoutMs` scales with the 3691 ms frame) but the ACK-repeat guard was NOT — `setAckRepeatPeerBurstGuardMs(arq_.getSackDelay())` = **30 ms**, vs an 18.7 s burst.
- **Fix (next session):** peer-burst-guard the hole-SACK repeat ALSO on the long-burst path — delay it past the sender's window-burst airtime (`connection_policy::mcDpskBurstAirtimeMs ≈ 18.7 s`, already computed) so the NACK lands in the inter-burst gap. Rate-agnostic = guard derived from the actual burst airtime, not the 30 ms sack_delay. The fully radio-correct version is **carrier-sense** (don't key up while the peer is heard); the burst-airtime-scaled guard is the minimal targeted fix. Needs rig A/B on a lossy channel (collision only appears on a hole). Likely interacts with BUG-MCDPSK-FILE-COMPLETION (a persistent hole that never repairs).

### BUG-MCDPSK-FILE-COMPLETION: MC-DPSK file never finalizes — sender ACK RTO under-budgets the RTT → FINAL chunk never reached — **FIXED + GATE-PROVEN + HW-PROVEN on IONOS (2026-06-30)**

**Moved from Active Issues 2026-12-06 (triage): FIXED** 2026-06-30, as its heading says.

- Status: **ROOT-CAUSED (workflow + adversarial verification) + FIXED + ctest-clean + FAITHFUL-GATE PROVEN + LIVE-IONOS PROVEN.** gui_qso good@7 1KB MC-DPSK (ULTRA_ROBUST_IDLE_PING=1 to clear the handshake floor, DBPSK R1/4): **FILE_CRC_OK_COUNT=2, ALPHA_FILE_DONE_COUNT=1, RESULT=PASS** (was FILE_CRC_OK=0 / resend-forever / FAIL). GOODPUT=10 bps (~11 min/1KB — the #71 SPEED lever, not this bug). Pre-existing (#73); surfaced once the handshake fixes let MC-DPSK connect + the ACK-collision fix (33ccade) widened the receiver hold.
- **HW proof (2026-06-30, IONOS MPG@8 Good, Pi5→Mac, commit 9579a1a both ends, ULTRA_ROBUST_IDLE_PING=1 + ULTRA_CONNECT_RATIOMETRIC_SNR=1):** ladder correctly dropped to **MC-DPSK DBPSK R1/4** (mcdpsk_in_band effective SNR 0.9–5.1 dB read < 10 → not OFDM), **ARQ window=3 timeout=43.6 s** (the fixed RTO; old ~30 s < 37.9 s RTT), both tone-burst ACKs `bitmap=0x0` (**0 retx, 0 holes**), sender `[FILE] Transfer complete (37.4 s)`, receiver `Received OK (568 bytes, CRC ok)` → **md5 65f0ced2…b0de byte-identical**. The old build blind-resent forever here; now it finalizes cleanly. Goodput 0.12–0.20 kbps = #71.
- **NOT an assembly/flag/routing bug** (the earlier hypothesis): the receiver path is byte-correct and identical to OFDM (every delivered seq → "Processed file transfer payload"; FINAL/MORE_FRAG plumbing sound; file chunks are FrameType::DATA → `file_transfer_.processPayload`, NOT the binary DATA_START/CONT/END path). The real cause is a **sender-side ACK-RTO defect**: `computeMCDPSKAckTimeoutMs` was passed `arq_.getSackDelay()=30 ms` instead of the **6376 ms receiver tone-burst SACK hold** (that 33ccade added), AND omitted the **~16 s receiver serial-decode latency** (#56). So the RTO (30.1 s) < the measured half-duplex RTT (**37.9 s**) → the sender blind-resends the whole window before the ACK lands (all 21 retx `cause=timeout`) → doubled airtime → the FINAL chunk (~seq 32 of 33) is never reached in a bounded session → `checkAndFinalizeReceive` never fires → `file-recv=0`. This bug and BUG-MCDPSK-ACK-COLLISION are the SAME bug (33ccade widened the hold without updating the sender deadline).
- **Fix (CHANGELOG 2026-06-30):** `computeMCDPSKAckTimeoutMs` now budgets the full physical RTT (`2·tx_burst + receiver_sack_hold + ack + turnaround` ≈ 43.5 s > 37.9 s), lower clamp lifted to the physical floor; Connection computes the hold ONCE and feeds both the receiver setter and the sender RTO. Completion now reliable in an unbounded session.
- **Remaining (separate lever, NOT this bug):** SPEED. RTT ~38 s × ~11 windows ≈ **~7 min for 1 KB** (the #56 decode latency + 32-byte chunks / window=3 = ~33 seqs). Practical MC-DPSK files need #71 (DQPSK rung / bigger chunk / window). Repro: `/tmp/v72_nat7`; completion proof: `/tmp/v73_complete`.

### BUG-MCDPSK-CONTROL-BAUD: CONNECT_ACK shipped at the data rung's mod/baud → handshake strand on sps≠1024 rungs — **FIXED (#72, 2026-06-29, CHANGELOG)**

**Moved from Active Issues 2026-12-06 (triage): FIXED** 2026-06-29, as its heading says.

- Standardized MC-DPSK on sps=1024 + routed handshake-negotiation frames through the DBPSK control profile. Forced rungs now CONNECT; no regression. See CHANGELOG.

### BUG-HANDSHAKE-PING-FLOOR: low-SNR PING/CONNECT classifier starves → handshake never connects below ~15 dB Good (caps ALL operation) — **FIXED, DEFAULT-ON (2026-07-01) — RE-OPENED for the mid-SNR SIM window (see re-open note)**

**Moved from Active Issues 2026-12-06 (triage): FIXED**: the absolute `kPingChirpLockMaxDataRMS` gate
was deleted (195d6da1, INV-RX-LEVEL-001), `ULTRA_ROBUST_IDLE_PING` frozen ON (f3818be2), and the PING
verdict is the spectral window test since 2026-12-05 (INV-PING-SPECTRAL-001,
`ping_gap_spectral::evaluate`).

- **RE-OPEN NOTE (2026-07-01 evening, found by the #58 Good@12 boundary probe):** at SIM
  reference levels good@12 the PING's noise-flooded gap reads data_rms **0.23** — ABOVE the
  a81725d high-SNR-churn gate `kPingChirpLockMaxDataRMS=0.16` — so the robust chirp-lock emit
  is SUPPRESSED (chirp corr 0.66-0.75 solid, ratio 0.78 "data-bearing", path1=0 path2=0, no
  PONG, 5/5 PING timeouts, 2/2 seeds). This is the documented "0.16 is absolute → level-fragile"
  caveat biting: the gate separates rig PING gaps (0.04-0.09) from good@20 false-syncs
  (0.28-0.33), but the good@10-15 SIM window falls in between. The a81725d "PROVEN good@10/12"
  claim predates the 0.16 gate and no longer holds. Rig low-SNR (MPM@8 etc.) unaffected. Fix as
  already noted: noise-floor-RELATIVE emit gate. Until then, sim work at good@10-15 cannot
  connect out-of-box.
- **ctest reproducer (2026-07-02):** `UltraTncSimAudio` (OTASim lobby awgn@15) now FAILS on
  this window deterministically — PING gap reads data_rms 0.1653 (> the 0.16 emit gate),
  ratio 0.547 (≥ 0.5 "data-bearing"), robust emit suppressed → no PONG → "timed out waiting
  for command line". Verified pre-existing on main (fails at main HEAD with a clean tree,
  2026-07-02); NOT a live-ladder or connect-policy regression. awgn@15 sits in the same
  in-between band as good@10-15. The red ctest is THIS bug; fix = the noise-floor-relative
  emit gate above. **FIXED 2026-07-07 by STAGE 1.5 (below): PASS ×3, handshake 16 s (was
  never-completes). NOTE: it can still fail under `ctest -j4` when a GUI sim runs
  CONCURRENTLY on the same machine (real-time CPU starvation, harness artifact).**
- **STAGE 1.5 (2026-07-07, LANDED — the mid-SNR window CLOSED):** the noise-floor-RELATIVE
  emit gate the entries above called for. `gap_is_noise` = IN-BAND gap RMS (same 101-tap FIR
  as `IdleNoiseSNREstimator`) ≤ the receiver's own measured idle floor × 1.5 — level-invariant
  (#74-safe) and high-SNR-safe by construction (a real payload rides sqrt(1+SNR_lin) above the
  floor; the good@20 false-sync class reads ~10×). TWO WRONG CUTS documented for posterity:
  (a) comparing the RAW-domain gap vs the in-band floor never fires (broadband ambient reads
  ~2.9× the in-band floor); (b) comparing raw-vs-raw fires but COMPRESSES the payload
  discriminant to sqrt(1+SNR·B_band/B_tot) ≈ 1.49× at good@10 → misclassified a real CONNECT
  as a PING (caught in sim). In-band-vs-in-band is the only correct domain. Also: the CW0-peek
  wait gate honors gap_is_noise (no more multi-second 4-CW waits per flooded probe), and
  sync-found feeds the estimator the pre-chirp ambient prefix (SyncResult.preamble_start_sample,
  boot-only) so a first-pass responder has a floor reference. This RETIRES the never-implemented
  STAGE2 `bare_chirp_expected_` plan as the gate for the robust emit (the noise-relative test
  subsumes it). PROVEN: sim good@10 out-of-box CONNECT+PASS (QPSK R1/4, CRC ×2), good@20 PASS
  2070 bps 0 spurious, UltraTncSimAudio PASS ×3.
- Status: **FIXED + DEFAULT-ON (rig path); mid-SNR sim window re-opened by the emit gate.** `ULTRA_ROBUST_IDLE_PING` promoted DEFAULT-ON (opt-out `=0`) after all three sub-issues were closed: (1) initiator #27 (bare_chirp_expected_=FALSE during CONNECTING), (2) responder starvation (STAGE2 expects-CONNECT window), (3) high-SNR churn (data_rms≤0.16 emit gate). VERIFIED: good@20 sim PASS with the emit active (2/2 PING/PONG, 1860 bps); rig **MPM@8 pure-default (zero env vars) connects + delivers CRC-clean** (2/2). With #74 (ratiometric) also default-on, the low-SNR path is now the shipped default on a real radio. See CHANGELOG 2026-07-01.
- **What:** a PING is a bare chirp with no data (`encodePing`→`generatePreamble`). The receiver tells a PING from a CONNECT with a LEVEL test (`data/training RMS ratio < 0.5`, abs floor 0.16). At low SNR broadband noise floods the PING's silent gap (ratio 0.68–0.88 > 0.5) → real PING reads as a faded CONNECT → waits for a 4-CW frame that never comes → no PONG → never connects. The chirp itself locks solid (corr 0.6–0.75). Floor map (faithful gate): never connects awgn@6/8 good@8/10/12; marginal good@15; reliable good@20. The published 5 dB AWGN *data* floor never caught this (`measure_ack_fer` skips the live handshake).
- **Fix (env-gated):** when the knob is ON, a solid chirp-lock with a low-LLR (false-lock-rejected) frame emits the PING on chirp signature alone; gated on `bare_chirp_expected_` (FALSE during CONNECTING) so a faded CONNECT_ACK isn't mis-PONGed (#27-safe on the initiator). PROVEN: good@10/12 never-connect→PASS, good@20 no-regress.
- **STAGE2 (2026-07-01, LANDED — responder hole CLOSED):** on PONG-TX the responder now sets `bare_chirp_expected_`=FALSE + arms a ~20 s expects-CONNECT window (app.cpp), mirroring the initiator's PROBING→CONNECTING disarm, then the tick re-arms. Sound for any window: while CONNECTING the initiator re-SENDS CONNECT (never re-PINGs, connection.cpp:2421-2442) and a stray PONG to a CONNECTING initiator is a no-op + half-duplex-inaudible, so worst case is occasional harmless waste, never permanent starvation.
- **Remaining before default-ON (RESOLVED 2026-07-07 by STAGE 1.5 — kept for history):** flipping `ULTRA_ROBUST_IDLE_PING` default-ON REGRESSES the faithful sim gate at good@20 — the near-silent HIGH-SNR PONG's residual pushes the data/train ratio just above 0.5 (data_bearing) with low LLR + a real chirp, so the robust emit fires SPURIOUSLY → PING/PONG churn (11/9) → ~30 s connect → gate overrun. Isolation-proven: same build with `=0` → good@20 PASS (1860 bps); STAGE2 alone is clean. FIX NEEDED: a high-SNR-safe emit gate (e.g. a higher data_bearing floor separating a noise-FLOODED low-SNR PING (ratio 0.68–0.88) from high-SNR PONG residual (~0.5–0.6)). Also: throughput below ~8 dB is a separate lever (#71), not this bug.

### BUG-IONOS-PI5-CHEAP-DAC (OBSOLETE 2026-12-06): Pi5->Mac handshake one-way on a cheap USB card

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: the cheap USB card left the path on
2026-07-26 (Fe-Pi, docs/ANALOG_CHAIN_VERIFIED_2026_07_26.md), and both software mitigations ship - the
level-relative erasure gate (`kBurstErasureAnchorFrac`, `streaming_burst_interleave.cpp:828-833`) and
MC-DPSK clock / slow-jitter tracking (`multi_carrier_dpsk.cpp:664-768`).

_Filed as:_ BUG-IONOS-PI5-CHEAP-DAC: Pi5→Mac handshake one-way — cheap-card carrier JITTER (root cause
REFINED 2026-06-15) — partial software mitigation landed

> **⚠ SUPERSEDED IN PART — 2026-07-26. The card described below is NO LONGER IN THE PATH and its
> measured figures MUST NOT be cited as current.** The Pi5 now runs an **Fe-Pi Audio / sgtl5000**
> codec HAT (confirmed via `aplay -l` and `wpctl`). That path was measured directly with
> `tools/measure_analog_path.py` (16-tone multitone, Pi5 → IONOS WGN@40 → Mac, at the operational
> RX level — capture RMS 0.0924 vs 0.082 in real transfers):
>
> | metric | this entry's cheap USB dongle | **Fe-Pi, measured 2026-07-26** |
> |---|---|---|
> | band tilt | 14.8 dB | **0.7 dB** |
> | analog SNDR ceiling | (implied by −17.8 dB distortion) | **30.7 dB** |
> | cost at dial 20 | — | **0.36 dB** |
>
> A 30.7 dB ceiling costs 0.36 dB at a 20 dB dial, so **the analog chain is clean and cannot
> explain the ~5.3 dB sim-vs-rig SNR discrepancy** that was briefly (and wrongly) attributed to
> it. See CHANGELOG 2026-07-26. The BURST_ERASURE level-relative fix below remains valid on its
> own merits — a level-relative gate is correct regardless of which card is attached — but the
> "~6× lower RX operating level" premise should be re-measured before being relied on again.
> What is still genuinely open from this entry: nothing hardware-side has been re-verified for
> JITTER; only tilt, distortion and SNDR were measured.

- Status: **OPEN (hardware), root cause REFINED + software mitigation landed 2026-06-15.** First
  Mac↔IONOS↔Pi5 bringup. After the CONNECT-decode code fix (CHANGELOG 2026-06-14), Mac→Pi5 completes
  (CONNECT decodes 4/4, Pi5 CONNECTED) but Pi5→Mac CONNECT_ACK never decodes → initiator never
  CONNECTED → no file transfer.
- **UPDATE 2026-06-16 — when the handshake DOES complete (Mac→Pi5, MPG), the FILE TRANSFER stalls,
  and the proximate mechanism is now isolated from the real receiver log (`/tmp/pi5_full.log`):**
  the chirp anchor decodes but burst data frames 2–6 are ERASED every group at broadband RMS
  0.0038–0.0145 (all under the absolute `BURST_ERASURE_RMS_THRESHOLD=0.015`) → all-zero-LLR group →
  `header invalid` → ARQ retransmit → stall. The 0.015 gate was implicitly "~25 dB below the SIM
  anchor (0.27)"; at the cheap card's ~6× lower RX operating level it became only ~5 dB below the
  anchor and erased recoverable frames. **FIX A landed (UNCOMMITTED, see CHANGELOG 2026-06-16):** the
  gate is now operating-level-RELATIVE (`max(0.055*anchor, 0.005)`), zero sim regression, keeps 16/20
  of the erased frames on IONOS. **Hardware note (user, 2026-06-16): the MPG logs are the CLEAN Fe-Pi
  HAT, not the old USB card** — so the deficit is codec-INDEPENDENT (high-PAPR data below the anchor +
  lower RX operating level + Good fade nulls), and on a clean codec the KEPT frames should DECODE, so
  FIX A is likely the actual fix (the cheap-card per-carrier-LLR / `CHEAP_CARD_ROBUSTNESS_PLAN.md` work
  applies only to the old USB card). Re-test Mac→Pi5 MPG with `ULTRA_BURST_RMS_DIAG=1` to confirm the
  anchor/level + that frames are KEPT and decode; if marginal, raise RX gain and/or use R2/3 (the
  morning run negotiated the fragile R3/4). Decisive proof is rig-only.
- **UPDATE 2026-06-15 — the "bad clock, swap the card" diagnosis was RE-EXAMINED and largely REFUTED;
  the real lever is carrier JITTER, and a software mitigation now recovers the slow-jitter regime.**
  In-sim impairment discrimination through the real encode→AWGN→decode path (`test_mcdpsk_clock_offset`,
  CHANGELOG 2026-06-15) showed: (1) sample-CLOCK offset is NOT the bottleneck — R1/4 LDPC decodes CRC-
  clean to ±1000 ppm with or without correction, and the prior "−1800..−3000 ppm wandering" figure was a
  measurement artifact (a crystal cannot wander ~1200 ppm run-to-run; the values match an integer ALSA
  buffer-period drop = USB starvation on the headless Pi); (2) band TILT is NOT the bottleneck (frequency
  diversity + LDPC ride through 20 dB); (3) the cheap DAC's ±7 Hz carrier JITTER IS the bottleneck (it
  exceeds the DQPSK ±45°/symbol decision margin → payload garbage, chirp survives). The MC-DPSK demod now
  has clock-offset + carrier-jitter tracking (default on) that recovers SLOW jitter and is a proven no-op
  / no-harm otherwise. So this is no longer purely an equipment fault — re-test with the current build
  before concluding a card swap is needed.
- **LIVE IONOS BRINGUP 2026-06-15 — DEFINITIVE ISOLATION (the re-test above, run on real hardware).**
  Worked the full Mac↔IONOS↔Pi5 path knob-by-knob and eliminated everything except the card:
  - **Wiring:** one direction (Pi5→Mac) was dead (Mac RX rms 0.0004 = digital silence) until a CABLE
    SWAP — then both directions carried signal. (So part of the original failure was a bad cable, not
    the modem at all.)
  - **IONOS input CLIPPING (the big one):** the Pi5's transmit was overdriving the IONOS input — the
    panel read `Lvl=2000 mvp-p` RED with `CF=1.01 [0.05 dB] (PEP/Pavg)` = the multi-carrier signal
    arriving as a HARD-CLIPPED SQUARE WAVE (a clean MC-DPSK signal is CF≈10 dB). That clipping, not the
    DAC, was garbling the CONNECT_ACK at high level. Gain staging: the IONOS CH-IN gain (factory default
    1; had been run at 5–20) and the **Pi5 ALSA `Speaker` volume are the real level knobs** — see tx_drive
    note below. Nominal IONOS input max is 1800 mvp-p; the modem's ~10–12 dB crest factor means target the
    *average* well under that (peaks clip first).
  - **CONNECT_ACK→PING misclassification (software, FIXED):** once clipping was removed, the Mac decoded
    the low-level CONNECT_ACK to garbage AND then mis-classified it as a PING via the
    `pre_ldpc_llr_reject` path (ldpc_attempted=false short-circuits `ping_by_chirp_lock`), firing BEFORE
    the 06-14 ratiometric 4-CW wait gate. FIXED (CHANGELOG 2026-06-15): a ratiometric guard lets a
    data-bearing (ratio≈1) MC-DPSK frame fall through to the full 4-CW decode instead of being pinged.
    HW-confirmed the Mac now attempts the 4-CW decode (`got 2592 soft bits`); PingDetector + 16/16
    regression still pass.
  - **Level matched, decode STILL fails → THE CARD.** With wiring, clipping, and classification all
    fixed, swept the Mac's RX: at 0.08 (low), **0.16 (matched to the Pi5's working 0.17), and 0.20**, the
    4-CW CONNECT_ACK decodes to GARBAGE every time — while the SoundBlaster→Pi5 CONNECT decodes fine at
    0.17. Same level, clean, green, no clipping; only the transmitting card differs. **Definitive: the
    cheap Pi5 USB dongle's TX is the limit** (its measured tilt+distortion+jitter), beyond what the
    clock/slow-jitter trackers recover.
  - **tx_drive is NOT a software bug (correction of an in-flight claim).** On the Pi5, changing tx_drive
    (0.10/0.20/0.70) barely moved the level — but the AUDIO-category log shows the per-burst hardware
    normalization is APPLIED, not bypassed (no `normalization bypassed fragment` warning), and tx_drive
    DID work on the Mac (0.7 clipped to 2000). So the software is correct; the Pi5 cheap card's analog
    output just doesn't respond linearly to the digital level (saturation/compression — same hardware
    trait as the decode distortion).
  - **Commercial-modem paradox / forward path:** the user runs this exact dongle with a commercial HF modem, so the
    card is usable by a *robust-enough* handshake. Our 4-CW DQPSK R1/4 CONNECT_ACK simply isn't as
    robust. Two paths: (a) swap to the SGTL5000 I2S HAT (on hand) for an immediate working QSO;
    (b) earn cheap-card tolerance in software — DBPSK control frames (double the phase margin vs jitter)
    + per-carrier SNR weighting (handle tilt) + more control-frame FEC. See docs/CHEAP_CARD_ROBUSTNESS_PLAN.
- **Root cause (tone-test measured, /tmp/measure_pi5_tx.sh + measure_mac_tx.sh + analyze_tone.py):**
  the Pi5's cheap "USB Audio Device" **DAC/playback** is the problem. Same IONOS, same two cards,
  TX/RX roles swapped — only the transmitting card differs:
  | metric | Pi5 cheap card TX (fails) | Mac SoundBlaster TX (clean) |
  | band flatness across 0.5-2.6 kHz | **14.8 dB tilt** | 5.7 dB |
  | 2nd-harmonic distortion | **-17.8 dB** | -36.7 dB |
  | freq accuracy (jitter) | **±7 Hz** | ±0.5 Hz |
  The cheap DAC's 15 dB band tilt starves the edge MC-DPSK carriers + the distortion/jitter smear the
  DPSK phase → the multi-carrier 4-CW payload fails to decode, while the robust band-sweeping chirp
  shrugs it off (CFO≈0, chirp decodes) — hence PING works, CONNECT payload doesn't. The cheap card's
  **ADC/record is fine** (reverse dir clean), so it's specifically the TX path.
- Of the three measured TX impairments, the discrimination (above) shows tilt is absorbed by diversity
  and a stable clock offset is absorbed by LDPC; the **jitter** is what crosses the DQPSK margin. The
  measurement was also taken on the Pi5 host, so part of the apparent jitter/tilt may be Pi-side USB
  starvation rather than the DAC itself (re-measure driving the cheap card from an unloaded host to
  separate DAC-intrinsic defects from host starvation — recommended experiment).
- **Fix order (revised 2026-06-15):** (1) re-test Pi5→Mac with the current build — the new MC-DPSK
  clock+jitter tracking may already close it if the real jitter is slow; (2) if it still fails, capture
  a Pi5-TX CONNECT recording and decode it offline to confirm jitter rate vs an ALSA-drop discontinuity;
  (3) swap the Pi5's cheap USB soundcard as a BACKSTOP only if the residual jitter is fast/large enough
  to be below the trackable regime. Earlier "balance the L/R levels" framing was wrong/incomplete. HW
  knobs the bringup harness sets: Pi5 `callsign=PI5`, `tx_drive=0.7`, ALSA Speaker −3 dBFS; Mac
  `tx_drive=0.7`, input vol 60. Run the gui_qso gate LID-OPEN on an unloaded machine (lid/throttle →
  ALPHA audio starvation `SKIP unsearched < min` → false FAIL).

### BUG-TNC-B2F-002: post-burst non-burst FF frame not delivered (blocks bulk-accum-to-burst B2F) — LAYERED

**Moved from Active Issues 2026-12-06 (triage): FIXED**: Layer 2 cannot happen (Z=27 only since the Z=81
deletions of 2026-11-29 / 2026-12-04), and Layer 3's trigger is gone - the TNC's burst lock releases at
modem backlog 0 (560d6f20, CHANGELOG 2026-11-30 "Short messages: interactive after a bulk"), so the
trailing FF goes interactive. TNC scenarios 13/13 PASS 2026-11-30. A PAT B2F image re-run would formally
close it.

- Status: **FIXED 2026-06-05.** ROOT CAUSE (LAYER 2, finally isolated): the ENCODER did not revert
  its LDPC lifting-z after a burst. A burst lifts the encoder to z=81 (`setLDPCLiftingZ(81)` in
  transmitBurst); nothing reverted it, so the next non-burst frame on the `transmit()` path (the FF
  terminator, a chat line, an SR-ARQ repair) was still encoded at **z=81 (~106 880 samples)** while
  the receiver — which DOES revert at group-end — decoded it as **z=27 (~17 920 samples)**. BRAVO
  read the first ~17 % of a z=81 frame as a z=27 frame → saturated-magnitude/random-sign LLRs
  (`|llr|=20`, `llr_avg≈0`) → LDPC 0/CW → never ACKed → stall. Fix: revert the encoder to z=27 for
  every non-burst frame (`modem_engine.cpp` transmit() dispatch). Plus the TNC accumulation was made
  spec-correct (honest VARA `BUFFER` — see CHANGELOG 2026-06-05) so the body no longer striped across
  burst+interactive transports (the out-of-order corruption). 20 KB JPEG now delivers byte-identical
  with a CLEAN teardown on the plain (no-bulk) path, GUI-verified. Layers, peeled in order:
  - LAYER 0 (sync acquisition): FIXED 2026-06-04 (catch-up drain + full-anchor buffer, CHANGELOG).
  - LAYER 1 (§14.24 gate drop): **FIXED 2026-06-05** — `have_burst_descriptor_` now drops at
    group-end (`finalizeBurstGroup`, streaming_burst_interleave.cpp) instead of persisting the whole
    connection, so the trailing FF is no longer gated as mid-burst. The FF now REACHES the decoder
    (`Chirp detected … escalating to N CWs`). Verified no multi-group regression: gui_bidir AWGN@20
    7/7 each way, 0 CWfail.
  - LAYER 2 (post-burst mode-revert — **REMAINING**): the FF demodulates to garbage — saturated
    magnitude, random sign (`CW FAIL, llr_avg≈0.3, |llr|=20`). RULED OUT as root (traced 2026-06-05):
    NOT a buffer/coordinate bug — `process()` calls `processPresynced(samples, 2)` which skips 2
    training symbols from the buffer START, and `sync_position_ = search_start + start_sample` points
    AT the training (the `training_start=63839` in the log is only the CFO phase ref, and cfo=0 here);
    NOT the CW-count (2 vs sent 1) — that fallback is a SYMPTOM: the CW0 header peek can't read a
    valid header BECAUSE the demod is already garbage. ROOT: post-burst, BRAVO does not fully revert
    to NON-burst interactive mode. The FF is a small non-burst interactive frame that on the normal
    (no-preceding-burst) path delivers fine via LIGHT-LTS + the proven non-burst decode; but here it
    is sent with a FULL preamble (post-burst `forceNextFrameFullPreamble` / `expect_full_ofdm_anchor_`
    re-anchor) and decoded through the full-anchor burst-data path, which mis-estimates/mis-structures
    it → garbage soft bits. LAYER 1's latch-clear reverted ONE piece of burst state
    (`have_burst_descriptor_`); the remaining burst-data-mode state (the full-anchor expectation, the
    data-decode profile, `fixed_frame_codewords_`) is not reverted, so the trailing FF is treated as
    burst data. Fix = complete the post-burst revert so the trailing interactive frame decodes as a
    normal non-burst frame — a COORDINATED encoder+decoder change (both ends must agree the burst is
    over and drop back to the light-LTS interactive PHY). This is the production form of the
    declared-but-unwired `traffic_profile.hpp` TrafficClass system (File vs Chat/Control). Deliberate
    work, must not regress the burst path; do not land blind against hanging-run verification.
  - LAYER 2 SIDESTEPPED (2026-06-05): rather than fix the broken non-burst full-anchor demod, the
    TNC now ROUTES the trailing FF through the BURST path too (`bulk_burst_started_`,
    tnc_session.cpp): once a body has bursted, trailing flushes stay burst, reusing the PROVEN
    burst descriptor+group decode (same path that delivers the body 10/10). This made the image
    deliver byte-intact over burst.
  - LAYER 3 (clean teardown — **REMAINING**): the FF is a tiny (3-byte) 1-frame burst. It DELIVERS
    (BRAVO `Received OK (3 bytes)`), but its tone-burst GROUP-ACK does not get back to ALPHA
    (`group-ACK timeout`), so ALPHA's `file_transfer_` stays SENDING/busy. The next trailing flush
    then fails `sendFile` "already in progress" and the bulk-accum retries every quiet period (~65
    wasted re-stages of the same 3 bytes) → the sender's `connect` never exits cleanly (the message
    IS delivered; only the sender-side close hangs). Root: tiny / turn-flip-boundary 1-frame burst
    groups don't ARQ-complete on the sender side (related to the old "Issue 2 turn-flip" ACK
    reliability). Fix candidates: (a) make tiny/last-group tone-burst ACKs reliable at the turn
    boundary; (b) coalesce body+FF into ONE burst (under-report BUFFER 0 early so PAT writes the FF
    before the body transmits, then burst both — risk: premature Flush close); (c) the LAYER-2 PHY
    fix so the FF can go non-burst. An idle-gated flush (only flush when `getTxBackloggBytes()==0`)
    was added but does NOT cover this (a tiny burst reports ~0 remaining bytes while file_transfer_
    is still busy on the ARQ).
- Symptom: with `ULTRA_TNC_BULK_ACCUM=1`, a PAT B2F body now bursts (z=81) and decodes CRC-clean,
  but the trailing non-burst `FF` terminator never reaches PAT (`Receiving … offset 0`, mailbox
  empty). PAT retries the whole message (`100%→0%→100%`) → the run HANGS instead of disconnecting.
- Root cause: after acquiring the post-burst full-anchor chirp (now succeeds, `up_pos` small),
  BRAVO does a control-first peek (1 CW) then processes the frame with the **burst-data geometry**
  it's still holding — `samples=10080` (burst frame size), reconfigures to the QPSK R1/2 *data*
  profile — but ALPHA's `FF` is a NON-burst frame (29 B → 106880 samples, full preamble, ~2 CW at
  R1/4). Geometry/profile mismatch → the FF never completes → not routed to the data port. The
  plain non-burst path WORKS when NOT preceded by a burst (the pre-bulk-accum image delivered),
  so the burst-left decoder state (`have_burst_descriptor_` set per group at
  `streaming_ofdm_decode.cpp:762`, the burst frame geometry, warm-sync next-group expectation) is
  what mis-decodes the trailing non-burst frame. There is no end-of-burst signal, so the receiver
  stays in burst-decode mode.
- SURGICAL root cause (fully traced 2026-06-05, with debug logging since reverted):
  1. The BODY delivers fine. Confirmed via temporary logs in `onFileReceived`/`onModemDataReceived`:
     the burst body decodes CRC-clean and BRAVO-TNC delivers all 12215 bytes out its data port to
     PAT-BRAVO (`state=CONNECTED, marker=raw, data_out=1`). The POLLOUT flush is correct. In B2F the
     sender writes body → `Flush()` → THEN the `FF` terminator, so PAT-BRAVO HAS the body and is
     waiting only for the FF (its `offset 0` line is just stale; VARA `Read` has no deadline so it
     waits forever, no timeout).
  2. The FF (a 1-CW non-burst frame after the burst) is DROPPED at the §14.24 gate
     `streaming_ofdm_decode.cpp:1013-1022`: `if ((use_burst_interleave_ || burst_transport_rx_) &&
     connected_ && have_burst_descriptor_) { re-search; return; }`. The control-first peek decodes
     the FF's CW0 at R1/4-control profile → garbage (the FF is DATA, not control) → reaches this
     gate → re-searched away.
  3. THE LATCH: `have_burst_descriptor_` is set on the first BURST_HEADER
     (`streaming_ofdm_decode.cpp:762`) and PERSISTS for the WHOLE connection — by deliberate design
     it is cleared ONLY on disconnect (`streaming_decoder.cpp:537-551`; it is the RX source-of-truth
     for the descriptor-declared z=81, must survive across groups+ACKs within a transfer). So after
     the body burst it stays set forever and the gate drops EVERY post-burst non-burst frame.
- Fix direction (NOT done — deliberate cross-engine change, must not regress §14.24 / z-lifecycle):
  clear `have_burst_descriptor_` when the burst FILE TRANSFER COMPLETES (the clean "burst is over"
  signal — preserves in-burst z-sizing). The completion signal lives in the ProtocolEngine
  (`FileTransferController::on_received_` → `Connection::setFileReceivedCallback`), but the latch
  lives in the ModemEngine's `StreamingDecoder`; there is no existing ProtocolEngine→ModemEngine
  path, so this needs new wiring (e.g. a `StreamingDecoder::clearBurstDescriptor()` invoked from the
  file-received callback at the app/TNC layer that holds both engines). Do NOT shortcut with
  `&& waveform_->wasBurstInterleaved()` on the gate — mid-burst noise has a ~50/50 marker and would
  fall through to the data decode, re-introducing the §14.24 shared-estimate poisoning.
- BONUS bug found: bulk-accum (BRAVO side) also hoards PAT-BRAVO's small CONTROL sends (BUFFER 50 on
  its SID/FS+) — the cap should apply only to bulk bodies, not tiny control writes.
- Repro: `ULTRA_TNC_BULK_ACCUM=1 /tmp/b2f_pat/run_image.sh` (BOUND with a timeout — it HANGS, PAT
  retries 100%→0%→100% forever). Diagnostics: VARA_DEBUG=1 on PAT for its data RX;
  `ULTRA_S16_TRACE_WARM_WINDOW=1` + BRAVO `--log-category …,sync`; mailbox
  `/tmp/pat_bravo_mbox/BRAVO/in/*.b2f`.

### BUG-TNC-B2F-001: bidirectional B2F stalls — the NON-BURST short path (the actual message path) was dead at RX + ACK

**Moved from Active Issues 2026-12-06 (triage): FIXED** (issues 1, 3, 4, 2026-06-03) and **OBSOLETE**
(issue 2): per-turn chirp re-acquisition no longer exists (R15), and bidirectional bulk over one
connection passes in the TNC marathon (`tools/tnc_scenario.py:707-714`, AWGN 10 / Good 10, 2026-11-30).

- Status: **FIXED for the message path** (2026-06-03). Issues 1, 3, 4 fixed; Issue 2 (burst
  turn-flip) remains but is **off the B2F message path** (Winlink messages are small → non-burst).
- Symptom: PAT↔PAT Winlink message over `ultra_tnc`/OTASim connects + completes the B2F
  handshake, then never delivers. **Reproduces single-machine** (shared clock) → NOT a
  cross-machine timing problem. (Earlier framing chased the burst path because an A/B test
  forced `kInteractiveMaxBytes=0`; the DESIGN routes small messages to the non-burst path.)
- Root cause (Issue 1, fixed `c27aa45`): the one-way burst bypass skipped the ISS/IRS turn
  gate → both B2F stations keyed up uncoordinated and collided. Fixed via `half_duplex_interactive_`
  turn-gating. Serialization verified correct.
- **Root cause (Issue 3, fixed 2026-06-03): the receiver synced cleanly (corr=1.0, SNR 28 dB)
  yet DROPPED every non-burst DATA frame.** When `burst_transport_rx_` became the unconditional
  default (ULTRA_BURST_TRANSPORT removed 2026-06-02), the §14.24 control-peek-fail re-search at
  `streaming_ofdm_decode.cpp:~1004` started discarding ALL non-burst multi-CW DATA as
  "burst-regime noise": a non-burst `sendBinary` frame carries no BURST_HEADER descriptor →
  `pending_total_cw_=0` → it enters the 1-CW control peek, fails it, and was re-searched away.
  Fix: gate the re-search on `sync_controller_.have_burst_descriptor_` (only mid-burst, where a
  real burst's SHARED channel estimate is at risk); a standalone non-burst frame falls through
  to the legacy data decode → delivered via SR-ARQ.
- **Root cause (Issue 4, fixed 2026-06-03): the responder ACK'd in the wrong waveform.** The B2F
  responder pre-confirms `handshake_confirmed_` in `enterConnected` (so it can speak first),
  which skipped the only site that fires `on_handshake_confirmed_()` → the modem's
  `handshake_complete_` stayed false (reset by `setConnected()`, with `setWaveformMode`→OFDM
  landing afterwards), so BOB keyed its SR-ARQ ACK in **MC-DPSK** while ALICE listened in OFDM
  → ACK never landed → ALICE retransmitted to the retry cap. Fix: re-fire `on_handshake_confirmed_()`
  once on the responder's first decoded frame (guaranteed past `setConnected`+`setWaveformMode`),
  switching TX onto the negotiated OFDM data waveform.
- Verified: `tests/test_ultra_tnc_sim_audio` (two real `ultra_tnc --sim-audio` over OTASim).
  Default = bulk burst file (8192 B, CRC-clean — no regression). `ULTRA_TNC_TEST_NONBURST=1` =
  bidirectional 300 B short message, **CRC-clean BOTH directions** (was: forward dropped entirely).
- **End-to-end VERIFIED (2026-06-03):** real PAT↔PAT Winlink B2F, single machine
  (OTASim → 2×`ultra_tnc` → 2×PAT). `pat connect varahf:///BRAVO` ran the FULL exchange clean —
  banner → proposal → `FS +` → body 0%→100% → `FF`/`>FQ` → disconnect — and the message landed in
  BRAVO's inbox. The prior session stalled at the proposal; now it delivers.
- Root cause (Issue 2, still open): the BURST path needs full chirp+LTS **anchor re-acquisition
  on every turn-flip**; a burst transfer whose turn flips mid-stream re-acquires at corr~0.27.
  Not on the message path; relevant only to bidirectional *bulk* over one connection.
- Full diagnosis + repro: `docs/TNC_B2F_HALFDUPLEX_FINDINGS_2026_06_03.md`.

### BUG-FINACK-001 (FIXED, moved 2026-12-06): final-group ACK loss made the sender resend the last group forever

**Moved from Active Issues 2026-12-06 (triage): FIXED**: every received group, duplicates included,
emits a cumulative tone SACK (`endGroupReceiveAndAck`, `selective_repeat_arq.cpp:1658-1664`), and sender
completion waits for the ARQ to drain (`file_transfer.cpp:266-285`). The FILE_END handshake is CLAUDE.md
Known Limitation 4.

_Filed as:_ BUG-FINACK-001: Final-group ACK loss → sender infinite-resends the last group; no clean
transfer close

- Status: **FIX LANDED, UNVALIDATED** (2026-06-02). Decode-independent re-ACK implemented
  in `connection.cpp::onBurstGroupReceived` (the `!all_ok` else branch now routes a resent
  ALREADY-DELIVERED group into the controller's existing `onGroupReceived`→`seqLess`→re-ACK
  path instead of dropping it). Builds; burst/ARQ unit tests pass (StopWaitARQ,
  SelectiveRepeatARQ, ConnectionAdaptive, ToneBurstAckMonitor/Watterson). **NOT yet validated
  on a triggering run** — needs a fade-timed seed where the final GROUP_ACK is genuinely lost
  so the re-ACK actually fires and the transfer closes cleanly on-air (re-ACK fired 0× on the
  post-fix runs because their final ACK happened to land). PRODUCTION-VISIBLE: the GUI/sweep
  quick-kill (scenario_passed now PASSes on delivery + pkills) MASKS this in the harness, but
  real hardware will still show the wasted-airtime infinite last-group resend until validated.
  Was OPEN since 2026-05-31, folded into thread C (`docs/OFDM_COHERENT_ONLY_DECISION_2026_05_31.md §5`).
  Pre-existing; exposed by a fade landing on the completion ACK.
- **Still TODO for the robust fix:** a FILE_END / completion handshake (FILE_END → FILE_END_ACK
  → DISCONNECT) so the close doesn't depend on a single per-group ACK landing at all. The re-ACK
  breaks the infinite loop; the handshake is the belt-and-suspenders close.
- Area: burst completion handshake — `Connection` GROUP_ACK path + the "payload drained →
  auto-disconnect" trigger; receiver duplicate-group handling in `onGroupReceived` / burst assembler.
- Reported by operator (live GUI), coherent QPSK R1/4 Moderate@14 seed 777:
  "it received the file and alpha is still sending."
- Repro / evidence (`/tmp/zmode_mod14_qpsk_s777b`): Bravo logs `Received …10240 bytes, CRC ok`
  at 282 s (file COMPLETE). Alpha sits at `cursor=10240/10240, resent=1, resend_left=0` and
  re-emits `TX Burst: 6 frames` for `group_seq=18` every ~10 s (ack_timeout) indefinitely; the
  scenario only ends via `exit_after`. seed 42 escaped it solely because its final ACK happened
  to land and `auto-disconnect (payload drained)` fired.
- Root cause: the completion handshake has no robust close. The last group's **GROUP_ACK was lost
  in a fade**, so the sender never learns the receiver has it and resends forever; "payload drained
  → disconnect" never triggers because the sender still considers the final group unacked. When the
  sender resends an **already-delivered** group, the receiver does **not re-ACK** — it tries to
  re-decode the duplicate (which here also hits the fade-lost-descriptor z=27 path →
  `0/6 max_iters=0`, a red herring) and stays silent. The file delivered fine; only the close fails.
- Impact: on real hardware, wasted airtime (sender keeps keying the last group) and a transfer that
  never cleanly terminates without an external timeout. Half-duplex final-ACK fragility.
- Fix (thread C): group-level **duplicate detection + re-ACK** — a resend of an already-delivered
  group re-emits the GROUP_ACK **without** re-decoding. Plus a proper **FILE_END / completion
  handshake** so the transfer terminates on "receiver has the whole file" (FILE_END → FILE_END_ACK →
  DISCONNECT), not on a single per-group ACK happening to land. (Note: §7.6 z-consolidation would
  *partly* help IF the re-ACK were decode-gated — but the robust fix is decode-independent.)
- Verification: a fade-timed seed where the last GROUP_ACK is lost (seed 777 Moderate@14) must still
  reach a clean DISCONNECT (no infinite group-18 resend); `ALPHA_DISCONNECTED_COUNT>0`, RESULT=PASS.

### BUG-CTRL-001 (OBSOLETE 2026-12-06): control path the bottleneck in aggressive forced fading profiles

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: the forced D8PSK / DQPSK OFDM profiles are
deleted (differential OFDM, 2026-05-31 and 2026-12-05), `cli_simulator` was retired 2026-05-30, and
`connect_timeout_ms` is unread (`connection.hpp:58`; CONNECT retries use `connectRetryIntervalMs`,
`connection.cpp:521-545`).

_Filed as:_ BUG-CTRL-001: Control path is still the bottleneck in aggressive fading profiles

- Status: IN_PROGRESS (handshake leg fixed 2026-04-26)
- Area: OFDM connected mode (ACK/SACK/control reliability)
- Symptoms:
  - Data codewords decode but ACK reception misses trigger avoidable retransmits/timeouts.
  - Most visible with aggressive profiles (for example D8PSK R1/2), but can still appear on weaker seeds in other OFDM rates.
- Impact:
  - Throughput tail collapse on bad seeds.
  - File transfer latency variance much larger than message transfer variance.
- Current mitigations already in tree:
  - R1/4 control profile for OFDM control frames.
  - ACK repeat/coalescing and improved ARQ observability.
  - `DISCONNECT_SEQ` protection against stale data ACK being mistaken as disconnect ACK.
  - **Proactive CONNECT_ACK retransmission (responder side)** — covers handshake-leg
    losses at OFDM data modes. Auto-mode baseline at SNR=15 moderate (DQPSK R1/2)
    went from 4/5 → 5/5 message tests and 2/3 → 3/3 file 2048 tests on 5/3-seed
    samples. See CHANGELOG 2026-04-26.
  - **Airtime-derived ACK/retransmit RTO (commit `d182751`, 2026-05-23, backlog #119).**
    Replaced the `[8000,12000]` magic timeout clamp with an RTO derived from burst
    airtime + carrier-sense/SACK coalesce + ACK airtime, so the sender no longer
    times out before a half-duplex-deferred ACK can physically return. Eliminated
    premature timeout-retransmission of already-delivered frames on a clean channel
    (AWGN SNR20 16QAM R1/2: 5/10 seeds → 0/10). See CHANGELOG 2026-05-23. NOTE: a
    longer honest RTO may add idle wait at window boundaries on clean channels —
    quantify under #121 (recoverable dead air) before further RTO tuning.
- Remaining work:
  - Connected-mode tail variance under aggressive forced profiles (D8PSK R1/2,
    DQPSK R3/4) when channel falls outside auto-selector envelope — these aren't
    auto-selected, so they bite only operators forcing modes manually.
  - BRAVO missing the initiator's CONNECT (opposite leg of the same race) is rare
    on the production envelope but lacks a comparable fast retry — initiator's
    `connect_timeout_ms = 60000` is far longer than the cli_simulator harness's
    30s PHASE 1 budget, so harness exposure of this case looks like seed noise.

### BUG-NACK-001: Burst GROUP_NACK sent over MC-DPSK handshake waveform, not the tone-burst

**Moved from Active Issues 2026-12-06 (triage): FIXED** 2026-05-29; GROUP_ACK / GROUP_NACK were since
deleted (2026-12-05).

- Status: FIXED (2026-05-29, branch feat/oneway-arch-2026-05-27, commit pending). Verified
  seed 2 Good@20 warm-ON: tone-burst NACK emits=1, MC-DPSK NACK=0, MC-DPSK TX post-connect=0,
  file PASS 11/11 CRC-clean, run ~34 s faster (171 s vs 205 s).
- Area: burst transport failure path (`Connection::onGroupReceived`, the `!all_ok` branch)
- Reported by operator (waterfall observation), seed 2 Good@20 file transfer:
  - "Bravo issues a NACK using the old NACK system, not the tone-burst."
  - "After group 0's initial failure there is a weird MC-DPSK signal repassing on the waterfall."
- Root cause (BOTH symptoms are one bug): on a failed group the receiver sent
  `transmitFrame(makeGroupNack(...))`, a 20-byte control frame over the CURRENT
  waveform. For group 0 `handshake_complete_` is still false (it is set later, in
  the `all_ok` path the NACK branch `return`s before reaching), so the frame went
  out as the **MC-DPSK handshake waveform = 149760 samples ≈ 3.1 s** on the air —
  the "weird MC-DPSK signal" — instead of the §15 tone-burst (675 ms). The §15
  work routed the success GROUP_ACK to the tone-burst but left the failure
  GROUP_NACK on the legacy control-frame path.
- Impact:
  - ~4.6× slower NACK (3.1 s vs 675 ms) → slower deep-fade resend recovery (a chunk
    of seed 2's latency); off-waveform MC-DPSK energy mid-OFDM transfer.
- Fix: emit a NACK-type tone-burst (`AckType::Nack`, whole-group missing mask) from
  the `!all_ok` branch, mirroring `setSendGroupAck`. The sender's `onToneBurstAck`
  already maps a NACK-type tone-burst to `burst_transport_.onGroupNack` (resend
  now), so the entire receive path already existed — only the emit was wrong.
  Falls back to the OFDM `makeGroupNack` frame if the tone-burst callback is absent.
- Verification: seed 2 warm-ON GUI re-run — expect 0 MC-DPSK TX bursts after
  connect and tone-burst NACK emits > 0, file still CRC-clean.

### BUG-8PSK-001: Decision-directed tracking corrupts the 8PSK channel estimate on fading

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: the decision-directed tracker is deleted
(3d681d3b, CHANGELOG 2026-12-05).

- 2026-12-04: the DD tracker is DELETED (it lost frames to the pilot interpolation alone on AWGN, the
  only channel its gate left it; CHANGELOG 2026-12-04). The history below is kept.
- Status: FIXED (2026-05-29, channel-adaptive DD gate). DD cascade removed; see
  `docs/8PSK_GOOD_FADING_DIAGNOSIS_2026_05_29.md` and
  `docs/SYSTEM_PICTURE_FADE_SURVIVABILITY_2026_05_29.md`.
- Fix: `use_coherent_dd` now also requires `last_fading_index < 0.15`
  (`channel_equalizer_pilot.cpp`) — DD off on frequency-selective/faded frames
  (where its wrong decisions poison H), on for AWGN/flat frames (where it's
  safe). Threshold from measured data (AWGN ≤0.07, Good ~0.34 median) and equal
  to the existing LLR-scaling "faded" boundary. Env override `ULTRA_DD_FADING_MAX`
  (default 0.15); `ULTRA_COHERENT_DD_OFF=1` force-off. A per-symbol pilot-anchor
  innovation gate was tried first and removed — ineffective (a wrong-decision
  rotation and a legit between-pilot interpolation error are indistinguishable
  per-symbol; flat across a 4× tightness sweep).
- Verification: GUI 8PSK AWGN30 PASS 2330 bps 0 CW fail (DD stays on, no
  regression); Good@20 cascade gone (DD-on 83–125 CW fails/no delivery →
  adaptive: seed 42 PASS, seed 43 delivered CRC-clean). Offline (measure_ack_fer
  qam8 Good@20): adaptive == DD-off (46/120 chunks) vs DD-on 41/120.
- RESIDUAL (separate, NOT this bug): 8PSK is too marginal a rung for Good@20 —
  delivers slowly with heavy resends and fails on hard fades (seed 44: 0
  delivery). QPSK is ~2× more survivable there (offline 106/150 vs 52/150
  chunks). This is a rung-selection design item (adaptive mod choice per
  channel), tracked in `docs/SYSTEM_PICTURE_FADE_SURVIVABILITY_2026_05_29.md`,
  not a DD bug.
- Original diagnosis (root-cause history):
- Area: `src/ofdm/channel_equalizer_pilot.cpp` (`use_coherent_dd`, ON for QAM8/QAM16)
- Symptom: forced 8PSK (QAM8) R3/4 delivers perfectly on clean AWGN (2330 bps) but
  fails on Good@20 fading — heavy resends, frequently no delivery, confident-WRONG
  bits (strong |llr|≈15-20, LDPC parity fails 50-99 unsat). Bimodal per group (6/6
  or 0/6, never partial).
- Root cause (experimentally confirmed by five-way elimination — chain/fade/demap/
  static-H all ruled out): decision-directed channel tracking feeds 8PSK's occasional
  wrong hard-decisions (its 22.5° boundaries are tight on a fading channel) back into
  the H estimate, poisoning it → cascade of confident-wrong bits. `ULTRA_COHERENT_DD_OFF=1`
  flips 8PSK Good@20 from FAIL → PASS. The base LTS+pilot H is fine (DD-off uses it and
  delivers); a genie perfect-H with DD *on* still failed (DD corrupts even a perfect H).
  Matches the code's own comment warning DD "poisons H on bad decisions during fades."
- Impact: 8PSK is the promotion lever toward 3000 bps; this blocks it on fading.
- Fix direction: reliability-gate DD (only DD a symbol whose EVM is well inside the
  95% noise radius — the code comment's own proposal), or gate DD off for 8PSK on
  fading; pair with channel-adaptive promotion (8PSK on clean/mild, QPSK on deep fade).
- Residual after DD-off: still marginal (heavy resends) — irreducible
  frequency-selective phase near spectral nulls; ARQ/adaptive-rate handles the tail.

### BUG-HARNESS-001 (FIXED, moved 2026-12-06): gui_qso_scenario.sh hard-aborted on an auto-negotiated mode != --expect-mod

**Moved from Active Issues 2026-12-06 (triage): FIXED**: the mode watchdog applies only when the rate is
locked (`tools/gui_qso_scenario.sh:549-556`, `hard_failure_reason` `:725-735`).

_Filed as:_ BUG-HARNESS-001: gui_qso_scenario.sh hard-aborts on auto-negotiated mode != --expect-mod

- Status: KNOWN (2026-05-29; harness limitation, not a modem bug).
- Symptom: on a channel where the auto rate-ladder legitimately promotes (e.g. AWGN30
  → 16QAM), running with `--expect-mod QPSK` makes `hard_failure_reason` abort the run
  at the MODE_CHANGE (`REASON=unexpected_data_mode`), ~25 s in, 0 file-transfer
  attempts. Falsely looks like a QPSK/AWGN modem failure (it is not — forced QPSK on
  AWGN30 delivers fine).
- Fix direction: when rate is not locked/forced, treat `--expect-mod` as advisory
  (accept the auto-selected mode) instead of hard-aborting.

### BUG-HARNESS-002 (FIXED/OBSOLETE, moved 2026-12-06): measure_ack_fer fidelity defects

**Moved from Active Issues 2026-12-06 (triage): FIXED / OBSOLETE**: defect 1 fixed
(`recommendedPilotSpacing`, `tools/measure_ack_fer.cpp:422`); defect 2 fixed (re-checked 2026-12-06:
AWGN `burst_chunk` 32/32 frames at 20-25 dB for QPSK, 8PSK and 16QAM; see
BUG-HARNESS-BURST-CHUNK-STALE); defect 3 obsolete (Z=81, `--ldpc-z` and `ULTRA_LDPC_Z` deleted
2026-11-29 / 2026-12-04).

_Filed as:_ BUG-HARNESS-002: measure_ack_fer fidelity defects (under-piloting + broken AWGN burst path)

- Status: PARTIALLY FIXED (2026-05-29). The pilot-spacing defect is fixed; the AWGN
  burst_chunk defect is documented, not yet fixed.
- Defect 1 (FIXED): `makeOFDMConfig` hardcoded `cfg.pilot_spacing = 10`, while
  production uses `ofdm_link_adaptation::recommendedPilotSpacing(mod,rate)` = 5 for
  R1/2 & R2/3, 8 for R3/4. This under-piloted coherent high-order mods by ~2× and
  made 16QAM look structurally worse than production would. Fixed to call
  `recommendedPilotSpacing` (`tools/measure_ack_fer.cpp`). NOTE: re-test showed the
  under-piloting was NOT the cause of 16QAM folding (folds at spacing 5 too) — but
  the harness should still match production.
- Defect 2 (KNOWN): `--config burst_chunk --channel awgn` returns 0 frames recovered
  for all mods (qpsk/qam8/qam16, all DD modes) — the offline AWGN burst path does not
  match the GUI/OTASim AWGN path (where these mods decode fine). So measure_ack_fer
  AWGN burst_chunk numbers are not usable; use the GUI for AWGN.
- Defect 3 (KNOWN, 2026-05-29): the **Z=81 / N=1944 (long-LDPC burst keystone) path
  decodes to 0% in measure_ack_fer — even noiseless QPSK** — on BOTH the frame path
  (`--config data4_full` + `ULTRA_LDPC_Z=81`) and the burst path
  (`--config burst_chunk` + `ULTRA_LDPC_Z=81`). Verified Good@60: qpsk/qam16 = 0/100
  at Z=81 vs 91/84 at Z=27; confirmed pre-existing (reproduces with all genie edits
  git-stashed). ROOT CAUSE: `ULTRA_LDPC_Z=81` changes the ENCODER codeword size and
  the decoder's *block size* (→1944, `streaming_decoder.cpp:641`), but
  `decodeFixedFrame`'s `ldpc_z` argument is sourced ONLY from the burst descriptor
  (`last_burst_descriptor_.lifting_z`, `streaming_ofdm_decode.cpp:2876-2889`), NOT
  from the env. With no BURST_HEADER on the wire (frame path never sends one; the
  burst_chunk harness only enables the descriptor in its `wrong_group` branch), the
  decoder accumulates 1944 soft bits but decodes them with a **Z=27 matrix** →
  guaranteed failure. Production (GUI burst transport) IS unaffected: it transmits the
  BURST_HEADER with `lifting_z=81`, so the decoder learns Z and decodes correctly
  (GUI-proven CRC-clean ~3.1 kbps Good@20). CONSEQUENCE: **measure_ack_fer cannot
  validly screen the production burst config (Z=81); all offline Z=81 numbers are
  garbage.** The valid offline data is Z=27 only.
- DEEPER ROOT CAUSE (2026-05-29, attempted fix found it is MULTI-LAYER — NOT a quick
  fix): even with the encoder emitting Z=81 (via `setLDPCLiftingZ`, added as
  `--ldpc-z 81`) AND the decoder env-forced to Z=81 (block-size getter +
  `decodeFixedFrame` ldpc_z both read `ULTRA_LDPC_Z`), Z=81 STILL decodes 0% — even a
  1-CW frame, noiseless. Two more layers:
  (1) the waveform's soft-bit-grab size (`active_ldpc_block_size`, used by
      `getSoftBits`) is bumped to 1944 ONLY by `setActiveLDPCLiftingZ()`, which fires
      ONLY on descriptor-consume (streaming_ofdm_decode.cpp:763). With no descriptor
      the decoder grabs 648 bits of a 1944-bit codeword ("Got 648 soft bits,
      proceeding to decode") → garbage.
  (2) the descriptor-consume itself does not fire in the harness: the BURST_HEADER (a
      DQPSK-R1/4 control frame) is routed to the DATA decode path (line 1124), not the
      CONTROL path (line 661, which recognizes `FrameType::BURST_HEADER`), so it is
      mis-decoded as a failed data frame and dropped — never consumed (verified:
      `--burst-descriptor 1` gives 0% at BOTH Z=27 and Z=81 on Good@60).
  KEY INSIGHT (user): the BURST_HEADER is the SINGLE self-describing conveyor of
  lifting_z AND cw_per_frame AND group_size AND interleave flags together — the
  decoder is designed to learn the whole burst geometry from the wire in one shot, so
  piecemeal patching (env for Z, setFixedFrameCodewords for cw) cannot reproduce
  production. The ONLY faithful fix is to make descriptor-consume fire in the harness
  (route the BURST_HEADER to the control decode path). That is real plumbing across
  the control-detection + block-size + descriptor-consume layers — deferred. The
  `--ldpc-z 81` scaffolding (encoder emits + announces Z=81; env wires the decoder
  decode matrix + block-size getter) is committed as a correct PARTIAL toward that fix.
- Impact (updated): characterize ANY 16QAM-on-production-burst (Z=81) claim on the
  real-time GUI; the offline harness cannot do it until descriptor-consume is fixed.
- Impact: measure_ack_fer is a fast *screen* for relative offline comparisons on the
  Good path at **Z=27 only**; its AWGN path and its entire Z=81 path are not faithful.
  Confirm any fade/throughput conclusion — and ANY 16QAM-on-production-burst claim —
  on the real-time GUI per the project's standing rule.

### BUG-CFO-001 (OBSOLETE 2026-12-06): OFDM two-stage CFO refinement incomplete

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: `src/ofdm/demodulator.cpp` and its TODO were
deleted (77065550, 2026-05-08); CFO is chirp coarse + LTS residual + CPE (`lts_cfo_update.hpp`,
`cpe_cfo.hpp`, INV-CFO-001..008).

_Filed as:_ BUG-CFO-001: OFDM two-stage CFO refinement remains incomplete

- Status: OPEN
- Area: `src/ofdm/demodulator.cpp`
- Evidence:
  - TODO at `src/ofdm/demodulator.cpp:1307` for proper two-stage CFO (CP/frequency-domain refinement).
- Impact:
  - CFO handling works for current tested profiles but remains less robust than desired for broader OTA variation.
- Next steps:
  - Implement and validate two-stage CFO refinement with seeded regression + OTA logs.

### BUG-TEARDOWN-001 (FIXED, moved 2026-12-06): RX decode thread use-after-free on disconnect/shutdown

**Moved from Active Issues 2026-12-06 (triage): FIXED**: the faulting stack is the one
BUG-DISCONNECT-WAVEFORM-SWAP-SIGSEGV root-caused (the DECODER's inline `setMode` swap on disconnect; the
encoder waveform named here is a separate object) and fixed by deferred reclamation (79fe2874,
`streaming_decoder.cpp:974-976`, freed on the decode thread `:581`; `setDataMode` deferred
`:1360-1376`); the 2026-11-12 ThreadSanitizer sweep (BUG-DECODER-THREAD-RACES) fixed the shared-state
races. This crashed "every gate run" in 2026-05; the 132-run soak of 2026-11-12 had none.

_Filed as:_ BUG-TEARDOWN-001: RX decode thread UAF crash on disconnect/shutdown (SIGSEGV in
HilbertTransform::process)

- Status: OPEN (surfaced 2026-05-31; PRE-EXISTING — identical faulting stack in crash
  reports from 2026-05-28, predating the SyncController work).
- Symptom: `ultra_gui` (receiver side) SIGSEGVs at end-of-transfer / disconnect / shutdown.
  EXC_BAD_ACCESS / KERN_INVALID_ADDRESS. Faulting thread = the RX decode thread:
  `HilbertTransform::process` ← `OFDMChirpWaveform::detectDataSync` ← `StreamingDecoder::
  searchForSync` ← `processBuffer` ← `ModemEngine::rxDecodeLoop`. The receiver's log ends
  abruptly right after `Disconnected ... (Remote disconnected)` + `SR-ARQ: Reset`, with NO
  `RX decode thread stopped` line (cf. the sender, which tears down cleanly).
- Does NOT corrupt results: the file delivers CRC-clean BEFORE teardown (e.g. QPSK R1/4
  AWGN@10 seed42 → RESULT=PASS, GOODPUT=380, 0 retx, then crash on teardown).
- Root cause (CONFIRMED from both racer stacks 2026-05-31): on disconnect, the MAIN thread
  synchronously rebuilds the waveform while the RX decode thread is mid-demod on the old one:
  - WRITER (main thread, frees/rebuilds): `Connection::enterDisconnected` → `ModemEngine::
    setConnected(false)` → `StreamingEncoder::setDataMode` → `MCDPSKWaveform::initComponents`
    → `new MultiCarrierDPSKModulator` → `new ChirpSync` → `ChirpSync::generateTemplate`.
  - READER (Thread 22, faults): `rxDecodeLoop` → `StreamingDecoder::searchForSync` →
    `OFDMChirpWaveform::detectDataSync` → `HilbertTransform::process` → UAF (`KERN_INVALID_
    ADDRESS`, small offset = deref into freed/rebuilt waveform memory).
  The §14.36 "crash fix v3" (`applyPendingConnectedOFDMMode`) deferred only CONNECTED-mode
  reconstruction to a safe boundary in the RX loop; the DISCONNECT reconfig
  (`setConnected(false)`→`setDataMode`→waveform rebuild) is NOT synchronized with the RX
  thread at all. `stopRxDecodeThread()` joins, but `enterDisconnected` runs the rebuild on the
  protocol/main thread WITHOUT first quiescing the still-running RX `detectDataSync`.
- Why it matters for the SyncController refactor: this is exactly the §7.7#4 lifecycle-
  discipline scope the refactor must own. It also POLLUTES the GUI gate's crash signal —
  every gate run crashes at teardown, so a refactor-introduced crash can't be cleanly
  distinguished from this one. Fixing it first gives the behavioral phase a clean crash
  baseline.
- Fix direction: synchronize disconnect/shutdown waveform reconfig with the RX thread —
  either stop+join (or quiesce under `reset_generation_` + `buffer_mutex_`) BEFORE the
  waveform/HilbertTransform is reconfigured on disconnect, or route the disconnect reconfig
  through the same deferred safe-boundary the connected path uses. Fold into the
  SyncController lifecycle ownership (`reset()` discipline).

### BUG-LADDER-SNR-DB-MEAN (OBSOLETE 2026-12-06; opened 2026-07-26): the rate ladder's SNR ring averaged dB where the dial and anchors are mean-power

**Moved from Active Issues 2026-12-06 (triage): OBSOLETE**: the dB-mean ring (`rx_auth_obs_db_`) was
deleted with the legacy ladder (91cf0d95, R14, 2026-11-25) and `ULTRA_LINEAR_SNR_RING` frozen OFF and
deleted (8fe92b8f); the latent controller reads no SNR ("snr_avg is never read",
`connection_rate.cpp:231-232`). `kOfdmLegacyAnchorScaleOffsetDb` (8.70) survives on one value tested
only for `< 0` (`modem_protocol_binding.hpp:141-146`, `connection_rate.cpp:208`). Leftovers worth a
cleanup entry: the fading SNR calibration grades QPSK R1/4 only
(`tests/test_ofdm_snr_calibration.cpp:149`); `ModemEngine::rx_filter_` is never applied.

_Filed as:_ BUG-LADDER-SNR-DB-MEAN: the rate ladder's SNR ring averages dB where the dial and anchors
are mean-power (open, 2026-07-26) — P1

**STATUS 2026-07-26: FIX IMPLEMENTED behind `ULTRA_LINEAR_SNR_RING` (default-OFF) — rig A/B
measured a WASH** (4 pairs: paired −2.5% mean, sign test p=0.688; churn 6.2 vs 6.8/run;
completion 3/4 vs 4/4). The compensation sizing WAS confirmed correct (matched pair: ladder
input snr_avg 23.7 ON vs 23.6 OFF, i.e. net neutral as designed). The bug below is therefore
REAL and FIXED-IN-CODE but NOT ENABLED, because a correct change with no measurable benefit
does not get switched on. Its remaining value is that the **anchor re-measure must be run in
the correct domain** — calibrating per-rung floors against a dB-domain mean would bake this
same Jensen error into the anchor table. See CHANGELOG 2026-07-26.

**Defect.** Two SNR rings exist in this codebase and they disagree on domain:

| site | code | domain |
|---|---|---|
| `connection.cpp:2500` (**feeds the rate ladder**) | `snr_sum += rx_auth_obs_db_[i]` … `/ snr_n` | **dB-domain mean** |
| `streaming_decoder.hpp:465-470` (`physicalSnrStats`) | `lin_sum += pow(10, db/10)` … `10*log10(lin_sum/n)` | **linear-power mean** |

The decoder is right and says so in its own comment ("mean is linear-domain (fade-averaged)"). The
ladder input is the one that averages dB. Both the IONOS dial and the anchor table are **mean-power**
definitions (`tests/test_ofdm_snr_calibration.cpp` gates on the linear/power mean), so by Jensen's
inequality the ladder is fed a systematically LOW number on any fading channel — the more fade
variance, the larger the error.

**Measured cost: 1.74 dB** on the 2026-07-26 MPG@20 OFF arm (per-frame dB-mean 13.89 vs
power-mean 16.42 over 1023 readings; the ring itself read 14.68). On the 2026-07-24 epoch the same
comparison gives **2.76 dB** (13 vs 1309 readings). This is the single largest identified term in the
~5.4 dB sim-vs-rig SNR discrepancy — see `docs/ANALOG_CHAIN_VERIFIED_2026_07_26.md` §4 for the full
decomposition, in which measured ANALOG loss is only 0.36 dB.

**⚠ THE FIX IS COUPLED — do not land it alone.** Making the ring linear RAISES the ladder's input by
~1.7-2.8 dB. The ladder is already measured to OVER-COMMIT by ~2 rungs on this bench (2026-07-26
offset A/B: dropping `kOfdmLegacyAnchorScaleOffsetDb` from 8.70 to 3.1 cut rung churn 65% and craters
60%). So a lone domain fix makes over-commit WORSE. It must land together with a ~2.5 dB reduction of
`kOfdmLegacyAnchorScaleOffsetDb` (`connection_policy.hpp:43`), or preferably as part of the §3 anchor
re-measure that deletes that constant outright.

**This also reinterprets last night's result.** The (3.1, 8.70) bracket was described as bounding
"~5.6 dB of implementation loss". Part of that is now identified as a DOMAIN ERROR in our own
averaging, not implementation loss at all.

**Secondary defects found alongside it (same investigation):**
- **Stale ring re-feed:** 3 of 32 verdicts carry an `inst=` identical to the previous verdict
  (`OFF_6_mac.log` ends with `inst=29.4` four times while `snr_avg` walks 25.1 → 28.0). The ring is
  re-fed without a fresh observation. Fix: gate on a fresh-observation sequence number — the
  machinery already exists for the level verdict at `modem_protocol_binding.hpp:118-121`.
- **Calibration grades the wrong branch:** the fading gate covers **QPSK R1/4 only**
  (`test_ofdm_snr_calibration.cpp:154-155`), while the rig runs QPSK R1/2·R2/3·R3/4, 8PSK R2/3 and
  16QAM R1/2·R2/3 — different pilot spacing. Worth 0.5-1.1 dB of the discrepancy purely as a
  reference mismatch. Add a rung sweep.
- **Doc bug (not code):** `rx_filter_` is constructed at `modem_engine.cpp:325` and reset at `:332`
  and referenced NOWHERE else — only `tx_filter_` is applied (`:763`). CLAUDE.md's "in-band RMS
  0.3048 (after 101-tap 50-2950 Hz RX FIR)" therefore describes a **noise-referencing convention**,
  not a filter in the RX signal path. Corrected in CLAUDE.md.

### BUG-PING-CLASSIFIER-CRASH (FIXED 2026-12-05, opened 2026-12-01) — P2: an atmospheric crash after a PING's chirp makes it read as a frame; no PONG

**GUI proof (2026-12-05, --cfo-hz 7.3, 1 KB, 8d15059f vs 8d15059f + 008862aa + 0202e154):**
- **80m QRN bed, 3 dB:** connect at seeds 42-46 is 15.6 / 14.7 / 45.5 / 40.1 / 15.6 s -> 14.6 / 14.7 / 14.6 / 12.2 / 14.6 s. Totals for seeds 44 and 45: 94 -> 45 s and 77 -> 47 s. An earlier race of 008862aa alone took seed 45 from 117 s to 12 s to connect.
- **Receive gain -40 / +10 dB (QRN 3 dB, seed 44):** connect 38.2 / 39.8 s -> 14.6 / 14.6 s.
- **Unchanged:** wideband power line, AWGN 0 / -10 and QRN -6 dB are identical.
GUI gate, 80m QRN bed at 3 dB, seed 44: BRAVO heard ALPHA's PINGs at chirp correlation 0.96 and did not
answer the first two (`PING check: ratio=1.585` / `1.461`, then the full decode, no verdict); the third
PING landed in quiet noise and was PONGed at 60 s, and the confused initiator never connected (FAIL in
125 s). The PING verdict asks whether the window after the chirp holds a payload: ratiometric silence
(data / training RMS < 0.5, which a weak PING's training never gives) or a "gap reads as noise" test
against the idle floor - the MINIMUM over fifteen 200 ms windows, the quiet between crashes - so a crash
inside the 104 ms check window reads as payload energy. Principled fix (same family as INV-MCDPSK-NOISE-
BINS-001): a payload concentrates its energy on its carriers / tones while noise, crashes included,
spreads over every bin - test each symbol's spectral concentration (e.g. carrier-bin over noise-bin
power, or the per-symbol spectral flatness against its chi-square distribution under noise), level-free
and crash-blind.
**Root cause** (9205ddd8): `streaming_frame_policy.hpp:220` (`gap_is_noise` = the window's MEAN in-band
RMS <= 1.5x `idle_noise_rms`, `streaming_ofdm_decode.cpp:797`/`:840`) - a crash in the window, or the
noise swelling between the inter-chirp gap and the window, read as a payload at the window AND in PATH2
(`:232`); its informativeness (`:225`) read a crash in the training as a strong training.
**Fix (2026-12-05, INV-PING-SPECTRAL-001, `ping_gap_spectral.hpp`):** the noise arm judges each symbol of
the window on its spectrum - carriers against the bins between them (Beta), 16-FSK tones (Fisher's g),
Fisher-combined at a 1e-3 false-alarm probability - with interferers the frame's own silent spans show
excised, a broadband guard for OFDM anchors (frames without a visible MC-DPSK training only), and
informativeness from the training's own symbols. Offline (`tools/ping_verdict_bench`, ModemEngine at both
ends, 30 trials per cell): PINGs answered on the 80m QRN bed 17-28 -> 28-30 of 30 at -12..10 dB (500 Hz
19-30 -> 29-30; 40m power line 25-30 -> 29-30; AWGN 30 = 30), the same at receive gains -40 / +10 dB and
with a VOX sender; CONNECTs called PINGs while on the air after a PONG 1-4 per cell -> 0 on both beds
wideband. Its two regressions are closed by the follow-up (CHANGELOG 2026-12-05, follow-up): OFDM
anchors PINGed more often on the beds (BUG-PING-OFDM-ANCHOR) and 500 Hz CONNECTs at 6-10 dB PINGed on the
air after a chirp false lock on noise (BUG-NB-CHIRP-FALSE-LOCK-NONSTATIONARY). CHANGELOG 2026-12-05. Move
to Fixed after the GUI races (QRN bed 3 dB seeds 42-46, power-line bed, AWGN -10 / 0 dB, 500 Hz,
--rx-gain-db -40 / +10).

### BUG-PING-OFDM-ANCHOR (FIXED 2026-12-05, opened 2026-12-05) — P2: an idle station calls a third party's OFDM anchor a PING and keys a PONG over it

**GUI (2026-12-05):** the gate cannot place a third, idle station, so this is proven on the bench only (KNOWN_BUGS table, CTest `PingGapSpectral`). The GUI race of the same build showed no handshake regression.

Accepted limit: at -12..-3 dB an anchor reads as a PING about as often as a real PING is answered. The LTS pair is buried there, the same evidence as a PING with buried training, and rejecting it would drop about two thirds of the real weak PINGs.
An OFDM_CHIRP burst's anchor is the wideband MC-DPSK chirp, so an idle station's MC-DPSK detector locks
on it and the PING verdict judges its LTS + data as the "training" and "window". Neither concentrates
on the DPSK carriers or a 16-FSK tone, so only the broadband guard (the training span's quietest 5 ms
of in-band power over the silence's median, INV-PING-SPECTRAL-001 item 3) stood between it and a PING;
at a peak-normalized 0-3 dB (-3..0 dB average in-band) a bed that ebbs and swells hides it.
StationCore then keys a PONG (`station_core.cpp:148`, `setPingReceivedCallback` -> `transmitPong`) over
the third party's session. `tools/ping_verdict_bench --frames ofdm`, 30 trials: at 9205ddd8 (RMS test)
80m QRN 0 / 3 / 6 / 10 dB 19 13 12 2, 40m power line 28 19 4 1, AWGN 30 26 0 0; the spectral verdict
(008862aa) raised the beds to 26 21 15 4 / 30 29 8 2. **Fix:** the LTS-pair test (INV-PING-SPECTRAL-001
item 6, `ping_gap_spectral::ltsPairStatistic`): the anchor's two identical LTS symbols at the training
start give every carrier the same pair-product phase; Rayleigh's test against the verdict's shared
1e-3 false-alarm budget, for frames whose training does not visibly show. Measured (same bench, 0 / 3 /
6 / 10 dB): QRN 8 7 1 0, power line 12 1 0 0, AWGN 23 0 0 0 - under base in every cell from 0 dB up, fresh
and after a PONG, and on ITU Good / Poor. At -12..-3 dB (-15..-6 dB average) the anchor is below every
test and is answered at the verdict's PING rate (as base answered both at its lower PING rate) - a
physical limit, not a fault of the test. CHANGELOG 2026-12-05 (follow-up). Not affected: 500 Hz OFDM anchors (a 500 ms sweep the 1000 ms MC-DPSK
template does not lock on - 0 PINGs base and now). Related: BUG-LISTENER-LOCKS-OFDM-CHIRP needs the
same discrimination (the statistic is reusable; not wired there).

### BUG-NB-CHIRP-FALSE-LOCK-NONSTATIONARY (FIXED 2026-12-05, opened 2026-12-05) — P2: the chirp detector locks on noise while a strong chirp enters its buffer

**GUI proof (2026-12-05, 500 Hz, --rx-filter 1250-1750, --cfo-hz 7.3, 1 KB):**
- QRN bed 6 dB: connect 42.2 -> 18.3 s (93 -> 87 s).
- QRN bed 10 dB: 91 -> 68 s.
- Power-line bed 6 dB: connect 45.8 -> 18.2 s (92 -> 65 s).
- AWGN 6 / 10 dB: identical.
`ChirpSync::detectChirpTemplateFFT` normalizes each lag by its own window's energy and took one noise
reference, the median over every lag (`noiseReferencedCorrelationFloor`, BUG-NB-CHIRP-FALSE-LOCK-FILTERED).
Lags whose windows hold energy the template does not match there - the leading edge of a real chirp still
arriving, a payload, a crash - read low, so a buffer partly filled with it pulled the median and the floor
down, and noise-only lags elsewhere cleared it. Seen on the PING bench at 500 Hz behind the IF filter,
after a PONG with bare chirps re-armed: up and down "chirps" at 0.13-0.16 on noise (floor ~0.17 for the
1000 ms chirp; the pair's gap error -7890 samples, CFO -41 Hz) while a CONNECT's real chirp was entering
the 2.5 s search buffer; the verdict's window then held that chirp's first 140 ms, read as noise, and
the CONNECT was PINGed on the air on 1-5 of 30 trials at 6-10 dB (`--bed awgn --narrow --snrs 6
--snr-index 6 --frames connect --after-pong`, seeds 1047520 / 1047538). The RMS verdict at 9205ddd8 had
masked it (the chirp's energy stood over the inter-chirp gap). **Fix (INV-CHIRP-CFAR-001):** the peak
must also clear the floor measured at its own lag - the greater of the two sides' floors within a
quarter template (greatest-of CFAR); it only refuses peaks the buffer's floor accepted. CTest
`ChirpCfar`: a +14 dB chirp entering band-limited noise past the search, 41 / 60 windows claimed an up
chirp before it at 9205ddd8, 0 / 60 now (a two-sided reference: 2 / 60). Bench, 500 Hz after a PONG at
6 / 10 dB on the 80m, 40m and AWGN beds: CONNECTs PINGed on the air 1 4 / 0 5 / 4 5 (008862aa) -> 0 on
all; CONNECTs decoded 29 26 / 29 25 / 25 24 (base and 008862aa: the false locks cost the real chirp) ->
30 / 30 on all. CHANGELOG 2026-12-05 (follow-up).

### BUG-DESC-LOST-MEMBERS-AT-OLD-RUNG (FIXED 2026-12-05, INV-DESC-RUNG-PRIOR-001) — was P2: a burst whose switch descriptor was lost was demodulated at the receiver's OLD rung and lost whole

**GUI proof (2026-12-05, --cfo-hz 7.3, 8d15059f vs bbcfe73c):**
- **The bug's case, Good 20 s42 (8 KB):** 95 s with 8 retransmission timeouts -> 56 s with none.
- **Also faster:**
  - Good 5 s44: 108 s (16 RTOs) -> 90 s (8).
  - Poor 15 s44: 58 -> 44 s.
  - 500 Hz Good 10: 155 s (2) -> 136 s (0).
  - AWGN dip to 0 dB, s42: 92 s (12) -> 77 s (8).
- **Identical:** Good 20 s43-46, Good 10 x2, Good 15 x2, Good 5 s45/46, Poor 15 s42, Moderate 15/20, 500 Hz AWGN 20 and Moderate 20, dip s43. Within 3 s: AWGN 3 81/84, Poor 15 s43 44/46.
- **The adoption fired only where a switch descriptor was lost** (Good 20 s42, the dip s42); every other session published priors and paid nothing.

GUI gate, ITU Good 20 dB, seed 42, `--cfo-hz 7.3`, 8 KB: every run of main took 95 s with 8
retransmission timeouts; the last release took 62-65 s.
- BRAVO commanded a switch in its tone ACK (`LATENT-RATE idx 3 -> 5`, `rate_hint=5`), so ALPHA logged
  `RX-AUTHORITY obey QPSK R2/3 -> 8PSK R2/3 via DESC-SWITCH` and `DESC-SWITCH commit 8PSK R2/3
  (epoch 0)`, and flushed 8 frames at 36.08 s behind `TX Burst descriptor: group=8 cw/frame=12 8PSK
  R2/3 flags=0x02`.
- The descriptor (and the group's head) arrived in a weak stretch; BRAVO missed them.
- BRAVO then acquired each of the next 7 frames as a separate "Group start acquired by frame structure
  (rho=0.85-0.97, no chirp)", 38.5-47 s, one per 1.24 s, and demodulated each as a QPSK R1/4
  control-first peek and then at QPSK R2/3 cw8, the OLD rung: "configured for QPSK R2/3 (51 data, 8
  pilots)", "EVM SNR estimate: 5.6-6.4 dB" on a ~15 dB channel (8PSK points sliced as QPSK). Nothing
  was delivered; ALPHA's RTO came at 59.2 s.
- The resend's chirp and descriptor fell inside BRAVO's own late ACK (half-duplex blanking): BRAVO
  armed the marked head as a marker-only group, again at QPSK R2/3, and lost it too. The group went
  through at its third transmission (descriptor decoded at 77.1 s).

**Root cause:** a connected OFDM frame outside a descriptor's group was demodulated only at the
decoder's data mode, the last rung in use (`escalateConnectedOfdmPeek`: `pending_total_cw_ =
fixed_frame_codewords_`; `decodeFrame`: `rate = code_rate_`; `armBurstAccumulation`: `burst_min_block_`
from `fixed_frame_codewords_`; streaming_ofdm_decode.cpp:2506, :3118 and :3171, :2230 at 8d15059f), although
the receiver had commanded the new rung itself (`Connection::updateRxAuthorityCommand`,
`rx_authority_cmd_`, stamped into its ACK; its protocol even kept the command through the loss,
`geometry-unproven-hold`). Nothing carried the command to the decoder. A switch that changes the pilot
grid (QPSK R1/4 <-> R1/2, 64QAM R2/3 <-> R3/4) was worse: the structure search held templates for the
control grid and the grid in use only, so the new grid's members were not even acquired (CTest
`DescriptorlessRungPrior`, the QPSK R1/2-over-R1/4 case, fails with the third template removed).

**Fix (INV-DESC-RUNG-PRIOR-001):** every ACK hands the decoders the rung it commands; a frame without
its descriptor is tried at that rung first and at the rung in use second, each judged by its CRC; a
decoded frame adopts the commanded rung or sets the prior aside for the burst. Details: CHANGELOG
2026-12-05.
**Replay proof (corpus case `wb_good20_s42_desc_lost_switch`, bravo):** the first transmission now
delivers seq 11-17 (7 of 8: the head died with the descriptor) at 39-47 s, adopting 8PSK R2/3 on the
first decoded member; the RTO resend's marker group (seq 10-13) is delivered at 67 s (base: group 3
first delivered at 83 s). The other 31 bundles decode identically.
**Open:** the GUI race (Good 20 seeds 42-46, fading cases with rung switches, 500 Hz). The head of a
burst lost with its descriptor is still lost; with the fix its resend carries that one frame, not the
whole burst.

### BUG-OFDM-FADING-INDEX-READS-AWGN-AS-GOOD (FIXED 2026-12-05) — P2: the OFDM LTS fading index calls a flat channel fading

**GUI proof (2026-12-05, --cfo-hz 7.3, main 973163c7 vs the fix 32f49d43):**

| Case | Seeds | Main | Fix |
|---|---|---|---|
| ITU Good 5, 2 KB | 5 | 486 s | 416 s (-14 %) |
| 500 Hz Good 10, 4 KB | 3 | 432 s | 386 s (-11 %, the risk case) |
| AWGN 3, 2 KB | 3 | 255 s | 248 s |
| ITU Poor 15, 2 KB | 9 | 368 s | 394 s |

- **Poor 15** is within its spread: 6 of the 9 seeds land within +-3 s, and one seed (45 vs 60 s) carries most of the difference. Main's own Poor 15 times ranged 38-62 s that day.
- **Identical:** Moderate 15 (3 seeds) and 20, Good 10 (3), Good 20, AWGN 8 and 20, 500 Hz AWGN 20 (3), and the AWGN dip to 0 dB (2).
- **Published index:** AWGN 3 / 8 read 0.10-0.12 / 0.05 (was over the 0.15 boundary); Good / Poor / Moderate read 0.23-0.52.
On the GUI gate's AWGN channel (no fading at all) the OFDM fading index (`channel_equalizer_lts.cpp`,
across-carrier CV of the LTS |H|) reads 0.21-0.26 at 8 dB and 0.10-0.12 at 20 dB - over the AWGN
bound 0.15 at 8 dB, so an OFDM session on a clean link runs as ITU Good (staircase fading column,
CW pick, follow floors, retx pacing). Two causes: (1) the noise term 0.25/(SNR M) is fed the IN-BAND
SNR, but an LS estimate H + e (e ~ CN(0, N0), M LTS symbols averaged) has a magnitude variance of
N0/(2M), i.e. CV^2 = 1/(2 gamma_c M) on the PER-CARRIER SNR: half the term on wideband, and on
narrowband the in-band SNR is 7.24 dB under the per-carrier one (over-correction there); (2) the
across-carrier CV measures static frequency response as well as fading: the TX filter's skirts on the
edge carriers here (~0.1 at 20 dB), a radio's IF filter on air. Fading is variation in TIME (the
Doppler coherence estimator measures it, after 24 readings). The MC-DPSK frequency CV
(`getFrequencyFadingIndex`, mean |x| per carrier, no noise correction) carries the same static shape.
The class thresholds (Good centre 0.62, Moderate 0.90) were measured on these definitions, so a fix
re-measures them: a controlled sweep (OFDM LTS through the production demodulator, AWGN and Watterson,
SNR 0-30 dB) before any change.
TRIED AND REVERTED 2026-12-01: the high-SNR term 1/(2 gamma_c M) on the per-carrier SNR. At ~1 dB
per-carrier SNR the magnitude is Rician and its noise variance tends to N0 (1 - pi/4), not N0/2, so the
term over-corrected Good 5 dB frames to 0.000 (raw 0.42) - and this index is not only a class input:
it gates the OFDM demodulator's decision-directed tracking and LLR fading scaling ("LLR > 0.15,
two-pass > 0.30"). With it at 0 the DD tracker ran on a fading channel at 0 dB, the burst descriptor
failed and every up-crossing died on "no ACK for the first OFDM burst" (GUI Good 5 dB: 539 s vs 153 s
on main). A fix needs the exact Rician magnitude moments AND those demodulator gates re-validated
(they were tuned on the current index), as one change.
UPDATE 2026-12-05: the demodulator gates are gone. The DD tracker was deleted 2026-12-04 (3d681d3b), and
no OFDM demodulator code reads the index any more (only the "Pilot quality" log line). What remains are the
protocol consumers: the connect pool's entry class (`entryClassificationFadingIndex`,
`connectSelectionSnrDb` / `dialEquivalentSnrDb`), `Connection::isFading` (0.65), the retransmission
trough pacing (`retxTroughDopplerHz`), the tone-ACK staircase's `fading_present`, the wire fading
index sent to the peer, and the follow floors. A fix re-measures those class thresholds.
FIX 2026-12-05 (INV-OFDM-FADING-INDEX-001, CHANGELOG 2026-12-05): a frame's reading is the LAG-1
across-carrier autocovariance of the LTS carrier powers over the squared mean signal power - noise, and
the peak-control clip distortion on the LTS, are independent between adjacent bins, so it needs no noise
model - taken against the session's static carrier power profile (frames >= one ITU Good coherence time
older, which therefore cannot cancel its fade); the published index pools the evidence readings of the
last 12.7 s (inverse-variance) and is NaN (unmeasured: consumers keep their last value) unless the pool
resolves the boundary. Hosted in the StreamingDecoder. `kFadingAwgnMax` 0.15 -> 0.13, the balanced-error
boundary of the new distributions. Measured (tools/fading_index_sweep, wideband, 5 seeds x 24 frames per
cell, the same LTS powers scored both ways): AWGN 0 / 3 / 5 dB read as fading 81 / 72 / 67 % -> 0 % of
the published frames (0 / 88 / 96 % published); under the GUI TX filter 88-90 % (3-5 dB) -> 0-4 %, behind
a 300-2700 Hz IF filter 100 % -> 7-8 % (the first coherence time only, 0-1 % after); ITU
Good/Moderate/Poor read as AWGN 0-10 % -> 0-4 % (>= 3 dB; 50-70 % published at 3 dB, 92-99 % from 8 dB).
The old index's best possible boundary erred on 22 % of the frames, the new one on 2 %. Gate
recordings (replay): AWGN 3 / 20 dB 29/34 and 0/8 members "fading" -> 0 of 18 and 0 of 8 published; ITU Good 5 / 10 / 20
30/30, 16/16, 11/12 -> 10/10, 10/13, 11/11 of the published. `Connection::isFading` and the rest of the `isFading()` family
had no caller and are deleted. Open: the GUI race (the parent runs it). At 500 Hz the static IF-filter
response no longer reads as fading, and with it ITU Good (which fades flat across 500 Hz) mostly reads
AWGN (median 0.11 against 0.21 for the old index's static response): the 500 Hz tone-ACK staircase may
now use the AWGN column on a flat-fading channel - race 500 Hz Good.

### BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION (FIXED 2026-12-05, e44be0f0) — P2 (on air: rig drift, a clarifier touch): a 4 Hz CFO step mid-transfer killed a 500 Hz session

**GUI proof (2026-12-05, --cfo-hz 7.3, 2 KB, 973163c7 vs e44be0f0).**
- **500 Hz:** every step case was FAIL at ~405 s with 14-20 retransmission timeouts and is now PASS at 78-103 s with none, the same as with no step (78 s).
  - +4 Hz at 40 s: AWGN 10 on seeds 42/43/44, Good 10 on 42/43, Moderate 20 (105 -> 78 s, RTOs 2 -> 0).
  - -4 Hz: AWGN 10.
  - +6 Hz: AWGN 20.
  - Each recovering run logged one `CFO step proven by the CRC`.
- **Wideband:** +2 / +6 Hz on AWGN 20 is identical (47 s), and the descriptor's CPE already followed those steps. Good 15 +4 Hz: 75 -> 57 s and 44 -> 44 s.
- **No-step controls** (500 Hz AWGN 10 / Good 10 / Moderate 20; wideband Poor 15 x2, Moderate 15, AWGN 20, Good 10): identical or within fading spread. Not one re-decode hypothesis fired.

**Symptom.** GUI gate, OFDM_NARROW (`--rx-filter 1250-1750`), AWGN 10 dB, 2 KB, `--cfo-hz 7.3
--cfo-step 40:11.3`: FAIL on ecd3b52e and 127d0048, 14 retransmission timeouts each, seeds 42 and 43.
After the step every frame's LTS read +3.96-4.03 Hz (sigma 0.10-0.16 Hz) and its CPE +3.98 Hz,
logged `NOT applied (certified prior)`; the structure detector's group-start sync reported the CFO
it searched at (`Full-anchor CFO: warm 7.30 Hz kept (chirp read 7.30 Hz)`).
**Cause.** A certified CFO is never corrected by the LTS stage (`lts_cfo::frameCorrection`); the
only path that moves it beyond the 1 Hz clamp is the chirp step rule (INV-CFO-007), and a warm
500 Hz burst carries no chirp; a control frame's CPE feedback corrects it only after a CRC pass, and
at 4 Hz (17 % of the 23.4 Hz carrier spacing) no frame decoded. No CRC was ever asked about the new
CFO. The wideband had the same lock for steps its frames cannot decode through (2-3 Hz for
QPSK/16QAM data, 6-10 Hz for the descriptor).
**Fix.** A connected OFDM frame that fails at the tracked CFO while its own LTS pair reads a CFO its
prior cannot explain (`lts_cfo::stepHypothesisHz`) is demodulated once more at that CFO; a CRC pass
proves the step (`CFOTracker::adoptDecodedStep`). Descriptor / control-first frame, burst members
and lone frames; once per frame; a decoded frame never asks. INV-CFO-007, CHANGELOG 2026-12-05.
**Evidence.** measure_ack_fer `--certified-cfo-hz 7.3`, 3 seeds x 20 per cell: 500 Hz descriptors
4 Hz off 0 -> 60 (AWGN 10 / 20), 0 -> 58 (Good 10), 0 -> 60 (Moderate 20); data frames 0 -> 52-60;
wideband 6-10 Hz descriptors and 3-10 Hz data frames (2 Hz at 16QAM) 0 -> 42-60; errors 0-1 Hz identical run for
run (96 runs), no run worse (336 paired). Burst groups (`burst_chunk`) 500 Hz +4 Hz 0 -> 48 of 48
frames, wideband 16QAM +6 Hz 0 -> 192 of 192. An UNCERTIFIED 500 Hz prior 4 Hz off (refused by the
LTS stage since BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA) 11-19 -> 60 of 60 descriptors. Replay corpus
identical (30 bundles), CTest 129/129. The GUI race is the operator's.

### BUG-LTS-CFO-PHANTOM-BOUND-NO-SIGMA (FIXED 2026-12-05) — P2 on ITU Poor: the LTS residual-CFO correction refused a residual past 5 Hz without allowing for its own error

**Symptom.** GUI race Poor 15 dB s43, CFO 7.3 Hz (`/tmp/abwr2_*_w_poor15_s43`): both arms read the
first anchor's chirp at 12.05-12.10 Hz (a 4.8 Hz multipath phantom); one arm's descriptor LTS
measured r = -4.70 Hz and corrected (descriptor and group decoded), the other r = -6.44 Hz (coh 0.85),
refused it, decoded the descriptor at 12.1 Hz (|LLR| 0.4), lost the group and took an RTO (+15 s).
**Cause.** `channel_equalizer_lts.cpp` applied a significant residual only when `|r| < 5 Hz` (the
prior's phantom bound CP / (2 kappa) = 4.8 Hz "rounded up"), with no allowance for r's own error. On
ITU Poor every dual-chirp phantom IS the bound (two equal paths 2 ms apart: the peak jumps 96 samples),
so the measured residual lands past 5 Hz on 25-40 % of those frames (sigma_r 0.3-0.8 Hz). A wideband
literal on a path the 500 Hz grid shares, too (its prior's support is 2.0 Hz).
**Fix.** `lts_cfo::frameCorrection`: refused only when |r| - t sqrt(sigma_r^2 + sigma_D^2) > B,
B = CP / (2 kappa) = sqrt(3) x the prior's sigma (the support of the same uniform phantom prior that
sets K), t the significance test's own t_(n-1) 3-sigma quantile, sigma_D = 0.5 Hz the design
channel's Doppler (ITU Poor: the channel's own frequency in the reading, which sigma_r misses on a
flat fade). A 15 Hz reading on a flat channel stays refused; a certified prior is never moved; the
correction is K r as before. Not taken from the frame's measured delay spread: one LTS snapshot reads
flat on ~half of ITU Poor frames (59 of 124), a channel-flatness gate. **Evidence.** measure_ack_fer
`--session-cfo-hz` (the session prior carries the ITU Poor phantom, +-4.8 Hz), 3 seeds x 30, CFO
7.3 / 0 / -23.5 pooled, base -> fix: descriptor (`desc_light`) Poor 12 / 15 / 18 dB 63 / 70 / 74 % ->
97 / 99 / 100 % (no-phantom and cold-acquisition reference at 15 dB: 99 / 98 %); QPSK R1/2 data
frame (`data4_full`) 46 / 58 / 64 % -> 69 / 81 / 89 % (reference 86 %). Every Moderate (+-2.4 Hz),
AWGN, no-phantom and cold run identical; AWGN 20 dB with a 15 Hz prior error 0/90 in both. 500 Hz:
every prior error within +-2 Hz identical; a +4 Hz error (no phantom of that grid, B = 2.0 Hz) is now
refused (descriptors 179 -> 44 of 180) - watch it (since recovered by the CRC-proven CFO-step
re-decode, BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION: 11-19 -> 60 of 60 per channel). Replay corpus identical (30 bundles). ctest 129/129.
CTest `LtsCfoUpdate` §6. CHANGELOG 2026-12-05.

### BUG-STRUCTURE-TEMPLATE-WIDEBAND-LENGTH (FIXED 2026-12-05) — P2 at 500 Hz: the frame-structure detector used the wideband template length on the 21-carrier grid

**Symptom.** 500 Hz chirp-less acquisition (descriptors, descriptor-less steady bursts, members after a
missed head) needed far more SNR than the frames themselves: a 500 Hz data frame was found only at
~9 dB per cell (0/20 at 4 dB AWGN; wideband: 0 dB), a descriptor at ~3 dB; on Moderate / Poor fading a
data frame was found in 8-29 % / 0-4 % of windows at 6-10 dB. GUI 500 Hz Good 10 s42 (2026-12-05 race):
a burst whose descriptor sat in a flat fade was not acquired at all (its data frames never cleared
the threshold) and the sender timed out.
**Cause.** `detectFrameStructure`'s template was a constant 9 symbols (LTS pair + 7 data symbols): the
wideband one-codeword control frame. On 21 carriers it held ~33 known cells in the data template
against a threshold of 30.8 (K = 7 lag groups): detection needed per-cell coherence >= 0.96.
**Fix.** The template spans the one-codeword control frame of the waveform's own grid
(`structureTemplateSymbols`): 9 symbols wideband (unchanged), 23 at 500 Hz; K, the threshold, the span
and the search window follow. 500 Hz data frame: 4 dB AWGN 0 -> 100 % (CTest `FrameStructureDetector`
§9); Good / Moderate / Poor at 6 dB 29 / 8 / 0 % -> 71 / 50 / 42 %. Wideband bundles of the replay
corpus identical. CHANGELOG 2026-12-05 has the table.

### BUG-STRUCTURE-TEMPLATE-CACHE-GEOMETRY (FIXED 2026-12-05) — P2 (memory safety): a decode thread that served a wideband and then a 500 Hz session reused the 59-carrier structure template

`detectFrameStructure` cached its templates per thread keyed by pilot spacing only. The control
template's spacing is the same on both grids, so after a wideband session (the GUI's bandwidth
selector, one persistent decode thread) a 500 Hz search used carrier indices up to 58 into 21-element
symbol vectors (out-of-range reads); the reverse order gave a wrong statistic. The key now holds FFT
size, carrier count, pilot spacing and template length (and the threshold cache K). CTest
`FrameStructureDetector` §9 runs the 500 Hz grid after the wideband one in one thread.

### BUG-WARM-HANDOFF-LIGHT-SEARCH-GRINDS (FIXED 2026-12-05) — P2: a connected receiver searched unknown positions with the light LTS, 12 rejects before the structure search took over

**Symptom.** A connected OFDM receiver whose next frame was not where the warm cadence predicted kept
searching with LIGHT-LTS windows (`use_light_search`, 9 600 samples, 100 ms steps; thresholds 0.90 for
QPSK/BPSK, 0.52 otherwise, relaxed at reject streaks 5/8) and armed the frame-structure (group-start)
search only after 12 rejects (`kConnectedOFDMReanchorEscalateStreak`): ~1.2 s of audio searched by a
detector without a false-alarm budget, long enough to pass the next turn's descriptor. GUI ITU Good
5 dB seed 42 (8 KB): 8 escalations, 8 retransmission timeouts; 119 of 122 rejects at correlation
0.16-0.17 (no LTS in the window).
**Cause (replay corpus).** The light-LTS detector did two jobs: the warm cadence window (the frame
contiguous with the last one decoded, at a known position, +-20 ms, with the WARM position gate) and a
scan of unknown positions once that prediction was spent - the group-start detector's job since R15.
In all 5 corpus bundles that ground (wb_good10_cfo7, wb_good20_cfo7, wb_poor15, wb_good5_s44_misses:
12 rejects + an escalation each; wb_dip0: 8 rejects) the trigger was a DATA frame decoded on the
per-frame path (a structure lock on a member after a lost descriptor, or a turn's last frame): the
cadence then predicted a contiguous frame that was not on the air, its position-gated decode failed, and
the scan began. wb_good5_s44_misses: the scan passed the next turn's descriptor at 155.7 s (rejects
at 155.3-158.8 s of audio, then nothing until the sender's retransmission at 171 s). wb_poor15: the
scan never acquired the peer's next frame (its best candidate read 0.74 under QPSK's 0.90 bar). Every
warm DESCRIPTOR hand-off in the corpus found or position-gated its group head in the cadence window:
that path was right.
**Fix.** `frame_arrival_policy::cadenceWindowDue`: the light LTS runs only when the warm cadence window
is due (the plan active or waiting for its samples, no miss since the last decoded frame);
`SyncController::acquireSearchWindow` arms the group-start search for any other light pass (under the
ring lock, atomically with the plan) and returns no window. The 12-reject escalation and its constant
are deleted (unreachable: one light pass per prediction). Replay corpus: 28 of 30 bundles identical;
wb_good5_s44_misses BRAVO decodes the descriptor and its 3-frame group the scan missed (groups 7/13 ->
8/14 complete, members 53 -> 56), wb_poor15 BRAVO decodes the frame the scan missed (+1 DATA);
light-LTS rejects 56 -> 0, escalations 4 -> 0 corpus-wide. CTest `SyncControllerPhase`
(`test_light_search_only_on_a_due_cadence_window`). CHANGELOG 2026-12-05 has the table.

### BUG-MI-RATE-FAST-FADING-OPTIMISTIC (CLOSED 2026-12-05, hypothesis refuted by measurement) — P3: the per-carrier effective SNR averages each carrier over the whole frame, so fast fading inside a frame reads optimistic

The multi-carrier effective SNR (INV-RATE-EVM-004) measures one SNR per carrier per frame. On fast fading
the channel moves inside the frame and the code sees the mean of the per-cell mutual information, not the
mutual information of the frame-averaged SNR (concave: Jensen), so the measured decode gap is 0.02-0.05
bit larger on Good/Moderate than on AWGN (measure_ack_fer, 3861 groups) and one gap per rung over-predicts
the dense rungs on fast fading (GUI, Moderate 20 dB behind a 300-2700 Hz filter, seed 42: 8PSK R2/3
predicted 0.61-0.77, delivered ~0.53, before the tail-climb fix). The outer-loop margin absorbs it within a
few groups. Principled fix: average the mutual information over time-frequency blocks inside the
coherence time and bandwidth (e.g. 4 adjacent carriers x 8 symbols, ~32 cells each), so a fade inside a
frame lowers its effective SNR as it lowers decoding; then refit the per-rung gaps (expected to converge
toward the AWGN values). Measure with `measure_ack_fer --frame-log` before and after.

**Closed 2026-12-05: measured, the within-frame-motion hypothesis does not hold; no change.**
`measure_ack_fer --frame-log` now logs each frame's within-frame channel motion (the power-weighted
temporal CV^2 of its pilot magnitudes, the `tcv` column of the G lines). Burst groups at each rung's
waterfall, 5 seeds x 12 groups per point, 935 groups (16QAM R2/3 and QPSK R1/2 on AWGN, Good,
Moderate, Poor). Group residual = decoded fraction - the MI model's mean prediction:

| rung | AWGN | Good | Moderate | Poor |
|---|---|---|---|---|
| 16QAM R2/3 | -0.021 | -0.014 | -0.008 | -0.013 |
| QPSK R1/2 | +0.108 | -0.007 | -0.012 | -0.056 |

Within the fading waterfall groups the 16QAM optimism is largest at the LOWEST within-frame motion
(-0.045 low / -0.010 mid / +0.005 high tcv tercile, 23 groups each), the opposite of the hypothesis;
QPSK's tercile trend (-0.03 / -0.07 / -0.07) rests on 6-8 groups. A time-sliced effective SNR would add
per-cell bookkeeping and fix nothing measurable: the model sits within +-0.02 of what 16QAM delivers on
every channel. The largest miss is QPSK R1/2 on AWGN, where the model is PESSIMISTIC (0.75 predicted,
0.86 delivered): the shared waterfall width (0.012 bit) is too wide for AWGN's steeper waterfall - a
slope effect at the rung where it costs least (the outer-loop margin calibrates it). Analysis script and
data were session-local (2026-12-05). Earlier "0.02-0.05 bit" gap differences came from a fit over
filtered and unfiltered channels together.


### BUG-DIAG-SESSION-DIRS-NEVER-PRUNED (FIXED 2026-12-05) — P1 for operators' disks: diagnostics retention never removed session directories
Retention evicted a session's journal and summary files but not its `sessions/<id>/` directory (the
audio), so the 2 GB cap and the 100-session / 30-day limits never bounded the storage: 27,653
sessions, 44 GB found on a developer machine, most from TNC test sweeps recording into the real
Library. Fix: whole-session eviction in `DiagnosticsRecorder::cleanupStorage`; tnc_scenario.py and
UltraTncSimAudio record into their own directories (CHANGELOG 2026-12-05). Test: `Diagnostics`
(`test_retention_prunes_session_directories`).

### BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT (FIXED 2026-12-05) — P3 (forced profiles only; `ultra_tnc --mod dqpsk` is one): a forced DQPSK/D8PSK profile on an OFDM session runs QPSK on the air while the protocol prices DQPSK/D8PSK

OFDM is coherent-only: `isSupportedChirpModulation` rejects DBPSK/DQPSK/D8PSK and the waveform's
constructors and `configure()` fall back to QPSK (`ofdm_chirp_waveform.cpp`). Nothing stops a forced
profile from putting a differential modulation into the protocol: `ULTRA_FORCE_DATA_MOD` parses
DBPSK/DQPSK/D8PSK (`waveform_selection.hpp:422`), the GUI's expert modulation list offers DQPSK and D8PSK
(`settings.cpp:1161`, `App` -> `setForcedModulation`), `ultra_tnc --mod dqpsk` needs no `--expert`
(`cli_enums.hpp` `isExpertOnlyModulation` exempts DQPSK; d8psk/dbpsk need it), and the
responder applies the force to OFDM as to MC-DPSK (`connection_handlers.cpp:412` env, `:443` CONNECT
field, `:470`; manual accept `connection_session.cpp:164`, `:194`); `isWireModulation` admits them on the
wire. The session's `data_modulation_` is then DQPSK/D8PSK on OFDM_CHIRP while both modems transmit and
decode QPSK. The protocol's airtime and timeouts are priced on the differential geometry
(`wideOFDMSymbolsForCodewords`: the differential pilot grid of `recommendedPilotSpacing` - DQPSK R1/2 53
data carriers vs the 51 on the air - and D8PSK's 3 bits per carrier vs QPSK's 2, i.e. D8PSK frames ~1.5x
longer on the air than priced), `ModemEngine::setDataMode` (`modem_mode.cpp:394`) stores the differential
pilot spacing beside a waveform that derives the coherent one, and `coherentRungIndexFor` returns no rung
(the latent seed). Until 2026-12-05 the protocol also gave such a session the differential window (16 at
R1/2 and near-AWGN R2/3+) and padded its partial bursts with ULPAD frames; it now gets the conservative
window 8 and no padding (CHANGELOG 2026-12-05). Automatic sessions never pick a differential modulation
on OFDM. Fix direction: refuse a differential modulation on an OFDM session where the profile is
resolved (the responder's pick and `applyDataMode`; an initiator that forced it then aborts on the
CONNECT_ACK conflict, which is the honest outcome), or drop DQPSK/D8PSK from the OFDM-facing force
parsers; not done in the 2026-12-05 cleanup (behaviour change to a forced path, several entry points).

**Fixed (2026-12-05):** one rule for what an OFDM frame carries,
`ofdm_link_adaptation::isOfdmCarriedModulation` / `ofdmCarriedModulation` (BPSK..64QAM; anything else
QPSK). The waveform's `isSupportedChirpModulation` is now that rule, and the protocol commits through it:
`connection_policy::committedModulationFor(mode, mod)` at the responder (CONNECT handler and manual
accept, before the CONNECT_ACK) and in the initiator's forced-profile conflict check. A forced
DQPSK/D8PSK (or QAM256, which the waveform never carried either) on an OFDM session is committed as QPSK
at both ends, with a warning; MC-DPSK keeps its DBPSK/DQPSK. Not an abort: the station asked for a
modulation the band cannot carry, and the honest commit is what the band does carry. Test: `Protocol`
(forced DQPSK, D8PSK, QAM256 on a 20 dB OFDM handshake -> both ends QPSK, connected).


### BUG-MI-PEAK-CARRY-AFTER-POOLING (FIXED 2026-12-04) — P2: the clip carry shifted the pooled effective SNR, crediting erased carriers
The EVM rate selector carried a frame of another rung to the target rung's peak-control clip by
shifting the frame's pooled multi-carrier effective SNR. The MI pooling is nonlinear, so erased carriers
received the live carriers' gain: P(64QAM R3/4) 0.9999 on a QPSK R1/2 frame with 15 of 59 carriers
erased. Fix: the carry per carrier before the pooling (`effective_snr::ClipCarry`,
`EvmRateSelector::rungReadings`; CHANGELOG 2026-12-04). Test: EvmRateSelectorClipped (0.011).

### BUG-MCDPSK-OTHER-RUNG-CONTROL-WAITS (FIXED 2026-12-04) — P3: a control frame at another MC-DPSK rung waited ~7 s for the 16-FSK look-ahead
The staged first slice tried a frame header at the configured rung only; a control frame keyed at
another rung (lost rung command) failed every stage and every DPSK rung at the full span and waited a
16-FSK frame's span (~10.5 s from the sync) before the constellation retry decoded it. Fix: the
control stage tries every rung (`decodeMcDpskFrameAtOtherRung`, CHANGELOG 2026-12-04). Test:
`StreamingMCDPSK` with 2.5 s of audio after the frame (was 8 s).

### BUG-RATE-EVM-POOLED-ACROSS-CARRIERS (FIXED 2026-12-04) — was P2: behind a radio's SSB filter the rate controller ran one or two rungs too low

The EVM rate selector judged every rung on one pooled decision-directed EVM per frame: total signal over
total error across all carriers, a harmonic-style mean that a few weak carriers dominate and erased
cells escape. Behind a 300-2700 Hz IF filter (9 of 59 carriers outside it; OTASim `--rx-filter`, first
modelled 2026-12-04) the reading fell 2-4 dB while the frames still decoded, and the link ran 7-25 %
slower than without the filter (GUI gate, AWGN/Good 10-20 dB, 8 KB). The per-rung pooled thresholds also
moved with the filter (8PSK R2/3 by 1.2 dB): the metric was not what the code sees. A real FT-891
(DATA-U, 3000 Hz) cuts only the low edge, 141 Hz -14 dB .. 375 Hz -3 dB (measured from its band noise).

**Fixed:** the multi-carrier effective SNR (ofdm/effective_snr.hpp, per-carrier sums in the equalizer)
and the mutual-information decode model (`miDecodeProbability`, per-rung measured gaps; INV-RATE-EVM-004).
Adapts to any filter shape (low cut, high cut, narrow, IF shift, notches) with no setting.
**Verified:** `measure_ack_fer --frame-log` calibration (log-loss 2252 -> 1550 over five rungs x four
conditions; filter moves no rung's threshold > 0.2 dB); GUI A/B behind the filter AWGN +7..+14 %, Good
even; without a filter even. `EffectiveSnr`, `EvmRateSelector` tests.


### BUG-CALLSIGN-HASH-RESERVED (FIXED 2026-12-04) — was P1 for the affected operators: a callsign hashing to 0 ran its sessions without compact frames; one hashing to 0xFFFFFF was read as broadcast

`v2::hashCallsign` (24-bit DJB2) maps real-format callsigns onto the two reserved addresses: KM0FBW,
KZ6ADG, AD4GTG, FP6ASW, GG3KGZ, GT3NAJ, TW5OVJ, VR4DIX, XH6BYX onto 0 and FP6AVM, GG3KHJ, GT3NNZ onto
0xFFFFFF (a brute force over 1-2 letters, a digit, 1-3 letters; ~1 in 8 million calls each). Every
compact-frame gate reads 0 as "no session" (`ModemEngine::setMcDpskSessionAddresses`,
`StreamingDecoder::mcDpskCompactActive`, the OFDM `session_known`), as do the MC-DPSK data combiner, the
OFDM chase combiner (`soft_combine.cpp`) and the handshake's authoritative-responder check: such a
session ran MC-DPSK on v2 codeword chains (`ultra ptx -s KM0FBW`: "30 bytes -> 2 CWs" instead of the
compact frame) and, on OFDM, cut chunks at the compact capacity that the v2 layout cannot carry (the
encoder truncates them: a file transfer should never complete; read from the code, not run). 0xFFFFFF is
the broadcast destination every station accepts. Found by the DATA_REPAIR reachability audit (the
multi-codeword repair path is reachable only through this).

**Fixed:** a reserved DJB2 result takes one more round (`isAssignableCallsignHash`, INV-ADDR-HASH-001);
every other callsign keeps its hash. `ultra ptx -s KM0FBW` now sends the compact frame and `ultra prx`
decodes it from 0x00002F. Not over-the-air compatible with older builds for the twelve callsigns above.
Test: FrameV2 `no callsign hashes to a reserved address` (fails "KM0FBW hashes to a reserved address"
without the fix).


### BUG-BURST-BUDGET-COUNTS-ABSENT-CHIRP (CLOSED 2026-12-04, no change: the phantom chirp is load-bearing margin) — warm groups are sized and timed as if their descriptor carried the 1.2 s chirp

`connection_policy::wideOFDMBurstAirtimeMs` and `Connection::physicalDataRoundTiming` add the 1.2 s chirp
anchor to every burst although a warm descriptor goes chirp-less (structure acquisition, since 2026-11-09):
a warm group is one frame short of its 8.6 s ceiling and its modelled play-head and ACK deadline run 1.2 s
past the air.

**Tried and measured (GUI gate, same base, both rejected):**
- Charge the chirp only when the encoder sends it, in the group SIZE and the round TIMING (the encoder's
  decision exposed to the sender as a query): 19 pairs - mid SNR even (1159 -> 1146 s over 16 cases), ITU
  Good 5 dB slower (434 -> 465 s, 3 seeds).
- TIMING only (size unchanged): 5 pairs, slower at Good 5 dB and Moderate 20 (574 -> 653 s).

**Why the 1.2 s must stay (mechanism, from 5996 acknowledged rounds in 2936 retained gate logs):** 95
rounds (1.6 %, mostly ITU Good 3-5 dB) were acknowledged in the LAST 1.2 s before the sender's deadline.
The deadline's ACK term is the 216 ms OFDM control ACK, but a low-SNR tone ACK lasts seconds (its
staircase symbol up to ~270 ms), and the receiver sizes that ACK to end before the sender's resend using
ITS model of the sender's deadline, which includes the chirp ("sender resend 19438 ms" in the staircase
log). Shortening the sender's deadline alone breaks that agreement: late ACKs become spurious whole-group
resends. A truthful model must move both ends together (the receiver knows whether the descriptor it
acquired carried a chirp) and price the tone ACK's real airtime; the gain is at most 1.2 s per lost group
and the frame-count change was measured even-to-worse, so it is not pursued. The rejected change is in
the PU-dbg stash.


### BUG-R13-FRAME-SIZE-VS-CODEC (FIXED 2026-12-04) — was P3: a forced R1/3 sizes frames for a code the LDPC codec does not have

The LDPC codec implements R1/4, R1/2, R2/3, R3/4 and R5/6 (`LDPCEncoder` base matrices;
`LDPCCodec::getInfoBitsForRate` falls back to 324 bits for anything else), but
`v2::getInfoBitsForRate` sizes R1/3 at 216 information bits (and R7/8 falls to 162). No automatic
path selects R1/3; `ULTRA_FORCE_DATA_RATE=R1_3` (waveform_selection.hpp) can, and the ConnectionAdaptive
8-byte-capacity fixtures force it under their LDPC pin. Fix with the LDPC data-frame removal: the force
parser accepts only implemented rates, and one rate table (the codec's) sizes both.
**Fix (2026-12-04, with the LDPC data-frame removal).** One table sizes every frame:
`v2::getInfoBitsForRate` is now `infoBlocksForRateBaseMatrix(rate) x 27`, the codec's own k for every
`CodeRate` value (R1/3 and R7/8, which have no base matrix, get the codec's R1/2-sized fallback instead
of a size of their own; not 0, because a peer-declared rate reaches `splitIntoCodewords`, which writes
a codeword header into a buffer of that size). `ldpcInfoBytesPerCodeword`, identical since, is deleted.
`v2::isImplementedCodeRate` names the five rates with a code; `ULTRA_FORCE_DATA_RATE` accepts only those
(R1/3 is malformed, like a typo) and the lone-frame rate list (`sameGridLowerRates`) drops R1/3. The
ConnectionAdaptive tiny-capacity fixtures moved to QPSK R1/4 x 1 codeword (12 bytes in the compact turbo
frame), and so did the `Protocol` suite's tiny-capacity message test. Tests: `FrameV2` (`frame info sizing ==
LDPC codec k for every code rate`, against `LDPCCodec::getInfoBits` and an actual `LDPCDecoder` decode),
`WaveformPolicy` (`test_environment_force_validity`: R1_3 rejected, the five accepted).

### BUG-TEST-GAP-FAST-DEFAULT (FIXED 2026-12-04) — was P2

**What.** Flipping `ULTRA_FAST` on by default left two suites testing the pre-flip baseline only:
ConnectionAdaptive runs with `ULTRA_FAST=0` and BurstStaleGeometry with
`ULTRA_BURST_ACQ=chirp;ULTRA_DATA_FEC=ldpc` (ctest `ENVIRONMENT`, tests/CMakeLists.txt). Their
contracts are chirp-mode anchor rules (full anchor on every DESC-SWITCH / ACK-revealed repair,
0/N crater repairs), July-set probe and prior timing, and per-codeword LDPC decode accounting,
which the new default changes by design (structure acquisition anchors only on an RTO; the
measured set seeds the prior at theta + logit(0.9)/slope; turbo decodes the frame as one block).
The shipping path's equivalents have no unit test: the structure-mode anchor policy
(connection.cpp `structure_acq` in the burst flush), the measured-set startup-probe behaviour
("one trusted clean R1/2 group must not launch the startup probe" fails under the new default)
and turbo decode-call accounting in the stale-geometry machinery. They are covered only by the
GUI gate.

**Fix.** Write the new-default contracts as tests (a second registration of each suite or new
cases), decide the startup-probe question on evidence, then drop the pins.
**2026-12-04:** R19 deleted the `ULTRA_FAST` umbrella; the two suites now pin the member knobs their
contracts need (`ULTRA_BURST_ACQ=chirp;ULTRA_DATA_FEC=ldpc`). Under the real defaults ConnectionAdaptive
fails 9 checks (chirp-mode anchors, the startup probe, LDPC payload geometry) and BurstStaleGeometry 7;
they get rewritten when R15 (chirp acquisition) and the LDPC data-frame baseline are deleted.
**2026-12-04 (R15):** the chirp half is closed. Those counts were low: the suite's `CHECK` returns
from the test function on its first failure, so a failing contract hides every later one in the same
function (run it with the early return removed to see them all). Under structure acquisition the
whole startup-probe contract (16 checks) failed, not one: a prior seeded at the bootstrap's own R1/2
steps to R2/3 after one clean group by itself (no switch anchor to price), so the probe never
launched. The fixture now seeds a pessimistic R1/4 prior - the regime the probe exists for, reached
on air after a lossy first group (a GUI Good 10 dB run launched and fail-closed it) - and all 16
hold. The three chirp-mode anchor contracts were rewritten for structure (a wideband DESC-SWITCH and
an ACK-revealed refill go warm). BurstStaleGeometry runs its trials on the handshake-less receiver's
chirp search (`sync::preferChirpAcquisitionWithoutHandshake`, still live for `ultra prx` and the
monitor). **Still open:** both suites pin `ULTRA_DATA_FEC=ldpc`; under turbo frames
ConnectionAdaptive fails ~27 payload-geometry checks (the 8-byte capacity fixtures, the default
selector's cw/payload table) and BurstStaleGeometry its per-codeword decode accounting.
**2026-12-04 (closed, with the LDPC data-frame removal):** the last pins are gone (no CTest sets
`ENVIRONMENT` for a FAST member). ConnectionAdaptive under turbo frames, run with the `CHECK` early
return stripped, failed 26 checks (one printed twice), all payload geometry: the forced R1/3 cw1
8-byte fixtures (the LDPC v2 layout: 27 - 19 bytes), the re-grid fixtures cut at 8 bytes, the oversized
stale-geometry chunk (9 bytes) and the selector's cw/payload table (QPSK R3/4 cw8 456 B, 8PSK R2/3 cw12
624 B). Rewritten against the compact turbo frame, every size from the production helpers
(`ofdmSessionPayloadCapacity`, `ofdmFixedFrameInfoBytes`, `FILE_DATA_OVERHEAD`): the smallest geometry
is QPSK R1/4 cw1 at 12 bytes (467 / 635 B for the selector rows). Two contracts could not keep their
trigger and were rewritten to what they protect: (1) no production geometry is below FILE_START's 11
bytes any more (the compact frame carries >= 12), so "reject a file that cannot carry FILE_START" became
a sweep that every implemented rate x 1..16 codewords (OFDM and MC-DPSK compact) carries FILE_START -
the guards in `sendFile` / `startFileTransferNow` are unreachable defensive code; (2) the queued-file
terminal failure is now triggered by the file vanishing before the turn opens (`startSend` fails), after
checking that a shrink to the smallest geometry keeps the request queued. BurstStaleGeometry's
"exactly 4 frame decodes" now counts turbo frame decodes: `ofdm_frame::decodeStatus` samples the
profiler's `decode_fixed_frame_total` like `decodeFixedFrame` does (4 decodes, unchanged contract).
ConnectionAdaptive 944/944 with the early return stripped; both suites pass at the production defaults.

### BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT (FIXED 2026-12-04) — P2: after a lost group, the next descriptor waits out a full data frame before it is decoded

`StreamingDecoder` readiness (streaming_sync_acquisition.cpp, "Structure acquisition: a structure lock
lands ~0.45 s into a frame"): an unmarked structure lock while `have_burst_descriptor_` is set is taken
for a member found after a missed head, and waits for a whole data frame before decoding. The flag means
"descriptor geometry active", not "the declared group is still on the air": after a lost group it stays
set, and the next group's DESCRIPTOR (also an unmarked structure lock) is decoded a full data frame late
(500 Hz QPSK R1/2: 6.1 s). Its consequence - the load-shed skipping the declared group - is fixed
(BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP); the delay remains. Fix direction: bound the wait by the declared
group's air span (descriptor end + anchor + N member strides): a lock past it cannot be its member.
**Fix.** At each decoded descriptor the decoder records its group's span (start = descriptor end +
the full anchor; frame count), and the member wait applies only to a lock before start + (N+1)
member strides (`streaming_decode_policy::structureLockInDeclaredGroup`, CTest
StreamingDecodePolicy). `have_burst_descriptor_` keeps its meaning (the transfer's geometry latch).
**2026-12-05:** an empty "(open)" heading of this bug in Active Issues (re-added by the replay-corpus
commit e81adb89, two minutes after this fix, c001ebea) was removed; the fix is in the code. The replay
corpus never meets the condition (no "Structure lock past the declared group" in its 30 bundles, at
8a19eb9d or after BUG-WARM-HANDOFF-LIGHT-SEARCH-GRINDS), and every descriptor a structure lock found
there decodes right after its lock: the latch is cleared at each delivered group's end, so only a lost
group leaves it set - the case the span bound covers.

### BUG-REPAIR-TURN-PHANTOM-ANCHOR (FIXED 2026-12-04) — P2: an ACK-revealed repair group went out short by a phantom 1.2 s anchor reserve

**Symptom.** Wideband OFDM, ITU fading: every turn that repaired holes from a partial ACK (and every
turn after a wideband rung switch) carried fewer frames than a normal group. QPSK R2/3: 9 frames
instead of 11 (CTest ConnectionAdaptive `test_ack_revealed_repair_turn_fills_the_normal_budget`).
**Root cause.** `Connection::prepareUnifiedBurstWindow(repair_turn)` reserved a second 1.2 s
group-start chirp whenever the turn repaired holes or a descriptor switch was pending - the
chirp-per-group mode's rule, where those turns did carry one. Under structure acquisition (the only
mode since R15) both go warm: only the RTO path anchors, and it sizes its own group
(`transmitFrameBatch`). **Fix.** The unified window is sized for a warm group; the `repair_turn`
argument is gone. GUI A/B in the CHANGELOG entry.

### BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP (FIXED 2026-12-04) — P1 at the 500 Hz floor: the real-time load-shed skipped the group a late-decoded descriptor had just declared

**Symptom.** 500 Hz, AWGN 0 dB, 500 Hz IF filter (GUI, 2 KB): connected at the first CONNECT, delivered
the first group, then every group was lost - 14 ACK timeouts, "Link lost (peer silent)" at ~240 s, in
both arms of an A/B. Each resend carried a chirp anchor that BRAVO never found (chirp correlation 0.21
in every window; the session's first anchor read 0.93 at the same SNR).
**Cause.** After a lost group the decoder's "descriptor-declared group in flight" flag stays set, so the
next descriptor - an unmarked structure lock - is taken for a member found after a missed head and its
readiness waited out a full data frame (BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT, fixed 2026-12-04): it was decoded ~6 s
late. Its consume then put the search cursor (correctly) at the group's start, 5.8 s behind live, and
the real-time LOAD-SHED - a guard for a search that fell behind on CPU - jumped it 3.2 s forward, past
the group's chirp, LTS and first member. Every resend repeated it.
**Fix.** A consumed descriptor protects its group's anchor span from the shed
(`SyncController::protectFromLoadShedUntilLocked`, held in `acquireSearchWindow` until the cursor passes
descriptor end + full preamble; cleared then, and by `StreamingDecoder::reset`, which restarts the absolute
count - a stale hold would otherwise keep the shed off in the next ring epoch, caught in review). The search walks the ring from the group
start; frame assembly reads the ring anyway. **Verified:** same case PASS, 130 bps (chirp found at 0.93
right after the late descriptor, every later group 2/2). CTest `SyncControllerPhase`
(`test_load_shed_holds_at_a_late_descriptors_group`: protected search starts at the group, unprotected
sheds 3.4 s).

### BUG-NARROW-SWITCH-GROUP-COLD-MISS (FIXED 2026-12-04) — P2 at the 500 Hz floor: the group after a rate switch was lost cold

**Symptom.** 500 Hz AWGN 0 dB (GUI, debug build with the load-shed hold): the QPSK R1/4 -> R1/2 switch
group was never acquired - an ACK timeout (~23 s) per switch.
**Cause.** Under structure acquisition a descriptor-committed switch goes chirp-less, and the mode hop
demotes the receiver's warm handoff (the geometry changes, BUG-HOP-DESCRIPTOR-DROPS-WARM-TIMING), so the
group start is re-acquired cold: at 0 dB the structure statistic sits at its threshold (chi 31-33 against
30.8) and the light-LTS fallback reads 0.38-0.48 against 0.50, while the chirp reads 0.93.
**Fix.** `Connection::rateSwitchCarriesAnchor(target)`: on 500 Hz a switch to a rung whose 50 %-FER point
(`latentNarrowThetaForRung`) is below the measured cold-acquisition floor (3 dB: lost at 0, acquired at 3)
carries the chirp+LTS group anchor - QPSK R1/4, R1/2, R2/3. A first version anchored every 500 Hz switch:
at AWGN 15/20 dB the anchor and the anchor-skip streak it resets put chirps on two groups per switch,
700 -> 650 and 800 -> 750 bps, where every light switch group had been acquired. Wideband unchanged.
**Verified:** 500 Hz AWGN 0 the switch group 2/2 at first try (was a timeout).

### BUG-NARROW-LATENT-CLIMB-ON-PRIOR (FIXED 2026-12-04) — P1 at low SNR on 500 Hz: the latent controller climbed two rungs on its prior after one group

**Symptom.** 500 Hz AWGN 0 and -3 dB (GUI): after ONE clean QPSK R1/4 group the receiver commanded QPSK
R2/3, which its own frames rated at 58 % (0 dB) and 8 % (-3 dB); the switch group was lost and the link
died (with BUG-LOADSHED-SKIPS-DESCRIPTOR-GROUP).
**Cause.** The narrowband posterior is seeded where the connect pick succeeds with p = 0.9: x = 5.6 for a
QPSK R1/4 pick whatever the channel (the bottom rung has no lower bound), and a flat-fading 500 Hz link's
slope (0.29 /dB) lets a clean group move it little - x_p25 4.0, mean 6.1 at both -3 and 0 dB - so its
argmax commanded R2/3. The 500 Hz design climbs on decoded frames' EVM; the EVM window was not ready.
**Fix.** On OFDM_NARROW, until the EVM window decides, an upward command goes no higher than the rung the
window's measured frames rate reliable (`bestReliable` at kCapProb, one rung until two groups -
`snapRungIndexUpToEnabled(cur)`, the first enabled rung above; a first draft passed cur + 1 and allowed two,
caught in review); with no
frames the incumbent holds; the wideband startup probe is not used on 500 Hz (connection_rate.cpp).
Wideband unchanged. **Verified (GUI, same seeds, old -> new):** 500 Hz AWGN 3 140 -> 230 bps (4 -> 0
timeouts), Good 5 130 -> 140; at 0 dB it holds R1/2 (frames 0.98) instead of R2/3.

### BUG-PING-NOISE-VERDICT-AFTER-CW0 (FIXED 2026-12-04) — P2: below ~10 dB every PING and PONG waited one handshake codeword for a verdict its window already held

**Symptom.** 500 Hz AWGN 0 dB: PING -> PONG 12 s (5.4 s at 15 dB); wideband AWGN 3 connect 17.0 s.
**Cause.** PATH1 decides a PING at the PING window only on ratiometric silence (training under ~5 dB in
its band fails it). The noise-relative verdict (`pingVerdictBeforeDecodeAllowed`: the gap reads as this
receiver's own noise and no CONNECT can be on the air, or a payload would have stood out) was taken only
after the CW0 slice arrived and failed to decode - one handshake codeword later: 3.4 s per side on 500 Hz,
1.6 s on wideband. **Fix.** The same verdict at the window (streaming_ofdm_decode.cpp PATH1) at a station
that has neither PONGed nor keyed a PING of its own (`StreamingDecoder::own_ping_keyed_`, set by
`ModemEngine::transmitPing`): in a call collision the peer may answer our PING with a CONNECT, which the
CW0 decode would have caught, so an initiator's PONG keeps the old timing (independent review). The PING
cursor park is clamped to live audio (it tripped the CURSOR-AHEAD guard on every early verdict). **Verified:**
CTest `StreamingMCDPSK` (`runNoisyPingEarlyVerdict`: called 0.2-0.3 s after the PING's end; 1.0 / 3.6 s
before); GUI connect 500 Hz AWGN 0 31.6 -> 24.9 s, Good 5 28.3 -> 25.0 s, wideband AWGN 3 17.0 -> 14.4 s.

### BUG-PILOT-TEMPORAL-CV-PER-SLOT (FIXED 2026-12-04) — P3: the pilot fading stats' "temporal" CV was accumulated per pilot SLOT, mixing carriers

`OFDMDemodulator::Impl::updatePilotFadingStats` accumulated `pilot_mag_sum_[i]` / `pilot_mag_sq_sum_[i]`
by the pilot's position `i` in the symbol's pilot list. Scattered pilots (every coherent rung) rotate
every symbol, so slot `i` visited a different carrier each symbol: its "temporal" CV carried the band's
frequency selectivity and its "frequency" CV (the spread of the slot means) lost it. A STATIC two-path
channel (1 ms, |H| 0.3..1.7) read time CV 0.29 and frequency CV 0.30 - the same time CV as ITU Poor.
**Reach** (every consumer traced): the public fading index of coherent rungs comes from the LTS
(`coherentPublicFadingUsesLTS`), the DD tracking gate from a one-symbol snapshot, the 500 Hz steadiness
from `carrier_motion.hpp` - none read these stats. The one production consumer is the static-selectivity
corroboration that keeps a decoded single frame's fading sample when its LTS timing reads > 24 samples
off (`hasCleanFadingMeasurementTiming`, streaming_ofdm_decode.cpp): it never held as designed under
scattered pilots. Recent GUI logs: it fired twice in the wideband Good 5 runs, none elsewhere, and both
frames were held by the symbol-mean motion test (0.12-0.16 > 0.08) either way - no throughput effect.
**Fix:** keyed by LOGICAL carrier (`pilot_logical_carrier_indices`) with per-carrier reading counts; a
carrier's time CV is the unbiased spread of its own readings (>= 2), the frequency noise correction uses
the mean 1/n. Fixed pilots (differential rungs) key the same as before. CTest `PilotFadingStats` (static
two-path time CV 0.02-0.03, ITU Poor median 0.41; the old keying fails it).

### BUG-MCDPSK-TURN-REQUEST-AT-DATA-RUNG (FIXED 2026-11-27, link-control rule R9) — P2: MC-DPSK first TURN_REQUESTs lost at the data rung
First requests rode the session rung the receiver raised on turbo data; one LDPC codeword ~1 dB weaker
lost 7 of 8 at DQPSK (16-FSK-F: 71 of 71), 18 s per loss. Fix: R7's expected-time rule between the
session rung and the rung below (CHANGELOG 2026-11-27). Remaining: the first loss per station, before
a robust round trip is measured.

### BUG-OFDM-SINGLE-FRAME-LINEAR-TX (FIXED 2026-11-27) — P1: OFDM control frames and one-frame rounds left ~6 dB below the bursts
Peak control clipped OFDM bursts only; a frame sent through `ModemEngine::transmit()` (one-frame data,
TURN_REQUEST, TURNOVER, MODE_CHANGE, DISCONNECT) stayed linear and, scaled to the same peak, rode ~6 dB
below the data. TNC AWGN 6 dB: singletons lost 9 of 11, the session flapped OFDM <-> MC-DPSK. Fix:
the rung's clip on every OFDM_CHIRP frame (CHANGELOG 2026-11-27); TNC pingpong -39 %, GUI -9 %.

### BUG-MCDPSK-FIRST-FRAME-LOOKAHEAD-LATENCY (FIXED 2026-11-27, opened 2026-11-12) — P3: a one-frame DQPSK burst is acknowledged 2.6 s late

A receiver buffers a whole frame at the slowest MC-DPSK constellation (DBPSK) before decoding a
burst's first frame, because it cannot know which one the sender used (the compact first-frame
decode then tries the configured constellation and the other). For a one-frame burst at DQPSK that
delays the decode - and the end-of-turn ACK - by 5184 - 2624 = 2560 ms (GUI 2026-11-12: burst end
122.0 s, decode 124.83 s; DBPSK bursts decode 0.33 s after their end). Multi-frame bursts recover
(frame 2 is already buffered when frame 1 decodes). Costs: ~2.6 s per one-frame DQPSK turn, and a
timeout guard that must allow it (`mcDpskFirstFrameLookaheadMs`, ULTRA_MCDPSK_MEASURED_RTO).
Root cause (engine trace, 2026-11-12): after a crossing to MC-DPSK the decoder that hears the
burst is the former listener slot, still configured at DBPSK (the follow's down target), and the
receiver never reconfigures it to the DQPSK it commands - so every DQPSK first frame waits a
DBPSK-length slice and decodes through the other-constellation retry ("decodes at DQPSK (configured
DBPSK)"). Direction: configure the MC-DPSK decoder at the constellation this receiver commands, and
size the first slice at it, waiting the slowest-rung length only when that decode fails (the second
stage keeps a sender's rung fallback decodable). A two-stage slice alone does nothing while the
decoder stays at DBPSK (tried and backed out; patch kept in the session scratchpad).
**Partly fixed 2026-11-27 (data stage):** in a compact session the first slice now grows control
frame -> one compact data frame at the configured rung -> the longest first frame
(`mcDpskFirstFrameStages`); a compact frame at the configured rung decodes at the end of its own span
(TNC log: "compact first frame decoded from a 259072-sample span", 16-FSK-F 3 CW, against 340992).
Closed 2026-11-27: the DBPSK-configured decoder no longer occurs - in the 12 TNC runs of the R8 A/B
(6f3ac57d) and the GUI AWGN -5 dB runs no first frame decoded with "(configured DBPSK)"; the
other-rung decodes left (0-7 per run) are rung changes (R8 step-downs, tone-ACK steps), one frame each.


### BUG-MCDPSK-TURN-REQUEST-STUCK-ON-RUNG (FIXED 2026-11-27, link-control rule R8) — P1: an MC-DPSK TURN_REQUEST retried at a rung that never carried it
TNC pingpong, AWGN 0 dB (peak-limited TX), 420185c4: 6 of 6 runs stalled at turn 4. ALPHA re-sent its
TURN_REQUEST every 18 s at the session's DQPSK R1/4 - the rung that had just carried its 180 B data -
and BRAVO measured each at -7 dB and lost it, for 240 s. One LDPC control codeword sits ~1 dB above the
turbo data frame of its rung, and the request never changed rung (R3 covers OFDM sessions only). Fix:
R8, an MC-DPSK TURN_REQUEST retry into a peer silent for a whole retry interval steps the session one
rung down, as R5 does for the close (CHANGELOG 2026-11-27).

### BUG-MCDPSK-ACK-STAIRCASE-BYPASSED (FIXED 2026-11-22, entry closed 2026-11-27) — P2: an MC-DPSK session's tone ACK never lengthened
`app.cpp` sized the tone ACK by the staircase only for an IDLE_IN_BAND or OFDM_BROADBAND reading, so
an MC-DPSK session always sent the 25 ms baseline. Fixed in 376e89ca: the shared
`gui/modem/tone_ack_staircase.hpp` lets an MCDPSK_IN_BAND reading lengthen (never shorten) the ACK,
in the AWGN column (the data-aided reading already carries the fade loss), with the 200 ms floor read
on the channel scale. The A/B logs of 2026-11-27 show MC-DPSK readings of -4..-1 dB keying 25-50 ms
ACKs and 0-1 dB keying up to 200 ms.

### BUG-MCDPSK-CONTROL-WAITS-DATA-SPAN (FIXED 2026-11-27) — P2: a robust control frame was decoded 3.5 s after it ended
The connected MC-DPSK first slice was the longest compact data frame (4 codewords at DBPSK, 340992
samples) while a control frame is one codeword (175104 at 16-FSK-F): every robust TURN_REQUEST and
TURNOVER cost 3.5 s, the round trip 17.2 s instead of 10.1 s. Fix: a control-frame stage first
(CHANGELOG 2026-11-27). BUG-MCDPSK-FIRST-FRAME-LOOKAHEAD-LATENCY (data frames) stays open.

### BUG-TURN-REQUEST-OFDM-AT-FLOOR (FIXED 2026-11-27, link-control rule R7) — P2: at the OFDM floor every turn waited a full retry interval for an OFDM TURN_REQUEST that was not answered
TNC pingpong at ITU Good 8 dB: 4 of 42 first OFDM TURN_REQUESTs answered; the one-codeword OFDM control
frames ride ~0-3 dB in-band on a peak-limited TX and either leg is lost about half the time; each loss
cost the 15.8-24.8 s retry interval before R3's MC-DPSK retry (17.5 s round trip). Fix: R7 sends the
first request on MC-DPSK when this session's measured answer rate and round trips say it gets the turn
sooner (CHANGELOG 2026-11-27). Rejected alternative: R3 silence counted from the last decoded frame
(slower, 3147 vs 2899 s). Residual: OFDM control frames at the floor are still weak in both directions
(a TURNOVER answering an OFDM request rides OFDM by R1).

### BUG-DROP6-MFSK-UNHEARD (FIXED 2026-11-27) — P2: on the Good 20 -> 6 dB drop the sender keyed its resend over a 6.8 s tone ACK and the link died
GUI ITU Good `--snr-profile 0:20,35:20,37:6`, seed 65: BRAVO delivered a failed 4-frame group 3.9 s
after its end and keyed a 200 ms-symbol tone ACK (6.8 s) that ran past ALPHA's 15.7 s RTO; ALPHA keyed
its resend over it (carrier sense cannot see a ~1 dB ACK), and every later round repeated the overlap
until the link was declared lost at 236 s. The measured ACK-length cap (`toneAckSymbolMsCapSinceAnchor`)
read no cap: a structure-acquired group stamps no anchor, so the last stamp was older than the RTO.
Fixed: `finalizeBurstGroup` stamps the delivered group's anchor from its geometry
(`noteDeliveredGroupAnchorAbs`; never later than the true anchor, at most one anchor early), replacing
stamps inside the group. CTest `BurstStructureMemberAnchor` (anchor bounds). GUI A/B 7 cases x seeds
61-67: 49/49 both arms, drop6 1786 -> 1461 s. See CHANGELOG 2026-11-27.

### BUG-HINT-REPLAYS-DECODED-BURST (FIXED 2026-11-27) — P2: a late dual-listen chirp hint decoded a delivered group a second time
The OFDM decoder dropped a hint only behind its search floor, which the burst path never advances;
a structure-acquired group whose chirp the MC-DPSK listener reported after delivery was delivered
again (two ACKs, the outcome counted twice; TNC: the sender's next group lost). Fixed: the delivered
group's air span (`delivered_group_lo_abs_/hi_abs_`, `finalizeBurstGroup`) drops a hint inside it.
CTest `BurstStructureMemberAnchor`. See CHANGELOG 2026-11-27.

### BUG-FRAME-WAIT-WALL-CLOCK (FIXED 2026-11-27) — P2: frame waits timed out on slow audio
The post-sync frame wait and the MC-DPSK burst continuation timed out on wall time since the wait
began, so a feed behind real time (decode backlog, ASAN CI) dropped frames that were only late
(StreamingMCDPSK `turn_end=0` on the Sanitizer job). Fixed: wall time since the feed last advanced,
plus an audio-time bound. CTest `StreamingMCDPSK` (feed 5x behind real time).


### BUG-LATENT-CRATER-ONE-RUNG, one rung per crater (FIXED 2026-11-26)
- A 0/M crater moves the latent posterior about one rung; after a sudden drop the receiver held a
  rung its EVM window measured at P ~0.3 (GUI Good 20 -> 6 dB, seed 63: seven QPSK R1/2 groups at
  0-1/4). Fix: hold must pay (`EvmRateSelector::demoteIfLowerPays`) - the window demotes when a lower
  rung is predicted to deliver more. GUI 70/70 PASS, drop -6 %, other cells within noise. CHANGELOG.

### BUG-LATENT-CRATER-ONE-RUNG, silent singleton (FIXED 2026-11-26)

GUI ITU Good drop 20 -> 5 dB (seed 45, g12): the first post-drop group cratered 0/4 at 8PSK R2/3 with a
decision-directed EVM of 6.5 dB, and the latent controller's posterior moved only to mean 15.6 dB
(x_p25 14.0), commanding QPSK R2/3 - still far above the channel. A 0/M crater says "x below this
rung's theta" but the likelihood is flat far below it, so x walks down one rung per crater; after that
the sender's rounds were single frames at QPSK R2/3 that never decoded, a single frame carries no
descriptor (no DESC-SWITCH), RTO resends keep the rung by design ("timeouts are no evidence against
the rung"), and the receiver had no frame to answer - six silent rounds until the follow's 60 s
patience fell back to MC-DPSK. Directions (rate control - needs the rig A/B, not the seeded sim): feed
the failed group's EVM reading into the latent posterior as a likelihood (the EVM decode thresholds
are per-rung and class-independent, docs/EVM_RATE_SELECTION_2026_11_08.md), and/or let a singleton
carry a descriptor so its rung can change. (Part of what the seed-45 rounds looked like - the
group whose era-head frame failed while the rest decoded drew no ACK at all - was
BUG-ERA-HEAD-LOST-SILENCE, fixed 2026-11-12; the single-frame rounds that follow remain.) A related
gap on the receiver: a failed single frame is
answered only by the anchored-burst backstop, 14.6 s after its anchor (the longest physical turn,
because a failed chirp-anchored codeword may be a group resend's descriptor), which is always later
than a singleton's resend (~8.7 s) and so is withheld (BUG-BACKSTOP-RACES-RTO) - the receiver says
nothing while the sender repeats a frame it cannot decode.
- **Fix 2026-11-26:** after a retransmission timeout with the peer unheard, a wide-OFDM one-frame
  round above QPSK R1/4 carries the addressed-away pad and a descriptor
  (`Connection::appendSilentSingletonDescriptorPad`). GUI ITU Good, seeds 61-67: 20 -> 6 dB drop
  2438 -> 1769 s, 8 dB 866 -> 813 s; main's 7-8-round silent chains (4/14 runs) gone; high speed
  unchanged. CHANGELOG 2026-11-26.

### Tone-ACK length on fading, 2026-11-26 (TNC short, ITU Good 8/15 dB, seeds 501-524; CHANGELOG 2026-11-26)

### BUG-ACK-STAIRCASE-UNMEASURED-FADING (FIXED 2026-11-26) — was P3
- An MC-DPSK frame (no fading measurement) entered the staircase's fading median as 0.0 = AWGN; after
  an MC-DPSK spell the first OFDM group's ACK went out on the AWGN column (seed 506: 25 ms at 1.1 dB,
  fading 0.385, lost). Unmeasured = NaN, skipped (`tone_ack_staircase.hpp` `fading_idx_`). The
  first fix alone (2026-11-26 morning) was rejected (15 dB 1.10x); it shipped with the two below.
  CTest ToneAckStaircase (seed 506 case).

### BUG-ACK-OUTLIVES-RESEND (FIXED 2026-11-26) — was P2
- The ACK cap of BUG-RTO-SHORTER-THAN-PEER-ACK assumed a fixed 1.4 s decode margin; a receiver
  decoding 3.7 s behind live audio (seed 502) keyed a 6.8 s ACK that ended after the sender's 17.0 s
  resend: the sender's re-armed monitor dropped it ("precedes the arm"). 200 ms ACKs at 8 dB lost
  11/24 with longer fading ACKs. The frontend re-caps from the measured audio time since the group's
  start (`toneAckSymbolMsCapSinceAnchor`, `toneAckPeerRtoMs`; group-sized wideband OFDM ACKs only, the
  anchor is stale elsewhere - see "Anchor age ignores light-LTS singletons"). CTest ConnectionPolicy.

### BUG-FOLLOW-SPELL-WINDOW-UNBOUNDED (FIXED 2026-11-26) — was P2 on long MC-DPSK spells
- The MC-DPSK spell's small-window period after a down-crossing (`followFallbackSmallWindowMs`) was
  unbounded (5-25 min); a link at MC-DPSK level ran one-frame rounds for all of it (seed 511: 52 B per
  DQPSK round). Bounded by `kFollowPatienceMs` (`connection.cpp` `applyWaveformCrossing`). Without it
  the two ACK fixes ran 1.13x at 8 dB (t 3.0); with it 1.01x (t 0.2) vs 3f4b82e9, 15 dB 0.98x
  (those TNC arms included the 12 ms edge change, since reverted).

### TNC + short-message polish, 2026-11-23 (found by `tools/tnc_scenario.py`: two real `ultra_tnc` stations over OTASim, driven like a messaging client)

### BUG-SINGLE-FRAME-MESSAGE-UNMARKED (FIXED 2026-11-23) — was P1 for every short message (GUI and TNC)
- A payload that fits one frame went from the ARQ straight to the transmitter without the CRC-protected
  PHYSICAL_BURST_END marker (BUG-OFDM-SINGLETON-UNMARKED marked the resend paths only). The receiver
  could not prove the turn was over, held its ACK to the ~11 s air ceiling past the sender's 8.75 s ACK
  window, and the message was resent: the host's BUFFER 0 came ~14 s after a 1-byte write delivered in
  4.8 s. `Connection::startPayloadNow` marks its single-frame submission (`single_frame_payload_submit_`).
  CTest ConnectionAdaptive `test_single_frame_message_carries_turn_end_marker` (fails without the fix).

### BUG-BINARY-FRAGMENT-OVERSIZE (FIXED 2026-11-23) — was P0 for TNC blocks over one frame
- A binary payload (every TNC data-port block) travels as DATA_START/DATA_CONT/DATA_END frames, which keep
  the v2 layout; only a plain DATA frame rides the compact layout. The fragmenter cut it to the compact
  capacity (312 B at QPSK R1/2 vs 301 B v2), the encoder truncated every fragment ("exceed the v2 layout -
  truncated"), and no block between one frame and the 4 KB file threshold ever arrived (900 B: 0 bytes in
  240 s, then a rate collapse to R1/4). Binary blocks now ride plain DATA frames (MORE_FRAG/FINAL) behind
  their BINARY_OBJECT identity, so they use the compact frame and its capacity like messages (also 56 vs
  37 bytes a frame on a 3-codeword MC-DPSK rung). CTest WaveformFollow
  `test_binary_fragments_fit_the_v2_frame` (production defaults: every fragment a DATA frame the compact
  encoder accepts).

### BUG-TURN-YIELD-DEADLOCK (FIXED 2026-11-23) — was P1 for any non-B2F use
- The interactive initiator yields its first DATA turn ("the B2F responder speaks first") and then waited
  for the peer's DATA before it would ask for the turn back. A peer with nothing to say never sent any:
  a TNC block written ~1 s after CONNECTED waited forever (0/400 B in 240 s). The yield now asks for the
  turn after one TURN_REQUEST round trip with no peer DATA (`yielded_turn_wait_ms_`).

### BUG-TURN-REQUEST-RETRANSMIT-RACE (FIXED 2026-11-23) — was P1 for interactive turn changes
- The TURN_REQUEST retransmit (3.8 s) was shorter than the token round trip (two full-anchor control
  frames, 1.41 s each, plus the search latency): the duplicate request keyed just as TURNOVER arrived, the
  peer re-asserted TURNOVER over the first DATA frame, missed it, and every direction change cost an
  8.4 s resend (15-19 s per turn). On MC-DPSK the same race ran in lock step (a 2.3 s token found ~6 s
  after it ends against a 10 s retransmit): the turn never changed (TNC ping-pong, AWGN 0 dB, 400 s).
  `turnRequestRetransmitMs()` now covers the round trip: two full-anchor tokens plus two search windows,
  and at least the ARQ's one-frame timeout for the waveform.

### BUG-IRS-NEVER-NOTICES-LOST-PEER (FIXED 2026-11-23) — was P1 (TNC host stuck CONNECTED)
- A receiver owed more of a transfer by a peer it no longer heard (the sender ABORTed, or vanished) had
  no exit: 230 s of silence, still CONNECTED. It now declares the link lost after the sender's whole retry
  budget ((max_retries + 1) x the full-window RTO, `peerSilentLinkLostMs`); an idle session is left to the
  hosts. CTest ConnectionAdaptive `test_receiver_declares_lost_peer_only_past_the_retry_budget`.

### BUG-SECOND-SESSION-CONNECT-GEOMETRY (FIXED 2026-11-23) — was P0 for a second session on one engine
- After an OFDM session the decoder slot that ran OFDM becomes the idle MC-DPSK primary on its own default
  constellation (DQPSK); the fixed CONNECT wait sized the frame at 90 symbols instead of the handshake's
  171 (DBPSK R1/4) and never decoded the next caller. Only a connected decoder switched to the handshake
  profile; now every one does. The TNCSession integration case that failed this way since 2026-05
  ("session 2 did not connect") was this bug.

### BUG-DECODER-RESET-MID-DECODE (FIXED 2026-11-23) — was P0 (crash)
- `StreamingDecoder::reset()` reset the waveform in place from the protocol/host thread while the decode
  thread could be inside it: ultra_tnc SIGBUS in `MultiCarrierDPSKDemodulator::processGotChirp`
  (memmove) when a disconnect met an MC-DPSK first-frame retry. Off the decode thread the reset is now
  applied by the decode thread at the top of its next iteration.

### BUG-TNC-ANSWERS-WHILE-NOT-LISTENING (FIXED 2026-11-23) — was P1 (keys the transmitter unasked)
- The engine defaults to auto-accept and answering PINGs; a TNC starts not listening. A TNC whose host
  never said LISTEN ON answered every PING (keying the radio) and could accept a CONNECT its host was never
  told about; a caller of a non-listening station saw a PONG and spent 210 s on 10 CONNECTs. LISTEN OFF
  (the default) now neither accepts nor answers probes (`Connection::setAnswerProbes`); the GUI unchanged.

### BUG-TNC-LISTEN-LOST-AFTER-SESSION (FIXED 2026-11-23) — was P1 for a TNC that takes calls
- After a session the TNC returned to READY while the modem still accepted calls: the second inbound
  session never reached the host. MYCALL did the same. A standing LISTEN ON now persists (`listen_enabled_`).

### BUG-TNC-ABORT-NO-DISCONNECTED (FIXED 2026-11-23) — was P2
- ABORT (and DISCONNECT during call setup) set the session READY before the modem's link-down arrived, so
  the host never got DISCONNECTED and its last BUFFER level stayed non-zero. `TNCSession::endSessionForHost`.

### BUG-BINARY-LOST-ON-GEOMETRY-CHANGE (FIXED 2026-11-23) — was P0 (silent TNC data loss)
- A binary block in flight across a geometry change (waveform follow, forced demote, rate change that
  re-cuts the ARQ) was abandoned - text messages were re-gridded by object id, binary blocks "failed
  explicitly" to a TNC layer that never listened - and the TNC host was told BUFFER 0. TNC, AWGN 10 dB
  after a cancelled call: a 30-byte block lost, sender BUFFER 0, receiver never got it. Binary blocks
  now carry the text object's identity (`PayloadType::BINARY_OBJECT` {0x05, id}), are re-gridded the
  same way and de-duplicated at the receiver; a bare block from an older sender is still delivered.
  WIRE CHANGE for TNC binary traffic (a 0.6.4.x receiver hands the 2-byte prefix to its host). CTest
  ConnectionAdaptive `test_midwindow_binary_geometry_change_regrids_block`.

### BUG-SIMULTANEOUS-CALL-LOCKSTEP (FIXED 2026-11-23) — was P1 (two stations calling each other)
- Two TNCs that called each other at the same moment never connected, three ways: (1) identical PING
  retry timers kept both PINGs on the air together, so on half-duplex radios neither heard the other
  (both "No response after 5 PINGs"); (2) once one heard the other, each cancelled its own call for the
  peer's CONNECT, but a TNC turns acceptance off while it calls, so nobody accepted it; (3) once
  connected, both hosts claimed to be the caller. PING retries now wait a random extra 0..timeout/2
  (`pingRetryJitterMs`, per-station seed), a CONNECT from the station being called is accepted whatever
  the listen state, and the TNC reports the protocol's own role (`ProtocolEngine::connectedAsInitiator`).
  `tools/tnc_scenario.py --scenario simultaneous`: 5/5 seeds connect (54-102 s), one session, both hosts
  agree. (The OTASim scenario test `two_endpoint_simultaneous_probe` that covered this case ran on the
  scripted runner deleted 2026-05-30 and had not run since.)

### BUG-MCDPSK-REBUILD-DROPS-MODULATION (FIXED 2026-11-23) — was P1 on fading (session stuck)
- Rebuilding the MC-DPSK waveform (a carrier/symbol config change, a mode switch, a narrowband/wideband
  control switch) created it at the config's bits-per-symbol and dropped the session's constellation,
  in `StreamingEncoder` and in `StreamingDecoder`. The waveform follow's crossing back to MC-DPSK applies
  the data mode (16-FSK-F) and THEN the session profile's config (DQPSK bits): the sender sent DQPSK
  frames labelled 16-FSK-F - 129280 samples where the same 71-byte frame was 316672 earlier in the
  session - about 11 dB weaker than the receiver needed. TNC marathon, ITU Good 10 dB seed 43, session 3:
  11 resends found at 20+ dB sync, none decoded, the session stuck until the line dropped. Every rebuild
  now configures the session constellation (`isMcDpskModulation`, types.hpp). CTest StreamingMCDPSK
  `runRebuildKeepsModulation` (fails without the fix: 129280 vs 316672 samples).

### BUG-TNC-UNDOES-WAVEFORM-CROSSING (FIXED 2026-11-23) — was P0 for TNC sessions on fading
- `ultra_tnc` kept its own copy of the session waveform from connect time (`tx_waveform_mode_`) and
  re-applied it in its data-mode callback. The protocol's waveform follow switches the modem itself, so
  after a crossing OFDM -> MC-DPSK the callback that follows put the modem back on OFDM 5 ms later: every
  resend went out as an OFDM frame labelled 16-FSK, which nothing decodes. A TNC session that started on
  OFDM could never fall back to MC-DPSK - exactly when a fading path needs it (tnc_scenario `reconnect`,
  ITU Good 8 dB seed 44: a 50-byte message never arrived). The same callback built a fresh default
  MC-DPSK config with 16-FSK at 2 bits per symbol (the trigger of BUG-MCDPSK-REBUILD-DROPS-MODULATION).
  It now does exactly what the GUI's does (app.cpp): `setMCDPSKProfile` with the right bits, and the data
  mode only - never the waveform.

### BUG-MFSK-LOOKAHEAD-CUT-BY-CONNECT-WAIT (FIXED 2026-11-23) — was P1 on fading
- A connected MC-DPSK receiver whose first frame failed at the DPSK rungs waits for a 16-FSK frame's span
  (`mc_mfsk_lookahead_pending_`). When the same frame had first been taken for a fixed CONNECT
  (`pending_total_cw_ = 2`), that pending count sized the next window (175104 samples) and cut the
  564480-sample 16-FSK frame short again, on every resend (same marathon: 9 more resends lost after the
  sender dropped to 16-FSK). A pending lookahead now sizes the window to at least the 16-FSK span, at the
  decode and at the readiness check alike; the flag is cleared on reset.

### BUG-FILE-CHUNK-CROSSES-TRANSFERS (FIXED 2026-11-23) — was P0 (silent data loss, TNC bulk + GUI files)
- FILE_DATA carried an offset but no transfer identity. Two ARQ paths deliver late FILE frames to the
  file layer on purpose (an era change's salvage, a resend arriving below the window), trusting offsets to
  make duplicates harmless - true within one file, not across files. TNC marathon, ITU Good 10 dB seed 43:
  a rate change re-sent a finished 905-byte unit, the late copies arrived after it completed, were staged
  as the NEXT unit's first bytes and merged into it; the 4097-byte unit failed its CRC and was dropped,
  while the sender's host had BUFFER 0 (its ARQ had every frame acknowledged). The top byte of FILE_DATA's
  offset and of FILE_START's / FILE_BLOCK's size now names the transfer (1..255; 0 = an older sender; a
  transfer is at most 16 MiB). The receiver remembers the last 8 finished identities of the session and
  drops their late frames: no stale staging, no receive opened by a late FILE_START (which would also have
  held off every later transfer), no FILE_BLOCK delivered twice. WIRE CHANGE for file transfers. CTest
  FileTransferController `test_late_frames_of_a_finished_transfer_never_reach_the_next`.

### BUG-TNC-STAGED-UNIT-DELETED-EARLY (FIXED 2026-11-23) — was P0 (silent data loss, TNC bulk)
- A TNC bulk unit is staged as a temp file the modem reads when its transfer STARTS. `TNCSession`
  deleted the previous unit's file at the next flush, assuming its transfer had started; a unit queued
  behind the peer's DATA turn had not. TNC marathon ITU Good 10 dB seed 43: a 5000-byte write flushed as
  4096 + 904 bytes, the 4096-byte unit's file was gone when the turn came ("Queued file transfer failed
  to start"), the host's BUFFER fell as if it was delivered and the peer's host got 904 bytes. The last 4
  staged units stay on disk (the modem holds one in flight and one queued) and all are removed at the
  session's end. CTest TNCSession "a staged bulk unit stays on disk until its transfer can start".

### BUG-TNC-TEMP-NAME-COLLISION (FIXED 2026-11-24) — was P0 (silent corruption, same-callsign TNCs)
- Staged units were named `ultra_tnc_tx_<CALL>_<n>.bin` in the shared temp directory. Two TNC
  instances with the same callsign on one machine (two ports, a restart overlapping the old process,
  parallel test runs - including CTest's TncScenario* under `ctest -j`) deleted or overwrote each
  other's units; a unit rewritten before `startSend` read it goes out with the other instance's bytes
  and a CRC that matches them. Found as "Queued file transfer failed to start" in parallel tnc_scenario
  runs (six runs, all ALPHA/BRAVO; the 2026-11-23 seed-43 marathon loss, run beside a second marathon,
  was most likely this too). Names now carry a random per-session token.

### BUG-TNC-SEND-FAILURE-SILENT (FIXED 2026-11-23) — was P1 (silent data loss)
- No part of the TNC listened for a failed send: a staged unit that failed (above), or a block the ARQ
  abandoned (terminal failure with move-epoch keeps the session up), simply left a hole in the byte
  stream while BUFFER fell. The bridge now watches the file-sent and message-status callbacks and ends
  the session on a failure (from tick; the callbacks run under the engine lock): both hosts get
  DISCONNECTED and retry. CTest TNCBridge "outbound data the modem gave up on ends the session".

### BUG-TNC-FAILED-BLOCK-SILENT (FIXED 2026-11-23) — was P1 (silent data loss)
- A TNC unit that failed its CRC at the receiver was dropped without a word: the receiving host got a gap
  in its byte stream, the sending host had BUFFER 0. The receiving TNC now ends the session (from its tick;
  the file callback runs under the engine lock), so both hosts get DISCONNECTED and retry.

### BUG-TNC-PEER-DISCONNECTED-LATE (FIXED 2026-11-23) — was P2
- The station receiving DISCONNECT told its host only at the end of its 23.6 s re-ACK grace, ~26 s after
  the peer's host. `Connection` now reports the peer's close when it arrives (`PeerClosedCallback`); the
  TNC reports DISCONNECTED then and the grace runs on in the background. A host CONNECT inside the grace
  ends it and dials at once; a DISCONNECT or ABORT ends it quietly. CTest TNCBridge (3 cases),
  ConnectionAdaptive `test_peer_closed_reported_at_grace_start`.

### BUG-DISCONNECT-TIMING-NON-OFDM (FIXED 2026-11-24) — was P1 (every MC-DPSK close)
- Outside wideband OFDM the close ran on fixed constants: DISCONNECT retry 5 s, responder grace 5 s,
  ACK repeat 2 s - whatever the control frame's airtime. An MC-DPSK control frame is 2.3-4.9 s on the
  air ("retry armed at 5000ms (control_keydown=5048ms)"): every retry keyed over the peer's ACK. Across
  the 2026-11-23 TNC runs 18 of 18 non-OFDM closes needed a retry and most timed out unacknowledged. All
  three now derive from the control key-down (retry >= the request + the peer's ACK + two search windows,
  `turnRequestRetransmitMs`; grace covers the retries; ACK copies never queue behind an airing ACK), and
  the close's hard timeout stretches to keep three complete retries. Wideband OFDM keeps its measured
  policy (F=1616/R=8000/N=2). The legacy literal pins in ConnectionAdaptive are replaced by these
  physical invariants (narrowband and MC-DPSK).

### BUG-CONNECTED-OFDM-IGNORES-CHIRP (FIXED 2026-11-24) — was P1 (control frames on fading)
- Under ULTRA_FAST a connected OFDM receiver's group search runs only the frame-structure detector
  (a false-lock budget of one per hour), never the chirp detector - yet DISCONNECT, TURN_REQUEST,
  TURNOVER and RTO resends carry a full dual chirp. On ITU Good 8-10 dB 12 % of first DISCONNECTs went
  unanswered (none on AWGN), and once all three: the peer's host never learned the session ended (TNC
  marathon Good 10 dB seed 43) while the dual-listen MC-DPSK listener locked their chirps at 21 dB. The
  listener's connected chirp lock is now a hint (`setChirpLockCallback` ->
  `StreamingDecoder::noteExternalChirpAnchor`, sample age across the two slots' clocks): the OFDM
  primary runs its own chirp+LTS detector once on the window around it (the chirp-mode search, at a
  position a chirp detector proved; no search cursor moves; a hint into decoded audio is dropped).
  Since the later 2026-11-24 change the hint goes from either decoder's connected MC-DPSK chirp lock to
  the other decoder, which uses it only while its own mode is wide OFDM: after a receiver-commanded
  down-crossing the OFDM decoder is the LISTENER, and the sender's next OFDM group (TNC
  bulk_then_short, AWGN 3 dB seed 102: the MC-DPSK primary locked the chirp, the OFDM listener never
  searched it) arrived there.

### BUG-LATENT-RATE-CLIMB-NO-BACKOFF (FIXED 2026-11-24) — was P2 (AWGN 3 dB transfers out of time)
- At a true AWGN 3 dB (peak-limited TX) QPSK R1/4 and R1/2 frames read the SAME EVM (~4.85 dB); R1/4
  decoded every frame, R1/2 none. The effective-SNR selector's outer loop was ONE common-mode margin,
  moved by whichever rung was in use: R1/4's clean groups drove it to -1.1 dB (R1/2 then predicted at
  0.85 and the climb went ahead), R1/2's failures drove it to +0.6 (vetoed back down) - 10-12 R1/4 <->
  R1/2 flaps per 6 KB transfer, each aborting the frames in flight; 4 of 10 TNC sweep-7 seeds ran out
  of time. Two rungs with opposite table errors cannot share one margin. The selector now keeps a
  margin per rung, moved only by that rung's own groups; a rung without groups uses the mean of the
  observed ones (the old common-mode estimate). And a latent climb the window predicts to deliver less
  than the incumbent is held (`Connection::evmPredictedGoodput`, CLIMB mode). CTest EvmRateSelector
  `test_rung_margins_do_not_cancel`. GUI A/B (3 seeds, 4 KB, CFO 7.3 Hz, hardware TX, vs 8902cead):
  AWGN 3 dB 238 -> 199 s, ITU Good 8 dB 114 -> 103 s, AWGN 6/10/20 and Good 20 identical, 0/36 fail.
- Not the fix, and reverted: re-measuring the QPSK turbo EVM thresholds with measure_ack_fer
  --frame-log. A failed turbo frame reports no EVM, so "decoded frames' EVM at the 50 %-FER SNR" reads
  high (it sees only the lucky frames); those numbers (R1/4 4.9, R1/2 5.4) are biased and were not
  kept. The QPSK turbo thresholds remain derived (LDPC minus the measured turbo gain) - an open
  measurement, made with a method that counts failed frames' EVM.

### BUG-SIMULTANEOUS-PING-LOCKSTEP (FIXED 2026-11-24) — was P2 (two stations calling never connect)
- Two stations that call each other at the same moment PING at the same moment; on half-duplex radios
  neither hears the other. The first retry carried no jitter (both at the same timeout) and later
  retries ignored carrier sense, so with 1.4 s PINGs in a ~10 s jitter span each round collided with
  ~27 % probability: TNC simultaneous, ITU Moderate 16 dB seed 313 (sweep 8) collided on all five
  rounds (offsets 0.02-1.1 s) and both gave up. A PING retry now waits while the channel is busy or
  the station is keyed, without spending a retry, bounded by one PING timeout (a channel that never
  reads quiet is keyed over); the deferring station hears the other's PING - the same chirp as a
  PONG - and proceeds to CONNECT. The first retry is jittered too. CTest ConnectionAdaptive
  `test_ping_retry_listens_before_talking`.

### BUG-MCDPSK-CLOSE-STUCK-ON-UNPROVEN-RUNG (FIXED 2026-11-24) — was P1 (peer never told)
- An MC-DPSK close went out at the closing station's own MC-DPSK TX rung, which the link may never
  have carried for it (it had been the receiver): TNC bulk_then_short, AWGN 3 dB seed 306 (sweep 7):
  all data delivered, then four DISCONNECT copies at DQPSK, the peer read -5 dB and decoded none while
  16-FSK-F had carried its own data. An unanswered MC-DPSK close now steps one rung down per retry,
  the rule an unanswered data burst already follows, and the retry interval is recomputed for the
  rung the copy rides. CTest WaveformFollow `test_mcdpsk_close_retries_step_down`.

### BUG-MCDPSK-CONTROL-REPLY-RUNG (FIXED 2026-11-25) — was P2 (close timed out)
- In an MC-DPSK session a control reply rode the replying station's own TX rung, and an LDPC R1/4
  control codeword sits ~1 dB above the turbo data frame of the same rung: TNC short, AWGN 3 dB seed
  407 (sweep 12) - ALPHA's DISCONNECT arrived on 16-FSK-F, BRAVO answered at its data rung DQPSK and
  ALPHA decoded none of three copies. Each delivered MC-DPSK frame now carries the rung it decoded at
  (`DecodeResult::decoded_mcdpsk_mod`, reported with the arrival waveform), and link-control rule R6
  sends a DISCONNECT ack or TURNOVER at the more robust of the station's own rung and the request's
  (`planControlTx`). CTest LinkControlPlan `rule6_mcdpsk_reply_at_request_rung`; the seed-407 case
  re-runs PASS with R6 firing on all three ACK copies.

### BUG-TONE-ACK-BEFORE-ARM (FIXED 2026-11-24) — was P0 (silent data loss)
- The armed tone-ACK monitor's scan window reaches back into audio buffered BEFORE arm() (it needs a
  whole burst span), and a CRC-valid noise decode there - normalized peak 0.055, min confidence 0.000,
  2 of 4 Hamming blocks corrected - passed the floor and the protocol predicate as an ACK of the burst
  just sent. The sender retired the message, the TNC told its host BUFFER 0 (delivered), the peer
  never received it, and its random rung field commanded 16QAM R2/3 at -4 dB (TNC cancel, ITU Good
  8 dB seed 304, sweep 7: "ACK" at stream 72136, armed at 85440). The floor's false-ACK budget
  (tone_ack_false_alarm.hpp, 1e-5 per armed hour) assumes only answers to the armed burst are
  considered; pre-arm audio is outside it. A detection that starts before the window's first arm is
  now dropped (`ToneBurstAckMonitor`, `armed_at_stream_` kept from the first arm, not moved by a
  re-arm while armed). CTest ToneBurstAckMonitor `test_armed_monitor_ignores_bursts_before_the_arm`
  (fails with the check disabled). Sweep 7 (pre-fix binary): 3 of 1522 accepted tone ACKs had min
  confidence 0.000; all 3 started before their arm (Good 8 dB s304, Good 8 dB s306, AWGN 3 dB s307),
  each retired a frame the peer never got and commanded 16QAM/32QAM R2/3 at 0-2 dB. Open defence in
  depth: a rung command far above the sender's own measured SNR is obeyed unchecked.

### BUG-CLOSE-DURING-UNCONFIRMED-UPCROSS (FIXED 2026-11-24) — was P1 (peer never told the session ended)
- A TNC host closes as soon as its data is acknowledged, and that ACK often carries the receiver's
  up-crossing command: the DISCONNECT left 3-13 ms after the sender crossed to OFDM, while the peer's
  PRIMARY decoder was still MC-DPSK. The OFDM copies reached only the peer's listener (hint path,
  BUG-CHIRP-HINT-UNVERIFIED) and their shared chirp sent its MC-DPSK primary into long failed decodes
  (a 16-FSK lookahead window of 506880 samples) that swallowed the robust last copy (training SNR -17
  dB). Sweep 6 (peak-limited TX, all other fixes): 5 of 70 runs - AWGN 3 dB reconnect, ITU Good 8 dB
  abort/cancel/reconnect. A close that starts during this end's unconfirmed up-crossing now returns to
  MC-DPSK at the constellation the session left (`Connection::disconnect`, applyWaveformCrossing +
  applyMcDpskTxModulation), so every copy, the retry timing and the ACK use the waveform both decode.
  The three seed-301 failures re-ran PASS with the revert firing once each. Robust control copies also
  target the peer's MC-DPSK decoder (`Connection::robustControlModulation`). CTest WaveformFollow
  `test_robust_control_targets_the_peer_mcdpsk_decoder`.

### BUG-TNC-SIM-IGNORES-TX-MODEL (FIXED 2026-11-24) — was P1 (test fidelity)
- `tools/tnc_scenario.py --tx-model hardware` (its default) sets ULTRA_SIM_PAPR_PENALTY=1, which only the
  GUI read: `ultra_tnc --sim-audio` scaled every burst to the same AVERAGE level and assumed a 0 dB PAPR
  offset, so every TNC sweep ran the old sim TX model, not a peak-limited transmitter (a true AWGN 3 dB
  link then read ~1 dB on DQPSK and never crossed to OFDM). The TNC sim TX now peak-normalizes at
  `tx_drive` under the flag, exactly as the GUI and the TNC's own hardware path, and uses the measured
  PAPR prior. TNC results before 2026-11-24 (all sweeps through sweep5) are average-level.

### BUG-REPLY-ON-WRONG-WAVEFORM (FIXED 2026-11-24) — was P1 (stalled turns, unclosed sessions)
- A control frame from the other waveform does not move the session (a late repeat must not), and a
  connected OFDM decoder also decodes MC-DPSK control frames itself, so a reply went out on the session
  waveform: BRAVO answered ALPHA's MC-DPSK DISCONNECT with an OFDM ack ALPHA never heard (ITU Good 15 dB
  reconnect, seed 204: ALPHA retried past the host's patience); ALPHA answered BRAVO's robust MC-DPSK
  TURN_REQUEST with an OFDM TURNOVER BRAVO never heard (AWGN 3 dB). Each delivered frame now carries
  `decoded_mcdpsk` (StreamingDecoder::decodeMCDPSKFrame), the engine reports it before delivery
  (`setRxFrameWaveformCallback` -> `ProtocolEngine::noteRxFrameMcDpsk`), and in an OFDM session the
  DISCONNECT ack (and its repeats) and every TURNOVER answering a request that arrived on MC-DPSK ride
  MC-DPSK once (`Connection::answerOnArrivalWaveform`). CTest WaveformFollow
  `test_control_reply_rides_the_arrival_waveform`.

### BUG-TURN-CONTROL-LOST-AT-OFDM-FLOOR (FIXED 2026-11-24) — was P2
- On a link at the wide-OFDM entry floor (AWGN 3 dB, peak-limited TX) the turn exchange ran on OFDM
  control frames at their own edge: 13 TURN_REQUESTs unheard over 200 s. A TURN_REQUEST retry now rides
  MC-DPSK when the peer has been silent for a whole retry interval: a peer holding the turn on a working
  link is sending and is heard, so a healthy transfer is never pulled down (Good 15 dB: 0 robust retries
  in 4 runs); silence means a link OFDM no longer carries, or an idle peer. With the reply rule above,
  AWGN 3 dB seed 202 bulk_then_short and pingpong went FAIL -> PASS. CTest WaveformFollow
  `test_turn_request_retry_rides_robust_waveform_only_into_silence`.

### BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP (FIXED 2026-11-24) — was P1 (message lost, session closed)
- A message in flight is re-gridded at every data-geometry change, at most twice
  (`kMaxMessageGeometryRegridAttempts`); the third waveform-follow crossing abandoned it (TNC pingpong,
  ITU Good 8 dB seed 205: 180 B lost on a delivering link, and the TNC's send-failure close then ended
  the session). A crossing or rung the receiver commanded rests on its evidence that the new geometry
  carries - the protocol's decision, not a failed delivery - so it no longer spends the allowance;
  failure-driven changes still do. CTest WaveformFollow
  `test_message_survives_receiver_commanded_crossings` (fails with the fix disabled).

- Second half (2026-11-24 night): a rung the receiver commands through MODE_CHANGE is applied when
  the MODE_CHANGE ACK arrives, outside the command's scope, so it still spent the allowance (TNC short,
  ITU Good 15 dB seed 412, sweep 14: the third commanded change abandoned a 900-byte message and the
  TNC closed the session on the send failure). `requestModeChange` now records the provenance
  (`pending_mode_change_receiver_commanded_`) and `commitPendingModeChange` applies the change under it.
  CTest WaveformFollow `test_message_survives_commanded_mode_changes` (fails with the fix disabled).

### BUG-RTO-SHORTER-THAN-PEER-ACK (FIXED 2026-11-24) — was P2 (lost ACKs on low-SNR rounds)
- The receiver keys a tone ACK of 0.4-6.8 s by its own SNR; the sender resends when its round timeout
  expires and, half-duplex, hears none of an ACK still on the air (TNC pingpong AWGN 3 dB seed 102:
  6.8 s ACKs against an 8.35 s deadline from a 2.4 s frame - every ACK met the resend). Lengthening the
  sender's deadline by the peer's last ACK length LOST on the GUI gate (Good 10 dB, 8 KB, 3 paired seeds)
  and was removed. Fixed on the receiver's side: both ends build the same timing table, so before each
  tone ACK the connection publishes the longest symbol duration whose 34-symbol ACK ends inside the
  slot the sender left (its committed timeout for the group's frame count - the unified-burst timeout
  on wide OFDM, the ARQ table elsewhere - minus the burst's airtime and the decode margin the timeout
  budgets; `Connection::publishToneAckAirtimeCap`), and the GUI/TNC frontends cap the staircase pick to
  the longest rung that fits (`tone_burst_ack::capSymbolMsToRung`; never lengthened). CTest
  ConnectionAdaptive `test_tone_ack_capped_to_sender_deadline`.

- Third half (2026-11-25): the frame count the cap uses is the frames THIS ACK answers - the group
  size when one arrived since the previous ACK, else the DATA frames delivered since then (a resend
  delivered frame by frame never reaches the group callback), else one frame. TNC pingpong, ITU Good
  8 dB seed 416: the cap stayed at an 8-frame burst and 6.8 s ACKs met the 8.3 s one-frame resend.

### BUG-ACK-STAIRCASE-NON-SNR-SOURCE (FIXED 2026-11-24) — was P2
- The staircase stored every decoded frame's reading with its source and fell back to the 25 ms
  baseline for any source it does not map, so a control frame decoded off its chirp (SYNC_QUALITY, a
  correlation score that read 14.8 "dB" on an AWGN 3 dB link) replaced the last OFDM reading and the
  next ACK went out at 25 ms - harmless on AWGN (25 ms is the AWGN pick down to ~0 dB), a lost ACK on
  fading where the reading asks for 3.4 s. Only in-band SNR readings (idle, OFDM, MC-DPSK) are noted
  now. CTest ToneAckStaircase.

### BUG-WEAK-CHIRP-ESTABLISHES-CFO (FIXED 2026-11-24) — was P1 (session dead on arrival)
- During a call collision a 0.078-correlation chirp lock (below the 0.15 detection threshold, admitted by
  the disconnected search's noise-relative threshold) read -52.15 Hz (true +7.3) and was ESTABLISHED in
  the CFO tracker as the first measurement; the drift clamp then protected it from every correct
  7.2-7.3 Hz chirp of the session, the CONNECT_ACK's decode (which itself demodulated at its own chirp's
  7.2 Hz) reported -52.15 Hz, the session was seeded with it, and no OFDM frame ever decoded (TNC
  simultaneous, ITU Good 15 dB seed 101). A chirp below the detection threshold now stores its value
  provisionally (`CFOTracker::storeProvisional`): usable for the frame in hand, never established, never
  over a measurement. CTest StreamingSignalPolicy `test_weak_chirp_does_not_establish`. Open follow-up:
  an MC-DPSK decode should report the CFO it demodulated with, not the tracker's.

### BUG-RESPONDER-NEVER-ASKS-TURN (FIXED 2026-11-24) — was P1 (call collision deadlock)
- An unconfirmed responder (CONNECT_ACK sent, no initiator frame yet) never sent a TURN_REQUEST, to stay
  quiet while the initiator might retry its CONNECT. When the initiator's first frame was a TURNOVER and
  it was lost, the initiator waited for the responder's data and the responder (data queued) waited for
  the initiator: deadlock until the 240 s half-open release (TNC simultaneous, ITU Good 15 dB seed 102).
  The initiator retries a CONNECT whose ACK it lacks within one retry interval; past that interval with
  no duplicate CONNECT (`responder_quiet_ms_`, reset by each duplicate) the responder asks for the turn.
  Also: `responder_half_open_ms_` was never reset at a new session, so after a half-open release the
  next session answered was released on its first tick; both counters now reset in `enterConnected`.
  CTest ConnectionAdaptive `test_unconfirmed_responder_asks_for_turn`.

### BUG-LISTENER-MFSK-LOOKAHEAD-BLIND (FIXED 2026-11-24, pending sweep proof) — P2
- **SUPERSEDED 2026-12-06:** the listener exclusion below is deleted (BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER:
  its premise failed after a turn change); the hazard is handled by dropping OFDM anchor locks first.
- A dual-listen MC-DPSK listener locks the dual chirp of every OFDM frame and fails it; two such failures
  in a row armed the 16-FSK look-ahead (made for an MC-DPSK session whose sender dropped to the bottom
  rung), and its 10.5 s window from the OFDM frame's position covered the robust MC-DPSK DISCONNECT
  behind it (sweep3 awgn_3_s101 cancel: the listener was still in that window when the robust copy
  aired, and after it the search did not lock the copy's chirp - that last part is NOT explained). A
  sender leaving OFDM lands on 16-FSK-F, the listener's rung, never on 16-FSK, so a listener never arms
  the look-ahead (`StreamingDecoder::setMfskLookaheadAllowed`, set in configureListener and on every
  role flip). The offline case in StreamingMCDPSK decodes with and without the change (the session's
  blinding is not reproduced offline); proof is the next sweep.

### BUG-MCDPSK-FAILED-SPAN-SKIP (FIXED 2026-11-24) — was P1 (listener blind for seconds at a time)
- After a FAILED MC-DPSK decode the search resumed at the end of the longest frame the decode had
  hypothesized (a 16-FSK look-ahead: 506880 samples, 10.5 s). A connected dual-listen listener locks the
  dual chirp of every OFDM frame (the same chirp) and fails it, so it was blind for up to 10 s after
  each - the robust MC-DPSK DISCONNECT, sent 5 s after an OFDM copy, was never even searched (sweep
  awgn_3_s101 reconnect/cancel; offline: a listener primed with four OFDM frames lost a 16-FSK-F
  DISCONNECT at 3 dB that a fresh one decodes at -3). A failed MC-DPSK decode now resumes one search
  step past its training start (the chirp it proved precedes it, so it cannot re-lock). Down-crossings
  (the peer's first MC-DPSK burst after OFDM) are caught by the same listener. CTest StreamingMCDPSK
  `runControlFrameAtListener` (primed case).
- **2026-12-06:** on real-time audio the resume was undone by the search's load-shed whenever the failed
  decode had held more than ~2.6 s; the test ran without real-time audio. Fixed by BUG-MCDPSK-REWIND-SHED.

### BUG-DISCONNECT-LOST-IN-FADE (FIXED 2026-11-24) — was P2 (close never reaches the peer)
- On ITU Good 8 dB every OFDM copy of a close can fall in one fade (sweep good_8_s102 cancel: copies at
  0.0 and 0.4 dB LTS SNR) and the peer's host is never told the session ended. The last useful
  DISCONNECT retry of a dual-listen OFDM session goes out on MC-DPSK 16-FSK-F at the listener's geometry
  (`Connection::setRobustControlOnceCallback` -> `ModemEngine::transmitNextOnRobustWaveform`), 10+ dB
  below OFDM's need; the peer's listener decodes it and the session follows it. The condition reads the
  session's dual-listen configuration, not `dualListenActive()` (false during the close itself). CTest
  WaveformFollow `test_last_disconnect_retry_rides_robust_waveform`.

### BUG-ACK-STAIRCASE-FADING-SPIKE (FIXED 2026-11-24) — was P1 (low-SNR AWGN messages stall)
- The tone-ACK staircase took the fading column from the LAST frame's fading index. At AWGN 3 dB one
  frame read 0.35 (noise; the previous 0.00), the ACK went from 0.85 s to the 6.8 s fading floor, and
  the sender's retransmit timeout (8.2 s from a 2 s frame) fired while it was still on the air: every
  ACK of the message met the resend and the host never got BUFFER 0 (sweep awgn_3_s102 short and
  pingpong). The column now follows the median of the last frames' indices, like the SNR. CTest
  ToneAckStaircase.

### BUG-REDIAL-WAITS-OUT-GRACE (FIXED 2026-11-23) — was P2 (connect latency)
- With DISCONNECTED reported at once, a host redials at once - and the station in its re-ACK grace
  dropped the CONNECT at the teardown ingress gate (and the redialing station's own grace left a queued
  ACK copy that delayed its PING onto the peer's PONG): second connects took 31-35 s against 15 s.
  A CONNECT received in the peer-close grace now ends the grace and is handled as a call to an idle
  station; a host CONNECT in the grace drops the queued TX audio first. TNC reconnect: 31 -> 20-21 s
  (AWGN 10, Good 8). CTest ConnectionAdaptive (redial case in `test_peer_closed_reported_at_grace_start`).

### BUG-SIMULTANEOUS-CONNECT-LOCKSTEP (FIXED 2026-11-23) — was P1 (call collision on fading)
- The PING retries were randomised (BUG-SIMULTANEOUS-CALL-LOCKSTEP) but the CONNECT retries were not:
  two stations whose CONNECTs crossed 0.6 s apart retried on the same fixed 20.6 s interval and keyed
  over each other ten times each (TNC simultaneous, ITU Good 8 dB seed 44, never connected). CONNECT
  retries now add the same per-station random 0..interval/2 (`retryJitterMs`). Good 8 dB seeds 44-46:
  3/3 connect.

### BUG-ABORT-PEER-NOTICE-SLOW (FIXED 2026-11-23) — was P2
- After a host's ABORT the peer kept going: a receiver waited the sender's whole retry budget (16 rounds:
  ~4 min OFDM, ~12 min MC-DPSK), and a SENDER had no supervision at all - it retried every frame 15 times
  and then, with move-epoch, stayed CONNECTED to do it again for the next message. Either side, owed an
  exchange and hearing nothing at all (no frame, no tone ACK, no sync), now declares the link lost at
  `peerSilentLinkLostMs()` = min(retry budget, max(4 rounds, 180 s)): 3 min on every waveform, longer
  than the 1-2.5 min total outages the GUI gate shows a session riding out. CTest ConnectionAdaptive
  `test_sender_declares_lost_peer_on_total_silence`.

### BUG-TNC-BUFFER-WIRE-BYTES (FIXED 2026-11-23) — was P3
- BUFFER counted wire bytes: the engine's 2-byte object prefix and the TNC's 1-byte raw/deflate
  marker (a 50-byte write reported BUFFER 51; a compressed unit reported its compressed size).
  `Connection::getTxBacklogBytes` reports no more than the caller's bytes in its open message records,
  and `TNCSession` keeps an in-order ledger of the units it handed the modem (host bytes, wire bytes)
  and maps the modem's backlog back to the host's bytes - the unit in flight in proportion, 0 exactly
  when the modem's backlog is 0. CTest ConnectionAdaptive `test_tx_backlog_counts_caller_bytes`,
  TNCSession "BUFFER counts the host's bytes".

### BUG-TNC-PENDING-ONLY-AT-CONNECTED (CLOSED 2026-11-23, by design)
- A PING probe carries no callsign, so the CONNECT is the first frame that names this station, and a
  listening TNC accepts it at once: PENDING and CONNECTED arriving together is the correct order.

### BUG-ORPHANED-DATA-TURN (FIXED 2026-11-23) — was P1 on fading
- A TURNOVER lost on fading left neither station with the DATA turn: the yielding side believed the peer
  had it, the peer never heard it and ignored every TURN_REQUEST because it did not hold the turn (TNC,
  ITU Good 8 dB: 26 requests over 220 s, the block never sent). A TURN_REQUEST received while not holding
  the turn proves it is orphaned; the receiver grants it, and when both want it the initiator keeps its
  claim and the responder grants. CTest ConnectionAdaptive `test_orphaned_data_turn_is_granted`.

### BUG-MCDPSK-MESSAGE-STOP-AND-WAIT (FIXED 2026-11-23) — was P2 (low-SNR messages)
- `Connection::sendNextFragment` burst-buffered and pipelined message fragments on OFDM only; on MC-DPSK a
  multi-frame message or TNC block went out one fragment per turn (~16 s each on 16-FSK-F at AWGN 0 dB)
  while the file path burst the same frames. Fragments now burst on MC-DPSK exactly like file chunks (same
  ARQ, compact frames, tone ACK, timing-derived window). CTest ConnectionAdaptive
  `test_mcdpsk_message_fragments_burst`.

### BUG-FALSE-NARROWBAND-LOCK (FIXED 2026-11-23) — was P1 (station deaf to wideband callers)
- An idle receiver's dual-listen narrowband search (run when the wideband search found nothing in a
  window) accepted a fragment of a wideband PONG's sweep as a narrowband dual chirp: corr 0.039 (the
  detection threshold is 0.15), a 21 % gap error read as 58.9 Hz on the narrow chirp's 96 samples/Hz,
  under ChirpSync's 100 Hz sanity bound. The receiver switched to the narrowband chirp for good and missed
  every later wideband PONG (TNC: the call after an unanswered call failed after 5 PINGs). The switch now
  needs corr >= `CORR_DETECT_THRESHOLD` and |CFO| <= `kPingMaxChirpCfoHz` (50 Hz).

### BUG-TNC-BITRATE-NOMINAL (FIXED 2026-11-23) — P3
- `BITRATE` was the bandwidth's nominal OFDM rate (2208 bps) whatever the session ran. It now reports the
  rung's information rate (`connection_policy::sessionDataRateBps`: one frame's payload over its airtime)
  at CONNECTED and on every rung change; STATS `bps` the same.

### TNC STATS reported idle placeholders as link values (FIXED 2026-11-23) — P3
- Outside a session STATS showed `snr=20 mode=OFDM-CHIRP bps=2208`; now `none`/0.

### BUG-MFSK-PHYSICAL-SNR-SCALE (FIXED 2026-11-23) — was P1 on ITU Good -5..+2 dB (v0.6.4)
- A 16-FSK frame's physical SNR (measured on its constant-envelope payload since 16-FSK-F) was
  published raw, ~6 dB above the DPSK-span scale its consumers were calibrated on (the fading
  selection's physical cap, the follow's OFDM judgment and initial OFDM rate), while its reading was
  already reported DPSK-equivalent (`kMfskOverDbpskReadingDb`). On fading the cap set the selection
  SNR, so a 16-FSK-F session commanded OFDM at ITU Good -2..-5 dB (1-2 failed excursions per run) and
  at +2 dB entered OFDM at R1/2 instead of R1/4. Now published less `kMfskOverDbpskReadingDb`
  (`MultiCarrierDPSKDemodulator::updateDataSpanPhysicalSNR`); the presence gate stays on raw power.

### BUG-ARQ-RTO-SURVIVES-WAVEFORM-CROSSING (FIXED 2026-11-23) — was P1 on fading near the OFDM floor
- `SelectiveRepeatARQ::setAckTimeout` kept the RTT estimator across a changed configured timeout, and
  the default RTO floor pins the estimate to the value it was sampled under. After a waveform-follow
  excursion OFDM -> MC-DPSK the sender kept OFDM's 15.6 s instead of MC-DPSK's 24-45 s: every burst
  was resent just before its ACK arrived, Karn discarded every sample (so it never corrected), and the
  resend keyed over the peer's ACK. GUI ITU Good -2 dB seed 42 (v0.6.4): FAIL after 1207 s, 91
  retransmissions. The reverse crossing left OFDM waiting MC-DPSK's 45 s. A changed timeout now
  restarts the estimator (RFC 6298, new path). CTest SelectiveRepeatARQ
  `test_changed_ack_timeout_restarts_rtt_estimator` (fails without the fix).

### BUG-PAPR-LEVEL-COUNTS-MCDPSK-BURSTS (FIXED 2026-11-23) — was P2
- `App::noteTxBurstLevelForPapr` counted every "TX burst audio" as OFDM data, MC-DPSK session bursts
  included: 16-FSK-F bursts (constant envelope) put the measured PAPR offset at -7.1 dB where OFDM
  measures -3.8. DBPSK data, near OFDM's level, had hidden it. Now only bursts in an OFDM mode count.

### BUG-MCDPSK-LOST-FIRST-STRIDE-HANDSHAKE-PROFILE (FIXED 2026-11-23) — was P2
- A compact burst whose first frame failed also as a CONNECT left the waveform at the handshake's DBPSK
  profile, and the "continue at the stride" position was computed there; DBPSK sessions matched by
  coincidence, a 16-FSK-F session (one symbol longer) lost every later frame. Computed at the
  session rung (`current_modulation_`).

### BUG-MCDPSK-FADING-NOISE-INFLATED (FIXED 2026-11-22) — was P1 on AWGN 3-6 dB
- The MC-DPSK temporal fading index (raw CV of |x|^2) read noise as fading: AWGN at low SNR
  classified Good and took the 5 dB Good OFDM floor. Fixed with a per-carrier noise-variance
  subtraction (`multi_carrier_dpsk.hpp demodulateSoft`). CHANGELOG 2026-11-22 (fix(ladder)).

### BUG-PAPR-PRIOR-STALE-PEAK-CONTROL (FIXED 2026-11-22) — was P1 on a peak-limited TX
- The connect pick's PAPR prior (+1.0 dB, OFDM below MC-DPSK) predated peak control, which puts
  OFDM data ~2.9 dB ABOVE the CONNECT; the measured offset was clamped >= 0 and taken over the whole
  burst (gaps included). Prior -2.9 with peak control, signed offset, typical in-band level.

### BUG-LATENT-DEAD-RUNG-HOLD (FIXED 2026-11-22) — was P1 at OFDM entry rates
- The latent posterior held QPSK R1/2 for three 0/32-codeword groups while the EVM window predicted
  4 % success (CLIMB mode could only lift). Dead-rung veto (p < kDeadProb) in `connection.cpp`.

### BUG-ARQ-WINDOW-SHRINK-ACK-DROP (FIXED 2026-11-22) — was P1 on MC-DPSK rate steps down

- A window shrink with frames in flight (MC-DPSK DBPSK -> 16-FSK: 3 -> 1) made the sender drop
  the legitimate ACK through those frames as "far-future". It resent until "max retries exceeded"
  while hearing every ACK (GUI Good 0-3 dB: 4/16 runs). Fix: TX-side span = frames outstanding
  (`SelectiveRepeatARQ::txSpan`); see CHANGELOG 2026-11-22.

### BUG-TNC-HEARS-ITSELF + BUG-TNC-STUCK-AFTER-FAILED-SESSION + BUG-TNC-PTT-STUCK-ON (FIXED 2026-11-21, GitHub #38) — was P1 for TNC users on a one-simulator bench or a VOX loop

- **Report** (GitHub #38, 0.6.2 under Winlink Express, one hardware HF simulator in half-duplex mode:
  each station's audio is mixed onto both outputs, so a station hears itself at the peer's level):
  1. `ultra_tnc` took its own PONG for a new PING and answered it every ~3 s forever; on the calling
     side it saw its own CONNECT ("Simultaneous CONNECT with identical callsign").
  2. After the host hung up mid-call, every later `CONNECT` was refused (`Cannot connect,
     state=CONNECTING`, then `state=CONNECTED`) while the old connect retries ran on; `DISCONNECT`
     during the handshake got `WRONG`. Only a restart recovered.
  3. `PTT ON` with no matching `PTT OFF` across three connect retries.
- **Root causes.** (1) The GUI mutes its receiver for every transmission (`app.cpp` `setRxMuted` +
  `stopCapture`); `ultra_tnc`'s hardware audio path fed every captured sample to the decoder,
  keyed or not. (2a) `TNCServer::evictCmdClient` made a fresh `TNCSession` when the host's command
  connection closed (or a new host replaced it) but never touched the radio session. (2b)
  `Connection::disconnect()` did nothing in PROBING (the PING phase). (2c) The bridge's `abort()`
  called the graceful `disconnect()`, which from CONNECTED runs the DISCONNECT handshake (seconds of
  retries) before a CONNECT is accepted. (2d) `TNCSession::cmdDisconnect` refused CONNECTING. (3)
  PTT follows the TX audio queue; queued audio that never plays (stalled output device) held PTT
  on with no bound. The report's excerpt does not show why the queue stopped draining.
- **Fix.** (1) `ultra_tnc` replaces received audio with digital silence from the moment its own audio
  is queued until the PTT tail (`TNCBridge::kPttTailMs`) + 20 ms receiver recovery + one capture
  buffer has passed (`receiveBlankedWhileKeyed`) - silence, not a gap, so the decoder's timeline
  stays continuous, as a rig's muted receiver behind a running sound card. (2) New hard abort
  `Connection::abort()` / `ProtocolEngine::abort()` (TX stopped, DISCONNECTED in any state, no
  handshake); the bridge's `abort()` uses it; the server aborts the radio session whenever the host
  that owned it goes away or is replaced; `disconnect()` cancels PROBING; `DISCONNECT` while
  connecting cancels the attempt (OK, then DISCONNECTED). (3) `TNCBridge::tick` drops TX audio that
  has not drained for 1 s (`kTxStallMs`, ~3x the largest device buffer) and the PTT tail unkeys.
- **Tests.** `Protocol` "DISCONNECT while pinging and ABORT while connected return to idle" (fails
  without the PROBING fix: "DISCONNECT left the PING phase running"); `TNCServer` "command client
  hanging up mid-connect aborts the radio session", "new command client replacing a connected one
  aborts its session", "DISCONNECT during call setup cancels it"; `TNCBridge` "stalled TX audio is
  dropped and PTT unkeys". `UltraTncSimAudio` passes.
- **Not verified:** the receive blanking on the reporter's hardware loop (the OTASim path already
  models a half-duplex radio and is not blanked a second time). Needs the reporter's re-test.

### BUG-TNC-BW-FORCES-OFDM (FIXED 2026-11-14) — was P1 for TNC users: every TNC session forced OFDM_CHIRP, so below the OFDM floor it connected and then moved almost nothing

`TNCBridge::waveformForBandwidth` mapped `BW2300` and `BW2750` to `OFDM_CHIRP` and `setBandwidth`
installed that as the engine's preferred mode - a forced waveform, which `selectNegotiatedMode`
honors over the SNR pick on both ends. `ultra_tnc` calls `setBandwidth(2300)` at startup, so every
wideband TNC session (the Winlink path) started in OFDM whatever the SNR, where a GUI session (AUTO)
starts in MC-DPSK below the class floor. `UltraTncSimAudio` at AWGN 0 dB (seed 42): connected in
OFDM QPSK R1/4 at a -1 dB reading, 49 retransmissions, 0 bytes acknowledged in 155 s until the
waveform follow crossed it to MC-DPSK. Found 2026-11-14 while re-running the TNC's 0 dB connect check
on the committed handshake fix. Fix: a wideband BW leaves the waveform AUTO (500 Hz still selects
OFDM_NARROW); the CONNECTED-time BITRATE line keeps the bandwidth's nominal OFDM rate
(`nominalBitrateForBandwidth` - the callback runs under the engine mutex, so it cannot read the
negotiated mode). Same test after the fix: connected in MC-DPSK, 0 retransmissions, ~3 KB acknowledged
by 250 s; the 15 dB default `UltraTncSimAudio` passes in 56.3 s (56.1-58.3 s before).

### BUG-PONG-JAMS-WEAK-CONNECT (FIXED 2026-11-13) — was P1: below about +1 dB in-band a responder took a CONNECT for a PING and keyed its PONG over the rest of the frame

A half-duplex radio is deaf while keyed. While a bare chirp was plausible, the pre-decode wait
decision and the pre-LDPC robust emit skipped the fixed CONNECT decode when the post-training gap read
as noise - the 1.5x RMS gate (2.25x power), which every payload under about +1 dB in-band fails to
clear, above the MC-DPSK CONNECT's decode floor. GUI, seed 65: ITU Good -3 dB and the realistic radio
(`--tx-model hardware --tx-pa on --clock-ppm 50`) at Good 5 dB never connected - after one failed
CONNECT the responder PONGed ~3.4 s into each 4.8 s retry (the GUI's 20 s connect-expected window
closed 0.2 s before each 20.2 s retry's verdict). The TNC, which never sets that window, PONGed over
even the first CONNECT and could not connect at AWGN 0 dB. Fix (INV-HALF-DUPLEX-REPLY-001): once this
disconnected decoder has called a frame a PING (a PONG went out, `connect_frame_plausible_`), a
pre-decode PING verdict needs proof - a silent gap, or a noise-level gap under a training that clears
the gate by 3 dB (`gap_test_informative`) - else the full CONNECT is decoded first and PATH2 classifies
after it; first contact keeps the immediate PONG. Shared decoder: GUI, TNC, CLI. GUI, seeds 61-70: 30/30 low-SNR
handshakes (28/30 before), CONNECTs read as PINGs 1 against 21, first contact as fast as before (connect 17 s at
AWGN 0 / -3 dB); TNC at AWGN 0 dB connects in 19 s (never before).

### BUG-FOLLOW-CLIMB-NO-HYSTERESIS (CLOSED 2026-11-13, not a defect) — was P3: at a true 0-1 dB on ITU Good the follow can climb to OFDM on one high reading

The 2026-11-12 evidence was single-seed pairs (Good 1 dB 415 vs 340 s, Good 0 dB 322 vs 244 s), and
the GUI's run-to-run spread at 0-1 dB on Good is larger than that: in the 2026-11-13 A/B the same
effective code ran Good 0 dB seed 62 in 245 and 616 s, seed 64 in 481 and 267 s (on AWGN the same
spread is +/-2 s). Across the five-seed campaign the time at 0-1 dB went into OFDM spells that
delivered about what MC-DPSK's floor does (~3-6 B/s against DBPSK's 3.6 B/s model), not into the
climbs: at a true 0-1 dB on ITU Good OFDM and MC-DPSK carry about the same, so neither hysteresis nor a
crossing rule has time to win on average. A receiver rule that commands MC-DPSK when an OFDM spell's
goodput trails MC-DPSK's (and backs the up-crossing gate off) was built and A/B'd (Good 0/1/2/3/5 dB,
AWGN 2 dB x 5 seeds, five moving channels x 2 seeds): 37/37 pass in both arms, the rule never fired
(OFDM never fell under MC-DPSK's floor rate), 22/37 pairs faster (p = 0.32). Not shipped - kept as
`git stash` "follow goodput down-rule" for a link where OFDM does trickle below MC-DPSK (interference
the simulator does not model). Judge 0-1 dB fading changes on many seeds per arm, never on pairs.

### BUG-NB-CHIRP-FALSE-LOCK-FILTERED (FIXED 2026-11-12) — was P3: behind a 500 Hz IF filter the dual-chirp detector locked onto noise

`ChirpSync::detectDualChirp` accepted a normalized correlation >= 0.15 (fixed). The statistic's
spread under noise depends on how much of the noise lies in the chirp's band: white noise over the
24 kHz stream leaves the 500 Hz narrowband chirp's noise maxima near 0.03, but a radio's 500 Hz IF
filter (`gui_qso_scenario.sh --rx-filter 1250-1750`) puts all of it there - noise maxima 0.16-0.21,
so each station took 16-21 false "anchors" during a 4 KB AWGN 20 dB transfer, against 0.99 for every
real one (the sending station's ones caused BUG-SENDER-BACKSTOP-STEALS-ACK). Fix: in the FFT
correlator a peak must also clear `noiseReferencedCorrelationFloor` - the Rayleigh scale from the
median lag (sampled once per quarter of the template's coherence length) times sqrt(2 ln N), N = one
correlation cell per 1 / bandwidth over an hour of audio (one false lock per hour). It is 0.24 for the
narrowband chirp behind the filter, 0.035-0.037 in white noise and ~0.11 for the wideband chirp behind
an SSB filter, so the fixed 0.15 still decides everywhere but a narrow filter. CTest `ChirpCfar`:
band-limited noise 13/30 false locks before, 0 after; real narrowband chirps at 0 and -6 dB in-band
6/6 found; white-noise floors under 0.15; the wideband chirp's reach unchanged.

### BUG-SENDER-BACKSTOP-STEALS-ACK (FIXED 2026-11-12) — was P1: a false chirp lock at the sending station made it key an ACK on top of the peer's

The anchored-burst backstop (`Connection::noteAnchoredBurstNoGroup`) answers "an anchor framed no
group" with a re-confirm ACK, a crater verdict and follow evidence - all receiver-side. It ran at
the station holding the DATA turn too, where the peer originates no group and every such event is a
false chirp lock. GUI narrowband behind a 500 Hz IF filter (`--rx-filter 1250-1750`, AWGN 20, 4 KB):
the sending station locked onto 20 weak "anchors" (correlation 0.18-0.19, one at -85.8 Hz CFO -
band-limited noise or the peer's own tone ACK), keyed 15 re-confirms queued behind its own bursts,
so each went out exactly as the receiver ACKed the burst; half-duplex, the sender heard none of the
receiver's ACKs (the receiver decoded all 14 groups 4/4) and the transfer FAILED at 361 s. Since the
OTASim half-duplex model (2026-11-11) a keyed station cannot hear through its own ACK, which is
plausibly why this case, measured at 340 bps on 2026-11-10, now failed. The same sender-side
backstop fired once or twice in 4 of 694 other GUI runs today. Fix: the handler returns while
`local_data_turn_` (one ISS at a time - the peer cannot be sending a group). ConnectionAdaptive
`test_anchored_backstop_ignored_while_holding_the_data_turn` (fails without the guard); the
receiver-side backstop tests now model the receiver as the non-ISS it is.

### BUG-UNPROVEN-HOLD-REVERSES-STEPDOWN (FIXED 2026-11-12) — was P2: a no-evidence verdict re-commanded the rung that had just failed

The receiver (rate authority) answers every group with an absolute rung command. A verdict with no
proven geometry - the anchored-burst backstop's re-confirm, a group whose descriptor and members
both died - was meant to "hold": no new evidence, no new decision. It held the PHYSICAL rung, the
one the receiver last saw in a descriptor. After a step-down whose descriptor the receiver lost,
that rung is the old one: GUI ITU Good 20 -> 5 dB drop (seed 44 in four batches), idx 2 commanded at
45.6 s and obeyed, the QPSK R1/2 group's descriptor lost, and the backstop's verdict commanded idx 3
- the rung that had just failed. 9 unproven holds in 45 runs, 5 changed the previous command, 4 of
them upward. Fix (`updateRxAuthorityCommand`, latent path): an unproven verdict keeps the command
this end issued last (`rx_authority_cmd_`, when it names an enabled rung) and falls back to the
physical rung only when there is none. ConnectionAdaptive
`test_latent_unproven_verdict_keeps_the_last_command` (fails without the fix: idx 3 for 2).

### BUG-STEPDOWN-ANSWER-DISCARDED + BUG-ERA-HEAD-LOST-SILENCE (FIXED 2026-11-12) — was P1: after a rate step-down the receiver's answers were lost for a minute

A rate change that re-cuts the sender's ARQ window starts a new move epoch (era), and the sender
ignores every ACK of another era (its seq claims were made on the old grid). The receiver learned
the era only from a decoded DATA frame. Two consequences, measured on the GUI gate at ITU Good after
a 20 -> 5 dB drop (12 drop runs over three batches):
- **Answer discarded** (seed 44 in all three batches, seed 45 once): the first group at the
  stepped-down rung failed entirely; the receiver, holding no frame of the new era, answered in the
  old one - its "nothing decoded, drop to QPSK R1/2" ACK was heard clearly (normalized peak 0.19,
  min confidence 4.75) and rejected before commit as a stale era, 3-6 times. With RX authority the
  sender moves only on the receiver's command, so it repeated the failing rung for 4 rounds until the
  waveform follow's 60 s patience left OFDM (bump at 39.6-40.0 s, crossing at 102.5-103.0 s).
- **Era head lost** (seed 45, two batches): the group's first frame (the EPOCH_REBASE head) failed
  and frames 2-4 decoded; the receiver adopted the era unanchored and suppressed every ACK
  ("group ack suppressed", 3-6 times) - six silent rounds, the follow crossed at 92-93 s.
Fix (INV-DESC-WINDOW-001): the burst descriptor's header seq field, always 0 on the unified-seq path,
carries the sender's move epoch and tx base; the receiver adopts the era and anchors its base there
before the group's frames (`SelectiveRepeatARQ::adoptPeerWindowAnchor`, refusing any base the
sender's cannot be: more than one window behind, or more than one window per era change ahead - the
switch's abort abandons the frames in flight and moves the base past them, so in the seed-44 drop the
sender's new base was 9 while the receiver still waited for 5). CTest `DescriptorWindowAnchor` reproduces both
failures at the ARQ and checks the field end to end through the encoder and decoder.

### BUG-ACK-STAIRCASE-SLOW-ON-DROP + BUG-TNC-ACK-FIXED-25MS + BUG-MCDPSK-ACK-STAIRCASE-BYPASSED (FIXED 2026-11-12) — was P2: tone ACKs too short for the channel

Three faces of one input: (1) the GUI's ACK duration read the median of the last 5 frame SNRs, which
after a 20 -> 5 dB drop held the pre-drop reading for three frames - 12 ms ACKs sent at 0.3-6.9 dB were
lost (GUI ITU Good drop seeds 44/45), each a lost round; (2) the headless TNC sent every ACK at the
25 ms baseline whatever the channel; (3) an MC-DPSK session's ACK was always 25 ms (its SNR source was
not trusted), whose 95 % edge on fading (+2..+4 dB) is far above where MC-DPSK runs. Now one shared rule
(`gui/modem/tone_ack_staircase.hpp`, GUI and TNC): min(median, latest), and an MC-DPSK reading may
lengthen the ACK (AWGN column: the data-aided reading already carries the fade loss) but never shorten
it below the baseline. Test `ToneAckStaircase`.
CHANGELOG 2026-11-12.

### BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD (FIXED 2026-11-12) — was P1: session death after a failed first up-crossing

A session that connected on MC-DPSK Robust (DQPSK, 4 codewords) commanded OFDM; the sender's first
OFDM burst was lost and it fell back to the follow's down target (ROBUST_MID: DBPSK, 3 codewords); the
receiver, which never decoded the OFDM burst, still listened at 4 codewords and decoded none of the
resends (GUI ITU Good 5 dB seed 49: 13 resends at 20 dB sync quality, FAIL at 582 s). MC-DPSK decoders
now try every ladder geometry on a failed first frame and the connection follows the peer to the
fallback geometry. Tests: DualListenEngine, WaveformFollow. CHANGELOG 2026-11-12.

### BUG-CONTROL-PRESCREEN-DROPS-DESCRIPTORS (FIXED 2026-11-12) — was P1 at the OFDM floor: 41 % of descriptors lost at ITU Good 5 dB

A mean-|LLR| < 1.5 pre-screen skipped the decode of weak but real one-codeword control frames; at the
floor a descriptor reads 0.6-1.5. Connected OFDM now always decodes, and retries a failed descriptor with
its 82 protocol-fixed bits pinned (INV-DESC-KNOWN-001). GUI 5 dB: descriptors consumed 55-65 % -> 85 %,
transfer time -27..-33 %. Test `DescriptorKnownBits`. CHANGELOG 2026-11-12.

### BUG-OFDM-SINGLETON-UNMARKED (FIXED 2026-11-12) — was P1 at the OFDM floor: a decoded OFDM single frame's ACK held ~11 s, past the sender's ACK window

The singleton flush and the frame-by-frame timeout batch stamped `PHYSICAL_BURST_END` for MC-DPSK only;
with frame-structure acquisition an accepted anchor no longer proves a standalone frame, so the
receiver held a decoded single frame's ACK to the descriptorless air ceiling and dropped it on the
resend (GUI 5 dB: 13 of 47 single-frame rounds). `Connection::physicalTurnEndWireCopy` stamps every
mode. Test `test_ofdm_single_frame_ends_its_turn`. CHANGELOG 2026-11-12.

### BUG-DEFERRED-ACK-INTO-RESEND (FIXED 2026-11-12) — was P2: a deferred tone ACK held to the provisional air ceiling keyed into the sender's resend

With the descriptor lost, listen-before-ACK holds an asynchronous ACK until the provisional air gate's
sender-policy ceiling (~12 s after the anchor); a short group's resend comes 8-17.6 s after the sender's
key-up, so the held ACK keyed on it, unheard, blanking this end's receive over the resend's head (GUI 5 dB
drop seed 46: 0.9 s into the resend). Now dropped when it could not end before the resend
(`deferredToneAckCannotEndBeforeResend`, GUI and TNC). Test: `ConnectionPolicy`. CHANGELOG 2026-11-12.

### BUG-PHYSICAL-REF-IDLE-FLOOR-CONTAMINATED (FIXED 2026-11-12, setIdleNoiseLearning) — was P2: an MC-DPSK decoder that listened through an OFDM spell carried an idle-noise floor at signal level, and its physical SNR gate failed for minutes

The physical reference is max(inter-chirp gap, idle min-statistics floor); the idle estimator learned
from any audio a SEARCHING decoder did not lock, and an MC-DPSK listener locks nothing during an OFDM
spell - it learned the peer's OFDM bursts as "idle". Primary in the fallback spell (busy, rarely
refreshing its 3 s ring), its gate failed below ~9 dB: GUI ITU Good 5 dB seed 49, 42 of 47 up-crossing
picks without a physical reading, ~800 s on MC-DPSK (intermittent: it depends on what the ring held at
the flip). A listener no longer learns idle noise; the role flag flips with the decoders.
Test: `DualListenEngine` (listener through 10.8 s of OFDM at ~7 dB, then the fallback frame: physical
MISSING before, 6.8 dB after). CHANGELOG 2026-11-12.

### BUG-FOLLOW-SPELL-CLASS-ONE-FRAME (FIXED 2026-11-12) — was P2: a fallback spell read AWGN from one OFDM frame's fading, and the way back up waited for luck

The spell's class was the last OFDM frame's single fading reading (ITU Good: 0.13-0.54) shrunk by the
entry classification (0.129 for one burst): 0.21 -> 0.08, AWGN. The AWGN rule then compares the
data-aided reading (a lower bound on fading) with the AWGN floor: GUI drop to 5 dB seed 45 stayed on
MC-DPSK 586 s, then failed. Now the fading pooled over the OFDM spell at the down-crossing.
Test: `WaveformFollow` (`..._spell_class_is_pooled_over_the_ofdm_spell`). CHANGELOG 2026-11-12.

### BUG-LISTENER-KEEPS-SESSION-PROFILE (FIXED 2026-11-12) — was P1: after following the sender up to OFDM, the MC-DPSK listener kept the session's profile and never heard the sender's fallback - the session died

GUI ITU Good 5 dB seed 48 (follow on, baseline build): connect pick MC-DPSK Robust (DQPSK, 4
codewords); the sender crossed up to OFDM QPSK R1/4 and the receiver followed (its OFDM listener
decoded the burst, the decoders flipped). The OFDM attempt failed and the sender fell back to the
down-crossing target ROBUST_MID (DBPSK, 3 codewords). The flipped decoder - now the MC-DPSK listener -
still had the session's Robust profile: it found every fallback burst (chirp at 20 dB sync quality)
and sliced it as a 4-codeword DQPSK frame, for 330 s, until the sender's ARQ gave up ("Terminal ARQ
FILE failure"). A new listener is configured for ROBUST_MID (`configureListener`); a flipped one was
not. Fix: `setWaveformMode` configures a decoder that becomes the MC-DPSK listener by a flip exactly
as a new listener. Only sessions that connect on an MC-DPSK profile other than ROBUST_MID, cross up and
must come back down are affected. Test: `DualListenEngine` (Robust session, OFDM frame then the
ROBUST_MID fallback: 1 of 2 heard before, 2 of 2 after). CHANGELOG 2026-11-12.

### BUG-STRUCTURE-MEMBER-STANDALONE (FIXED 2026-11-12) — was P2: a member found by structure acquisition after a lost head was taken for a standalone frame, and its ACK keyed into the rest of the burst

A frame decoded at an accepted full anchor proved a standalone turn - a dual chirp's meaning - but
frame-structure acquisition finds every connected group start, a mid-burst member included. GUI ITU
Good 5 dB seed 44: ACK 2.3 s before the sender's key-down, lost, a 15.7 s RTO. Only a dual-chirp lock
proves it now, and every OFDM turn's last frame (singletons included) carries PHYSICAL_BURST_END.
Test: `BurstStructureMemberAnchor`. CHANGELOG 2026-11-12.

### BUG-MCDPSK-PHYSICAL-REPUBLISHED (FIXED 2026-11-12, updateDataSpanPhysicalSNR) — was P2: a compact burst's continuation frames re-published the first frame's physical SNR

Continuation frames (no training span) kept the demodulator's latch from the burst's first frame, so
one ~85 ms snapshot reached the follow pick and the decoder's ring three times. GUI ITU Good 0 -> 20 dB
step, seed 43: "physical 4.7 dB x3" on a 20 dB channel (data-aided 12.9 dB) held the up-crossing one
burst. Each continuation now measures its own data span; a frame that cannot measure publishes
nothing. Test: `StreamingMCDPSK` (`runCompactBurstPhysicalPerFrame`, middle frame 6 dB down reads
6 dB down). CHANGELOG 2026-11-12.

### BUG-LISTENER-WAITS-FOR-CONFIRMATION (FIXED 2026-11-12, updateDualListen) — was P1: a session that started on a waveform the channel could not carry died at the half-open timeout

GUI ITU Good +5 dB seed 44, 2 KB, both arms of an A/B: the responder's entry pick chose OFDM QPSK R1/4
on a 4.0 dB reading (`sel=8.3`, BUG-CONNECT-PICK-LOW-SNR-FADING). No OFDM group decoded, so the
responder never confirmed its handshake (it confirms on the first CRC-valid frame from the
initiator). The initiator followed down to MC-DPSK DBPSK after two silent rounds (58 s) and sent five
bursts - but the responder's dual-listen listener starts only once the handshake is complete
(`updateDualListen`: `connected_ && handshake_complete_`), so nothing heard MC-DPSK. At 257 s the
responder released the "half-open" session ("handshake never confirmed 240011 ms after CONNECT_ACK"),
the initiator retried until its ARQ gave up at 711 s. RESULT=FAIL in both window arms.

Fix: the listener runs from the moment the session exists (`connected_`); the initiator's MC-DPSK
frame then both confirms the handshake and moves the session. A listener always runs the other
waveform from the primary, so a repeated CONNECT cannot be delivered twice. Test: `DualListenEngine`
- a connected responder awaiting confirmation hears the initiator's MC-DPSK frame (1 of 2 frames
with the old condition, 2 of 2 with the fix).

### BUG-MCDPSK-CONNECT-AFTER-DQPSK-PICK (FIXED 2026-11-12, decoder handshake profile) — was P1: a lost CONNECT_ACK made the handshake unrecoverable when the responder picked DQPSK

GUI ITU Good 0 dB, seed 44-48 batch, seed 47: BRAVO decoded ALPHA's CONNECT at 19.0 s, connected,
and its entry pick chose MC-DPSK DQPSK R1/4 with 4 codewords ("Adaptive ladder selected Robust
(SNR=1.9 sel=7.2)", BUG-CONNECT-PICK-LOW-SNR-FADING). Its CONNECT_ACK (DBPSK, 4.85 s) was lost in a
fade. ALPHA repeated the CONNECT nine times - always at DBPSK, the handshake's control profile
(#72, `isHandshakeNegotiationFrameBytes`) - and BRAVO, now connected, waited for and demodulated each
repeat at its DQPSK session constellation ("waiting for 2-CW fixed CONNECT frame (92160 samples)",
half the DBPSK length): nothing decoded, the cached CONNECT_ACK was never replayed, "Connect failed
after 10 attempts" at 216 s. The transmit side pinned handshake frames to the control profile; the
receive side had no counterpart (the narrowband twin was BUG-NARROW-MCDPSK-CONNECT).

Fix: a connected MC-DPSK receiver that starts waiting for a fixed CONNECT configures its waveform to
the control profile (`streaming_control_profile::profileForMCDPSK`), so the frame is sized and
demodulated at DBPSK, and restores its own constellation when the candidate is consumed
(`mc_handshake_profile_frame_`, `restoreMcDpskSessionProfile`). Test: `DualListenEngine` - a
responder on a DQPSK 4-codeword session decodes an unconnected initiator's CONNECT (missed with the
switch removed).

**Second half (2026-11-12, 07:40).** The GUI re-run (Good 0 dB seed 47, measured timeout on) failed
the same way with the fix built: the wait was now sized at DBPSK ("waiting for 2-CW fixed CONNECT
frame (175104 samples)"), and the very next line was "Frame timeout after 7072 ms (need=175104
samples, timeout=5648 ms)". The readiness check tested the frame clock (from the sync) before the
samples: the first-frame slice of a 4-codeword session is 340992 samples (7.1 s), so a CONNECT
re-armed after it read as late with every sample in the ring, and was never decoded - at either
constellation, so this also blocked the pre-fix DQPSK attempt. The engine test runs synchronously
and could not see it. Fix (92e8a26a): `streaming_decode_policy::frameWaitTimedOut` - a wait times
out only while its samples are missing (test `StreamingDecodePolicy`).

### BUG-MCDPSK-FALSE-TAIL (FIXED 2026-11-12, mc_burst_next_slot_proven_) — was P1 at low SNR: a burst ended after frame 1 while its frames said more follow

The receiver ended an MC-DPSK burst continuation whenever the next frame's window read as noise
(`inBandPowerReadsAsNoise`) against a reference measured in the 60 ms centre of one 100 ms
inter-chirp gap: 2880 samples, a 7.6 % spread, so the 3-spread threshold sits at 1.23x the reference.
A -5 dB frame reads 1.32x the noise: whenever the reference read ~7 % high (about one burst in five)
every continuation slot of that burst read as noise, and a static crash in the gap did the same at
any SNR. GUI, MC-DPSK 1 KB (ULTRA_MCDPSK_ACK_REPAIR A/B at HEAD, 18 runs): 24 of the 25 burst-tail
decisions came right after a CRC-valid frame with MORE_FRAG and no PHYSICAL_BURST_END - proof that
another frame was on the air (sender: "TX Burst: 3 frames", receiver: frame 1, tail at frame 2's
slot, all three resent 43.5 s later). AWGN -5 dB: seeds with four false tails took 349-425 s, the
seed without one 176 s; no continuation frame was actually lost at -5 dB.

Fix: a slot the previous frame proved skips the test (compact and v2 continuations); the test decides
only after a lost (compact) or partial (v2) frame, which may have been the turn's last
(INV-MCDPSK-TAIL-001). Tests: `DualListenEngine` and `DualListenEngineV2GapCrash` - a static crash in
the gap: 3 of 3 frames (1 of 3 with the gate removed).

### BUG-SIM-TX-KEYED-EARLY (FIXED 2026-11-12, App::keyedUntilAfterQueuing) — was P2, simulator fidelity: a frame queued behind a burst ended the keyed state early

The sim TX path set the key-down end to now + the new frame's length, so a control frame queued
behind a 6.4 s burst cleared `tx_in_progress_` 6 s before the station stopped transmitting; the
MODE_CHANGE retry deadline (held while keyed) then fired while the peer's ACK was still in the
decoder's backlog, and the retry's own key-down lost it (GUI follow off, Good 100 s dip, seed 44:
two retries, 22 s). Fixed: queued transmissions extend the key-down end.


### BUG-UPCROSS-STALE-SCALAR (FIXED 2026-11-12, SessionPick::burst_reading) — was P2: the first MC-DPSK ACK after following the peer down commanded OFDM on the pre-fade SNR

`sessionLadderPick` fell back to the session scalar `measured_snr_db_` when the burst span held no
pool reading; a down-crossing clears the pool (with the reading of the frame that triggered a
dual-listen switch) but not the scalar. GUI 2-minute 0 dB dip, seed 42: the receiver commanded OFDM
8PSK R2/3 in the dip on 18.6 dB from before the fade, the crossing failed, the run doubled, and the
real return came one MC-DPSK round (8 s) late. Fixed: without a reading from the burst the pick names
no OFDM rung. Test: `WaveformFollow` (`test_dual_listen_up_crossing_needs_a_reading_from_the_burst`).


### BUG-STRUCTURE-ACQ-DROPS-CFO (FIXED 2026-11-12, SyncResult::measured_cfo_hz) — was P2: structure acquisition measured the residual CFO and threw it away

`OFDMChirpWaveform::detectFrameStructure` (the `ULTRA_BURST_ACQ=structure` group-start detector,
on by default through `ULTRA_FAST`) computes the LTS1 -> LTS2 residual CFO of the burst it finds,
logs it (`STRUCTURE sync at ... resid_cfo=+7.39 Hz (known 0.0)`) and hands the decoder the tracked
value (`last_cfo_ = known_cfo_hz`). Downstream the LTS stage may correct an uncertified prior only
within the 5 Hz dual-chirp phantom bound (`LTS residual CFO 7.47 Hz NOT applied (beyond phantom
bound)`), so a burst acquired with a tracked CFO more than ~5 Hz off is demodulated off-frequency
and every frame fails, although the detector measured the right offset (chi 88, rho 0.96).

Exposure: a live session seeds the tracker with the handshake's dual-chirp CFO and keeps it
certified, so it is right at almost every group start. It bites whenever the tracker is empty or
wrong at a group start: `measure_ack_fer --cfo-hz` with the default stack (every frame, cold
decoder: 0/10 at 25 dB AWGN with a 7.3 Hz offset), and in a session any path that resets the
tracker without a session reference. The detector's estimate is the burst's own measurement
(unambiguous to +-20.8 Hz, one LTS symbol), so it should act as the Stage-1 CFO producer when the
tracker is not established (as the chirp does under INV-CFO-005) instead of being dropped. The
phantom bound exists for dual-chirp priors and does not describe this one.

Measurement workaround (used 2026-11-10): `ULTRA_BURST_ACQ=chirp --preroll-ms 300` (8/8 at 25 dB,
7.3 Hz); without the preroll the tool's chirp at sample 0 is not found either (best correlation
0.09, the first-frame artifact of BUG-HARNESS-003) and the LTS fallback runs at 0 Hz.

Also hits every receiver that joins without a handshake, so it has no session CFO: `ultra prx` on
a KiwiSDR-like recording (12 kHz WAV, 18 dB, +7.3 Hz) decoded 4/8 frames with structure
acquisition and 8/8 with chirp acquisition. Since 2026-11-10 `ultra prx` and the GUI's OFDM
`--monitor` modes call `sync::preferChirpAcquisitionWithoutHandshake()` (chirp unless
`ULTRA_BURST_ACQ` is set); remove that call when this bug is fixed.

**Fixed 2026-11-12.** Structure acquisition reports the burst's own CFO (the tracked value it
searched at plus the LTS1->LTS2 rotation) and the light-LTS sync reports the pair's rotation, both
as `SyncResult::measured_cfo_hz`; `searchForSync` acquires on it when `CFOTracker::established()`
is false (INV-CFO-005), and a burst that then fails revokes it (INV-CFO-006). A session's receiver
holds the handshake's CFO, so the GUI path is unchanged. `measure_ack_fer --cfo-hz` (data4_light,
AWGN 25 dB, cold per frame): 9/10 at 0, +7.3, -7.3 and -10 Hz (was 0/10 at 7.3; the miss is the
first-frame artifact of BUG-HARNESS-003). `ultra prx` with `ULTRA_BURST_ACQ=structure` on a 12 kHz
WAV at 18 dB (4 OFDM frames): 4/4 at 0, +7.3 and -15 Hz, against 4/0/0 before. Test:
`FrameStructureDetector` §8. The chirp preference for receivers without a handshake stays: the
structure measurement aliases beyond +-21.4 Hz, the chirp reaches +-50 Hz on chirped bursts (a
monitor that combines both is open work).

### BUG-POST-CROSSING-OVERCLIMB (FIXED 2026-11-12, kMinGroupsForMultiRungClimb) — P2: one group's EVM jumps the ladder three rungs

After an up-crossing the OFDM ladder starts fresh (`resetOfdmLadderState`); the receiver authority
commanded 8PSK R2/3 -> 32QAM R2/3 on the first group's EVM, and the next 9-frame 32QAM burst failed
whole on ITU Good 20 dB (GUI, seeds 44 and 46: ~13-14 s each, then 16QAM). One group is one sample of
a fading channel; a multi-rung climb on it bets the next burst on a fade crest. Direction: bound a
climb by the confidence of the EVM estimate over the groups behind it, not by one group.

### BUG-ESCAPE-STALE-AFTER-DEAD-CHANNEL (FIXED 2026-11-12, escapeHasPeerEvidence) — P2: a dip's retries demote the returned link

Follow off, ITU Good 20 -> 0 -> 20 dB, seed 46 (GUI, carrier sense fixed): the collapse escape's
MODE_CHANGE retried into the dead channel (80-110 s, all lost); at the return a "frame stuck, 5 retx
at current rate" escape fired on retries accumulated during the dip and demoted 8PSK R2/3 -> QPSK
R3/4 although that same 8PSK burst decoded 4/4. Its MODE_CHANGE was queued behind the data burst;
the receiver's ACK for the burst collided with it and the handshake took 22 s (167 -> 189 s, two
timeouts). The follow-off arm is ~14 s slower on dips than before the carrier-sense fix because of
it (the false busy used to hold those retries). Direction: retries made while nothing at all was
heard are no evidence against the rung (the stale-evidence rule follow already has); a control
frame must not queue behind a data burst whose ACK is due.

### BUG-STARTUP-PROBE-COPY-DISARMS-MONITOR (FIXED 2026-11-12, latent) — a probe's launch-ACK copy disarmed the monitor

`onToneBurstAck` consumed a flagged copy of the ACK that launched a latent startup probe after the
tone-ACK monitor had delivered it - and a delivered detection disarms the monitor, so the probe's
own verdict could go unheard until the RTO (the crossing ACK's copy showed exactly this). Never
seen in a GUI run (no probe committed). Fix: `isToneBurstAckCandidatePlausible` rejects the flagged
copy while the probe is airborne (the handler rule stays as a backstop). Test
`test_startup_probe_launch_copy_is_not_a_candidate`.

### BUG-DECODER-THREAD-RACES (FIXED 2026-11-12) — cross-thread races in the receiving engine

ThreadSanitizer on the new `EngineConcurrency` stress test (decode threads + the GUI main thread's
mode changes + a render reader + decode-thread ACK encoding): the frame interleaver's lazy static
tables (heap-corruption risk at first use), the QAM32 demap table, the decoder's frame codeword count,
the ring's fed counter, the engine's waveform mode and 24 shared log-throttle statics. Fixed with
`call_once`, a function-local static initializer and atomics; zero reports after.

### BUG-FILE-REQUEUE-WITHOUT-ARQ-ABORT (FIXED 2026-11-11) — P0 data loss: a mod-only move desynced the file ledger

A modulation-only rung move (32QAM R2/3 <-> 16QAM R2/3, same rate and codeword count) re-queued the
file's pending chunks while the ARQ kept and retransmitted the frames carrying them; the file
ledger's sent/acked counts diverged and the next real abort re-queued nothing - a chunk was lost and
the sender reported the transfer complete (GUI, seed 47). Reachable on the default ladder since
v0.6.2. Fix: re-queue only when `txAbortGeneration` advances. Test
`test_mod_only_move_keeps_the_file_ledger_with_the_arq`.

### BUG-GUI-CONSTELLATION-RACE (FIXED 2026-11-11) — the render thread read the decoder's waveform

`StreamingDecoder::getConstellationSymbols` (GUI render loop) called into `waveform_` while the decode
thread may rebuild the waveform's demodulator mid-decode without the buffer lock: SIGSEGV in
`OFDMDemodulator::getConstellationSymbols` (ips 2026-11-09 01:11, 2026-11-11 21:09 - the receiver of
a GUI QSB run died, the sender retried to its cap). Fix: the render thread reads only the snapshot the
decode thread captures (`captureConstellationSnapshot`, now also on every MC-DPSK delivery), the
modulation included. Test `DualListenEngine` (a render-thread reader across decoding and crossings).

### BUG-FOLLOW-SPELL-FADING-AWGN (FIXED 2026-11-11) — a fallback spell read the channel as AWGN

Dual-listen's MC-DPSK decoder never measures a fading index; its 0.0 reached the connection as
"AWGN", overwrote the session's measured class and sent the up-crossing pick down the AWGN branch
(no fading basis, 6 dB floor on the raw reading). Fix: the decoder reports whether it measured one
(`hasLastFadingIndex`); unmeasured reaches the protocol as absent. Tests `DualListenEngine`,
`test_waveform_follow_spell_keeps_the_measured_channel_class`.

### BUG-CCA-SILENCE-FLOOR (FIXED 2026-11-11) — carrier sense learned its own transmit silence as noise

A half-duplex station's receive is digital silence while it transmits; the carrier-sense floor
learned the zeros, went to 0 after any own burst longer than its 5 s window and then refused every
real noise sample (0 x 2 admission gate): busy until the 25 s relearn, 75-95 % of a GUI session on
the sender. Busy-gated egress waited for its deadlines (a MODE_CHANGE retry held 17 s). Fix:
digital silence (`kDigitalSilenceRms`) never enters the floor. Test `ChannelBusyDetector`
`testDigitalSilenceIsNotNoise`.

### BUG-MCDPSK-RESEND-NO-TURN-END (FIXED 2026-11-11) — a one-frame MC-DPSK resend lacked the end-of-turn marker

`transmitFrameBatch` sent a lone timeout resend unstamped; the receiver waited for a continuation
and did not ACK until the next RTO (22 s per resend with one-frame fallback bursts). Fix:
`mcDpskTurnEndWireCopy` on every single-frame path. Test `test_mcdpsk_one_frame_resend_ends_its_turn`.

### BUG-FOLLOW-MODE-CHANGE-STRADDLE (FIXED 2026-11-11, before follow shipped) — a MODE_CHANGE outlived the crossing and split connection from modem

With follow on (dual-listen dip, ITU Good, seed 44): while the sender sat out its 60 s of patience on a
dead OFDM link, the collapse escape requested a lower OFDM rung by MODE_CHANGE, which could not get
through and kept retrying. The crossing to MC-DPSK left it pending; its next retry went out on
MC-DPSK, the receiver's MC-DPSK listener decoded and acknowledged it, and the sender committed it -
its connection back on OFDM QPSK while its modem stayed on MC-DPSK ("Waveform crossing: MC-DPSK ->
MC-DPSK" in the engine against "OFDM-CHIRP QPSK -> MC-DPSK" in the connection at the next crossing),
and the receiver followed only 158 s later. Fix: a crossing supersedes a pending MODE_CHANGE (its
suspended timeout intents released, as when one is given up); and any data-mode change that still
moves the session across waveforms outside a crossing logs an error and takes the modem with it.
`WaveformFollow` `test_waveform_follow_crossing_supersedes_mode_change`.

### BUG-FOLLOW-STALE-EVIDENCE (FIXED 2026-11-11, before waveform follow shipped) — the up-crossing was decided on the channel that had collapsed

With `ULTRA_WAVEFORM_FOLLOW=1`, ITU Good 20 -> 0 -> 20 dB (GUI gate, seed 44): one fade gave OFDM >
MC-DPSK > OFDM > MC-DPSK > OFDM. In the fade the receiver read -5..+1 dB (data-aided), but the SNR pool
still held the 20 dB handshake reading and the physical cap was made of pre-fade frames, so the fading
basis (+11 dB at low readings, bounded only by that cap) selected 9.5-13 dB and commanded OFDM into the
fade: a failed probation and a doubled run. Fix: a down-crossing clears the pool and the physical
measurement on both ends, and the modem restarts the decoder's physical ring; until the MC-DPSK spell
measures the channel physically, the reading stands unboosted. `WaveformFollow`
`test_waveform_follow_down_crossing_forgets_stale_evidence` (fails without the fix).

### BUG-MCDPSK-MID-BURST-ACK-SCORED (FIXED 2026-11-11) — re-ACKs raised in the middle of a burst were scored as losses

Every MC-DPSK tone ACK that did not close the physical turn counted as a lossy burst for the receiver's
burst controllers (the DBPSK/DQPSK command and the follow up-crossing gate) - including the re-ACKs of
duplicates after a fade, when the sender resends its window because the fade ate the ACKs. Frames
decoded at 12-14 dB restarted both clean runs. Fix: only the ACK that closes the turn, or one that
reports a hole, gives a verdict (`mcDpskRungCommandForAck`); real losses keep their own path
(`noteRxMcDpskFrameLost`). `WaveformFollow` `test_waveform_follow_mid_burst_acks_are_no_verdict`.

### BUG-MCDPSK-TRAINING-SNR-CFO (FIXED 2026-11-11) — the MC-DPSK training SNR read -2.4 dB at any SNR with a dial offset

Since the 2026-11-08 move of the CFO removal into the per-carrier correlator, the channel estimates
were CFO-free while the samples were not, and `updateTrainingSNREstimate` rebuilt the expected
training waveform at the nominal carrier frequencies. At +7.3 Hz (1 rad per 1024-sample symbol) the
rebuilt waveform kept the right power and lost the phase: residual ~2x the signal, a -2.4 dB ceiling
(GUI gate: `training=-2.4 data_aided=21.5` at AWGN 20; -4.4 vs 0.0 at AWGN 0). It was routed as the
session SNR for every failed MC-DPSK frame. The calibration CTest ran at 0 Hz only. Fix: the model
re-applies the correlator's continuous CFO phase; `MCDPSKSnrCalibration` gates CFO invariance
(+7.3 Hz: 11.8 dB at 12, was -2.5).

### BUG-MCDPSK-RTO-FULL-WINDOW (FIXED 2026-11-11, 07f41a1, `ULTRA_MCDPSK_INFLIGHT_RTO`) — an MC-DPSK resend of one frame waited a full-window timeout

`computeMCDPSKAckTimeoutMs` sized every retransmission timeout for a full window (43.6 s for DBPSK
R1/4 x 3 frames). Fix: a timeout table over the frames in flight, also used to arm resends; a
one-frame DBPSK resend waits 22.0 s. GUI A/B (all new MC-DPSK features off vs on, CHANGELOG
2026-11-11 compact-frame entry): ITU Good -3 dB FAIL -> PASS 387 s, Good 0 dB 490 -> 231 s.

### BUG-MCDPSK-CONFIG-SWAP-SIGSEGV (FIXED 2026-11-11) — the MC-DPSK waveform was freed under the chirp search

`StreamingDecoder::setMCDPSKConfig`/`setMCDPSKCarriers` replaced `waveform_` from the caller's thread
while the decode thread ran `searchForSync` -> `MCDPSKWaveform::detectSync` on it outside the ring
mutex: SIGSEGV in `ChirpSync::detectChirpTemplateFFT` (ultra_gui-2026-11-11-084958.ips, -105718.ips),
made frequent by mid-session MC-DPSK constellation changes. Fix: both setters store a pending config;
`applyPendingMCDPSKConfig` rebuilds at the top of `processBuffer`, the pattern of the 2026-05-28
`setDataMode` fix.

### BUG-CONNECT-BOOST-NO-EVIDENCE (FIXED 2026-11-11) — a weak fading link was selected 11 dB above its reading

On ITU Good at -3 dB (GUI gate, seed 42) the responder read -3.9 dB data-aided and selected 7.1 dB:
`Adaptive ladder selected Robust (SNR=-3.9 sel=7.1 ...)` -> DQPSK R1/4, which never decoded, and
MC-DPSK has no rate change after the pick, so the transfer failed after 27 retransmissions. The
fading basis in `connectSelectionSnrDb` raises the reading toward a dial-equivalent; the default
affine map is `clamp(19.55 - reading, +2, +11)`, fitted on 48 connects all at 20 dB, so every
reading below 8.55 dB gets +11. The physical cap that bounds it (`min(sel, physical mean + 2)`)
had no input: every physical producer records only frames whose signal power exceeds the noise,
so below 0 dB the ring is empty, and the cap was skipped. Fix: the boost stands only with a
physical measurement to bound it; without one the selection is the reading, a lower bound on the
channel SNR (`boundByPhysicalEvidenceDb`), and the GUI's "~dial" readouts follow the same rule.
After: Good -3 selects -3.8 -> DBPSK R1/4; Good 20 and Moderate 20 select 17.3 and 19.5 as before
(physical measurement present). Test: `ConnectionPolicy` `test_connect_selection_needs_physical_evidence`.

### BUG-RX-ABSOLUTE-LEVEL (FIXED 2026-11-10) — receive gates read the audio level, not the noise

**Symptom.** Hidden by the simulator, which delivered every station's audio at its peer's transmit
level. With a receive-level control (`gui_qso_scenario.sh --rx-gain-db`, AWGN 20 dB): -40 dB never
connected, -30 dB connected and moved zero data frames (wideband and narrowband), -20 dB passed.
A real station's input level is the operator's AF / USB-audio / sound-card setting.
**Causes.** Receive gates against fixed levels in nine places: the sync search skipped windows under
0.015-0.040 RMS (connected) or 0.006-0.025 (idle); the tone-ACK floor was 5 % of the TRANSMIT
amplitude's ideal Costas peak; the MC-DPSK burst ended under 0.012 RMS; the PING classifier took
any frame under 0.16 RMS as payload-free (and 0.001 / 1e-4 RMS as unwritten memory / no noise
estimate); the idle SNR divided the simulator's reference power by the noise; carrier sense had a
0.005 RMS quiet floor; the burst erasure gate's backstop was 0.005 RMS (found after the first
fixes: at -40 dB it erased every burst member after the anchor); the light-LTS sync's leading-quiet
pre-gate (0.05 / +0.01 RMS) searched only a quiet buffer's first 4 symbols; and the legacy
interleaved-burst continuation ended bursts under 0.04 RMS. **Fix.** INV-RX-LEVEL-001: digital silence is the only absolute test; every
other decision is a ratio or relative to measured noise (details in CHANGELOG). **Verified.**
GUI gate AWGN 20 dB: -50, -40, -30, -20, 0 dB all 1230 bps (was: -40 no connect, -30 no data),
+10 dB 1820; narrowband -30 dB 430 bps and ITU Good -30 dB 1510 bps, as at 0 dB; old vs new at the
normal level identical on 15 interleaved pairs (AWGN/Good/Moderate, 12-20 dB). Tests:
`ToneBurstAckRoundTrip`, `ChannelIdleNoiseSNRCalibration`, `ChannelBusyDetector`,
`StreamingFramePolicy`, `ChannelCoreModels`, `PingDetector`; full ctest 115/115.


### BUG-NARROW-PING-GAP (FIXED 2026-11-10) — narrowband PING detection failed near 5 dB

**Symptom.** Forced narrowband at AWGN 5 dB (7.3 Hz offset): 4 PINGs and 91 s to connect, after
which QPSK R1/4 ran out of the scenario budget. **Cause.** Below ~5 dB a bare PING's silent gap
fills with noise, the data/training RMS ratio crosses 0.5, and only the noise-relative chirp-lock
path can recognize it. That path required |gap_error| <= 1000 samples (`kPingMaxGapError`), a bound
written for the wideband chirp: the up/down pair moves 2·CFO·fs/chirp_rate samples, 10 samples/Hz on
the wideband chirp (so 1000 = +/-50 Hz) but 96 on the narrowband handshake chirp (500 Hz in 1 s), so
on narrowband the bound was +/-5.2 Hz and every PING at 7.3 Hz (1402 samples) was refused. (The first
diagnosis filed here, "the gap is measured over 3 kHz", was wrong: the ratio test fails near 5 dB on
every geometry; the noise-relative path is what was missing.) **Fix.** The classifier takes the
chirp's implied CFO in Hz (`sync_chirp_cfo_hz_`, the raw dual-chirp estimate before the tracker) and
bounds it at `kPingMaxChirpCfoHz` = 50 Hz, the acquisition range, on every chirp geometry; wideband is
unchanged (1000 samples / 20 = 50 Hz). **Verified.** GUI gate, forced narrowband, 2 KB: AWGN 5 dB
connects at 34.9 s (was 91 s), AWGN 3 dB at 38.3 s, both PASS; wideband AWGN 5 dB unchanged (connects
at 23.8 s, PASS). Test: `StreamingFramePolicy` (a 7.3 Hz narrowband chirp signature, the 50 Hz edge).

### BUG-NARROW-MCDPSK-CONNECT (FIXED 2026-11-10) — no narrowband session could connect

**Symptom.** Forced OFDM_NARROW sessions (`ULTRA_FORCE_WAVEFORM=OFDM_NARROW`) got PING/PONG through and
failed all 10 CONNECT attempts, on released v0.6.2 too; offline `ultra ptx connect -w narrow` -> `prx`
decoded nothing, even noiseless. **Two causes.** (1) The narrowband MC-DPSK preset put 4 carriers
133.3 Hz apart at 93.75 baud (spacing x symbol time = 1.42, not an integer): each carrier took -10 dB
of its neighbours, a noiseless frame read ~8 dB data-aided SNR, and the clock/jitter trackers took the
leakage for a 6.9 Hz dial offset and 31 deg of jitter. (2) Every modem-side narrowband waveform was
built from the preset alone (DQPSK) while the handshake rides the fixed DBPSK profile
(`profileForMCDPSK`), so the receiver demodulated the CONNECT with the wrong constellation (the 1-CW
DISCONNECT, sent at the preset's DQPSK, decoded by luck). **Fix.** The preset is orthogonal (1024-sample
symbols, 3 symbol rates = 140.625 Hz apart around 1500 Hz, 1242-1758 Hz, 375 bps raw), and
`WaveformFactory::createNarrowbandMCDPSK(session)` gives every narrowband waveform the session's
constellation, as `createMCDPSK(session)` does for wideband. `CliLoopback` `narrow_connect`.

### BUG-NARROW-NO-ANCHOR (FIXED 2026-11-10) — coherent OFDM_NARROW never anchored a burst

Re-enabling OFDM_NARROW (it was dropped from the capability set on 2026-05-31 with the differential
OFDM demod) showed the connected narrowband receiver could not acquire bursts: the chirp-anchor
machinery (full-anchor search, `expectFullOFDMAnchorOnce`, light-reject escalation, crater re-anchor,
burst-group marker, arrival prediction, ACK-listen suppression, the connect-time full-preamble and
anchor expectation in ModemEngine) was gated on `mode_ == OFDM_CHIRP`, and `detectDataSync` refused
windows under 3 symbols, which rejected every narrowband warm window (6656 samples < 3 x 2240). The
sender's chirp-less descriptors (structure acquisition) would have stranded it too. **Fix.** Those
gates take any OFDM mode (`isOFDMMode`); structure acquisition stays wideband-only on both ends (its
detector is built on the wideband grid: the receiver keeps the chirp search, the sender never omits a
narrowband chirp); `detectDataSync` needs the LTS pair plus one candidate offset.

### BUG-NARROW-TX-LEVEL (FIXED 2026-11-10) — narrowband data left the transmitter 6.7 dB under its budget

One OFDM output scale (40) served every geometry, so with the 1/N inverse FFT a narrowband symbol
(2048 FFT, 21 carriers) left the modulator 10.5 dB below a wideband one. The 0.8 peak normalization of
each transmission (`ModemEngine::postProcessTx`) then let the constant-envelope chirp set the peak, and
the narrowband data rode far under it (RMS 0.101 vs wideband 0.175): the 7.5 dB per-carrier advantage
of putting the power in 500 Hz was spent at the transmitter, and narrowband needed the same in-band SNR
as wideband per rung. Now the modulator keeps the per-symbol power for every geometry (scale x N/1024 x
sqrt(59/Ncar); wideband byte-identical): narrowband data RMS 0.194, and every narrowband rung's AWGN 10 %
FER point fell by ~9 dB in `measure_ack_fer` (QPSK R1/2 8.0 -> -0.3 dB, 16QAM R3/4 17.9 -> 8.9). The
receiver's SNR meter converts per carrier from the geometry (2 Ncar/N) and does not read the level.

### BUG-NARROW-TIMING (FIXED 2026-11-10) — the narrowband ACK window was shorter than a QPSK R1/4 burst

`narrowOFDMFrameTiming(mod, cw)` timed every rung with one fixed pilot spacing (10, the differential
era's), so a QPSK R1/4 frame (83 symbols with its spacing-5 pilots) was timed as 74, and the ACK
timeout did not include the burst's 2.2 s chirp anchor and descriptor. Behind a 500 Hz filter the
session ran QPSK R1/4 and its first ACK was decoded 0.4 s after the 15.57 s monitor window closed.
Now `narrowOFDMFrameTiming(mod, rate, cw)` and `computeNarrowOFDMAckTimeoutMs(mod, rate, ...)` follow
the waveform's layout and budget the anchor (R1/4 window 3: 20.6 s; every ACK arrived in time).
`ConnectionPolicy` (`test_narrow_ofdm_timing_and_timeout` and the coverage loop over coherent rungs).

### BUG-NARROW-ACK-OUT-OF-BAND (FIXED 2026-11-10) — narrowband sessions acknowledged outside their channel

Tone-burst ACKs used the wideband plan (2400-2625 Hz plus the 1075-1300 Hz diversity subband) in every
session, so behind a radio's 500 Hz filter a narrowband session would never hear an ACK; the simulator,
with no IF filter, could not show it. **Fix.** A narrowband band plan (`ToneAckBand::Narrowband`: tones
1375-1600 Hz, no diversity subband, full amplitude) chosen by both stations from the negotiated
waveform (`ModemEngine::setWaveformMode`); the detector reports the dial offset without the plan shift.
OTASim gained the receivers' IF filter (`RxBandpassChannelModel`, `gui_qso_scenario.sh --rx-filter
LOW-HIGH`) to test it. CTests `ToneBurstAckRoundTrip` (narrowband plan) and `ChannelCoreModels`.

### BUG-CLI-PTX-PRX-BROKEN (FIXED 2026-11-10) — `ultra ptx`/`prx` did not decode most frames

**Symptom.** Reported by a user. `ptx` -> `prx` loopback: `prx` decoded OFDM only (PING, CONNECT and
DISCONNECT needed `-w dpsk`), never decoded MC-DPSK data, hard-coded DQPSK (OFDM is coherent-only:
`Unsupported modulation` warnings), offered no 8PSK/16QAM/32QAM, ran `-w narrow` on the wideband
geometry, and dropped audio by feeding a threaded ModemEngine faster than real time (`LOAD-SHED`).
**Root cause.** The CLI had its own setup of the modem instead of the states a session puts it in,
and `ptx` built data frames with `DataFrame::makeData` (sized from the payload) where a session
sends `makeFixedDataFrame` at the negotiated codeword count. **Fix.** Both run ModemEngine in the
session's state (`joinConnectedSession`); `prx` runs one synchronous ModemEngine receiver per
station state over the whole recording. CTest `CliLoopback`. CHANGELOG 2026-11-10.

### BUG-GUI-NARROW-WIDEBAND-GEOMETRY (FIXED 2026-11-10) — the GUI ran OFDM_NARROW on the wideband geometry

Only `ultra_tnc` switched to `presets::narrowbandOFDM()` (FFT 2048, 21 carriers, 1250-1750 Hz
chirp) for OFDM_NARROW; the GUI (and so `ptx -w narrow`) kept the 1024/59 wideband geometry under
the narrowband label, so a GUI and a TNC in a narrowband session could not decode each other.
`ModemEngine::applyOfdmGeometryFor` now applies the geometry whenever the waveform changes.

### BUG-CHIRP-NORM-SILENCE (FIXED 2026-11-10) — normalized chirp correlation far above 1 over near-silence

`ChirpSync::detectChirpTemplateFFT` divided the FFT correlation, whose rounding noise is set by the
whole buffer, by each window's own energy (from a float running sum). Over near-silent windows (the
gaps of a resampled file) it reached 3477 and false chirps hid real ones: a 44.1 kHz WAV lost one
frame in eight. Window energies now come from a double running sum floored at 1e-6 of the buffer's.

### BUG-RESAMPLER-RATIO (FIXED 2026-11-10) — WAV input at 44.1 kHz was destroyed

`Resampler` designed its 64-tap anti-alias filter for max(in, out) but ran it at in x up (7 MHz
for 44.1 -> 48 kHz; 12 -> 48 kHz happened to work). Rewritten as windowed-sinc interpolation at the
fractional input position (Blackman, 16 zero crossings, cutoff 0.46 x min(1, out/in) of the input
rate) with `flush()`. CTest `Resampler`: error below -60 dB at 8/12/16/44.1 kHz.

### BUG-LTS-EARLY-EXIT (FIXED 2026-11-10) — high-SNR burst groups locked ~33 samples early, ~6 dB of EVM lost

**Symptom.** On the GUI gate at AWGN 15-25 dB (7.3 Hz offset) about a third of burst groups had
every data frame sliced 28-35 samples early (`LTS phase slope ~11.7 deg/carrier (timing offset
~-33 samples)`), and those frames read 6-8 dB less EVM than correctly timed ones (AWGN 20: 18.4 ->
12.5 dB; AWGN 25: 21.4 -> 13.3). 16QAM R2/3 mostly survived it (7/8); 16QAM R3/4 and 32QAM groups
cratered (2/8) and the rate controller then stepped down for the rest of the transfer.

**Root cause.** `OFDMChirpWaveform::detectDataSync` (the warm narrow search that places the first
data member of a group; members after it are sliced at stride, INV-SCO-001) stopped its coarse
scan at the first offset whose correlation exceeded 0.95. Two identical LTS symbols make the
Schmidl-Cox metric a peak about one symbol wide, and at high SNR it clears 0.95 tens of samples
before the frame start; the +-4 sample refinement could not walk back. The log line of a bad lock
shows it: `Data sync detected ... corr=0.95 (sc=0.95 mf=0.07)` (the matched filter is far from
its peak); a good lock reads `sc=0.93 mf=0.95`. Locating the maximum instead is not enough either:
the Schmidl-Cox top is flat (0.96 from the start to 35 samples late at 30 dB), so its maximum is
decided by noise.

**Fix.** The scan continues one symbol past the first high-confidence crossing, and for any
detected peak the matched filter against the known LTS places the lock: its maximum over the
peak region (one symbol either side of the crossing, or of the best detection when nothing
crossed), then 1-sample steps, when it clearly sees the LTS (>= 0.5; payload projects at ~0.05).
The reported correlation stays the detection's own, so acceptance decisions are unchanged. Two
intermediate versions failed in ways worth keeping: (1) the plain maximum of the Schmidl-Cox top
is a noise draw (it is flat: 0.96 at the start and 35 samples late; 51 samples off at 12 dB); (2)
searching the matched filter only AFTER the crossing locked its side peak at the second LTS
symbol, one symbol late (`sc=0.22 mf=0.59`), whenever the crossing came after the start; on the
GUI gate whole groups were then lost (AWGN 20 dB 4250 -> 2940 bps).

**Verification.** `WaveformLoopback` `test_ofdm_chirp_data_preamble_timing_high_snr` (LTS after
data, 7.3 Hz, all eight coarse-grid phases at 12/15/20/25/30 dB): the old detector -37 samples,
version (2) +1120, the fix within 2 samples everywhere. GUI gate A/B: CHANGELOG 2026-11-10.

### BUG-CFO-REVOKE-TO-ZERO (FIXED 2026-11-10) — one unproven burst at session start left the CFO at 0 Hz and the link dead

**Symptom.** On marginal links (GUI gate Good@6, the 2026-11-09 hardware-TX dial-15 stall) the
first OFDM burst lost its descriptor, its decoded frames were discarded ("Unproven burst marker
abandoned"), and after that nothing ever decoded again: every resend demodulated as noise (mean
|LLR| 0.1), the anchored-burst backstop fired every ~17-25 s, 88 retransmissions, 0 bytes.

**Root cause.** The abandoned burst reconciles the CFO tracker (`reconcileUncertainBurstEnd`;
the 0/N and partial outcomes behave the same). With no certified snapshot — none exists until a
group is delivered — it stored the 0 Hz default: "Uncertain burst CFO reconcile:
action=revoke-no-certificate tracked 7.40 -> 0.00 Hz". From then on data syncs ran at 0 Hz on a
7.3 Hz link; the LTS measured the error (`residual CFO 7.29 Hz`, chi 36.3) but may correct an
uncertified prior only within the 5 Hz dual-chirp phantom bound, so it was rejected; the chirp
re-anchor did not land, and the receiver stayed 7.3 Hz off.

**Fix.** INV-CFO-006: the tracker keeps the handshake's dual-chirp CFO as the session reference
(`setSessionReference`, from `StreamingDecoder::setKnownCFO` at connect). Every revoke path with
no certificate restores it — established, uncertified, cold — and logs
`action=restore-session-reference`; the 0 Hz default remains only when no reference exists.

**Verification.** `StreamingSignalPolicy` (new cases); full `ctest`. GUI gate, Good@6 2 KB,
seeds 42-49, interleaved builds: the one pair whose first descriptor was lost (s43) went from
`revoke-no-certificate`, 0 frames, FAIL to `restore-session-reference`, 14/14 frames, PASS
510 bps; the other seven pairs unchanged within run-to-run spread; AWGN@20 3610, Good@20 3210,
Moderate@10 910 unchanged.

### BUG-ASYNC-ACK-ALWAYS-DROPPED (FIXED 2026-11-10) — an ACK without completed-turn provenance could never be sent

**Symptom.** Near the floor, the receiver decoded frames but the sender never heard an ACK for
them and retried to its cap (Good@6 s42 MC-DPSK: 5 ACKs dropped, `seq=13 failed after 10
retries`). On the GUI the ACK was deferred and then dropped; the headless TNC dropped it at once.

**Root cause.** `App`'s listen-before-ACK defers a tone ACK whose `inbound_group_complete` is
false while the decoder has RX evidence within `kDescriptorLostReverseTxHoldMs` (13 s), and drops
it at the defer deadline (2.5 s, or the remaining declared airtime + 0.5 s) if that evidence is
still within the hold. The evidence is the decode that produced the ACK, so the hold always
outlasted the deadline. `ultra_tnc` dropped such an ACK immediately on the same test.

**Fix.** INV-TONE-ACK-005: one shared policy (`connection_policy::decideDeferredToneAck`) for
the GUI tick and the TNC tick (the TNC now defers instead of dropping). An ACK produced by a
decode is held only by substantive decoder evidence NEWER than that decode (the peer still on
the air). The anchored-burst backstop's re-confirm keeps the age rule, because it fires about
when the sender's RTO resend begins (BUG-BACKSTOP-RACES-RTO); the first version of this fix
treated it like the rest and keyed it over the resend's anchor (Moderate@10 s43: seven times,
112 retransmissions, FAIL). `ULTRA_ASYNC_ACK_NOVELTY=0` restores the old rule.

**Verification.** CTest `ConnectionPolicy` 455/455 (`test_deferred_tone_ack_policy`). GUI gate,
interleaved pairs in one build (`ULTRA_ASYNC_ACK_NOVELTY=0` vs default): MC-DPSK pinned
(`ULTRA_FORCE_WAVEFORM=MC_DPSK`), Good@8, 2 KB, seeds 42-49 — the old rule dropped 11/11 deferred
async ACKs, the fix 0/10; frames delivered before the time limit 188 -> 234 (+24 %), and in the
four pairs where async ACKs occurred 48 -> 99 (s42 16 -> 21, s46 18 -> 33, s47 4 -> 21,
s49 10 -> 24); the other four 140 -> 135 (no async ACKs; run-to-run spread). Paired t p ~= 0.10,
sign test 4-1 (p = 0.38): suggestive at n = 8, not significant. No regression: AWGN@20 3610,
Good@20 3190 / 3210 / 3180, hardware dial 16 940-960 bps.

### BUG-BURST-OPENING-SETS-PEAK (FIXED 2026-11-10) — the burst header set every OFDM burst's level

**Symptom.** On a peak-limited transmitter (the hardware TX path; any real PA) OFDM data went out
3.2 dB below the MC-DPSK CONNECT the connect SNR is measured on, so the PAPR correction (INV-SNR-
PAPR-001) had to keep a real station on MC-DPSK up to dial 17 (90 bps). A TX recording
(`gui_qso_scenario.sh --tx-model hardware --record`) showed that most of the gap was not OFDM's
nature: in every OFDM burst the loudest sample was in the first symbol of the BURST_HEADER
descriptor, 15.3 dB over the burst RMS, while the 5-6 s of data that followed peaked at
12.3-13.3 dB. The burst is scaled to that one sample, which cost 2.0-2.9 dB of average power.

**Root cause.** A control frame is one R1/4 LDPC codeword with no interleaving, so its first
symbols carry the 20 header bytes as systematic bits. The fixed fields put the same QPSK point on
34 of the 59 carriers and they added in phase. (Data frames were already whitened: turbo whitens
its whole info block, LDPC data frames their padding.) A second, smaller outlier: one fixed symbol
of the chirp-less burst's settling fill peaked at 13.1 dB.

**Fix.** INV-FRAME-WHITEN-001: the 20 bytes of a one-codeword OFDM control frame are XORed with
`v2::kControlFrameWhitening` before LDPC encoding and restored by the receiver after decoding (by
the whitened magic; raw frames are still accepted). The settling fill redraws any symbol peaking
above a typical data symbol (10 dB over RMS). The PAPR correction's prior drops 3.4 -> 1.0 dB.
`ULTRA_CONTROL_WHITEN=0` sends the old frames. Over-the-air: a receiver older than this cannot
decode whitened control frames — upgrade both stations.

**Verification.** OFDM bursts at the hardware peak target, in-band level vs the reference:
-10.6 / -10.5 / -11.6 dB -> -8.2 / -8.3 / -8.6 dB; every burst's peak is now its own data's;
CONNECT-vs-data body gap 3.2 / 3.2 / 2.7 -> 0.8 / 1.1 / 0.2 dB. GUI gate, AWGN s42, 2 KB,
`--tx-model hardware`, correction on: dial 15/16/17 MC-DPSK 90 bps -> OFDM 770/970/960 bps, dial
18 810 -> 950, dial 14 unchanged (MC-DPSK). Default simulator unchanged (AWGN@20 3590/3600,
Good@20 3190/3210 and 3180/3180). CTest `ControlFrameWhitening`.

### BUG-SCO-NOT-TRACKED-IN-BURST (FIXED 2026-11-09) — soundcard clock drift walked in-burst frames late

**Symptom** (found by the OTASim clock offset, `gui_qso_scenario.sh --clock-ppm`). A burst group
is synchronized once and its members were sliced at the fixed frame stride, so the stations'
clock difference accumulated member after member: at 100 ppm each 59 360-sample frame slipped ~6
samples, the FFT window walked late into the next symbol (no CP protection on that side), and
member EVM fell 17.7 -> 10.8 dB across one 8-frame 16QAM R2/3 group (AWGN@20). Same on the
`ULTRA_FAST=0` arm (4-frame QPSK group: 14.5 -> 9.7 dB). Real soundcards differ by 20-50 ppm,
cheap USB dongles ~100.

**Why not just re-slice each member from its own LTS estimate:** that was tried and disabled in
May (§14.25) — on Good fading a deep-faded member's noisy estimate re-cut it at a wrong position
and took whole interleaved groups down (~50 % burst loss).

**Fix** (`src/sync/sco_tracker.hpp`, `ULTRA_SCO_TRACK`, default on). Each group's members give
(nominal distance from the anchor, total timing offset) points; a Theil-Sen line per group gives
the drift; the session slope is the mean over the last 8 groups and is applied only when it is
significant at 3 standard errors against the BETWEEN-group spread, with at least two groups.
Members are sliced at stride + round(slope x distance). A clock offset is identical in every group
and passes; a fading channel's mean-delay wander changes from group to group and does not.
Wiring: `scoBeginGroup` at the group start (`streaming_ofdm_decode.cpp`) and late join,
`scoAdvanceSlice` at every member advance, points added after each member's demodulation
(`streaming_burst_interleave.cpp`), reset at session end (`streaming_decoder.cpp setMode`).

**Verified** (GUI gate, seed 42, 7.3 Hz): tracker estimates -102.2 +- 1.8 ppm at -100 and
+98.7 +- 1.1 at +100 (AWGN); corrected groups hold member offsets within ~3 samples and EVM at
17.3-18.5 dB through member 8. AWGN@20 +100 ppm 3170 -> 3490 bps; AWGN@20 -100 ppm 50 KB 3660 -> 4030 (`ULTRA_SCO_TRACK=0` vs on); AWGN@15 -100 ppm 2720 -> 2840 (reaches 16QAM R2/3);
Moderate@20 +100 ppm 2340 -> 2510; no-drift AWGN@20 3610 (unchanged), Good@20 3200, Moderate@20
2680, with ZERO corrections applied at 0 ppm on AWGN, Good and Moderate. The first two groups of
a session stay uncorrected by design (significance needs two groups), so a short transfer whose
loss sits in its first groups (AWGN@20 -100 ppm, 21 KB: 3180) does not move. CTest `ScoTracker`.

### BUG-MCDPSK-ACK-DROPPED (FIXED 2026-11-09) — was BUG-MCDPSK-AWGN8-BIMODAL-HANDSHAKE: every MC-DPSK file ACK was dropped

**Symptom.** AWGN@8 file/message runs failed about half the time with a bimodal signature (PASS
in ~80 s, or FAIL at ~347 s after `SR-ARQ: Frame seq=0 failed after 10 retries`). On 2026-08-06
the cause was suspected to be harness carry-over between runs.

**Root cause (2026-11-09).** The bimodality is the CONNECT decision: the handshake SNR reads 7.8 or
8.0 dB around the 8 dB OFDM entry floor. At 8.0 the link takes OFDM and passes; at 7.8 it takes
MC-DPSK, and every MC-DPSK file transfer failed. The receiver decoded every frame
(`MC-DPSK continuous burst frame 3 decoded: OK 4/4 CW`) and requested a tone ACK, but the ACK had
no completed-turn provenance — an MC-DPSK burst carried no physical-end marker, and MORE_FRAG means
"the FILE continues", so the decoder learns the turn ended only ~0.9 s LATER (no continuation
header). The frontend therefore treated it as an asynchronous ACK: `shouldDeferToneBurstAck`
deferred it on decoder RX evidence held for `kDescriptorLostReverseTxHoldMs` (13 s), and with a
2.5 s defer deadline that evidence is always still fresh, so every ACK was DROPPED
(`LISTEN-BEFORE-ACK: ... ACK DROPPED (RTO covers)`, 28 per run) and the sender retried to its cap.
BRAVO's own TX recording contained no tone ACK at all.

**Fix.** The sender stamps the CRC-protected `PHYSICAL_BURST_END` marker on the last frame of every
MC-DPSK DATA turn, singletons included (`streaming_frame_policy::shouldStampPhysicalBurstEnd`,
`Connection::flushBurstBuffer`); the receiver reports `physical_turn_complete` for a marked frame on
both MC-DPSK delivery paths (`hasMcDpskTurnEndMarker`, first frame and continuation) and stops
waiting for a continuation after it. The ACK then rides the existing completed-turn path. An old
receiver ignores the marker (same behaviour as before); an old sender sends none.

**Verified** (`gui_qso_scenario.sh`, AWGN@7 → MC-DPSK DQPSK R1/4, 2 KB, seed 42, 7.3 Hz): old build
FAIL (28 ACKs dropped, 27 retransmissions, 0 bps), fixed build PASS (0 dropped, 0 retransmissions,
90 bps); a 21 KB run delivered 33 ACKs with 0 retransmissions. AWGN@8 seeds 42/43/44, all three negotiating MC-DPSK DQPSK R1/4: 3/3 PASS (two of them had failed on that path in the 2026-11-09 broad matrix, one under `ULTRA_FAST`); OFDM AWGN@20 unchanged at 1720 bps. Remaining: the 8 dB
OFDM entry floor sends a 7.8 dB reading to MC-DPSK although OFDM delivers ~2300 bps there
(`ULTRA_FAST`) — an entry-floor question, not this bug.

### BUG-GUI-DISPLAY-SLEEP-STALL (FIXED 2026-11-09) — was P1 for unattended stations

`ultra_gui` drains RX audio into the modem from its RENDER loop (`App::pollRadioRx` /
`pollOtaRx`, once per frame), and with vsync on (`SDL_GL_SetSwapInterval(1)`) SDL's Cocoa backend
waits for each swap on a CVDisplayLink, which stops while the display sleeps: both GUI-gate
stations stopped feeding audio ~2 s after start (main thread parked in
`Cocoa_GL_SwapWindow -> SDL_CondWait`, "Display Asleep: Yes"). **Fix** (`main_gui.cpp`): swap
interval 0 (and no `SDL_RENDERER_PRESENTVSYNC` on the software path); the loop paces itself at
~60 Hz with `SDL_Delay`, so nothing on the RX path waits on the display. **Verified:**
`gui_qso_scenario.sh` AWGN@20 s42 PASS 1720 bps, the vsync build's goodput (modem timing
untouched); A/B with the display ASLEEP for both runs (`pmset displaysleepnow`; gate copy holding
`caffeinate -ims`, i.e. without waking the display): vsync build FAIL, 0 bps, no audio fed; fixed
build PASS 1720 bps. (A locked but awake screen does not stall even the vsync build; the
2026-11-09 01:40 `freeze_guard` batch failures were 16 simultaneous GUI launches missing the
gate's 12 s liveness check, fixed in the batch runner by staggering lanes.) The headless
`ultra_tnc` was never affected.

### BUG-TONE-ACK-CLEAN-MISS (FIXED 2026-11-08) — a clean ACK lost to a Costas alias in its own payload

**Symptom.** GUI gate Good@15 s42 (QPSK R1/2 pinned): the group-42 tone ACK was missed in 4 of
13 runs, with the old single-tone detector and with the two-subband one alike, one RTO
(~17 s) each. OTASim's client log showed a flat, strong 408 ms burst received and pulled by the
GUI inside the armed window; the monitor logged nothing.

**Root cause (found with `ULTRA_TONE_ACK_TRACE` + `gui_qso_scenario.sh --record` +
`measure_ack_staircase analyze`).** Group 42's payload carries the exact Costas sequence
0 1 3 2 at symbols 5-8. The detector tried timing candidates only above 3x the WINDOW AVERAGE of
the Costas statistic — but the monitor's 12 ms tail window is only 27 % longer than the burst, so
that average is the ACK's own energy and 3x it exceeds every alignment except the global maximum.
When a slow fade left the preamble ~1 dB under the alias, only the alias was tried: decoded
5 symbols late (2880 samples — first misread as 60 ms of audio lost in transport), CRC fail,
every pass. ~10 % of payloads contain the sequence somewhere.

**Fix (`tone_burst_detector.cpp`).** Candidates are the LOCAL MAXIMA of the coarse statistic
(one per lobe; an alias is >= 4 symbols from the preamble, a lobe +-1 symbol), tried strongest
first above the monitor's absolute floor (min_peak_fraction x ideal peak, the gate it already
applied after decode) within the distinct-candidate budget. Ranking every coarse offset instead
of maxima let the alias lobe's slope points spend the budget. Regression test
`ToneBurstAckRoundTrip` (`costas_alias_in_payload_does_not_hide_the_preamble`): old gate 0/4,
average-free gate without maxima 3/4, final 4/4. The recorded GUI windows replay correctly.
Side effect: on noise the floor admits no candidate, so an armed pass no longer decodes the top
noise candidate — 3.8 -> 0.8 ms per pass.

### BUG-TONE-ACK-RETURN-LOSS-ON-FADING (FIXED 2026-11-08) + two latent tone-ACK defects found with it

Filed as: on ITU Good@15-20 the 4-FSK tone-burst ACK was occasionally not detected although the
receiver delivered the group and transmitted it; each loss cost a full RTO (~16-20 s, −11..−21 %
goodput on a 21 KB transfer). Three separate mechanisms, all fixed (CHANGELOG 2026-11-08
"tone-burst ACK: frequency diversity, carrier-offset prior, scannable staircase"):

1. **Single-branch fading.** A 225 Hz-wide ACK fades as ONE Rayleigh branch; its loss has a floor
   that SNR barely moves (`measure_ack_staircase`, 1000 trials: single-tone 12 ms on Moderate
   1.5 % at 20 dB, 1.0 % at 22 dB; Good 2.6 % at 12 dB). Fix: every symbol on TWO subbands
   (1325 Hz apart, the minimax of the two-path branch correlation over the ITU delays), square-law
   combined: Moderate 0.1 % at 20-22 dB, Good 0.1 % at 12 dB.
2. **No carrier-offset tolerance.** The detector probed fixed frequencies; a 7.3 Hz dial offset
   cost the 100 ms rung > 6 dB and 20 Hz cost the 25 ms rung > 4 dB and zeroed the 50-200 ms rungs
   at 0 dB. Fix: the decoder's tracked reverse-link CFO is the detector's prior, searched over its
   uncertainty on a half-bin grid (20 Hz offset with a 3 Hz-wrong prior: 25 ms at −4 dB 95.0 % =
   the 0 Hz value).
3. **Unscannable staircase floor.** `symbolMsForSNR` returned 200 ms below 0 dB (fading) /
   −8 dB (AWGN), but the production monitor scanned only 12/25/50/100 ms with a buffer too small
   for a 200 ms burst — a guaranteed miss. Fix: `kStaircaseSymbolMs` is both the staircase rung
   set and the monitor scan set; the floor is 100 ms.


### BUG-LTS-CFO-SEED-GATE (FIXED 2026-11-08) — formerly filed as BUG-COHERENT-MODERATE-DOPPLER-FLOOR

**Symptom.** Coherent QPSK on ITU Moderate had a frame-error floor that did not fall with SNR
(`measure_ack_fer`: QPSK R1/2 14.6 % @20 dB, 17.4 % @26 dB). Filed the same morning as a Doppler
tracking limit of coherent PSK — WRONG: a Doppler sweep cannot separate the two causes, because
a dual-chirp phantom also needs time variation.

**Root cause.** On multipath the dual-chirp CFO estimate (peak-position gap) carries a phantom
of up to delay_spread / (2 κ) Hz when the dominant path differs between the up- and down-chirp
(2.4 Hz for Moderate's 1 ms; measured residuals 2.4-3.1 Hz). The LTS pair measures it, but the
correction was gated on `|chirp CFO| ≥ 0.75 Hz || across-carrier CV < 0.20`: the first branch was
dead (CFO pre-correction hands the demod 0 Hz), the second false on every fading channel. The
harness chirp-seeds EVERY frame, so every frame was exposed; in the GUI the exposure is the first
group after connect and every group after a 0/N revoke (Moderate@20 s43 lost its first group in
both acquisition modes, F-today).

**Decisive control.** Sync CFO forced to the simulator's true value (`ULTRA_DIAG_FORCE_SYNC_CFO=0`):
QPSK R1/2 Moderate 0.0 % / 0.0 %.

**Fix.** `src/ofdm/lts_cfo_update.hpp` + `channel_equalizer_lts.cpp`: K·r only for an UNCERTIFIED
prior and a significant residual (t-quantile of the 3σ level on the coherence-derived σ_r). Result
= genie on QPSK, within 1-2 frames/144 of genie on 8PSK, AWGN unchanged except the 0.27 %
false-correction tail. CHANGELOG 2026-11-08; CTest `LtsCfoUpdate`. Five further CFO defects surfaced once the
simulator applied a real dial offset (OFDM 65-tap pre-correction, chirp guard falling back to an
unestablished 0 Hz, chirp search floor cutting the up-chirp peak, clamped certification, MC-DPSK
pre-shift + uncorrected continuations) — all fixed the same day, see the CHANGELOG entry
"the CFO chain, made correct for a REAL dial offset".


- 2026-08-05: BUG-STALE-SNR-SENTINEL-DRIVES-DECISIONS fixed — the "no measurement" marker
  was steering live rate decisions. IONOS rig logged three consecutive demotes
  (**R2/3 → R1/2 → R1/4**), each stamped `SNR=-10.0 dB (ofdm_broadband)`, on a link that was
  successfully transferring a file (`local_fading=0.12 AWGN`). **Root cause:** `-10.0` carries
  two meanings no consumer can separate. `kConnectSnrStaleSentinelDb` (−10.0) means "no
  measurement"; the existing comment argued it is collision-free because no frame decodes at a
  true −10 dB effective SNR. That argument justifies the ENCODING, not the CONSUMPTION — the
  sentinel is a finite float, so `isfinite()` passes and a decision consumer reads it as a
  catastrophic channel. `wireSnrDb()` returns it whenever the connect-SNR pool holds nothing
  younger than 3·Tc, and it flowed straight into `recommendCWCountForChannel()`, so a healthy
  link with a merely STALE pool got the most conservative geometry. **Fix:** separate what we
  REPORT from what we DECIDE with — `isStaleSnrSentinel()` (0.5 dB tolerance, matching the
  GUI's existing n/a render) plus the pure, env-free selector `decisionSnrFromWire()`;
  `Connection::decisionSnrDb()` delegates and falls back to `measured_snr_db_`, which is only
  ever assigned from a finite reading that passed `acceptsRateSelectionSNR()`. The wire is
  deliberately unchanged — it still sends the honest "unknown" (byte 0 → peer renders n/a),
  because reporting a frozen number is the dishonesty the freshness gate exists to prevent.
  Direction set by cost asymmetry: mistaking a real −10 dB channel for "unknown" costs nothing
  (no rung is usable there, every floor ≥ 5 dB); mistaking "unknown" for −10 dB collapses a
  healthy link. **Scope note — the first fix was 1 of 4.** A sweep of every `wireSnrDb()`
  consumer found three more decision sites (`connection.cpp:4272`, `:4336`, and
  `tryDescriptorModeSwitch()`, whose `measured_snr` parameter is fed `wireSnrDb()` by both its
  call sites). The descriptor path is the one that runs mid-file-transfer — exactly where the
  rig saw it — so stopping at the first site would have left the observed defect alive. Also
  corrected a stale comment claiming `ULTRA_WIRE_SNR_FRESH` is "default OFF" while the code
  beneath returns DEFAULT-ON since 2026-07-05; that disagreement is why the path is reachable
  in production at all. Tests: the seam is covered by unit-testing the pure selector — the test
  binaries pin `ULTRA_WIRE_SNR_FRESH` process-wide via a function-local static latch, so a
  knob-dependent Connection test cannot exercise it (that variant was written, found
  un-runnable, and removed rather than left passing vacuously). ctest 101/101.

- 2026-08-05: BUILD-PROVENANCE-STALE fixed — `ultra_gui --version` reported the commit the
  build tree was CONFIGURED on, not the code in the binary. The Mac reported
  `commit=923ce70 dirty=false` while running feature-branch code, during a rig campaign where
  binary provenance is the entire basis for attributing a measurement; caught only because
  `strings` disagreed with `--version`. `execute_process(git rev-parse)` + `configure_file`
  run once at configure time and incremental builds never re-run configure. Fixed by
  regenerating `build_info.hpp` at BUILD time (`cmake/UltraBuildInfo.cmake` via an ALL custom
  target), writing a temp and `copy_if_different` so the 6 TUs including it rebuild only when
  git state actually moved (verified: no-op rebuild recompiles 0 TUs). `kBuildTimeUtc` is now
  HEAD's COMMIT date, deliberately not wall-clock — a wall-clock stamp differs every
  invocation, defeating copy-if-different and forcing a rebuild every time. Verified: reports
  the true commit and flips `dirty` correctly across a commit.

- 2026-08-05: BUG-MESSAGE-LOST-ON-FORCED-DEMOTE fixed — an in-flight operator message was
  destroyed by a MANDATORY geometry escape (receiver-commanded / stuck-frame demote), on
  **Good@20, a clean channel**, 2 of 10 GUI matrix rows. **Root cause:** `applyDataMode()`
  failed the logical object rather than serializing old-sized fragments through the smaller
  frame builder — correct as far as it went (silent truncation is worse than loss), but it
  treated a FRAGMENTATION problem as an OBJECT problem. A geometry change invalidates the cut,
  not the content; the payload is still in hand and nothing physical requires it to die.
  **Why the obvious fix fails:** simply re-sending duplicates the message, because "record
  still active" covers both mid-flight AND fully-sent-awaiting-ACK — the classic ARQ ambiguity.
  Both sender-side variants were built and MEASURED unsound (duplicate delivery `rx = #1/#2/#2/#3`;
  then a narrowed gate that stopped firing). No sender-side heuristic resolves it: the sender
  cannot know what the receiver holds. **Fix — make the resend IDEMPOTENT so the sender no
  longer has to guess:** (1) new `PayloadType::TEXT_MESSAGE_OBJECT` = `0x04`, wire form
  `{0x04, object_id, text…}` in the message-object payload prefix — NOT in `DataFrame::HEADER_SIZE`,
  which feeds `FIXED_FRAME_OVERHEAD`/CONNECT sizing/the RX framer; (2) a rolling per-session
  `object_id` allocated at admission and held CONSTANT across re-grids; (3) receiver keeps the
  last 8 delivered ids (`delivered_message_object_ids_`) and drops a repeat in
  `handleDataPayload` before any application callback; (4) the sender re-grid is re-enabled in
  `applyDataMode()`, bounded at `kMaxMessageGeometryRegridAttempts` = 2, re-admitted at the
  FRONT of `queued_payloads_` by admission rank so the cross-class FIFO holds, gated on
  `arq_.moveEpochEnabled()` (the forced epoch bump is what makes the peer drop the stale
  partial prefix — without it the path still fails closed and disconnects). A 1-bit generation
  toggle was rejected with a counterexample: a fully lost object desynchronizes the toggle and
  the NEXT message is dropped as a duplicate = silent loss, the original bug reintroduced.
  **Also hardened:** a reassembled text object whose first byte is neither `0x04` nor the legacy
  `0x00` is now discarded with a WARN instead of being handed to the operator as content —
  that is exactly what a stitched stale-prefix object looks like. Status truthfulness holds:
  one SUBMITTED and one terminal result per object across any number of re-grids, `submitted_at`
  stamped only on the FIRST wire submission so elapsed_ms reports the operator's real wait, and
  the legacy `on_message_sent_(false)` fires only when something actually died. Binary/TNC
  payloads carry no identity and are NOT re-gridded — they still fail explicitly, and the TNC
  session layer owns their retry. Per-session scope: id counter and delivered-set cleared in
  `enterConnected()`, `enterDisconnected()` and `reset()`. Tests: 4 new deterministic
  regressions in test_connection_adaptive (re-grid delivers exactly once end-to-end; re-cut
  honours the NEW capacity on every resumed frame; the budget is bounded then fails closed with
  one attributed FAILED; receiver suppresses a duplicate by identity, delivers a distinct id
  with identical text, and handles the fragmented case) — the escape no longer depends on a
  seeded channel happening to demote. **Verification:** ctest 101/101; `tools/message_gui_matrix.sh`
  **10/10 PASS** (binary md5 `ccc7b4ed…`), every message row `msg_tx == msg_rx == msg_delivered`
  with `MESSAGE_EXACT_MATCH=1`, both file regressions `FILE_CRC_OK_COUNT=2`, and **zero**
  `msg_rx > msg_tx` (the attempt-1 duplicate signature). Crucially the matrix did not merely
  fail to reproduce the bug — **rows m2 and m3 exercised the whole path**: `Regridding 1 /
  abandoning 0 … QPSK R1/2 -> QPSK R1/4` → `Re-queued 1 message object(s)` → receiver
  `Dropping duplicate message object id=3 (97 bytes) — already delivered` (m3: `id=4, 50 bytes`),
  with `cmp` byte-identical text. That dropped duplicate IS the ambiguous fully-sent-awaiting-ACK
  case that made attempt 1 deliver twice. Zero `Abandoning active message` and zero `FAIL #`
  anywhere in the matrix. NOTE: m4/m8 — the two rows that failed originally — did NOT hit an
  escape this run (the documented non-determinism), so they are no-regression evidence only;
  the fix evidence is m2/m3 plus the deterministic unit regressions.

- 2026-07-14: BUG-MPG20-OVER-DEMOTE-R14 fixed — Good@20 read as Moderate → RX authority
  pinned QPSK R1/4 (operator: "R1/4 doesn't make sense"). **Root cause:** the Good/Moderate
  class boundary `kFadingGoodMax` sat at **0.65 — essentially ON the measured Good cluster
  center (0.62)**, giving a true-Good channel ~zero margin. On a dial-20 Good channel
  single-frame fading readings scatter to 0.74 (σ 0.129, 48-entry ledger), so the upper tail
  false-classified Moderate → the ladder's sparse Moderate column (R2/3 needs 20, R1/2 needs
  18 dB) → QPSK R1/4. The per-group RX-authority verdict (`updateRxAuthorityCommand`) used the
  RAW boundary and re-issued R1/4 every group (38× rate_hint=1 in one transfer); connect-time
  had a partial mitigation (`entryClassificationFadingIndex` σ/√N shrink) but the running
  verdict did not. **Fix:** `kFadingGoodMax` now = the maximum-likelihood midpoint of the Good
  (0.62) and Moderate (0.90) cluster centers = **0.76**, DERIVED not hand-tuned
  (`waveform_selection.hpp`). At the verdict SNR of a Good@20 channel (~17.5 dB after the +8.70
  legacy-anchor offset) the class flips Good→R2/3 instead of Moderate→R1/4. All duplicated 0.65
  class boundaries consolidated onto the single constant (connection_policy classifyChannel/
  fadingLabel/designDoppler, app.cpp fadingToQuality); the `isFading()`/`isHighThroughputOFDM`
  "significant-fading present"/conservative-window gates keep their own 0.65 (a different
  question than the class label). Cost-asymmetry backs the move up (false-Moderate = minutes of
  low-rung crawl; false-Good = one ~16 s group before the crater-demote self-corrects). Tests:
  test_connection_policy (classifyChannel(0.74)==GOOD, (0.78)==MODERATE + regression comment),
  test_waveform_policy — full ctest 87/87 green. Was independent of the keepalive, which only
  AMPLIFIED it by re-asserting the low rung (see 2026-07-14 keepalive revert).

- 2026-07-02: BUG-FILE-REQUEUE-OFFSET fixed — the live-ladder Moderate@20 data-loss root cause.
  `FileTransferController::requeuePendingChunks()` reconstructed the resume offset as
  `(chunks_acked_-1) * chunk_size_` — wrong the moment chunk_size_ has EVER changed mid-file
  (every mid-stream rate/mod move re-derives it). On the Moderate@20 gate cell the stuck-frame
  ESCAPE-drop (gate-bypassing by design) aborted 8 in-flight 16QAM chunks; the formula computed
  108×408=44064 where the true acked bytes were 34048, jumping the send cursor FORWARD 10016
  bytes (8 aborted chunks + 6.7 KB never sent). Reused seqs kept the receiver's ARQ space
  contiguous, the receiver-blind completion (count parity + cursor-at-EOF) declared done, and
  the auto-disconnect cancelled the receive — sender "Transfer complete", receiver stuck at
  expected=34048 with 16 buffered chunks. Fix: send-order ledger `tx_pending_ledger_`
  ({offset, metadata} per chunk handed to the ARQ, popped on retirement — retirement is strictly
  TX-base-order); requeue resumes exactly at `front().offset` for ANY chunk-size history;
  forward jumps impossible by construction. Companion receiver hardening (adversarial-review
  findings): `processFileData` tail-merges chunks that straddle the contiguous edge (a requeue
  resend on a CHANGED grid can start below the edge — the old whole-chunk drop lost the unseen
  tail forever), and the buffered-chunk drain is overlap-aware (covered entries drop, straddlers
  tail-append; the old exact-offset drain stranded covered entries and permanently blocked
  compressed finalization). `startSend` clears the ledger (SENDING→RECEIVING trample). Deferred
  structural sibling: BUG-FILE-ACK-IDENTITY (mixed-retirement trigger contained by
  one-logical-operation serialization; origin-tagged ARQ slots remain deferred, above). Proof: new
  test_file_transfer_controller cases (requeue-across-size-change reproduces 44064-vs-40 exactly;
  straddle-merge + covered-drain byte-exact CRC) + full 5-cell sequential gate PASS incl. the
  first-ever Moderate@20 pass (CRC-clean ×2, 1150 bps, 4 moves). See CHANGELOG 2026-07-02.

- 2026-07-02: BUG-DOPPLER-COHERENCE-MODECHANGE-WIPE fixed — the `ULTRA_RATE_ADAPT` precondition
  (2026-06-16 four-tier review): a mid-stream MODE_CHANGE could revert the Good/Moderate coherence
  verdict to the blind `fading_index` during the ~30 s re-pooling window. As-verified mechanics
  (2026-07-02 code read — the original "pool wiped every rate move" claim was PARTLY STALE): the
  decoder-hosted estimator pool + its atomics already survive `applyPendingConnectedOFDMMode`
  (waveform rebuild) and the pre-TX echo-clears (post 06-17/#67 `reset_doppler_coherence=false`
  paths); the remaining hole was that ANY modem-layer reset that does wipe the pool
  (`ModemEngine::reset`, future rebuild paths) immediately overwrote the Connection's valid verdict
  with invalid via the per-frame binding refresh. Fix per the named option: CARRY at the Connection
  layer — `Connection::setChannelCoherence` now holds the last VALID verdict while CONNECTED (the
  estimator is a cumulative mean and never un-validates on its own, so an invalid feed while
  connected can only mean "pool reset"), made safe by NEW per-connection clearing in
  `enterConnected()`/`reset()` (also fixes a latent cross-connection verdict leak). The mid-stream
  `requestModeChange` CW-count pick now routes through `coherenceAdjustedFadingIndex` (the
  CONNECT-time sites already did; remaining CONNECT-time raw-`fading_index` sites are provably
  identical there since coherence is invalid at CONNECT). Shipped with the fade-riding ladder
  default-ON (CHANGELOG 2026-07-02).
- 2026-05-13: BUG-PING-DETECTOR-001 fixed - real-HF PINGs now classify via additive chirp-lock plus LDPC-invalid PATH 2 while preserving the clean-cable/AWGN RMS-silence PATH 1.
- 2026-05-13: BUG-TNC-SESSION-001 fixed — R1 added the full RX decoder/session reset on disconnect; R2 added audio-producer quiesce/drain plus a reset-generation guard for in-flight decode callbacks, so a persistent `ultra_tnc` starts the next back-to-back PAT CONNECT from a fresh modem session boundary without stale capture backlog or stale cursor commits.
- 2026-05-08: BUG-CARRIER-LDPC-001 fixed — CarrierLDPC v1 was a new OFDM coded-bit wire image, but SP4 enabled the runtime as a local modem default instead of a negotiated peer capability. A partially upgraded Mac↔Pi pair applied the TX permutation on one endpoint while the peer decoded legacy ordering, producing the AWGN R1/2 1KB 0-ACK/15-timeout failure. The repair uses the existing `PHY_MASK_V1` capability: modern-modern CONNECT/CONNECT_ACK enables CarrierLDPC on both TX/RX; modern-legacy leaves the legacy ordering active. Synchronized upgraded hardware now passes AWGN / Good / Moderate at SNR=15 R1/2 1KB with DATA `Ncw=8` active and ACK/control `Ncw=1` inactive.
- 2026-05-08: BUG-BENCH-001 resolved — committed `fixtures/*.wav` are valid
  post-CONNECT DATA fixtures. They decode cleanly with
  `./build/decode_bench --mode bench --connected ...`; the earlier `0`-frame
  result came from running the bench in disconnected control-search mode.
- 2026-05-05: BUG-RATE-001 fixed — adaptive MODE_CHANGE panic-downshift on short Watterson-Good transfers. Hysteresis (`ADAPTIVE_PRESSURE_WINDOWS_FOR_DOWNGRADE = 2`) + lockout reduction (`ADAPTIVE_POST_DOWNGRADE_LOCKOUT_MS` 15 s → 5 s). 5-seed reproducer now 5/5 PASS with worst-case throughput improved 444 → 684 bps (no panic downgrade). See CHANGELOG 2026-05-05.
- 2026-02-12: GUI immediate TX abort control (`STOP TX`) added.
- 2026-02-12: GUI telemetry split into PHY vs effective goodput, plus ARQ health view.
- 2026-02-11: OTA control-path hardening and bootstrap safety updates.
- 2026-02-06 to 2026-02-10: ACK/control-frame decoding and ARQ robustness fixes.

For full details and commit-level history, use:
- `docs/CHANGELOG.md`
