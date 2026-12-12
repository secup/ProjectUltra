# ProjectUltra: architecture map and cleanup plan

2026-12-10, read at commit 6818c213. Nine reviewers each read one layer in full.
Status of the work: `docs/STATUS.md` (now / next / done).

---

## 0. The short version

- **The methods are mostly sound, and several are our own.** The code around them is the problem:
  - Our own methods:
    - the receiver commands the rate from measured EVM/MI per carrier (MIESM, which adapts to any SSB filter);
    - dual-listen waveform follow;
    - LLRs from measured noise;
    - a constant-envelope 16-FSK floor at full PEP;
    - two-sided Wiener interpolation from each frame's own Doppler.
  - Problems in the code around them:
    - The two biggest classes hold about 28k lines between them.
    - Decisions are made in the wrong layer.
    - The same quantity is computed 3 to 7 different ways.
    - The safety nets don't cover much of the code they should protect.
- **Biggest surprise: the replay corpus checks only the receiver.** It does not run the protocol, the rate controller or the transmitter.
  - So "replay identical" proves nothing for about half the code.
  - Step 1 builds the missing nets before anything big moves.
- **About 25 likely real bugs surfaced from reading the code** (§3). None is measured yet. Each one gets a failing test before any fix.
- **Plan:**
  - 0 land in-flight work
  - 1 safety nets
  - 2 delete
  - 3 bugs, test first
  - 4 split by layer
  - 5 research toolkit
  - 6 one wire upgrade, then a release (the release is the operator's call)
  - Features are frozen throughout; bug fixes are still allowed.
- **Split:** the Mac takes the receiver side, Windows the call side. No file has two owners at once (§9).
- **Goal for new methods:** as fast or better than the best existing systems, with ideas of our own. Inspiration is fine; copies are not (§4).

---

## 1. The modem in one picture

```
operator / host: GUI, TNC, CLI      layer 9
  session and call control          layer 8
  rate and waveform control         layer 7
  link: ARQ, ACKs, turns, files     layer 6
------------- frames (bytes) -------------
  receiver orchestration            layer 5
  FEC, framing, wire format         layer 4
  PHY: MC-DPSK, 16-FSK, OFDM, tone  layer 3
  sync and acquisition              layer 2
  radio: TX chain, audio, PTT, CS   layer 1
------------- 48 kHz audio -------------
radio
```

Each layer is described in its card in §8: what it does, what is wrong, what is missing, its target shape, its first cleanup slices, and where new methods plug in.

---

## 2. Problems every layer shares

1. **The safety nets cover part of the code.**
   - Replay covers the receiver only.
   - Rate decisions cannot be replayed.
   - Transmitter output is not pinned by any test.
   - `Connection` is tested only through a friend struct, used 1,246 times.
2. **Nothing answers "whose frame is this?"**
   - The burst descriptor carries no address.
   - In-session control frames are acted on from any sender.
   - Frames meant for another station feed our SNR pool and keep a dead link alive.
   - Frames found by the listener decoder carry the primary decoder's SNR.
   - A third station can overwrite our peer's VOX release.
3. **Three clocks.**
   - Wall clock: carrier sense, 11 reads inside `Connection`, decoder gates.
   - Modem sample count.
   - The frontend's elapsed ms.

   This rules out faster-than-real-time tests and makes replay drift.
4. **Hand-written reset lists that disagree.** `Connection` has 2, OFDM has 2, MC-DPSK resets only partly, and `ModemEngine` carries call state over into the next call.
5. **Decisions in the wrong layer.**
   - The modem picks the handshake frame form.
   - The decoder holds session rules: half-open answers, PING plausibility, the ALC verdict.
   - The frontends hold session policy and the whole transmitter.
   - The protocol packs bit layouts.
6. **One quantity, several computations.**
   - CFO: 7 copies.
   - Noise floor: 3 estimators. (Foundation 3, 2026-12-10: one floor, the carrier sense's, INV-NOISE-FLOOR-001; the per-frame gap stays as the frame's local noise.)
   - In-band filter: built ad hoc in 10 or more places.
   - SNR scales: about 10. Their offsets (5.4, 6.5 and 2.9 dB) are tied to the TX chain.
   - Fading classifier: 2.
   - Timeouts: 4 formulas.
7. **The wire format has no home and no version.**
   - Bit layouts live in 10 or more files.
   - There is no version field, so an incompatible build just fails CRCs.
8. **GUI and TNC are different radios.**
   - These exist only in the GUI: ALC, the carrier-sense defer, PAPR learning, PTT order and the half-duplex rule. So the TNC sweep measures a different transmitter.
   - The GUI-on-a-real-radio path runs in no gate: capture stop, echo clear, PTT before audio.

Also: 42 `ULTRA_*` switches are read deep in the code; about 60 dated design docs sit in `docs/`; and CLAUDE.md has grown into a history log.

---

## 3. Likely real bugs (from reading; each needs a test first)

**A. Call side (Windows)**
- **A1** In-session frames are never checked for the sender (`connection_arq.cpp:389`).
  - DISCONNECT, MODE_CHANGE, TURNOVER and NAK are acted on from any station.
  - A late DISCONNECT retry from the last contact can close the next session.
- **A2** A third station's CONNECT silently cancels our outgoing call, and the host is never told (`connection_handlers.cpp:309-335`).
- **A3** Once the handshake is confirmed, the same peer can't reconnect: it gets a busy NAK. An idle session never ends.
- **A4** The entry SNR pool and link liveness use frames not addressed to us, and every frame enters the pool twice.
- **A5** A third station rewrites our peer's VOX release, and the release is never cleared between calls.
- **A6** Rate problems:
  - one failed startup probe caps the whole QSO at QPSK R1/2 (`connection_rate.cpp:516-521`);
  - the latent controller's bins stop at 25 dB, so they never credit 64QAM R3/4;
  - an escape from 32QAM or 64QAM R2/3 asks for R1/2, which is not a ladder rung.

**B. Receiver side (Mac)**
- **B1** On a real radio the GUI clears the decoders at every transmit, which wipes the MC-DPSK CFO lock at each turnaround (`modem_engine.cpp:1395-1430`). No gate runs this path. **Fixed 2026-12-10 (e27fe328, INV-RX-KEYED-001, BUG-GUI-RADIO-TX-CAPTURE-GAP):** a keyed station's receiver is fed zeros at its sample clock and no decoder is reset for a transmission; `gui_qso_scenario.sh --radio-path` runs that path (A/B: the radio path now equals the sim path; before it AWGN 20 -46 %, 500 Hz -28 %).
- **B2** Possible hang after long uptime. A float phase-wrap loop (`ofdm_chirp_waveform.cpp:1372`) never ends once the phase passes 2^27 rad: about 59 h at a 100 Hz offset without a reset, or about 34 days at 7.3 Hz. The first test is whether any path (a monitor station, for example) runs that long without a reset. **Fixed (15bf4d73):** `OFDMChirpWaveform::cfoPhaseAtSample` takes the cycle count's fraction in double and wraps it with `std::remainder`; no loop.
- **B3** The 500 Hz chirp lead uses the wideband value (1,000 samples instead of 2,400), so the up-chirp peak is lost above about +21 Hz. **Fixed 2026-12-12 (INV-CHIRP-003, BUG-NARROW-CHIRP-LEAD-WIDEBAND):** the lead is the chirp's own, κ × its acquisition range.
- **B4** The descriptor is unaddressed (CRC-16, no session hash), so another QSO's descriptor can reconfigure our receiver.
- **B5** The CFO ingest clamp is 2 Hz, while the LTS correction may legally move up to 4.8 Hz. A correct 4 Hz correction arrives as 2. **Fixed 2026-12-12 (INV-CFO-FRAME-001):** the clamp is gone and every OFDM frame feeds the tracker one reading by one rule (`frame_cfo::read`: the demodulation CFO plus the pilots' slope when significant; a decoded frame certifies it when the slope certifies). The Layer 5 decode-path inventory found the same quantity under four rules (control first peek, lone, group head / late join, member), so this is also the first concern of the one-decode-path work (Layer 5 slice 6).
- **B6** Thread hazards:
  - callbacks are rewired while the decode thread may be calling them. **Fixed 2026-12-11 (Layer 5 slice 4, 203c8a31, H1,
    INV-DECODER-CALLBACKS-001):** each decoder's callbacks are installed once, before its thread runs; the
    engine's targets are read at call time (`CallbackSlot`);
  - nested ring mutexes (a latent deadlock). **Fixed 2026-12-12 (INV-RX-LOCK-ORDER-001):** the one cycle
    was the dual-listen chirp hint, sent under the sender's ring lock to the other decoder, which locks
    its own (the same code on both decoders: opposite orders); it is now sent after the lock. Every
    other nesting runs one way. The decoder pair's slot pointers are read through atomics (a data race
    on the listener's first creation);
  - the TX filter is rebuilt without the TX lock while a transmission renders. **Fixed 2026-12-12
    (INV-TX-FILTER-001):** a transmission filters with its own copy of the published design.
- **B7** Frames found by the listener or idle decoder reach the protocol carrying the primary decoder's SNR and fading. **SNR fixed 2026-12-10** (INV-SNR-READING-001), **fading fixed 2026-12-11** (`SnrReading::fading_index`, the source decoder's; BUG-IDLE-RECEIVER-CONNECT-NO-FADING). Left: the binding's Doppler coherence verdict (`setChannelCoherence`) still reads the primary decoder - OFDM-only, and a listener's frame that moves the session flips the pair first; a listener's OFDM control frame that does not would carry the primary's verdict.
- **B8** D8PSK can be selected in settings but is broken end to end.
- **B9** The light-sync thresholds are keyed on QPSK/BPSK, so 8PSK through 64QAM get the non-coherent thresholds. **Fixed 2026-12-11 (4f8d74b0, BUG-LIGHT-SYNC-THRESHOLD-BY-MODULATION):** the rule reads only the grid and the window; GUI A/B neutral.
- **B10** On the decode thread, every failed OFDM data frame at a rate other than R1/4 rebuilds the LDPC decoder twice, about 50-75 ms on a Pi 5. This is a salvage path for a frame type that was deleted. **Fixed 2026-12-11 (eb5bc532, Layer 5 slice 1):** the session-rate tries are deleted; the R1/4 salvage stays.

**C. Transmitter, PTT and simulator fidelity (both)**
- **C1** PTT timing is right only because of audio buffer latency.
  - The GUI unkeys 50 ms after the SDL queue empties, with up to 170 ms still unplayed.
  - The TNC keys PTT after the audio is queued.
  - The rig control (rigctld) latency is never measured.
- **C2** While keyed, the GUI on a real radio stops capture, but reply timing counts fed samples. The reply window is therefore late by the TX length (unmeasured).
- **C3** The simulator over-credits the software ALC. It pins the noise while the drive raises the peak, and models no PA. Every ALC step-up buys SNR in the sim that a full-PEP rig would not give.
- **C4** The TNC transmits differently from the GUI: no ALC, no carrier-sense defer, a fixed PAPR prior, and a 200 ms PTT tail instead of 50 ms.
- **C5** State derived from PING/PONG survives between calls (CFO seed, the fast-CONNECT decision, the CONNECT counter). The PING removal must take these over.

---

## 4. Where we stand, and where "better" comes from

**Measured today (GUI gate, `docs/PERFORMANCE_HISTORY.md`)**
- Wideband top speed is 5.1 kbps (32QAM R2/3 at AWGN 20-25 dB); the rung's raw rate is 7.1 kbps. ITU Good at 20 dB averaged about 2.15 kbps (2026-11 measurement).
- 500 Hz top speed is about 0.95-1.09 kbps.
- Lowest working SNR:
  - 16-FSK: -12 dB AWGN, -8 dB Good;
  - OFDM: from about 3 dB AWGN, about 5 dB Good;
  - 500 Hz: -3 dB.
- Time to connect: 11.0 s wideband, 18.0 s at 500 Hz.

**The physical ceiling.**
- At 20 dB over the 2.77 kHz occupied band, Shannon gives about 18 kbps.
- At high SNR the gap comes from the rung ceiling, overhead and turnarounds, not from the channel.
- At the low end, the tone ACK limits the session, not the data (about -10 to -12 dB).

**The rule: inspiration yes, copies no.** We study what exists and derive our own methods from first principles. A method is adopted only if it beats the incumbent on the standard score (§7). No ported code, no ported wire formats.

**Ideas for doing better.** Each is a hypothesis, not a result, and each goes through §7. Ordered by cost:

*Receiver-only (no wire change):*
- Soft-decision tone-ACK decoding. Estimated about 2 dB where the ACK sets the floor.
- One CFO estimator with variances that fuses the chirp, LTS, CPE and tone readings, replacing clamps and medians.
- MC-DPSK LLRs on the 1/σ² law, with a calibration test, so combining across copies is weighted right.
- Rate candidates in shadow mode. The receiver commands the rate, so any new rate controller stays wire-compatible.
- A streaming chirp matched filter: less CPU on Pi-class hosts, less load-shedding.

*Link and timing (no wire change):*
- One airtime model, including measured device and PTT latency. A code comment estimates about 1.1 s unmodelled per turnaround; measure it.
- An airtime ledger that says where every second of a session goes (missing today).
- Turn fairness by airtime; a retransmission timer that learns, or none at all.
- MC-DPSK/OFDM crossings decided on the same EVM/MI evidence as the rate.
- Credit 64QAM R3/4 at high SNR.

*One batched wire upgrade, version byte first:*
- Incremental redundancy: a resend carries new parity, not the same bits (the turbo rate matcher already supports this). Plus combining after regrouping.
- An addressed descriptor at zero cost, by pinning the session hashes as known bits.
- 16-FSK without the unused DPSK training (about 192 ms per frame), with orthogonal tones.
- Gray-labelled DQPSK.
- A one-codeword CONNECT: half the robust CONNECT airtime, or about 3 dB more margin.
- A stronger tone-ACK code, one compact header for both waveforms, and cross 32QAM (about 1.1 dB more minimum distance).

---

## 5. The plan

**Rules for every slice**
- One purpose per slice; it merges on its own.
- A **neutral** slice must reproduce every applicable net exactly:
  - replay (receiver);
  - TX golden vectors (transmitter);
  - rate decision trace (rate);
  - protocol trace (session and link);
  - plus ctest, and the TNC sweep for protocol or simulator changes.
- A **behaviour** slice needs:
  - a failing test first;
  - a GUI paired A/B with an A/A arm, on several seeds, across the whole matrix;
  - CHANGELOG, KNOWN_BUGS and MAP entries.
- Nothing is built for one modulation, channel or SNR; derive it instead (CLAUDE.md, ADAPTIVITY).
- No new env switches. Experiments go in the variant registry, and every variant has an expiry date.

**Step 0: land in-flight work.** The Windows queue (landings 4+5 plus the anchor fix) lands as one rebased branch, gets one proof, then goes to main.

**Step 1: safety nets** (nothing big moves before these exist)
- Mac:
  - **N1** TX golden vectors: air bits and an audio hash for every TX entry point × waveform × rung × VOX setting, plus both normalizers.
  - **N4** Scored replay with a versioned corpus manifest.
- Windows:
  - **N2** Rate decision-trace golden test: recorded observation sequences in, the command sequence pinned.
  - **N3** Protocol trace harness: two `Connection`s on an injected clock over a frame channel with airtime, half-duplex, VOX and loss, ending in a golden event trace.
  - **N5** Env registry: name, class and default for every switch; non-default values stamped into the journal and `summary.env`.

**Step 2: delete.**
- Each layer card lists its dead code. Respect the REMOVAL_BACKLOG KEEP lists.
- PING/PONG removal (Mac, already designed). The CONNECT opens the call. It must take over the 7 things PING does today:
  - the counter reset;
  - the fast-CONNECT decision;
  - the CFO seed;
  - bandwidth detection;
  - the bare-chirp window;
  - collision handling;
  - the close-grace gate.

  This is a behaviour change, with its own gates.

**Step 3: bugs, test first.** §3, most dangerous first: A1, A2, B2, B1, A4, C1.

**Step 4: split by layer** (neutral; pure tables first, because they unblock the rest)
1. The tables:
   - `wire/` (every bit layout);
   - `RungCatalog` (one entry per rung; landed 2026-12-10 as `src/protocol/rung_catalog.hpp`,
     INV-RUNG-001, with the measured per-rung tables - EVM threshold, MI gap, latent thetas, TX crest
     gap, MC-DPSK margins; R1b the connect anchors, the ladders built from them, the speed order
     and up/down. Frame geometry stays a rule over modulation and rate. Open, to settle on evidence:
     two "dense" rules (burst ceiling: index >= 8PSK R2/3; window: rate >= R2/3), two 16QAM R2/3
     Good 50 % points, the 500 Hz session commanding the wideband set);
   - `LinkTiming` (one airtime model; its TX half, `ultra::airtime`, landed 2026-12-10 as foundation 4,
     INV-AIRTIME-001 - the protocol's models move onto it with L6's round_timing);
   - `SnrScale` (every cross-scale constant, pinned by tests).
2. Explicit state:
   - `FrameState`, `CallState`, `SessionState`, reset by assignment;
   - `ModemEngine::beginCall` / `endCall`.
3. One event path:
   - `RxEventSink` feeding one protocol thread;
   - `LinkObservation`;
   - a provenance tag on every received frame.
4. The two god classes:
   - `StreamingDecoder` → `FrameReceiver` per waveform family, `HypothesisRunner`, `AcceptancePolicy`;
   - `Connection` → `CallSetup`, `SessionSupervisor`, `TransferEngine`, `RateController`, `WaveformFollow`, `ArqEngine` adapter.
5. One station:
   - `StationRuntime` and a shared `Transmitter` for GUI and TNC;
   - an `AudioPort` interface;
   - a TX chain that every TX entry point and every tool calls.

**Step 5: research toolkit** (§7). Starts alongside Step 1 and grows with each split.

**Step 6: one wire upgrade.**
- W1: a version byte plus a capability extension, first.
- Then only the items from §4 that won on measurement.
- It ships together with the three unreleased wire breaks already on main (station-id, FILE_CANCEL id, callsign widening).
- The release itself is the operator's call.

---

## 6. Docs and comments (runs through every step)
- **Living docs:**
  - this plan;
  - `STATUS.md`;
  - `INVARIANTS.md`;
  - `MODEM_INFRASTRUCTURE_MAP.md`;
  - `CHANGELOG.md`;
  - `KNOWN_BUGS.md`;
  - one short design note per layer when its split lands.
- **Archive:** the ~60 dated design docs move to `docs/archive/designs/`.
- **Code comments** say what the code does and why, in present tense. Bug history (598 `BUG-` references in comments) moves to the CHANGELOG.
- **CLAUDE.md** shrinks to rules plus pointers.

---

## 7. Research toolkit: how a new method gets tried

1. **Variant registry.**
   - One binary, `--variant slot=name`.
   - Slots: acquisition, CFO tracker, channel estimator, equalizer, LLR model, decode order, rate decider, ARQ/ACK/turn policy, PeakShaper, carrier sense.
   - Typed and recorded in the journal; an unknown name is an error.
   - Every experiment carries an expiry date that fails CI, so clutter can't come back.
2. **Scored replay.**
   - Scores: decode yield, false frames, tone-ACK detection, CPU ms, per-stage counts.
   - Oracle metrics: channel-estimate error against the true H, and LLR mutual information and BER against the TX bits.
   - A versioned corpus:
     - a manifest pinned to the wire version;
     - several seeds;
     - a stored channel recipe, so it re-records itself after a wire change;
     - a tier of on-air recordings.
3. **Fast closed-loop harness.**
   - Two full stations in one process on a virtual sample clock, 10-50× real time and bit-reproducible.
   - It swaps only the audio device and the clock, never the PHY wrapper.
   - An agreement test pins it to the GUI gate, which stays the final judge.
4. **Truth sidecar.**
   - OTASim writes the true frame start, the CFO per pair, ppm, SNR and fade state.
   - That gives CFO and timing errors and false-lock rates per stage.
5. **ab_race + ab_report.**
   - Seed-paired, interleaved arms, each run isolated, provenance recorded.
   - Bootstrap confidence intervals and a Wilcoxon test (Fisher for pass rates).
   - Verdict: better, worse or inconclusive, plus the n needed.
6. **Standard score.**
   - A fixed matrix: AWGN, Good, Moderate, Poor, low-SNR MC-DPSK, 500 Hz, QSB dip.
   - Geometric-mean goodput, reliability and duty cycle.
   - Appended automatically to PERFORMANCE_HISTORY.
7. **Event journals instead of regexes over human logs:** RxEvent, SyncTrace, LinkObservation, link events, airtime ledger.
8. **Benches:**
   - one FER bench over the production codes × channel models;
   - `sync_bench` (ROC against the false-lock budget);
   - `cs_bench` (detection vs SNR, false-busy per hour);
   - `rate_replay` (counterfactual).

Each layer card names its own plug-in seams. Each seam carries today's code as its first implementation, so production does not change when a seam lands.

---

## 8. Layer cards

### Layer 1: Radio interface (TX chain, audio, PTT, carrier sense)
- **Does:** turns waveforms into what a peak-limited SSB transmitter keys, and turns capture into the stream the decoders and carrier sense read.
- **Wrong:**
  - It has no home: it is spread over `ModemEngine`, App, ultra_tnc, AudioEngine, `src/ptt`, `src/audio`, `src/dsp` and `src/radio` (the level code and the PAPR clip, in `src/sim` until slice 4).
  - The transmitter exists twice (GUI and TNC).
  - Five TX entry points each assemble the shaping chain by hand, in different orders.
  - The production level code lived in `ultra::sim` (`ultra::radio` since slice 4; it still builds into the `ota_channel_core` library).
  - The 50-2950 Hz filter is built in 10 or more places, and three estimators measure the same noise floor.
  - Dead code (checked in slice 2; the list it was written with was partly stale):
    - `setRxMuted` is gone (2026-12-10, e27fe328: `AudioEngine::setRxKeyed`, INV-RX-KEYED-001);
    - the PAPR-reduction setting clips no session frame. It clips one transmission: the F2/F3 test pattern, whose OFDM frame is labelled DQPSK;
    - F1-F3 keyed the transmitter in the release GUI, and F7 fed a recording into the live receiver (`App::render`) - fixed 2026-12-11, BUG-GUI-FKEYS-KEY-TX: the keys act only in -sim, idle and unkeyed.
- **Missing:**
  - a PTT/T-R timing model and latency calibration;
  - a sample-timeline contract (overflow and capture stop drop audio silently);
  - a TX→channel→RX loopback through the production TX chain;
  - ADC clip detection and rig telemetry.
- **Target:** `src/radio/`:
  - `AudioPort` (SDL, OTASim, WAV, loopback);
  - `RxFrontEnd`;
  - `CarrierSense` separate from `NoiseFloorService`;
  - a `TxConditioner` pipeline (lead-in → band limit → `PeakShaper` → chirp lift → level);
  - a shared `Transmitter` with a `PttSequencer`;
  - one `RadioTiming` model, also used by the protocol's airtime model.
- **First slices:**
  1. N1 TX golden vectors (done: 55780981, re-pinned at the 11-character callsign c4948f82).
  2. Dead code (done: 2c57b917).
  3. Move serial PTT into `src/ptt` (done: 3a859b0b).
  4. Rename the normalizer out of `sim` (done: 05f81ec9).
  5. Take the TX lock in `rebuildFilters` (done 2026-12-12: the filter is a published design each
     transmission copies, INV-TX-FILTER-001).
  6. One in-band FIR factory.
  7. `TxConditioner`.
- **Seams:**
  - a `PeakShaper` strategy that publishes its clip model;
  - `CarrierSense` and `NoiseFloorService` interfaces on the sample clock;
  - the loopback port;
  - `cs_bench`.

### Layer 2: Sync and acquisition
- **Does:**
  - cold dual-chirp acquisition;
  - connected structure detection and warm LTS;
  - multi-stage CFO with certificates and steps;
  - clock-offset slicing.
- **Wrong:**
  - CFO is held in 7 copies, and every decoder slot tracks the same link on its own.
  - 5 near-copies of "re-demodulate at a hypothesis, adopt on CRC".
  - Two phantom bounds disagree at 500 Hz.
  - Hand light-sync thresholds sit beside the principled LTS-pair noise threshold.
  - Protocol side effects run under the ring lock.
  - Decode metrics live in the sync file.
- **Missing:**
  - one CFO state estimator with variances;
  - one time/frequency model per link;
  - cheaper chirp search (four 128k FFTs and 5 MB of allocations per detect).
- **Target:**
  - pure detectors returning candidates with σ and false-alarm probability;
  - a private search planner;
  - `FrequencyTracker` with one phantom-bound function;
  - a `LinkSync` per peer, shared by the decoders.
- **First slices:**
  1. Dead code and comments (done: 8db21e69).
  2. Split `signal_policy.hpp` (done: b1c60206).
  3. Move the metrics out (done: 15153d3d).
  4. Reuse the ChirpSync buffers (done: e61601f9).
  5. One phantom-bound function (done 2026-12-12: `sync::chirpPhantomBoundHz` from the chirp's own
     autocorrelation, INV-CFO-PHANTOM-001; the tracker's 500 Hz bounds were 30-40 % tight).
  6. A `StepHypothesis` helper (OFDM part done 2026-12-12: `cfo_step::finest` chooses the hypothesis of
     every OFDM site - control-first frame, burst member, lone frame - as the frame's finest reading,
     BUG-CFO-STEP-COARSE-READING-ADOPTED; the five "re-demodulate, adopt on CRC" bodies and the
     MC-DPSK chirp sites are still separate).
  7. Phase wrap in double (B2) (done: 15bf4d73).
- **Seams:**
  - `IAcquisitionDetector`, `IFrequencyTracker`, `IClockTracker`;
  - the SyncTrace journal;
  - the truth sidecar;
  - `sync_bench`.

### Layer 3: PHY waveforms
- **Does:** bits ↔ audio for MC-DPSK, 16-FSK, coherent OFDM (wideband and 500 Hz) and the 4-FSK tone ACK; on receive, returns LLRs plus channel observations.
- **Wrong:**
  - `IWaveform` has 64 virtual methods (67 before slice 1), and the decoder downcasts 28 times.
  - 16-FSK is a flag inside DPSK: it sends unused training, and its tones are not orthogonal.
  - LLR laws differ: 1/σ for DPSK, 1/σ² plus a stack of inflation factors for OFDM.
  - The DQPSK map is natural binary, not Gray.
  - D8PSK can be selected but is broken.
  - The carrier interleaver is still named "CarrierLdpc" in the wire format, `fec/` and `gui/modem` (Layer 3's names went in slice 2), runs on turbo frames, and covers wideband only.
  - Its reset relies on rebuilding objects.
  - It computes every FFT twice per data symbol.
- **Missing:**
  - soft tone-ACK decoding;
  - an MC-DPSK LLR calibration test;
  - carrier interleaving and a derived pilot grid at 500 Hz;
  - one home for the SNR scale constants.
- **Target:**
  - `phy/core`: `ConstellationSpec`, the LLR contract, `SnrScale`;
  - `phy/ofdm`: geometry, tx, rx split into Frontend / Estimator / Equalizer / LlrModel / Observers;
  - `phy/mcdpsk`, `phy/mfsk` and `phy/tone_ack` as separate modules;
  - a thin `IWaveform` (about 15 methods) with typed capability queries.
- **First slices:**
  1. Dead code (done: 9db2f100).
  2. Names and comments (done: 30383f15).
  3. One source for the duplicated tables (done: fac271a8).
  4. `SnrScale` (done: 1e49b7e4).
  5. One frame state per demodulator.
  6. The geometry module.
  7. Move the interleaver to `fec/` (already there: `src/fec/carrier_ldpc_interleaver.*`; the "CarrierLdpc" name is still open).
- **Seams:**
  - `IChannelEstimator`, `IEqualizer`, `ILlrModel`, `IFrameObserver`;
  - an injected `IOracle`;
  - a span-level waveform interface, so a new modulation needs no protocol edits until it is adopted.

### Layer 4: FEC, framing, wire format
- **Does:** protocol messages ↔ coded air bits:
  - CRC and session binding, whitening, interleaving;
  - LDPC and turbo;
  - tone-ACK codes;
  - chase combining.
- **Wrong:**
  - The wire format is spread over 10 or more files (one home since slice 5, `src/wire/`) and has no version.
  - The encoder picks the FEC by sniffing bytes.
  - Three LDPC decode schedules exist.
  - The two compact layouts disagree on rate semantics.
  - The CONNECT byte patch appears twice (one builder since slice 4, `v2::connectWireImage`).
  - It decodes OFDM frames that no longer exist on the air.
- **Missing:**
  - incremental redundancy (combining across regrouping done 2026-12-12: a failed OFDM DATA frame is held and its
    resend, in any group at any position, combines with it, INV-OFDM-HARQ-001);
  - an addressed descriptor;
  - versioning;
  - soft tone-ACK decoding;
  - time diversity for control tokens.
- **Target:**
  - `wire/` (every layout, static asserts);
  - `fec/FrameCode` (turbo and LDPC behind one interface, one LDPC decode service);
  - `framing/` (FrameEncoder from a `TxFrameSpec`; FrameDecoder with a soft history keyed by ARQ identity).
- **First slices:**
  1. TX golden vectors (done: N1, 55780981).
  2. Dead API (done: 892311ea).
  3. Resolve the CW1+ KEEP conflict.
  4. One CONNECT wire image (done: e933a782).
  5. Layouts into `wire/` (done: ea45ec48).
  6. One scrambler (done: d1148ca6; five different sequences, none merged: MAP 5z).
  7. One LDPC service with a per-rate cache (B10).
- **Seams:**
  - a `FrameCode` registry negotiated by wire code id;
  - a FEC-input trace from replay;
  - one FER bench.

### Layer 5: Receiver orchestration
- **Does:** fans audio out to up to 3 decoders, runs a 35-stage hypothesis chain per frame, assembles bursts, and publishes evidence to the protocol.
- **Wrong:**
  - It is about 15k lines:
    - 56 atomics and 6 mutexes;
    - about 45 state setters and 16 callbacks pushed in;
    - the protocol running on up to 5 threads.
  - MC-DPSK code lives in the OFDM file (its whole functions moved out in slice 2; its branches inside
    the stages both families run remain).
  - Session rules live in the receiver.
  - Duplication: CFO re-demod ×6, rung search ×5, combiners ×3 (readiness sizing ×2 is one function
    since slice 3).
  - Hazards H1-H9 (B1, B6, B7). H1 (callbacks rewired under a running decode thread) fixed 2026-12-11 (slice 4, 203c8a31). H6 (the per-TX echo clear) is gone since 2026-12-10 (the keyed receiver gets zeros, B1). H5 (the codeword count changes between readiness and decode, set from another thread) is real: `holdTruncatedBurstFrame` still guards it (slice 3). H7 fixed 2026-12-11 (a frame's fading is its own decoder's). H8 fixed 2026-12-11 (`framePeerEvidence`: only the peer's frames set its CFO and handshake state). A tenth, found 2026-12-12: the GUI and the TNC declare the modem before StationCore and the protocol, so they died under the running receiver (BUG-RX-SINK-SHUTDOWN-UAF); fixed the same day, `~StationCore` ends the receiver first (INV-RX-SHUTDOWN-001).
- **Missing:**
  - per-stage telemetry;
  - a CPU budget across hypotheses (measured since 2026-12-12: the hypothesis ledger, INV-RX-HYPOTHESIS-001, logs
    each hypothesis's attempts, decodes and time; over the 15-run HARQ A/B the whole retry stack cost ~1.6 s of
    decode time, the half-open CONNECT retry 473 ms for nothing decoded, the control first peek 437 ms for 66
    frames; no budget enforced yet);
  - coverage of the hardware path;
  - one protocol thread;
  - parity at 500 Hz (no listener).
- **Target:**
  - `RxFrontEnd`;
  - an `RxSessionContext` snapshot;
  - a `FrameReceiver` per family plus a small core loop;
  - `HypothesisRunner` (under a budget) and `AcceptancePolicy` (every threshold derived in one place);
  - `RxEvidence` carried in each event;
  - `RxEventSink` drained by one thread;
  - `RxRouter`.
- **First slices:**
  1. Dead code (done: eb5bc532).
  2. File moves (done: 648cf60c).
  3. One readiness function (done: 10c61e5a).
  4. Install the callbacks once, H1 (done: 203c8a31).
  5. `RxEventSink`: 5a one event stream, each event carrying its evidence, and the failed-frame report
     (done 2026-12-11, INV-RX-EVENT-001); 5b the stream delivered on one thread, the receiver's
     dispatcher (done 2026-12-11, INV-RX-THREAD-001).
  6. One per-frame pipeline (was "`HypothesisRunner`"). A read-only inventory (2026-12-12) found the
     receiver's decode paths - lone frame, control-first peek, group head, late join, burst member,
     MC-DPSK first/continuation, half-open CONNECT, rung trial / monitor ladder, CW0 escalation - ruling
     each per-frame concern differently. Each concern below becomes one function every path calls; a
     behaviour change is proven on its own (GUI A/B), the moves are neutral (replay):
     - **CFO feedback** (done 2026-12-12, INV-CFO-FRAME-001, B5): one reading (`frame_cfo::read`), one
       store, a failed frame moves nothing, a decoded frame certifies by one criterion. Before: control
       first peek read the slope and certified, data frames stored a 2 Hz-clamped demodulation CFO, a
       lone data frame never certified, a 1-codeword control salvage kept the failed demodulation's
       walk, a failed member's reading was the next member's CFO, a frame read twice moved 2 + 2 Hz.
     - **CFO-step hypothesis:** the group head and a late join never get it (decoded at group end only);
       `slope_alone` on the lone path only; a waveform reset before the re-demodulation on the lone path
       only.
     - **Metrics, once per demodulation, before any recovery re-demodulates:** the descriptor reads no
       metrics; the head and late-join templates never feed Doppler; the fading latch's timing gate
       runs on lone frames only (members latch every frame); a failed lone frame reports the LAST
       demodulation's metrics (a 1-codeword salvage, a step re-demodulation); a Frame event's
       `fading_index` is the decoder's latch, stale on control-first and MC-DPSK frames.
     - **Delivery, one function:** `deliverControlFirstFrame` skips `stampRxSubstantive` (the ack-repeat
       cancel gate) that `deliverDecodedFrame` runs; `result.cfo_hz` means four things (post-feedback,
       step, certified, chirp) and becomes the peer's CFO.
     - **Once per frame:** a rung-trial group head is decoded twice (placeholder stored, decoded again
       at finalize); a rung trial holding feedback skips it when the frame decodes as control.
     - **Evidence to the protocol** (with Windows, `modem_protocol_binding.hpp`): one `FrameEvidence`
       per demodulated frame carried by Frame, FrameFailed and each Group member (today 5 parallel
       vectors), one binding feed; today the EVM selector sees only group members and the Doppler
       coherence only lone frames.
  7. Split `DecodeResult`.
- **Seams:**
  - a `FrameReceiver` registry;
  - `HypothesisPolicy` and `AcceptancePolicy`;
  - `RxVariant` set at construction;
  - the RxEvent stream as the only output.

### Layer 6: Link (ARQ, ACKs, turns, files)
- **Does:** one selective-repeat engine for every waveform, tone ACKs, bursts and turn control, and file/object transfer.
- **Wrong:**
  - Three timing regimes are bolted onto one engine through per-waveform branches.
  - Four timeout formulas disagree; the receiver re-derives the sender's deadline from a hand copy.
  - The ARQ builds DATA frames and owns the code rate.
  - A control-frame ACK plane that production never uses (the tests exercise it instead).
  - The retransmission timer is decorative.
  - Turn fairness ignores the rate: 1 KB is 400 s at 16-FSK.
- **Missing:**
  - a per-round efficiency metric;
  - swappable policies;
  - airtime fairness;
  - resume across sessions;
  - message compression.
- **Target:**
  - `LinkTiming` (one struct per geometry, read by both ends);
  - `ArqEngine`, `FrameCodec`, `AckCodec`;
  - a typed `AckReport` plus `AckSideband`;
  - `AckPolicy`, `BurstPlanner`, `TurnPolicy`, `ObjectTransport`.
- **First slices:**
  1. Dead code.
  2. Env read once.
  3. One slot reset.
  4. One send path.
  5. Typed `AckReport`.
  6. `LinkTiming` verbatim, with a table test.
- **Seams:**
  - `ArqEngine`, `AckPolicy`, `TurnPolicy`, `BurstPlanner`;
  - a per-session link profile;
  - a link event journal;
  - an in-process link harness.

### Layer 7: Rate and waveform control
- **Does:** picks the waveform and entry rung at connect; in session, the receiver commands rungs in the tone ACK, plus the MC-DPSK↔OFDM crossings.
- **Wrong:**
  - 12 independent deciders, each with its own model; conflicts are settled by call order.
  - 8 setters must be called in a fixed order.
  - The rung word is built by three successive overwrites.
  - The "steady" flag is smuggled inside the ALC advisory.
  - The channel class rests on a statistic calibrated on the simulator (rig 0.045 vs sim 0.30).
  - The PAPR offset was measured only in the GUI (moved into StationCore 2026-12-10, `TxLevelModel`;
    then deleted 2026-12-11 with the offset itself, R27 942143e2: one channel-SNR scale, no PAPR offset).
- **Missing:**
  - one link model across waveforms;
  - replayable decisions;
  - counterfactual metrics.
- **Target:**
  - `RungCatalog`;
  - `link_state/` (`SnrScales`, pool, one classifier, `LinkObservation`);
  - one pure `connect_pick`;
  - `OfdmRateAuthority`, `RateCommandObeyer`, `McDpskRateAuthority`, `WaveformFollowPolicy`;
  - a command-word composer with explicit precedence.
- **First slices:**
  1. N2 decision-trace test.
  2. Comments.
  3. Dead code.
  4. Merge the classifiers.
  5. `RungCatalog`.
  6. `connect_pick` with a golden grid.
- **Seams:**
  - `IRateDecider` in **shadow mode**: it runs beside production and logs the command it would send;
  - a C++ `rate_replay`;
  - a `LinkObservation` journal.

### Layer 8: Session and call control
- **Does:** calling, answering, collisions, entry, keep-alive (confirmation, IDENT, link loss) and close.
- **Wrong:**
  - Call control is only about 2.5k of `Connection`'s roughly 13k lines (286 members, 42 callback setters).
  - The modem decides the handshake frame form.
  - The frontends implement session policy.
  - State events are emitted from 4 places.
  - `StationAction` is not complete, so the live path and replay differ.
  - Live defects A1-A5.
- **Missing:**
  - a peer filter and session nonce;
  - reconnect and resume after an outage;
  - busy-channel etiquette;
  - handshake metrics;
  - more than one parked call.
- **Target:**
  - `CallSetup` (a pure state machine on an injected clock, emitting `SessionAction`s and `SessionParams`);
  - `EntryPicker`;
  - `SessionSupervisor` (peer filter, link loss, idle supervision, IDENT, a real close machine);
  - `TurnControl`;
  - `Connection` as the composition root, about 1.5k lines;
  - `ProtocolEngine` reduced to the thread boundary plus a documented dispatch table.
- **First slices:**
  1. Comments.
  2. Shared reset core with a pinning test.
  3. Dead connect-waveform plumbing (keep its clear).
  4. Unreachable code.
  5. `EntryPicker`.
  6. `HandshakeTiming`.
- **Seams:**
  - `ICallSetup` with a capability bit;
  - the protocol clock;
  - a frame-level harness with airtime, half-duplex and fades;
  - handshake metrics.

### Layer 9: Frontends, tools, test infrastructure
- **Does:** the GUI, TNC, CLI and monitor; OTASim and the gates; about 30 tools; 146 test programs.
- **Wrong:**
  - The station is assembled twice and configured through two schemas.
  - There are three half-duplex receive policies.
  - The TNC station lives in `tools/`.
  - `ModemEngine` is compiled about 13 times.
  - Scenario scripting lives inside the production App.
  - The TNC's PTT is never exercised by the sweep.
- **Missing:**
  - Operator UX:
    - a first-run wizard and level calibration;
    - CFO, drive and clip indicators;
    - one config file.
  - The simulator does not model QRN, QRM, AGC, TX SSB filter ripple, or anything beyond Watterson.
  - CI runs ctest only.
- **Target:**
  - `src/station/`: `StationRuntime`, `Transmitter`, `ReceiveFeed`, `IAudioDevice`, `StationConfig`;
  - frontends become thin views;
  - `tools/` split into gates, bench, research and analysis.
- **First slices:**
  1. Docs.
  2. Warn on inert TNC options.
  3. N5 env registry.
  4. Build `ModemEngine` once as a library.
  5. Move TX DSP out of `src/sim` (done by Layer 1 slice 4, 05f81ec9: `src/radio/`, namespace `ultra::radio`).
  6. Move the TNC station into `src/tnc`.
- **Seams:** the toolkit in §7.

---

## 9. Ownership

**Mac (receiver side):**
- layer 1 receive path and `TxConditioner`;
- layers 2, 3, 4 and 5;
- replay and corpus;
- the truth sidecar;
- the PING/PONG removal.

**Windows (call side):**
- layers 6, 7 and 8;
- layer 9: GUI App, TNC, `StationCore`, `Transmitter`, config, env registry;
- the protocol trace harness, the rate trace, `ab_race` and `ab_report`.

**Boundary files** (one owner at a time; the other side asks by message):
- Windows: `modem_protocol_binding.hpp`, `station_core.*`, `connection_policy_*`.
- `streaming_frame_policy.hpp`: the Mac splits out the ARQ/TX parts, then hands them to Windows.
- `modem_engine.cpp`: the Mac owns it. Windows asks for call-scoped APIs such as `beginCall` / `endCall`.
- The CHANGELOG, KNOWN_BUGS and MAP files are shared. The Mac resolves conflicts when work lands.
- During the PING removal, the `Connection` handshake files are the Mac's. Windows works elsewhere until it lands.

---

## 10. Gaps no single layer owned

- **Airtime ledger:** where every second of a session goes: data, preamble, descriptor, ACK, turnaround, idle, resend.
- **Frame provenance:** which decoder found the frame, its waveform, whether it matches our session, and its sender. Every consumer checks it (fixes A1, A4, A5, B4, B7).
- **One clock:** sample time, injected. This is what allows the fast harness and deterministic replay.
- **The hardware path in sim:** an OTASim "radio path" mode that runs the echo clear, the capture stop and the PTT order (B1, C1, C2).
- **CI:** a short gate smoke test and a Pi-class CPU budget, beyond ctest.
- **Operator UX** and **docs sprawl** (§6, layer 9).
- **Session features:**
  - resume across sessions;
  - idle supervision;
  - a "QSO in progress" verdict before keying;
  - handshake metrics;
  - a reply to a second caller instead of silence.
