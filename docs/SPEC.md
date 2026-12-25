# ProjectUltra v2: Clean Rebuild Specification

This is the contract for every agent and reviewer who works on v2. Read all of it before your
first commit. Only the owner changes it.

## Purpose

v2 rebuilds the HF sound modem from an empty repository, with exactly one way to do each thing. It keeps every result v1 measured and drops everything else.

**Goal:** a modem a new engineer can read end to end in a week. It has no switches, experiments or duplicate paths, and it matches or beats v1 on every target in the Definition of done.

**Why rebuild.** v1 grew through six months of AI iteration:

- 122k lines in `src`, 79k in tests and 74 docs files.
- 29k lines in the receiver engine alone, with 56 atomics and 6 mutexes.
- A 35-stage hypothesis chain per frame.
- Six copies of the CFO-retry logic.
- 45 environment switches still read.

Its physics is sound and hard-won; its structure is not.

**How v1 is used.** v1 (branch `main` of this repository) is a reference to read and an oracle to test against, never code to copy. Its measurements decide physics questions (section *Physics and measured truths*). This document decides structure and standards. When the two conflict, the agent stops and reports to the owner instead of guessing.

## Product scope

v2 is a half-duplex HF data modem that runs over an SSB radio's audio. It moves files and messages between stations from -12 dB to 25+ dB SNR (in a 3 kHz noise bandwidth). It adapts its waveform and rate as the channel moves.

| Area | Requirement |
| --- | --- |
| Audio | 48 kHz float samples, pull callbacks on the sound card's clock. PTT by CAT, RTS/DTR or VOX. |
| Channels | 2.8 kHz wideband and 500 Hz narrowband, both centred at 1500 Hz. |
| Robust waveform | Chirp-synchronised robust modems with a constant envelope at the bottom. MSK-DSSS (BPSK bits spread over MSK chips) carries the two bottom data rungs and the control frames (CONNECT, CONNECT_ACK, DISCONNECT); 8-carrier DQPSK sits above. Works down to -12 dB AWGN. |
| Fast waveform | Coherent OFDM, QPSK to 64QAM, code rates R1/4 to R3/4. Wideband: FFT 1024, 59 carriers at 46.875 Hz, CP 128 samples (2.67 ms: the 2 ms design delay and a 16-sample guard each side for the transmit and receive filters' ringing). Narrowband: FFT 2048, 21 carriers, CP 192. The same code runs both geometries. |
| Sync | A dual up/down chirp at connect gives timing and CFO (±100 Hz). An LTS pair heads every OFDM frame. A burst descriptor heads each group. |
| FEC | One turbo codeword per frame, data and control alike, CRC seeded from both callsigns. Two exceptions. The short call's two signatures use a Reed-Solomon code over GF(16), decoded only with the awaited station's hash known, the code its own check. A station identification (Ident) is sealed under the public key, so any station reads it: it names the sender and, once the station has learned it, the peer's callsign; a named peer must agree with the frame's destination. A missing name leaves the peer field empty; the destination is still the peer's address when the station knows it, and every station only when it knows no address (a short call's callee that never heard frame 3). |
| Link | Selective-repeat ARQ with bursts of frames per key-down. A short tone ACK carries the receiver's rate and waveform command. |
| Delivery | Sized to the payload: the least expected time to deliver it, not the most throughput. Every payload is compressed before link cuts it into frames: deflate with a published preset dictionary for short text (a licence forbids obscuring meaning), sent raw when raw is smaller. The call carries the payload's size, so the first rung and the last burst are chosen for it. Both stations may send within one call (turn hand-over). An interrupted transfer resumes where it stopped, in a later call. The station shows the expected time before it sends, and how long it keeps trying scales with the payload. A stream of unknown size (the TNC, typed text) goes in compressed chunks. |
| Rate control | The receiver picks the rung from its decoded frames. A session crosses between the robust and fast waveforms as the channel moves. |
| Session | CONNECT/CONNECT_ACK (a call opens with its CONNECT), MODE_CHANGE, DATA/ACK and DISCONNECT. Periodic station ID (inside a long contact too), a listen-only monitor mode and an optional manual call accept. |
| Frontends | Desktop GUI, a TNC with a host TCP API (VARA HF API compatible), and a CLI that encodes frames and decodes recordings. |
| Simulator | A channel server that real stations connect to. It models ITU-R F.1487 fading (AWGN, Good, Moderate, Poor) and per-path CFO and clock offset. It also models a peak-limited TX with ALC, half-duplex blanking, VOX and RX gain. |
| Platforms | macOS, Linux (including Raspberry Pi 5) and Windows. |

v2 does not need to be wire-compatible with v1. Every v2 frame carries a wire version from the first release.

## Engineering standards

These rules are not guidelines. A PR that breaks one is not merged, and CI checks the ones a machine can check (`tools/check_standards.py`, `.clang-tidy`, `.clang-format`).

### One path

1. **One implementation per function.** Two ways to do the same thing is a defect. The PR that proves one way deletes the other.
2. **No runtime switches in production.** There are no environment variables, feature flags, `#ifdef` experiments or "legacy" paths. A session's settings are one immutable `SessionConfig`, fixed at a burst boundary.
3. **Experiments live on branches.** Each has an owner and an end date. It merges only by winning the proof in *Testing and proof* and replacing what it beat. A loser is deleted, never kept switched off.
4. **No dead code.** A function with no caller, a parameter that is always the same value, or a test of deleted behaviour is removed in the PR that orphans it.

### Derived, not tuned

5. **Every constant states what it is.** It is physical (sample rate, CP length), derived in code from the parameters in scope, or a probability (a false-alarm rate). Its comment gives the derivation. A number that "works" at one SNR or channel is rejected.
6. **No per-modulation special cases on shared paths.** Write no `if (mod == X)` on a shared path. Shared code works for the whole family from constellation geometry, per-carrier SNR, and coherence time and bandwidth.
7. **The receiver reads no absolute level.** Every decision is a ratio, or relative to measured noise. Digital silence is the only absolute test.
8. **The modem's only clock is the audio sample count.** No wall-clock time enters the modem, link or session logic. This makes the simulator exact and lets it run faster than real time.

### Size and shape

9. Files stay under 400 lines and functions under 50 lines, with at most 4 levels of nesting and 5 parameters. A breach is a design problem to fix, not a limit to waive.
10. A module exposes a small header: its types and a few functions. Everything else is internal.
11. State lives in explicit structs owned by one object. Use no globals, singletons, static mutable state or `mutable` caches.
12. DSP blocks are pure functions over input spans and an explicit state struct. Side effects (I/O, logging, events) happen only at module edges.

### Names and comments

13. Names come from the domain: `ChannelSnrDb`, `CfoTracker`, `estimateLtsCfo`. Units are suffixes: `_hz`, `_db`, `_samples`, `_s`. Identifiers never contain a modulation name (on shared code), `v2`, `new`, `legacy`, `fix`, a bug ID or a date.
14. Comments explain why, in the present tense, about the code as it is. History belongs in git, so write no "was", "until" or bug stories in code, and never who found something or in which PR.
15. Each module has one design note (`docs/design/<module>.md`, at most 2 pages). It covers purpose, interface, invariants, the physics relied on and how it is tested. The note changes in the same PR as the code.

### Language and tooling

16. C++20 with clang-format and clang-tidy. Builds use `-Wall -Wextra -Werror` on clang, gcc and MSVC. CI runs ASan/UBSan and TSan builds.
17. Allowed dependencies: PocketFFT, Dear ImGui and SDL2 (GUI only), one portable audio library, miniaudio, and one radio library, Hamlib, in module `rig` alone (the owner's choices). Anything else needs the owner's approval.
18. The real-time path does no allocation and no logging, and holds no lock across DSP. Logs go to a lock-free queue drained elsewhere.
19. Errors are values (`expected`-style results). A fallback that hides a failure is a defect.

## Architecture

v2 is fifteen modules in strict layers. Each depends only on the layers below it, and one owner holds each module. Events flow up through queues; commands flow down through function calls. No callback reaches upward. The allowed dependencies are `cmake/modules.txt`; CMake links and the checker enforces exactly those.

```
 app        GUI · TNC API · CLI, no modem logic            (GUI thread: reads snapshots)
  │ calls down; reads snapshots
 rig        the radio on CAT, through Hamlib               (the PTT line's thread)
  │ asks whether the station is idle
 engine     StationCore: builds the modules, owns the threads
  │ builds, starts threads
 session · link · rate   one event loop on RxEvents and sample-time timers   (control thread)
  ▲ RxEvent (queue)                         │ TxJob (queue)
 rx  ─── libraries: sync · phy · fec · wire ───  tx
  ▲ samples (ring)                          ▼ air samples (ring)
 audio      sound device · PTT · the only clock: the sample count   (callback thread)
            sim (tests only) stands in for the device
```

Samples rise from audio to rx as events, and jobs fall from control to tx. The libraries own no thread and no session state.

| Module | Owns | Never does |
| --- | --- | --- |
| `rig` | The radio through Hamlib: PTT by CAT, frequency and mode, the list of radios | Deciding when to key |
| `audio` | Sound device I/O, PTT (RTS/DTR, VOX) and its fail-safe line, the sample clock, TX release timing | Any DSP or protocol decision |
| `tx` | One path from frame bits to air samples: modulate, in-band filter (one FIR factory), peak control, level | Choosing what to send |
| `sync` | Chirp detection, LTS/structure acquisition, `CfoTracker`, `ClockTracker` (sound-card drift) | Decoding bits |
| `phy` | Waveforms `spread` (MSK-DSSS), `dpsk` (DQPSK), `ofdm`: geometry, modulator, demodulator, channel estimate, equaliser, LLRs, frame measurements | Holding session state |
| `fec` | The turbo code and the signatures' Reed-Solomon code behind one `Codec` interface: rate matching, the channel permutation, known-bit pinning | Knowing frame types |
| `wire` | Every frame format in one place: headers, CRCs, descriptor, ACK words, wire version | DSP |
| `rx` | The receiver pipeline: acquire, slice, demodulate, measure, decode, recover (bounded), emit `RxEvent` | Protocol decisions |
| `link` | Selective-repeat ARQ, turn-taking, tone ACK content, file transfer | Reading samples |
| `rate` | The rate controller: the connect pick and in-session rung and waveform commands, from `FrameEvidence` | Demodulating |
| `session` | Call control: CONNECT, MODE_CHANGE, DISCONNECT, station ID, manual accept | Touching audio |
| `engine` | `StationCore`: builds the modules, owns the threads; the only interface frontends see | Algorithms |
| `monitor` | A listen-only station: the calls between others, read from received audio | Transmitting; clocks, threads, files |
| `app` | GUI, TNC API, CLI, all thin | Modem logic of any kind |
| `sim` | Channel models, channel server, virtual sound device on the sample clock, TX/PA model | Anything production links |
| `tools` | Measurement harnesses built on `engine` or `rx` only (`station_live`, a live station, on `app`) | A private copy of any decoder |

`base` (units, the sample clock, spans, results) sits under every module and holds no state.

### Threads and clock

There are exactly three modem threads:

1. **Audio callback.** It only copies samples into and out of lock-free rings.
2. **Receiver.** It runs the `rx` pipeline and emits `RxEvent`s.
3. **Control.** An event loop runs `session`, `link` and `rate` on `RxEvent`s and sample-time timers, and queues TX jobs.

The GUI reads snapshots and never locks modem state. Every timer counts samples. The control thread is the only writer of session state.

### Data that crosses modules

- **`FrameEvidence`:** one record per demodulated frame, carried by every `RxEvent`, whether the frame decoded or not. It holds the channel SNR on the one scale, EVM SNR, per-carrier SNR, CFO reading, timing offset and fading measurement.
- **`RxEvent`:** a frame decoded, a frame failed, a group finished, or a channel-activity change. It is the receiver's only output.
- **`SessionConfig`:** immutable; it holds waveform, geometry, rung and window. A change makes a new config, applied at the next burst boundary.
- **`TxJob`:** frames, waveform and timing for one key-down.

### The receiver pipeline

Every frame of every waveform takes the same steps, and each step is one function:

1. Acquire: chirp or LTS structure.
2. Slice.
3. Demodulate at the tracked CFO.
4. Measure (`FrameEvidence`).
5. Decode.
6. Run the recovery hypotheses: an ordered, bounded list; each has a measured win rate and a CPU budget.
7. Settle CFO and timing by one rule.
8. Emit one `RxEvent`.

The group head, a late-joined member and any later member of a burst are the same "member" path.

## Physics and measured truths to keep

Each row below cost v1 days or weeks to find, usually as a session-killing bug. v2 builds them in from the start, and a module that touches one cites its row in its design note.

| Topic | Rule in v2 | Why (v1 evidence) |
| --- | --- | --- |
| Half-duplex and duty | Never pipeline across the ACK gap. Win by longer bursts, fewer turnarounds and lean ACKs. Respect PA duty and T/R time (5-30 ms). | A rig cannot transmit and receive at once; finals derate under continuous key-down. |
| Ceilings | Every throughput claim states the Shannon limit and the rung's raw bit rate first. | A result above either is a bug, not a win. |
| Peak-limited TX | Every burst leaves at the same peak, not the same average. PAPR is a cost. The robust rungs' MSK-DSSS and the control frames on it have a constant envelope. | On a real radio the DPSK payload rides 6-9 dB under its peak. 16-FSK R1/4 reaches -12 dB where clipped DBPSK needs -6. |
| One SNR scale | Channel SNR = transmitter peak over noise in 3 kHz. Every estimator has a truth test. No consumer adds an offset. | v1 ran estimators on different scales with hand offsets for months. |
| No absolute RX level | Decide only on ratios. Test every RX change at -40, 0 and +10 dB RX gain. | Nine fixed-level gates hid until the gain was varied; -30 dB input connected and moved no data. |
| CFO acquisition | The chirp gives coarse CFO. Its multipath phantom bound is tau k / 2 at the design delay, tau 2 ms and k the sweep rate (4.8 Hz wideband, 0.5 Hz at 500 Hz). | A dominant-path switch between up and down chirps fakes up to ~2.4 Hz on ITU Moderate. |
| CFO tracking | The LTS corrects an uncertified prior only inside the phantom bound. A certified CFO moves only when a frame's CRC passes at the new value. A failed frame leaves the tracker as it found it. | A latch at a wrong CFO, a 4 Hz step that killed every 500 Hz session, and walks on noise outliers. |
| CFO state | "Measured" is a flag, never \|cfo\| > ε. Never reset to 0 Hz; fall back to the handshake's value. | A peer at exactly 0 Hz read as unmeasured; a reset to 0 on a 7 Hz link killed it. |
| Sound-card drift | Slice burst members at the stride plus a session drift model. Never re-slice a member from its own timing estimate. | Per-member re-slicing lost about 50 % of bursts on fading. |
| Fading | Deep nulls are irreducible, so ARQ is mandatory. Use two-sided Wiener interpolation over the whole frame's pilots, with Doppler from the pilots' lag-1 correlation. | One-sided prediction cost 17 % on wideband fading and 35-63 % on ITU Poor. |
| Rate decisions | Decide on decision-directed EVM and per-carrier effective SNR, not channel SNR. | EVM thresholds agree across Good and Moderate to 0.1-0.3 dB; channel-SNR thresholds differ by 2-4 dB. |
| FFT window | Open the window at the centre of the CP the channel leaves free, (CP - tau_ext) / 2 before the body; without a delay reading tau_ext is the design delay (2 ms): 16 samples wideband, 48 at 500 Hz. Wideband opens 24 instead while the stride is nominal and no delay reading exists (measured, beside); re-measured when the clock tracker corrects the stride or a delay reading arrives, and the rule's centre then replaces it. | Wideband's CP was 96, the design delay alone: no guard for the filters' ringing (time-symmetric, -35.3 dB at a 16-sample guard, about 0.05 dB at 64QAM R3/4's 50 % point) or a slow card's walk (-100 ppm cost 64QAM R3/4 1.0 dB on AWGN and 1.4 dB on Poor). CP 128 opened 24 had the least burst-airtime goodput regret over AWGN, Good, Moderate and Poor, rungs 9 and 13, -100 to +100 ppm, for 3.3-3.9 % more airtime (codex/wide-cp-study); 24 against 16 is a statistical tie (+0.13 %, 95 % [-0.06, +0.31] %), with Poor 64QAM R3/4 at +100 ppm its known cost. At 500 Hz a window 4 samples into the CP failed 64QAM R3/4 from a lock 32 samples late, and the chirp's lock is up to +35 late (p95, ITU Good); 48 decoded from 96 early to 64 late. A lock one sample late had capped 500 Hz SNR readings near 45 dB. |
| Complex baseband | Demodulate an analytic signal with a tested image rejection. | v1 leaked a mirror image at any CFO: its lowest carrier sat only 21 dB above the image at 7 Hz. |
| Own transmission | While keyed, the receiver gets zeros. Silence is never decoded as bits. | MC-DPSK read its own key-down silence as confident bits. |
| VOX | Model attack and hang. Announce the release delay. Never reply inside the peer's hang. | Every file transfer failed with 500 ms VOX radios. |
| Answer timing | A reply's chirp starts on the air no earlier than the peer hears again (its frame's end plus its announced deaf-after plus G = 10 ms) and no later than L = 1.5 s after that. Each station checks its own worst case against L when its settings are chosen; a caller waits exactly L. G and L are wire-level constants. | The caller cannot know the answerer's latencies. A deadline from its own timing missed an answerer with a 200 ms output buffer. |
| Carrier sense | Use a per-bin CFAR plus a whole-band test, both from the noise law. | A per-bin test alone misses flat OFDM below about +9 dB. |
| Per-path channel | Each sender-receiver pair has its own fade, CFO and clock offset in the simulator. | Needed for a correct third station (monitor). |

The full evidence for each row is in v1's `docs/INVARIANTS.md`, `docs/CFO_CORRECTION_FLOW.md` and `docs/CHANGELOG.md` (branch `main`). Read the matching entry before re-deriving a rule.

## What v2 leaves behind

None of the following is ported, even as an option. An agent who finds a reason to bring one back writes it up for the owner first.

- **Retired waveforms and codes:**
  - Schmidl-Cox sync (OFDM_COX)
  - differential OFDM (DQPSK/D8PSK on OFDM)
  - the decision-directed channel tracker (the owner approved a data-aided successor on 2026-12-14, built
    as a refused member's soft re-read: phy.md, Data-aided estimate; rx.md, Soft re-read)
  - LDPC codes, for data and control frames alike: turbo leads by 0.05-0.75 dB at 1 % FER on every control frame (fec PR #42)
  - v1's single-carrier PSK modem (the owner allowed one single-carrier modem after the R1 comparison: MSK-DSSS, a constant-envelope spread modem, as the bottom data rung; phy.md, Spread robust modem)
  - the OTFS/MFSK placeholders
- **PING/PONG.** A bare chirp carries no address, so every idle station answered every PING and a third station could seize a call on another's PONG; v1 removed them on 2026-12-10.
- **Retired link machinery:** stop-and-wait ARQ, the burst controller, GROUP_ACK/NACK and the variable-codeword data frame.
- **Every environment switch and A/B baseline arm.** v1 still reads 45.
- **The 35-stage per-frame hypothesis chain.** v2 keeps a short ordered list. A recovery hypothesis stays only while it shows a measured win rate within its CPU budget.
- **Two decoder instances sharing one ring under two locks.** v2 has one acquisition front end that recognises both waveform families.
- **Per-site copies** of CFO feedback, CFO-step retry, metrics, delivery and member settle.
- **Old SNR scales, hand offsets and "historical" field names.**
- **Fixed level gates, the 2 Hz CFO clamp and wall-clock timers.**
- **Harnesses with a private decoder setup.** v1's retired CPU-paced simulator kept producing passes that the real modem failed, because it ran a divergent copy of the PHY. Every v2 tool runs the production engine.
- **Docs that duplicate code.** That means no hand-kept infrastructure map, no 4,000-line invariants file and no bug lists in markdown.

## Testing and proof

Nothing counts until it is measured on the production code path, on a binary built from the committed tree. v2 builds the measurement tools first (milestone M1), so every module is measured from its first commit.

### Test levels

| Level | What it proves | Runs |
| --- | --- | --- |
| Unit | Each function against physics (for example, QPSK bit error rate vs theory on AWGN, within a statistical bound) | Every PR, seconds |
| Truth | Every estimator against known truth: SNR on every rung and both TX models (-10 to 40 dB), CFO (±100 Hz and steps), timing, drift, fading class | Every PR, minutes |
| Replay | Recorded audio (simulated and on-air) decodes to the same frame fingerprints | Every PR |
| Protocol gate | Two production engines over the channel server, on sample-clocked virtual sound devices: deterministic per seed and faster than real time | Every PR (short set), nightly (full) |
| Real-time gate | The same, with real audio timing and real threads | Changes that touch timing or threads |
| Matrix | {AWGN, Good, Moderate, Poor} × SNR (-12 to 25 dB) × {2.8 kHz, 500 Hz} × at least 5 seeds; goodput, connect time and failures | Nightly, and every behaviour change |
| Hardware | Analog-path measurement on the rig; an on-air recording decoded | Each release |

### Proof rules

- **A refactor** (no behaviour change) passes the unit and truth tests, and replay must be identical. It needs no matrix run.
- **A behaviour change** first shows its mechanism at frame level. It then runs a matrix A/B with at least 5 seeds per cell; no cell may get worse beyond its measured noise. The logs must show the mechanism firing.
- **Low-SNR fading cells are noisy.** In v1 the same code took 245-664 s for one transfer on Good at 0-1 dB. Judge them on many seeds, never on pairs.
- **Every bug fix** lands with the test that failed before it.
- **Statistical bounds** come from standard errors, never from a hand-picked tolerance.
- **Every result reports** the commit SHA, the seeds and the command that reproduces it.

## Build order

v2 is built in ten milestones. Measurement comes first, the robust link before the fast one, and frontends last. A milestone starts only when the one before it has passed its gate. Inside a milestone, independent modules run in parallel with one owner each.

1. **M0 Foundations.** Set up the repository layout, CMake and CI on three OSes with sanitizers. Add clang-format and clang-tidy, plus a standards linter: file and function size, banned identifiers, no `getenv`, no wall clock in modem code. *Gate:* the modules build green everywhere, and the linter fails on a planted breach.
2. **M1 Measurement first.** Build the channel models, the channel server, a virtual sound device on the sample clock, the TX/PA model and the truth harness. *Gate:* the channel models reproduce ITU-R F.1487 statistics (Doppler spectrum, path delays, levels) in tests.
3. **M2 Robust connect.** Build chirp sync and CFO, the 16-FSK and DPSK modems (16-FSK carries the control frames), turbo control frames, `wire`, and CONNECT/CONNECT_ACK between two engines. (Met on 16-FSK. Since 2026-12-16 the control frames go on MSK-DSSS, the owner's decision after the Connect study, which scored HOLD with CONNECT and CONNECT_ACK +0.7 dB and DISCONNECT +0.05 dB; 16-FSK and DBPSK leave the code.) *Gate:* connect at -12 dB AWGN and -8 dB Good on 20 of 20 seeds, with SNR and CFO truth tests inside their bounds.
4. **M3 Robust data.** Add compact data frames, turbo, selective-repeat ARQ, the tone ACK and rung changes within the robust waveform (its bottom data rung on MSK-DSSS since the R1 comparison, phy.md). *Gate:* a 1 KB file at -10 dB AWGN on every seed, with goodput within 10 % of v1 or better.
5. **M4 OFDM PHY.** Build geometry, modulator, demodulator, channel estimate, LLRs and the LTS meter. *Gate:* truth tests on every rung; bit error rate vs theory on AWGN; frame error rate on Good and Moderate at or below v1's measured anchors.
6. **M5 OFDM link.** Add bursts, the descriptor, the rate controller and the waveform crossing between robust and fast. Add delivery sized to the payload: compression, the payload's size in the call, and the first rung and the last burst chosen for it. *Gate:* the wideband matrix at or above v1 in every cell, short messages included.
7. **M6 Narrowband.** Run the 500 Hz geometry as configuration of the same code, with no new paths. *Gate:* the 500 Hz matrix at or above v1, including behind a 500 Hz IF filter.
8. **M7 Session features.** Add station ID (periodic inside a long contact), monitor mode, VOX handling, carrier sense and manual accept. Add turn hand-over, so both stations send within one call, and resume of an interrupted transfer. *Gate:* a three-station monitor test; file transfers with 500 ms VOX.
9. **M8 Frontends.** Build the GUI, the TNC API and the CLI on `engine` only. Show the expected time before a send. The TNC's stream goes in compressed chunks. *Gate:* the TNC compatibility suite and a GUI smoke run.
10. **M9 Parity and cut-over.** Run the full matrix, replay v1's on-air recordings, validate on hardware, then go on the air. *Gate:* every target in the Definition of done.

## How agents work

Agents work in small, proven steps, with one owner per module. Speed comes from parallel modules behind agreed interfaces, not from skipping proof.

### Ownership and interfaces

- Each module has one owning agent (`README.md`, Owners). Another agent changes it only through its owner.
- A module's header and design note are agreed before implementation starts.
- Changing an interface needs the owners on both sides.
- Two modules that need the same state means the design is wrong. Stop and raise it; do not share state.

### Pull requests

- One purpose per PR, under about 400 changed lines excluding tests.
- Tests and the design-note update ship in the same PR.
- **The pre-merge gate** runs on the batch's integration commit: v2 plus its PRs, merged in order.
  Its unit is that commit's tree, the tree v2 has once the batch is in; the PRs' heads are not
  gated one by one. The gate is the fast set
  of `.github/workflows/ci.yml`'s jobs, run with each job's own commands, compilers and file lists:
  the lint (the standards check and its self-test, clang-format over every tracked `.cpp` and
  `.hpp`, clang-tidy over `src`, `tests` and `tools`, at ci.yml's pinned versions) and gcc Release
  on a Linux builder, macOS Release natively (Mac), and Windows Release (Windows). The heavy jobs,
  gcc Debug, both clang sanitizers and macOS Debug, run after the merge on the merged commit, and a
  failure there is fixed forward (the owner's decision, 2026-12-15). The lint belongs on Linux:
  clang-tidy's optional-access check models libstdc++'s `std::optional`, not MSVC's, and some
  checks depend on the platform's integer widths, so on Windows it misses what CI's lint flags.
  Nor does a Windows clang-tidy report compiler warnings, and MSVC has no `-Wswitch` or
  missing-field warnings: before pushing from Windows, compile each changed `.cpp` syntax-only
  with Visual Studio's clang-cl (`clang-cl /std:c++20 /Zs /EHsc -Wswitch
  -Wmissing-field-initializers -Wmissing-designated-field-initializers` with the include paths,
  and `/D_ALLOW_COMPILER_AND_STL_VERSION_MISMATCH` when its clang is older than the STL wants),
  which reports both as gcc and clang do. A
  local Mac toolchain is not the hosted runner's either (a standard library feature the hosted
  macOS libc++ lacks compiled here). A batch merges when every fast-set job passes on that
  commit, recorded with the SHA on its PRs, and only onto the v2 it was cut from: if v2 moves first,
  the batch is cut again and gated again. A conflict between PRs is resolved in the integration
  commit, recorded on the PRs, and v2 then is the gated commit itself.
- **CI runs on v2's newest commit**, and on demand (a release runs it): a check after the gate,
  not a wait before it. A batch lands as one push: v2 moves to the gated integration commit (each
  PR's head is in it, so GitHub marks each merged), and a newer push cancels the older run (one
  concurrency group per branch, the owner's decision, 2026-12-17: a run per PR merge left four
  3-hour runs sharing the hosted runners), so the gated tree is the one checked. The batch's final
  SHA's run is the result read before the next batch (a cancelled run is no evidence for its
  commit), and a red v2 holds the next batch until it is fixed; a fix for a failure only the hosted
  runners show is proven by dispatching the run on its branch.
- The PR description states the claim, the measurement (numbers, seeds, SHA, command) and the v1 file the algorithm came from. That v1 reference never goes in the code.

### Port, never copy

- Read v1 for the algorithm and its tests, then write v2 code to these standards.
- Use v1 as an oracle: feed the same inputs to both and compare outputs (LLRs, SNR readings, CFO estimates) before claiming parity.
- A v1 comment, constant or doc is a claim to verify, not a fact. Six months of iteration left stale ones.

### Proof and honesty

- "Should work" is not a result. Report what was measured, including failures and skipped steps.
- A test that passes in the simulator but fails on a radio is a simulator bug: fix the simulator.
- Stop and ask the owner when a physics rule seems wrong, a standard blocks a needed design, or the evidence is unclear.

### Review checklist (every PR)

- [ ] One path: nothing duplicated, nothing left switchable
- [ ] Every constant physical, derived or a probability, with its derivation
- [ ] No absolute level, wall clock or per-modulation branch on a shared path
- [ ] Within size limits; names carry units
- [ ] Tests prove the claim at the right level; replay identical for a refactor
- [ ] Design note updated; dead code removed

### Documents v2 keeps

- `README.md`
- `docs/design/<module>.md` (one per module)
- `docs/decisions.md` (one line per decision, with its measurement)
- this specification (`docs/SPEC.md`)

Bugs live in the issue tracker, each with a failing test. The changelog is generated from PR titles.

## Definition of done

v2 replaces v1 when it meets every target below on the matrix (at least 5 seeds per cell), decodes v1's on-air recordings at least as well, and passes the hardware check. v1 is then archived read-only.

### Performance (v1 figures measured on its full-protocol gate, peak-limited TX)

| Case | v1 measured | v2 target |
| --- | --- | --- |
| Robust floor, AWGN (1 KB; v1 on 16-FSK R1/4, v2's bottom rung on MSK-DSSS) | -12 dB | -12 dB or lower |
| Robust floor, ITU Good | -8 dB | -8 dB or lower |
| OFDM QPSK R1/2, AWGN 3 dB | 550 bps | 550 bps or more |
| OFDM, ITU Good 5 dB | ~600 bps | 600 bps or more |
| ITU Poor 15 dB | 390-400 bps | 400 bps or more |
| Wideband, ITU Good 20 dB | 2,150 bps (mean) | 2,150 bps or more |
| Wideband peak, AWGN 20-25 dB (32QAM R2/3) | ~5,100 bps | 5,100 bps or more |
| 500 Hz, AWGN 20 dB, steady state | ~1,090 bps | 1,090 bps or more |
| 500 Hz floor, AWGN | -3 dB (60 bps) | -3 dB or lower |
| Connect time, wideband / 500 Hz | 11.0 s / 18.0 s | the same or less |

### Code

- Every standard in *Engineering standards* holds, and the linter enforces it.
- No environment reads, feature flags or experiment branches remain in the v2 mainline.
- Size targets (proposed; the owner fixes them at M0): modem code, excluding `app`, `sim`, tests and third-party, at most 40k lines (v1: 122k in `src`). `rx` at most 6k lines (v1's receiver engine: 29k).
- A new engineer can trace a frame from audio to `RxEvent` by reading only the `rx` design note and the files it names.
