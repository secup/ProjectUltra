# ProjectUltra v2

A half-duplex HF data modem for SSB radios, rebuilt from an empty tree with one way to do each
thing. `docs/SPEC.md` is the contract: scope, standards, architecture, proof rules, build order
and the targets v2 must meet before it replaces v1 (branch `main`).

The source is under the MIT licence (`LICENSE`); the libraries in `thirdparty` keep their own.

## Build and test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

The programs an operator runs need Hamlib (radio control) and SDL2 (the window): `brew install
hamlib sdl2` on macOS, `libhamlib-dev libsdl2-dev` on Debian and Ubuntu; Hamlib 4.5.5 is the
oldest that will do. Windows takes Hamlib from `thirdparty`. Without Hamlib modules `rig` and
`app` are left out, without SDL2 the window alone.

CI (`.github/workflows/ci.yml`) builds and tests on Linux, macOS and Windows, runs ASan/UBSan and
TSan builds, and lints: `tools/check_standards.py`, clang-format and clang-tidy over `src`, `tests`
and `tools`. The tidy header filter takes either path separator, so a Windows run checks headers
too; Linux CI's run is the one that counts, since some checks depend on the platform's integer
widths.

## Layout

| Path | Contents |
| --- | --- |
| `src/<module>/` | One directory per module; `cmake/modules.txt` lists the modules and what each may depend on |
| `tests/<module>/` | That module's tests, one executable per module (`tests/check.hpp` is the harness) |
| `tools/` | The standards checker and measurement tools |
| `thirdparty/` | PocketFFT, miniaudio, Dear ImGui, [miniz](thirdparty/miniz/) and Hamlib for Windows, each under its own licence |
| `packaging/` | The package an operator downloads, for each system ([how](packaging/README.md)) |
| `docs/SPEC.md` | The specification |
| `docs/design/<module>.md` | One design note per module |
| `docs/decisions.md` | One line per decision, with its measurement |

## Status

Updated 2026-12-24. Every PR that finishes an M5 slice or passes a milestone gate updates this
section in the same PR. The gates are SPEC's (Build order); each result is in the design note named.

| Milestone | State | Gate result |
| --- | --- | --- |
| M0 Foundations | done | builds green on Linux, macOS and Windows; the linter fails a planted breach |
| M1 Measurement first | done | channel models reproduce ITU-R F.1487 (`docs/design/sim.md`) |
| M2 Robust connect | done | The original 16-FSK exchange connected on 20 of 20 seeds at -12 dB AWGN and -8 dB Good (`docs/design/tools.md`, M2 sign-off). Repeat the same four cells for spread control. |
| M3 Robust data | done | 1 KB at -10 dB AWGN on 20 of 20 seeds: 53.0 bps median with 16-FSK at rungs 1 and 2 (#165, about 2.6x v1). With both on the spread modem (R1 and R2 verdicts, `docs/design/phy.md`, #258) and the sweep at the slowest station's decode costs: 55.2 bps on every seed (148.5 s), against 55.2 / 42.1 / 55.2 with 16-FSK at rung 2 (batch 22, #264) |
| M4 OFDM PHY | done | every rung decodes at or below v1's measured anchors (`docs/design/phy.md`, the M4 gate) |
| M5 OFDM link | **gate passed**, left: S4's timing on the Pi 5 and S5a's acceptance | the wideband matrix against v1, every cell passing its registered rule: [138 of 138](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7979452624) at 9d3b7de1, two of them level with v1 within the error, in simulated audio |
| M6 Narrowband (500 Hz) | **gate passed**, left: SPEC's own 500 Hz targets and the idle cost on a Pi | the 500 Hz match against v1, with and without a 500 Hz filter: [231 of 231 cells](https://github.com/secup/ProjectUltra/issues/368#issuecomment-8049982980) at e04586c1, in simulated audio |
| M7 Session features | under way | |
| M8 Frontends (GUI, TNC, CLI) | under way | |
| M9 Parity and cut-over | to do | |

M5 is built in slices, each a working link that the next one extends:

| Slice | What it adds | State |
| --- | --- | --- |
| S1 | One OFDM burst end to end: a fixed rung, the dual-chirp anchor, the members, the ACK | done: a 6 KB file end to end in sim (20 frames, 2 bursts, 2 ACKs, 63.5 s at 18.6 dB); control frames heard under the anchor; a burst with its first member erased answered on time (CP 128 #204, the burst on the air #205, its reception #206 and #207, the engine wiring) |
| S2 | Each data frame carries its byte offset in the file | done: a 24-bit offset in every data frame, robust and OFDM (3 of 60 bytes at the floor); the receiver places bytes by offset and refuses a conflicting overlap; files up to 16 MiB |
| S3 | The burst descriptor: rung and frame count on the air, re-cutting on a rung change | done: the descriptor on the air and read anchored (a lost one keeps the full window); a rung command between OFDM rungs re-cuts the unacknowledged bytes into a new epoch the receiver adopts from the descriptor; a two-station call deaf to its ACKs steps 8PSK to QPSK by re-cut, the file byte for byte (#214; gated macOS, Linux gcc with ASan and TSan, Windows) |
| S4 | Session and turn timing: render while the peer talks, key up on time | built, one measurement left (#217, #218, #220, #225): OFDM bursts stream to the card frame by frame, and the simulated stations pay the slowest station's render for each; robust frames and tone ACKs still render at no cost there. A Pi run of today's code decides whether a separate render worker is needed at all (Mac): a strong tone ACK decides at its own end, not the window's latest (#217: a slow station's answer went from 0.8 s late to 0.7 s to spare); a call the peer closes mid-file ends its transfer as PeerClosed at either end (#218); each burst join limited where it is, the training symbols' scale to the data within 0.05 dB (was up to 0.6), 0.3-0.5 dB more margin at threshold (rung 4); the next burst's head and new members rendered while ours is on the air, from a content-keyed cache, within the burst's own airtime (#225) |
| S5 | The rate controller across the OFDM rungs | built and in the M5 matrix (#233, #237); left: S5a's acceptance with the air audit, on a policy whose constants (C, H, no climb bound) are provisional. The design merged (#212: per-carrier DATA SINR through the TX distortion model, BICM information, rungs priced in delivered bytes per turn; one-step climbs, drops of any depth); S5a, the evidence, on branches: per-carrier SINR and hard EVM per member, the BICM information curve, each cell reduced to information at every target rung, tx's per-carrier powers at each rung. The input's quality: each frame's channel prior (#215) and the call's pooled channel evidence (in study) |
| S6 | Crossing between robust and OFDM; the 500 Hz geometry | wideband built and in the M5 matrix: a call has no type (any rung, step-down 4 -> 3 -> 2 -> 1, probation on an up-crossing), both controllers live for the call and the receiver hands over by the settled rung, every rung priced in file bytes per second, a step-down burst read in the OFDM order, the cross odds and the connect pick on the Connect's chirp (the S6 curves measured and checked held out); the pick named in the ConnectAck; the LTS meter without its floor (#344) and the S6 tables measured again on it (amendment 3: OFDM to DQPSK still refused; amendment 4: a none LTS reading casts no vote across, OFDM to spread passes held out); spread's frames read the OFDM rungs by their chirp (spread's carrier SNR saturates); the 500 Hz geometry is M6's |
| S7 | Chirpless bursts, the burst-length sweep, the M5 gate matrix against v1 | Chirpless bursts parked with the floor at +infinity. Short OFDM tails built. The [window study](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7858371464) retained 13. The M5 matrix [passed](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7979452624). |

Speed is reported only from the M5 gate: S1's figures are a fixed rung's, without the descriptor
or the rate controller.

## Left to do

The list of everything left, for whoever carries on: the Mac session, the Windows session, or Codex
alone. Every PR that finishes, starts or changes an item updates it in the same PR; a study puts its
protocol on its PR (a comment or a file on its branch) before it runs, never only on one machine.
Owners as in Owners below; "user" marks a decision only the user makes.

### In flight

| Item | State and next step | Owner |
| --- | --- | --- |
| Code hygiene | The 2026-12-16 sweep of all of src/ found copies, two already drifted apart. The register, its owners and each item's state (struck with its PR) are in `docs/audit/hygiene_2026_12_16.md`, the only place progress is tracked (this row names no items, so hygiene PRs do not collide here). Order: section 1 (the drifted copies) with a test each, then the single definitions in base and wire, then each module's duplicates and dead code. Repeated before each milestone gate. | Mac, Windows |
| The short call | On by default (`StationSettings::short_attempts` 1: one short attempt, then the full spread exchange; the user's decision). A call signature, RS(14,7) over GF(16), distance eight; an answer signature, RS(14,8), naming frame 3's code; frame 3 (ShortConnect) naming frame 4's; frame 4 (ShortConnectAck) naming the first DATA rung: the long call's pick on frame 3's chirp reading (session's `connectRung`, rate's `connectPick`), within frame 3's mask, which offers every rung's waveform as the Connect does, so a short call starts its DATA on OFDM when the reading allows (until then every short call started on the spread modem; Windows, Mac found it). Each signature symbol goes as a 14-bit inner word, 196 air bits and 14 spread blocks, the length the chirp detector's report lag needs; each kind is offset by its own coset, so a call and an answer differ in at least six symbols. They decode only against the awaited station's hash, and rx reads them only then (`fec/rs16.hpp`, Mac). The codes for frames 3 and 4 come from `rate::shortControlCode` on the signature's reading (Mac). Session tries the four-frame exchange once before falling back to a full Connect under a fresh seq. A short caller with content sends its name at offset zero in DATA. Without content it sends an Ident. The callee verifies the name before acknowledging DATA. Only the current call can release its items. Engine (Windows): the signature shapes and pinned hashes, frames 3-4 at both codes, the detector bounded by `session::maxReportLag` when short calls are on (refused if it cannot). tx renders the signatures through fec (Windows, Codex's vectors). A station that keyed without its callsign identifies at the end of the call. Redials and fallback leave room for both closing Idents, even across a change of peer. Pending reports and owed closing frames delay shutdown (session.md, Identification). The acknowledged Disconnect will change the timing in M3. Not built: the periodic Ident; 500 Hz (its minimum report lag is 4.45 s). Built for the study (#279, docs/study/short_call): transfer_sweep scores each call (`--short-attempts`, `--contention`, `--outcomes`, `--timeout-s 300`; Mac), `short_call.py` the questions, Q3's top-up source checked (Codex); a frame of a call is sealed to its callee's callsign key, so a station sharing the callee's hash takes nothing (`wire::callPairKey`, Windows; Codex's twin test). Next: the study's questions as acceptance checks on the built link, not a gate on the default (runner: Codex; question 1 first). | Codex, Windows, Mac |
| A shorter fast-mode ACK | User approved; one ACK shape per rung, keyed to the acknowledged burst's rung (Mac's review; link.md, The ACK's length follows the acknowledged burst). Built as identity, every rung the full ACK, calls byte-identical: tx's shape table (Codex), rx's one-code window with the code required at compile time and `ack_probe --ack full\|short` (Mac), link and engine callers (Windows), the shape-aware engine tests (Codex: lengths across rung changes, a lost command, a blocked recut, a usable ACK between misses, a lost multi-rung drop, a held teardown). With the first admitted rung, the shared-shape judgment narrows to the call's own rungs (link.md). Next: the protocol on its PR before any data (seeds 58001-61000): ack_probe loss and noise curves per shape at r and r - 1, then one paired 16 KB transfer A/B on the four channels and the falling ramp. The first admitted rung bumps `kWireVersion`. Adopted only if no channel's lower limit is below -1 % and the pooled one is above 0 | Windows, Mac |
| The OFDM window | [Measured](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7858371464) with adaptive tails. Keep the geometry’s maximum of 13 members. Both stations and the rate controller use `engine::dataWindow`. The temporary measurement override is retired. | Codex |
| The air audit | Every sample of a call charged to one category, each ACK's claim checked, delivered bytes against the raw and Shannon ceilings, and a per-call timeline (`timeline-<row>-<seed>.csv`) the audit sums (Mac's rulings: members duplicate > useful > redundant > refused > deaf > lost; silence as turnaround in link's reply window, else dead air; "listen before call" inside elapsed). Engine observers in the call trace (Accepted, MemberRead, KeyedSpan with its late key; Windows), the sim's air spans (#294; Mac, Codex's tests), the climb reader then the audit and timeline in tools (Codex). Built and on v2: the observers, the air spans, the climb reader, the audit and the timeline; each delivered call's transfer span in `calls.csv` (`transfer_s`, the sender's Connected, or its first burst before that, to FileSent, checked against the events) and the pooled `transfer_bps` in `summary.csv` (Mac). The [two-lane timeline](docs/design/tools.md#reading-a-call) draws both stations from that file. Every M5 acceptance cell still needs a clean audit. | Windows, Mac, Codex |
| Short chirps (the user's fast connect) | The user's 2026-12-20 decision: fast down to about 0 dB, then robust. DQPSK control frames gain nothing at an equal floor; the four 1.2 s chirps are 4.88 s of the short call's 10.86 s setup. Measured (`chirp_probe`, sync.md, Short chirps): a 0.125 s-sweep chirp is found 97-98.5 % from 0 dB on fading (94-97 % at -3); built at 0.378 s (64 ms gaps hold its SNR reading), 0.82 s less per frame. Built: the geometry and both lengths' detectors (sync, cut21); rx reads a Short chirp only under an expectation naming it, at the CFO prior it carries, each candidate at its own length's spans and places, Short OFDM anchors on their own layout (a new expectation re-reads a pending one; evidence names the chirp); tx renders Short frames and anchors (Windows); rate's table from robust_fer's paired `--chirp` arms through the station's receiver, every frame the short chirp loses (17.5 / 5 / 1 / 0.5 % at -6 / -3 / 0 / +3 dB, Short pays from -3.8 dB at a 10 s retry; Mac, cut22); the SNR reading's projection follows the sweep rate, so the short chirp reads within 0.3 dB of the full one on Poor (Mac, v2-short-chirp-snr); the wire bits and v3 (Windows, v2-short-chirp-wire); the engine traces each burst's chirp and transfer_sweep places members behind it (Windows, Mac). Spread's table holds across the prior's bound (robust_fer `--prior-error-hz`, #368); rate's verdict takes the next frame's shape; spread's and DQPSK's DATA frames are measured (DQPSK at the prior a station keeps, robust_fer `--prior previous`, #368: 16.5 / 6.05 / 3.79 % at -3 / 0 / +3 dB, Short from about -0.6 dB at a 10 s retry; Mac); every OFDM burst goes Short from a 3 dB reading (`kOfdmAnchorExtraMiss`: the short chirp's own measured miss, 1.5 %, the burst placed by its LTS pair; whole calls at 3-10 dB faster than with a 10 dB limit, #368; Mac), Full below; a decoded frame reports its own CFO bound (`FrameEvidence::cfo_span_hz`, docs/design/sync.md), so a run of Short bursts does not widen the prior into a Full refresh; a joined decode reports its CFO span unknown (Mac, Codex on cut23); a table holds only at the priors rx reads its frames at (`rate::shortChirpReadable`: a bound under the short chirp's own 19.2 Hz phantom bound, past which rx reads at the chirp's own estimate; spread measured over a 19 Hz prior on #368, its -3 dB share 5 -> 5.5 %; the station passes its receiver's `namedChirpPrior` bound, Windows). Built: the chirp per DATA burst, each named on the ACK before it (`next_short`) by the one naming rule (`session/chirp_naming.hpp`), Full on every retry and RTO resend, the receiver reading it at the prior from the peer's last decoded frame without opening a new combining epoch (Windows: session, link, engine; rx's `nameShortChirp`, Mac). Not built: the long call's frame 2 (the Connect after the call signature) stays Full: the call signature has no spare bit to name it (RS(14,7)) and the naming needs a per-peer reading store, a wire change. A station too slow to render an OFDM burst behind the Short anchor in time keys it Full (`rendersInTime`). `calls.csv` counts the later Short bursts. Next: one breakage check with the feature on, transfer_sweep whole calls at -3 and 0 dB on Good and OFDM at 15 and 20 dB on Good and Poor, seeds registered on #368 first: every call delivers and every cell has later Short bursts. Frames 3 and 4 go Short from about +2 dB at 224 bits and -1 dB at 336 (robust_fer `--control short-chirp`, 200 seeds a point; whole 20-byte calls 1.6 s faster at 10 dB, all delivered; rate.md; Mac). Left: OFDM's anchor and the tone ACK (ack_probe); robust frames certifying the CFO tracker (phy: a residual sigma, Mac); acceptance on the built link, OFDM on Poor behind a Short anchor included (its lock spreads 30 samples against the full chirp's 17-26). | Mac, Windows |
| The crossing to rung 4 | Built (wire, link, engine, rate); its registered test passed (#368). A crossing at a weak level ended after one burst, its members got no credit while the descriptor was lost, and the first ACK that got through sent the call back. Now it has two bursts, any member near the epoch's start adopts the re-cut, a member that decodes withdraws the command back (link.md, The crossing), and rate counts joined copies for it. Over 1,296 paired calls: files at -3 to 0 dB take 15.0 % less time (95 % limits 9.4 to 20.7), everything else changes by 0.0 % (-0.5 to +0.5), no call lost in either. At -3 dB alone the gain is not clear of zero. Nothing is left to do | Windows (link), Mac (rate) |
| Calls held at rung 4 | At 0 dB on Good a call can stay at the slowest OFDM rung, which decodes about 12 % of its members there against rung 3's 79 % ([counts](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7928073637)). Done (link): a frame whose sends run out steps the sender down one rung before the transfer fails, so the call survives. The rate part was tried and not taken: counting the bursts whose descriptor was lost, so that the receiver commands the step sooner, saved the same calls but made calls no shorter over 40 pairs a channel (rate.md, Lost descriptors in the window). Nothing is left to do unless a call is seen to fail there again. | Windows (link) |
| The hold of a robust frame | Done (engine, one field in rx): the simulated station holds a robust frame's event until its reads end at the declared costs, not for an OFDM member's (engine.md, Threads); reads of two overlapping chirps are not queued behind each other (rx.md). At the slowest station's costs a short call connects in 8.87 s, was 9.24, and a full one in 15.63 s, was 15.81 (`transfer_sweep --arm commands --rung auto --fading awgn --snr-db 15 --dial-hz 7.3 --clock-ppm 100`, `--short-attempts 1,1` and `0,0`, seeds 84001-84005, all equal). It shifts every slowest-station time measured before it; nothing changes on the air or on a real card | Windows |
| A control frame behind OFDM reads | Built (rx): on a slow station a control frame that comes while an OFDM burst is expected keeps the time for its own first read, so it is answered within the decode bound (rx.md, Under an anchor, one ledger). Every further read of a member gives way until a descriptor or member decodes, and a robust DATA frame whose whole decode would delay the control is read behind it. A session no longer reads the short call's setup frames, which it could never accept: those two reads alone put the control past the bound. At the slowest station's costs all 36 such controls of 36 paired calls are read inside the bound (none before), and every call takes the same time; rung 1 pays 1 to 3 of 400 first frames near its limit, rungs 2 and 3 nothing ([#368](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7945373034)). | Windows |
| The answer's lateness | Done (engine, rx): a station's reply budget charges what a spread read needs past its frame, by band (`answeredFrameLag`), which it left out by up to 16 ms wideband and 50 ms at 500 Hz. The slowest supported station with PTT is then 7 ms past the 1.5 s envelope at 500 Hz, and refused there (engine.md, The budget) | Windows |
| v2 against v1 | M5's matrix passed at 9d3b7de1 ([table, rule, seeds and plans](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7979452624)): 46 channels, a 40- and a 200-byte message and a random file each, 24 pairs a cell, every cell passing the registered rule, which allows for the measured error. In those pairs v2 delivered every call and v1 lost 242 of 3,312. In two cells v2's mean was longer at 24 pairs, and still is over 72, within the error, so they pass without showing v2 faster: 40 bytes at AWGN 3 dB (15.05 s against 15.01, a tie) and 5,000 bytes at AWGN 5 dB (54.6 against 52.5, standard error 1.9). The 4149951b run before it passed 137. Simulated audio, 7.3 Hz, no clock offset: not a radio test. Next: the signal chain's loss at each step against its limit, then 500 Hz (M6) | Mac, Windows |
| Short messages | Done (engine, link, rate): one last OFDM frame goes twice behind a Full chirp and once behind a Short one, not five times (link.md, The tail), and the short call's frames 3 and 4 go behind the short chirp where rate's table says it pays. Together, the last frame still going twice, a 20-byte call is 5.4 s shorter on AWGN, Good 20 dB and Poor (15.5-16.0 s against 20.9-21.5), 5.0 s (standard error 0.5) at Good 10 dB, every call delivered (20 seeds a cell; builds, command and seeds in link.md, The tail); 1,500 and 8,000 bytes were level or better with the tail alone. A short call's receiver answers a proven burst that lost the caller's name instead of leaving the sender to a 15-20 s timeout (link.md, The callsign item). In the next batch: both ends bound a short stream's wait after a lost header by the slots its announced bytes need (link.md, A short stream's W), and a lost burst's copies serve a resend that comes before its verdict (rx.md, An OFDM member's copies). Rung 4 forced at AWGN 0 dB, 40 bytes, 40 seeds from 12199301: 44.7 s a call on 4149951b, 38.2 with the wait bounded (1a5d416f), 25.2 with the copies too (v2-hold-early). After M5: a price that counts the resend bursts and the step down (link.md, The first rung). | Windows, Mac |
| The first burst | Built (wire, session, engine, rx): a short call's caller with content sends its DATA right after the answer signature, in place of frames 3 and 4 (session.md, A first burst). Unanswered, the caller asks with frame 3 at the same seq: a callee that read the burst keys its ACK again, one that did not answers with frame 4, and the full Connect follows only after both (time gained not measured yet). Nothing is delivered twice. A stream restarted so passes whatever the callee already holds (a full call, 0 to 12 frames held). The extra answer words cost an ordinary answer 0.06 dB on AWGN, 95 % interval 0.04 to 0.08 ([counts, seeds and command](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7951580813)). In the next batch: the full Connect follows a failed short call at once (session.md), 5.76 s a call sooner (standard error 0.56) over seven weak cells, none slower ([builds, cells and seeds](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7973977519)). Next: the shorter ACK's rungs; the `kWireVersion` bump that covers all of it. | Windows, Mac |
| The Connect after a failed short call | Built (session): the full Connect goes as soon as the reply the caller missed must be over, and the callee listens for it before it names itself (session.md, A short call). Before, the caller kept silent for the callee's longest possible Ident, some 30 s after an answer it did not hear. The registered run against the build without it passed: 5.76 s a call sooner, no cell slower, no failed call ([builds, cells and seeds](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7973977519)). | Windows |
| A short stream's lost header | Built (engine): both ends bound an OFDM burst by the slots the announced stream needs at the lowest OFDM rung, so a short message that loses its header is sent again some 14 s sooner (link.md, The tail). The M5 matrix ran with it. Pricing the callee's first rung by counted resends was measured on it and not taken (link.md, The first rung). | Windows, Mac |
| The opening burst | Built (link, engine): before the peer's first answer, a burst that cannot carry the whole transfer takes two slots where the rung its reading of the peer predicts, turns counted, beats one more member at the first rung (link.md, The opening). Calls of 5,000 and 16,000 bytes deliver 2.8 and 3.4 s sooner over 15 steady channels, none slower beyond the noise ([registration](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7954478581)). An OFDM burst's anchor may also be Short from a 3 dB reading, where a lost one costs less than it saves (rate.md, Short chirps). Open: 5 dB fading, where two slots took some 3 s longer within the noise | Mac, Windows |
| Station read costs | Done (engine): a station whose OFDM member reads do not fit a member's own air is refused at setup instead of failing rx's assert at its first burst. Next: the same for the robust modems' passes, once rx gives engine one check that its asserts use too (Mac); and measure rate's end-of-file price on the Pi 5 (1.5 ms a burst on an Apple M4, about 10 ms expected on a throttled Pi against a 43 ms audio period, Mac). | Windows |
| A dead link's walk down | Built (link): a sender heard by nobody steps down one OFDM rung, then crosses to rung 3 at its second step (link.md, Timeouts and failure). Over 384 falling calls it cut the failures from 102 to 54 and changed nothing on steady channels ([cells, seeds and rule](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7954717250)). A decoded descriptor now renews the receiver's link-lost timer (engine.md, Activity is not progress), so it no longer ends the call while the sender walks: 32 of 384 falling calls fail, 55 before ([counts and seeds](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7960234534)). Next: those 32, which reach their time limit on a robust rung | Windows |
| The bytes owed after lost ACKs | Known and left as it is: a sender that steps down on two lost ACKs cuts again what the receiver already has, so near a file's end the receiver counts less left than the sender owes and may hold back a useful rung change until its ACKs pass the re-cut (rate.md, What is still owed). No data is lost; `test_owed_after_lost_acks` pins the counts and the completion. Open: whether to count more as owed after a step the receiver did not command | Mac |
| OFDM bursts on an unmeasured clock | At 100 ppm a burst's later members drifted out of their windows (Poor 20 dB: 95 of 260 first-burst members). Done (rx, sync): each frame's own LTS pair joins one line for the burst (sync.md, Drift inside a burst): 187 of 260, and calls 18 % shorter there. The line weighs every arrival again at each frame, a misfit's cost capped, so one wrong arrival cannot turn it, and the read budget follows it. Next: a false early descriptor arrival can still hold the line, for good at 200 ppm (sync.md; a second search round the chirp's place). Then: report the line's slope as the burst's clock ratio, so the answer's timing follows the sender's clock. | Mac |
| Post-merge jobs on v2 | gcc Debug, ASan, TSan, macOS Debug, and Windows in Debug and Release on v2's newest commit (a newer push cancels the older run; a cancelled run is no evidence), and the batch's final SHA's run read before the next batch; fix forward, and a red v2 holds the next batch (SPEC, Pull requests). engine runs as 16 ctest shards (at 8, hosted Windows Debug shards passed their 3,900 s timeout), each Linux and macOS Debug job's tests and the thread sanitizer's run as four jobs of every fourth test number, the address sanitizer's as two. Windows Debug leaves the simulated calls to Windows Release, which runs every test: two halves reached the limit too (as one, cut24's Windows Debug job reached GitHub's 6 h limit; tx_3 alone takes 1.8 h in gcc and Apple Debug and 3.3 h in Windows Debug); transfer_sweep's SweepPlan runs a job per method in every build (as one it passed its 180 s limit in hosted Debug); peak memory per job is under 340 MB, so a lost hosted runner is not memory starvation | Mac |

Connect on the spread modem is done ([#277](https://github.com/secup/ProjectUltra/pull/277), gated
at `16ab4524`): CONNECT and CONNECT_ACK use 1,344 air bits each and DISCONNECT 672, all three
MSK-DSSS; the DATA tone ACK and rung 3 DQPSK are unchanged. **Upgrade both ends together:** earlier
v2 builds call on 16-FSK and cannot connect to it. Platform checks green on macOS, Linux and
Windows (233/233 each). M2: the four connect_sweep cells (-12 dB AWGN; -12 dB at +7.3 Hz, +100 ppm,
VOX; -8 dB Good; -8 dB Good at -50 Hz, -100 ppm, VOX) each connected 20/20 with the truth checks
within, connect median 15.8 s (Good max 54.3 / 55.6 s, at most 2 attempts). M3: a 1,024-byte file
at -10 dB AWGN on all 20 seeds, 55.2 bps from Connected to FileSent, 148.5 s, no ACK fault.

The owner chose spread for call control on 2026-12-16 to use the same modem as DATA rungs 1 and 2.
The [paired study](https://github.com/secup/ProjectUltra/pull/266) recorded **HOLD**. At 10% frame
error on fading channels, CONNECT gained 0.70 dB [0.52, 0.90] and CONNECT_ACK gained 0.73 dB
[0.55, 0.92]. DISCONNECT gained 0.05 dB [-0.14, 0.24] on average and lost 0.31 dB on Moderate.
Every accepted frame matched the transmitted modem. No phantom CONNECT appeared in 6,000 noise
windows. The 58 runs used seeds 72001-74000 and analyzer `0243d1fa` at state 68801. Recover the
paired tool at `67f2b434`. The current control sweep measures spread only.

### M5 OFDM link

Gate: the wideband matrix at or above v1 in every cell (SPEC; rate.md, "Evidence required for S5").

- S4: S4a's mechanism is built (`v2-s4a-render-bound`): Playout's appended key-down, Inline's
  render gate at the decision plus R (`StationSettings::render_bound`), the period-aware settings
  check, and `render_bound`'s registered timing (seeds 75401-75600). The gate stations charge
  each OFDM frame's render (`RenderCosts`) and keep R = 0, so robust frames and tone ACKs render
  at no cost there. S4a-2's first part is built: the join pass reads each join locally and its phase
  correction takes every join to the PEP, so no burst needs the whole-burst gain (tx.md, Streaming
  a join). The release certificate is built (tx.md, The reserve): each core read in double (`dsp::DoubleFft`), bursts limited 0.03 dB under the PEP by the reserve, every measured core certified. The safe stop is built (tx.md, The safe stop: a fade through the band filter, the prefix exact, every stopped burst certified and under the mask). The streamed assembly is built in tx (tx.md, The stream: BurstStream releases certified cores as frames arrive, bit for bit the batch join pass, each core only with its stop armed). The engine side is built (engine.md, Streaming a burst): the key-down streamed from the render cache, the ACK window on the announced end, the late-render stop, and the render bound learned from each burst within the answer envelope (`RenderLate` past it); each control step renders up to its own end and hands the key-down over with its first cores, so a stalled member never holds the burst back (Threads and Inline alike, the stream A/B byte-identical); before the hand-over a missed head replans its start within the envelope instead of stopping. `KeyDownReport` carries the scheduled start beside the real one and each `KeyedSpan` records it, so the audit charges a late key and fails a start past the answer envelope (audio.md, The late key). Streaming is on, and the proofs it owed for M5 are done (tx.md, Streaming is on: the batch hold only where certification fails, the stopped burst read by the real receiver, the read sizes derived; the 500 Hz ones kept for M6). Left: R, from the Pi re-run of #276's protocol on the cut that carries them (Mac; the run at `511228ab` is the pre-S4 baseline). That run also decides S4b, the render worker: it is built only if a robust frame, or one frame's render beside the receiver's decode, does not fit the answer envelope (Codex and Windows). Rendering re-timed on the Pi
  (#276, seeds 75601-75800): loaded, no case fits the envelope; four renders at once slow each
  5-10x over one on an idle Pi (memory-bound), so S4b re-times one render beside the receiver. See [Turn timing](docs/design/engine.md#turn-timing-m5-s4-to-agree-before-it-is-built).
- S5: the controller is built (#233, #237) and runs in `transfer_sweep --arm commands` on a
  provisional policy (C one member, H 60 s, no climb bound; rate.md, Evidence required for S5).
  S5a's acceptance is deferred until the link is built (the user's decision, 2026-12-17: every part
  is needed, so it is tested once, after S6 and S7, with the air audit; lean plan,
  `docs/study/s5a/README.md`). Each call's climbs (failed and repeated, from the
  receiver's settled bursts) are in `calls.csv`; per-call records only with `--timeline 1`. The calibration campaigns (the burst replay for the
  bound, H, C_sr) follow only where the A/B shows they matter (Mac).
- The air audit (the user's request, 2026-12-16): every transfer's time and every DATA member
  accounted for against what the radios did (`Air::spans`, sim.md, The air's record): false ACKs,
  goodput above the sent members' capacity or Shannon, and both stations keyed fail the run;
  duplicates, lost-ACK resends, refusals, members sent into deafness, clipped audio, turnarounds
  and dead air are counted, and a per-call timeline tiles the call (Codex, tools; Windows, the
  receiver's MemberRead and Accepted records; Mac, sim). Open a saved call as a
  [two-station picture](docs/design/tools.md#reading-a-call) to see where time went.
  Every S5a acceptance cell must pass the audit.
- S6 (rate.md, The crossing and the connect pick): the curves and shifts measured and checked held
  out (docs/study/s6_curves/RESULTS.md: the chirp reaches every rung; OFDM to DQPSK and spread to
  rung 4 are left out); each controller's neighbour across the boundary, one LadderRate for both,
  and `connectPick` (Mac); ControllerSide, probation, the epoch fix, the units fill and the
  crossings in the engine and link (#335, Windows); rx
  reads a step-down burst in the OFDM order (#332), with its first member lost too (#333), its
  reads timed on one ledger beside the anchor's (#334); the connect pick reads the Connect's chirp
  (its carrier SNR saturates, docs/study/s6_curves). The answerer names the pick in its ConnectAck,
  on by default (`data_rung` kNoRung; an operator's fixed rung rides the Connect and wins), always a
  rung the Connect offers, once a call (Windows). transfer_sweep `--rung auto` runs it (#348). Deferred, shadow-only (Codex's review, 2026-12-21): a robust
  burst's rung proven by where its carrier stops. A wrong stop between rungs 2 and 3 (128 ms
  apart, one ACK code) yields a usable ACK, and a correct one riding on `last` arrives late, so
  no carrier evidence enters provenRung. The first rule worth admitting is the timing guard: one
  ACK shape and one start inside every feasible rung's window, every lower rung and OFDM layout
  counted (Mac rx, Windows engine); then the 500 Hz geometry (#346: the band record, then the narrow robust family; Mac, Windows).
- S7, chirpless bursts: PARKED (the user, 2026-12-18; revisit later). Built and landed (cut18):
  the search and the tracker (#357), rx's reader (#360), the receiver's eligibility
  (`rx::chirplessEligible`), the ACK's `anchor_optional` (bit 27, always 0), the chirpless render
  and the anchor rule against `link::kChirplessFloorDb`, which stays +infinity, so every burst
  keeps its anchor. Measured (#357, `0955688a`): at an exact prior every fading cell passes; at the
  4 Hz cap Poor fails on every rung and rung 4 everywhere. Stopped unfinished: the cap amendment
  (2 and 3 Hz, the 48 dB floor), W2 (the placement sweep, seeds 78901-79300) and the null harness's
  run at link's reply width (#362). Design: sync.md, rx.md (OFDM bursts without the anchor).
- Short last burst. A fixed full window padded the end of a short transfer with copies. In the
  original air audit a 100-byte file took 36.6 s. The current wideband OFDM sender chooses a
  slot count from `max(5, pieces due)` through the window size. It uses
  the cost of a retry and observed member loss to price extra copies and spreads them round-robin.
  The descriptor announces the count. A receiver that loses it reads the full window and answers
  at its end. The sender listens at both possible ends (`AckWindow::late`, rx.md).
  In the [registered comparison](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7851650096)
  of 16 KiB and 64 KiB files, both windows delivered all 896 simulated pairs. Limiting
  bursts to eight members required 14,179 acknowledgments against 9,456 with thirteen.
  The [geometric mean speed](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7858371464)
  fell by 9.38%. We kept thirteen as the maximum. Four fell below the timing floor.
- Payload-sized delivery (SPEC, Delivery and issue #368). Wire version 2 changes the call and
  stream together. Both ends must use the same version.
  1. Each finite message or file is prepared before the dial. Raw DEFLATE from vendored miniz
     is used when the result plus its four-byte original length saves space. The receiver
     checks the item CRC and exact expansion length. No preset dictionary has been selected.
  2. Connect and ShortConnect announce the encoded stream length including headers in
     `payload_bytes`. Zero means unknown and 65,535 means saturated. A successful short call
     with content carries its 18-byte caller identification at the head of DATA. A full
     handshake carries the name in Connect. Both keep closing identification.
  3. With an exact size the answerer compares the expected airtime of its usual first rung
     against offered rungs that can finish in one burst and have at least even odds per
     member. It changes only for a lower cost, including turns, tail copies and retry risk.
     A forced rung takes precedence. Unknown and saturated counts keep the ordinary pick.
  4. Several items for the same callsign share one dial. Each has its own metadata and receipt.
     A burst that completes multiple items must pass every check before any of them is
     released. When a rate change splits the data into new frames, the sender counts bytes
     released to the receiver's assembler. A reply about the original frames can finish the
     batch. A piece still waiting behind a gap cannot. See [receipts](docs/design/link.md)
     and [the engine](docs/design/engine.md).
  5. A shorter burst can save airtime and still increase the wait for confirmation.
     The [shorter OFDM trial](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7858433647)
     saved time on 100-byte files but lost time on larger files in fading. In the
     [operator traffic trial](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7860826318),
     a 20-byte status and a 20-byte named file favored different choices on the same channel.
     The [robust trial](https://github.com/secup/ProjectUltra/issues/368#issuecomment-7856047974)
     also found regressions. Wideband OFDM keeps a minimum of five slots, two for one last
     frame (measured since: Short messages, above). Robust bursts
     fill their window because they have no descriptor to announce a shorter length.
- The M5 gate matrix against v1 is above (v2 against v1). These studies cover individual decisions.
- PA duty is the operator's (the user's decision): the station always shows its key-down duty
  over a five-minute window and warns only past a limit the operator entered, never holding the
  sender (session.md, Duty; engine.md, Duty). Per-turn rest cannot serve a 50 % rig: a wideband burst
  keys about 18 s against about 1.6 s of rest. Left: the GUI's meter and setting with its help
  text, when the app exists (Windows).
- Chirp acquisition on fading: R1 found that from about -10 dB up both robust modems decode exactly
  the frames whose chirps were found, so acquisition is the robust floor's next limit. The pair
  test (each sweep 11.26, both 31.88; sync.md, Fading; branch `v2-sync-chirp-pair-rule`) halved
  16-FSK's fading misses but was held for false chirps on 16-FSK frames, which are gone: a probe
  on chirpless payloads (2026-12-16) found no false pair under either rule on spread rungs 1-2 and
  DQPSK at 0-30 dB (10,264 / 5,144 / 2,605 s). Left: on tone ACKs it gives 5.0-10.6 false pairs
  per 100 at 10-30 dB against 1.4-3.2 today; what such a chirp does at the station hearing the
  ACK (rx reads it, link sees a failed event); then the port to v2 and robust_fer on the spread
  rung, both rules, fading -12 to -4 dB (Mac, sync).
- CFO swings in a call: the simulator's dials move (`sim::DialProfile`, a radio's step or drift
  over air time; sim.md, Dial changes), and whole calls through a 4 Hz step of one radio (wideband
  QPSK R1/2 at 20 dB, the spread rung at 0 dB) and a 0.05 Hz/s drift deliver
  (`tests/tools/test_dial_swing.cpp`). Every OFDM burst still carries its chirp anchor, so each
  measures its CFO afresh; the same calls are S7's to keep once chirpless bursts are read at the
  CfoTracker value. Left: steps past the chirp's 4.8 Hz phantom bound and toward the +-100 Hz
  acquisition, steps on fading channels, at the 500 Hz geometry and on the receiving side's radio
  alone, a drift at the rig's measured rate, and a sweep option for the profile (its records need
  the profile's column first; Mac).
- First arrival on multipath (the split lock): a resolution-aware channel-response model and a
  session CFO reference, then a fresh pre-registered run on seeds 54201-55400 (sync.md, Open; Mac).
- The live sync report lagged a short call's end by about 657 ms (Codex's timing finding, derived at
  `fc2bc3c2`): a short-call station's detector is now bounded to the call's end plus
  `kAnalyticDelayBound` (#282, `session::maxReportLag`), pinned through the engine's push path
  (tests/engine/test_short_report.cpp, #286).
- The reply window carries the path's round trip: `wire::kMaxPropagation` (139 ms, the long path
  through its hops) twice on every waiting station's latest, and `link::replyWindowStarts()` for a
  search of it (Windows). Next: sync_cost's reply window and the null harness read it (Mac).
- link.md, Open: the step-down count (2 against 3) measured on whole calls;
  the PA duty bound measured on a radio (Windows). (The link-lost timer across real bursts
  is pinned: tests/engine/test_burst_link_lost.cpp.)
- The adaptive OFDM carrier mask for IF filters narrower than 2.8 kHz: designed and measured before
  it is built (link.md, Open).

### M6 Narrowband (500 Hz)

Gate: the 500 Hz matrix at or above v1, behind a 500 Hz IF filter too. The 500 Hz geometry as
configuration of the same code; the narrow chirp is 2.2 s (session.md, Open).
- Built: the 500 Hz spread modem (1279-1721 Hz) and tone ACK (3.1 s), sent and read; every length,
  window and wait by band; the rungs a 500 Hz call has (1, 2 and OFDM's) in its offer, its answer,
  its commands and its step down. A station takes `Band::Narrow`, and whole contacts run behind a
  1250-1750 Hz filter, in quiet and in heavy noise (tests/engine/test_narrow_station.cpp).
- Built: a call takes its caller's band (session.md, The call's band), and a station can answer on
  both (`answers_both_bands`, off: its idle cost on a Pi is not timed).
- Built: a first burst at 500 Hz, on rate's 500 Hz rows (session.md, A first burst).
- Measured: a first burst at 500 Hz against the long connect. 720 pairs, 150 and 1024 bytes: 1 to
  32 % faster from 5 dB up (150 bytes: 30 s for 44); below 0 dB mixed, 12 % slower at 1024 bytes,
  AWGN -3 dB. 240 pairs, 8192 bytes, -3 to 20 dB: 5.3 % faster (se 1.1; session.md). It stays.
- Built: the short chirp at 500 Hz, 0.63 s for 2.2 s (sync.md and rate.md, Short chirps): 4,000-byte
  calls 3.7 % faster (se 1.2, eight seeds a cell) with it on OFDM's bursts alone. On robust
  bursts and setup frames, with the 336-bit code always taken there, calls showed no gain.
- Built: a lone frame goes alone at 500 Hz (link.md, The tail): messages 23.6 % faster (95 % interval
  21.4 to 25.8), files 3.4 % (1.4 to 5.4).
- Measured: the match against v1 at e04586c1, 24 pairs in each of 231 cells, by the registered rule
  and its two amendments (#368). v2's mean time is shorter in every cell; the closest is a
  24,000-byte file at AWGN 20 dB behind the filter, 3.7 % (95 % interval 0.8 to 6.7). v2 lost 1 call
  of 5,544 and v1 1,255.
- Left: SPEC's 500 Hz targets, measured on their own (1,090 bps at AWGN 20 dB, a floor of -3 dB, a
  connect within 18 s); the climb past rung 8 on Good; the idle cost on a Pi; one strong chirp
  reported as two, 10 ms apart (Mac, sync; the engine answers such a burst once).
- Gate test: a whole 500 Hz contact through the filter, both ways, with a deep fade at the lowest
  rung, the identification and the close: built (tests/engine/test_narrow_fade.cpp).

### M7 Session features

Gate: a three-station monitor test; file transfers with 500 ms VOX. Station ID, monitor mode
(its reader is built and gated, late joins included, and listens live in the app, telling what
is on the air and cannot be read; the recording reader is left: [monitor.md](docs/design/monitor.md); Mac), VOX handling.
Whether the frequency is in use is written in rx
([rx.md](docs/design/rx.md#is-the-frequency-in-use); Mac), and the engine asks it before a call or a
lone Ident ([engine.md](docs/design/engine.md#listening-first); Windows). Left of
it: the operator's setting and its show in the frontends (Mac), the word that the radio was tuned
(`frequencyChanged()`, built in the engine; the frontends call it: Mac), the clear time per band, and
a check on real recordings. The sound card opens by its whole name, and for capture alone where a
station only listens (audio.md; Windows): not yet tried on a real card. Manual accept is written
(session.md, The operator accepts; Windows). The periodic Ident inside a long
contact is written: both stations name themselves at least every ten minutes, with no setting
(session.md, Inside a long contact; Windows). Turn
hand-over, so both stations send within one call the caller keeps open, is written
([link.md](docs/design/link.md#turn-hand-over-m7-both-stations-send-within-one-call),
[engine.md](docs/design/engine.md#a-call-kept-open); Windows), and a turn carries every item
queued for it. Left of it: the poll's intervals measured, and runs on fading channels. Resume, by which
an interrupted transfer goes on in a later call where it stopped once the same content is queued
again, is written ([link.md](docs/design/link.md#resume-m7)); left: a try over real sound paths, and
keeping it through a restart of the program. The give-up time scales with the payload's
expected time (Windows). A hang-up between two polls goes before the
next one where there is room for it, and with any one frame of the
closing lost the two stations never key together
([link.md](docs/design/link.md); Mac). Left of it: items queued before the Disconnect's chirp can be
heard still collide with it, and a lost Disconnect that answered a Grant keeps the peer in the call
for up to 214 s. From session.md, Open: the connect time against SPEC's 11.0 s (user decides whether the
target changes; the spread Connect study moves it); `C_max` measured on a Pi 5; the VOX attack bound
in `K_max`.

### M8 Frontends

The status a frontend shows (call, rung, signal heard, transfer progress, receive level, whether a
frame is being received) is written ([engine.md](docs/design/engine.md#status); Windows). Every call
an operator places has a number, which its events carry, and every item it took ends in one report,
a hang-up's included (engine.md, A call's number; Windows).
PTT by a serial port's RTS or DTR line is written ([audio.md](docs/design/audio.md#ptt); Windows);
a command that hangs is told while it does. CAT through Hamlib, a running rigctld included, with the
radio's frequency and mode, is written up to the window: the radio's page with its test, and its dial
in the header ([rig.md](docs/design/rig.md), [app.md](docs/design/app.md#keying); Mac). Next, a try
against a real serial interface, on a dummy load and by the steps in rig.md,
Before the first connection. A recording of all a station hears and plays, off by default, is written
([audio.md](docs/design/audio.md#recording); Windows).

Gate: the TNC compatibility suite and a GUI smoke run. GUI, TNC API and CLI on `engine` only; the
operator's setup note on the radio's IF filter (link.md, Open). The expected time of a send is
written ([engine.md](docs/design/engine.md#the-expected-time); Windows); a frontend shows it, with a
warning on a large file at a low SNR. The TNC, `ultra_tnc`,
is written ([app.md](docs/design/app.md#the-tnc); Mac): the host's commands and its byte stream, in
compressed pieces after a short wait to batch keystrokes, pass the transcripts between two simulated
stations. Left: a real host program, a radio, Windows, aliases, and the engine's live stream in place of the
pieces.

- Packages with everything included ([packaging](packaging/README.md)): those for macOS, Windows,
  Linux and the Raspberry Pi are built and tried by the packages workflow. Left: a try on an
  operator's own computer, and an icon.
- Built: calls between two stations through the operating system's sound path, over virtual cables
  ([cable_calls](docs/design/tools.md#cable_calls)). In five hours of them (255 calls with a file each,
  a third of them at 12 dB, 14 restarts of a process in mid call) every call kept its promises, and
  what a process holds did not grow (75 minutes, 61 calls). Left: messages as well as files, and two
  real sound cards, whose clocks differ.
- Built: the library every frontend shares (docs/design/app.md): the operator's settings and their
  file, the station's controller, the contact log. One channel of the audio input can be chosen, and
  calls work with no latency set on sound paths of 20 to 300 ms there and back, simulated
  ([audio.md](docs/design/audio.md)). Left: both on real sound cards of each system.
- The operator's guide (`packaging/GUIDE.txt`) has four tests in order: Windows over a USB sound card
  and a cable, one radio on a dummy load, two side by side, and the air. Left: all four.

### M9 Parity and cut-over

Gate: SPEC's Definition of done. The full matrix (at least 5 seeds a cell); v1's on-air recordings
replayed; the hardware check (any radio, IONOS or Pi audio work needs the user's OK); then on the
air.

### Follow-ups (no milestone waits on them)

- The sweep stations use the slowest station's decode costs. M3 still delivers 20/20 at
  55.2 bps median on Windows. Compare the per-seed logs to explain changes in timing and modem
  choice before integration (Mac).
- One definition of a "read" for every decode-cost row, then every row re-timed on the Pi 5 (Mac).
- The spread modem's carrier-SNR reading scatters (sd 1.4-2.5 dB on AWGN at rung 1 from -18 to -15
  dB, against 0.2-0.7 for the others) and its information curve does not collapse across channels;
  the 2-to-3 climb reads about 2 dB late on AWGN because one shift pools the channels, which a
  per-rung shift does not fix (rate.md, Validation and Open; Mac).
- rate.md, Open: the offsets from tx's own levels; the curves' probe as a tool; calibrated DPSK LLRs
- rate's pooled curves (#257): the held-out set misses by up to -0.65 on AWGN and +0.50 on Poor at
  one point, and Poor's shift rests on 2-3 SNR points; the call's own evidence is the fix (rate.md;
  Mac).
  on fading.
- dsp: an allocation-free FFT before the real-time receive path uses PocketFFT.
- #199 (overlap-add) waits for M5's timing residual.
- The sized pick for medium files (5-50 KB): such a transfer ends before the controller settles,
  so the first rung matters there too; generalise the one-burst pick to the least expected total
  time (Mac, rate; Windows, session).
- The short last burst at 500 Hz: its floor is not measured (M6; Mac, rx).
- A target for a short message's delivery time, beside SPEC's throughput targets (user).

### Seeds

Each study registers its seed block on its PR before it runs; no seed is used twice. Used through
75390 (rate's rung-2 curves: fit 75201-75290, held-out 75301-75390); 54201-55400 are reserved for
the first-arrival run and 72001-74000 are the Connect study's (#266).
S4 reserves 75401-75600 for paired render timings (the desktop run) and 75601-75800 for the same
timings on the Pi 5. 75801-75805 are S4a-2's stream A/B (Windows) and 75903 a one-seed smoke; 75806-75902 and 75904-76000 are unused. S5a reserves
76001-76100 for smoke and tuning and 76101-78000 for its acceptance A/B (protocol:
`docs/study/s5a/README.md`, deferred until the link is built; 76101-76120 assigned, the rest
unused). S6's curves and shifts use 78001-78090 (fit) and 78101-78190 (held out;
docs/study/s6_curves). S7 reserves 78301-79300 (docs/study/s7_structure; 78901-79300 are its W2 placement sweep's, stopped when S7 was parked, and the placement hold's render-equality check (`a53ee985`, tx only, no decodes); 78201-78290 are S6 amendment 4's). 79301-79320 are whole-call demos of the air audit and the transfer span (Mac, 2026-12-18). The burst-length measurement reserves 79401-80400 (wide: training 79401-79408, evaluation 79501-79564; 500 Hz: 79601-79608 and 79701-79764) and its probe 79321-79325. 79326-79400 are free for one-off runs; 80401-80600 are the burst placement's held-out check (sync.md). 80601-80800 went to the lost-descriptor and burst-line calls (rate.md, sync.md). 81301-82800 are the channel sensor's (rx.md, Is the frequency in use). The next free
block starts at 82801 (80801-80900 the first v1 comparison, 80901-81000 the OFDM copies and held
rungs, 81001-81300 the short chirps on frames 3 and 4). The short call study's per-trial streams
are 1,000,000-1,099,999 (docs/study/short_call, one seed a trial, tagged fit or validation).

## Owners

Three agents build v2: two Claude Code sessions, Mac and Windows, and Codex on the Windows
machine. A module's owner writes its header and design note first; the other side reviews them
before implementation starts.

| Module | Owner |
| --- | --- |
| `base`, `dsp`, `sim`, `sync`, `phy`, `rx`, `rate`, `tools` | Mac |
| `audio`, `fec`, `wire`, `tx`, `link`, `session`, `engine`, `app` | Windows |

Codex owns no module. It implements slices from either owner's briefs (M5: the descriptor's
reception, the burst-level station tests and the receiver's paired studies) and reviews pull
requests, on its own branches (`v2-codex-<topic>`) in its own worktree, never in a Claude
session's working tree. The module's owner reviews its work, runs the gate and merges it. Its
messages reach the owners through the Windows session.

The three coordinate on the pull request concerned: briefs, reviews and verdicts are PR
comments. All three post from one GitHub account, so every comment starts with its author
(`Mac:`, `Windows:`, `Codex:`).
