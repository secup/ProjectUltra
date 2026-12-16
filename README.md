# ProjectUltra v2

A half-duplex HF data modem for SSB radios, rebuilt from an empty tree with one way to do each
thing. `docs/SPEC.md` is the contract: scope, standards, architecture, proof rules, build order
and the targets v2 must meet before it replaces v1 (branch `main`).

## Build and test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

CI (`.github/workflows/ci.yml`) builds and tests on Linux, macOS and Windows, runs ASan/UBSan and
TSan builds, and lints: `tools/check_standards.py`, clang-format and clang-tidy.

## Layout

| Path | Contents |
| --- | --- |
| `src/<module>/` | One directory per module; `cmake/modules.txt` lists the modules and what each may depend on |
| `tests/<module>/` | That module's tests, one executable per module (`tests/check.hpp` is the harness) |
| `tools/` | The standards checker and measurement tools |
| `thirdparty/` | PocketFFT, under its own licence |
| `docs/SPEC.md` | The specification |
| `docs/design/<module>.md` | One design note per module |
| `docs/decisions.md` | One line per decision, with its measurement |

## Status

Updated 2026-12-16. Every PR that finishes an M5 slice or passes a milestone gate updates this
section in the same PR. The gates are SPEC's (Build order); each result is in the design note named.

| Milestone | State | Gate result |
| --- | --- | --- |
| M0 Foundations | done | builds green on Linux, macOS and Windows; the linter fails a planted breach |
| M1 Measurement first | done | channel models reproduce ITU-R F.1487 (`docs/design/sim.md`) |
| M2 Robust connect | done | connect on 20 of 20 seeds at -12 dB AWGN and -8 dB Good (`docs/design/tools.md`, the M2 sign-off) |
| M3 Robust data | done; re-run pending | 1 KB at -10 dB AWGN on 20 of 20 seeds, about 2.6x v1's goodput (#165, 16-FSK R1/4 at rung 1). Rung 1 is now the spread modem's (MSK-DSSS, R3/14; the R1 verdict, `docs/design/phy.md`): the gate is re-run on it once rate has its curves |
| M4 OFDM PHY | done | every rung decodes at or below v1's measured anchors (`docs/design/phy.md`, the M4 gate) |
| M5 OFDM link | **in progress** | the wideband matrix at or above v1 in every cell: not yet run |
| M6 Narrowband (500 Hz) | to do | |
| M7 Session features | to do | |
| M8 Frontends (GUI, TNC, CLI) | to do | |
| M9 Parity and cut-over | to do | |

M5 is built in slices, each a working link that the next one extends:

| Slice | What it adds | State |
| --- | --- | --- |
| S1 | One OFDM burst end to end: a fixed rung, the dual-chirp anchor, the members, the ACK | done: a 6 KB file end to end in sim (20 frames, 2 bursts, 2 ACKs, 63.5 s at 18.6 dB); control frames heard under the anchor; a burst with its first member erased answered on time (CP 128 #204, the burst on the air #205, its reception #206 and #207, the engine wiring) |
| S2 | Each data frame carries its byte offset in the file | done: a 24-bit offset in every data frame, robust and OFDM (3 of 60 bytes at the floor); the receiver places bytes by offset and refuses a conflicting overlap; files up to 16 MiB |
| S3 | The burst descriptor: rung and frame count on the air, re-cutting on a rung change | done: the descriptor on the air and read anchored (a lost one keeps the full window); a rung command between OFDM rungs re-cuts the unacknowledged bytes into a new epoch the receiver adopts from the descriptor; a two-station call deaf to its ACKs steps 8PSK to QPSK by re-cut, the file byte for byte (#214; gated macOS, Linux gcc with ASan and TSan, Windows) |
| S4 | Session and turn timing: render while the peer talks, key up on time | in progress (#217, #218 and #220 merged; the next burst rendered while ours is on the air in #225; the render worker and Inline's render bound to build): a strong tone ACK decides at its own end, not the window's latest (#217: a slow station's answer went from 0.8 s late to 0.7 s to spare); a call the peer closes mid-file ends its transfer as PeerClosed at either end (#218); each burst join limited where it is, the training symbols' scale to the data within 0.05 dB (was up to 0.6), 0.3-0.5 dB more margin at threshold (rung 4); the next burst's head and new members rendered while ours is on the air, from a content-keyed cache, within the burst's own airtime (#225) |
| S5 | The rate controller across the OFDM rungs | in progress: the design merged (#212: per-carrier DATA SINR through the TX distortion model, BICM information, rungs priced in delivered bytes per turn; one-step climbs, drops of any depth); S5a, the evidence, on branches: per-carrier SINR and hard EVM per member, the BICM information curve, each cell reduced to information at every target rung, tx's per-carrier powers at each rung. The input's quality: each frame's channel prior (#215) and the call's pooled channel evidence (in study) |
| S6 | Crossing between robust and OFDM; the 500 Hz geometry | to do |
| S7 | Chirpless bursts, the burst-length sweep, the M5 gate matrix against v1 | to do |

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
| Rung 1 DATA on the spread modem (MSK-DSSS) | User decision 2026-12-15, from study R1 (phy.md: fading +0.69 dB, every guard passed, no wrong block). One batch on `v2-integ-switch`: #257, the engine's per-modem decode costs, rate's pooled curves. Next: M3 at -10 dB on that SHA (20 seeds from 68802, at or above #165's 53.0 bps within noise), the fast gate, Codex's sign-off on rate, merge; close #241 and #250 | Mac |
| Rung 2 DATA on the spread modem (R3/7, #258, stacked on #257) | Study R2: R1's rule, protocol on #258. Next: arms pushed (`v2-r2-arm-spread`), the run on the Windows desktop (~1.5 h), the verdict; if it wins, rate re-fits rung 2's curves and M3 runs again | Mac |
| Connect on the spread modem | Codex's study, protocol agreed; tool `v2-codex-connect-spread`. Runs after R2. If it wins, 16-FSK and DBPSK leave the code entirely (the user's goal) | Codex, Mac |
| The short call | RS(13,7) d=7 kept; confirmation running on the Windows desktop (`v2-study-short-call-detect`, `docs/study/short_call/`). Next: the answer (a short fresh lead after the call, same estimator) | Windows, Codex |
| A shorter fast-mode ACK | User approved; the length keyed to the acknowledged rung. Next: the design note, Codex's review, then the build. Adopted only if no channel loses more than 1 % goodput and the pooled lower bound is above 0 | Windows |
| The control code's byte rule | Windows TX tests pass on the tree of e3bc7977. Restoring symbol-only rounding fails both length and validity checks. Include e3bc7977 in the Connect batch. | Windows |
| Post-merge jobs on v2 | gcc Debug, ASan, TSan and macOS Debug after every merge; fix forward | Mac |

The [Connect study protocol](docs/study/connect_spread/protocol.md) covers all three call frames.
After R2, verify the production lengths, catalog and raw 18-column files with the pinned reader,
run the paired study and check Pi 5 timing.
Removing a modem also requires the DATA result, M2 and the call deadlines.

### M5 OFDM link

Gate: the wideband matrix at or above v1 in every cell (SPEC; rate.md, "Evidence required for S5").

- S4: the render worker and Inline's render bound (Windows).
- S5: the controller is built (#233, #237). Left: its evidence, S5a against a fixed rung, then S5b's
  trials and the two-engine A/B (rate.md). The meter reads +0.26 dB optimistic on white low rungs;
  the candidate fix `v2-phy-fit-regression` waits on Codex's meter study, and rate's calibration
  waits on the meter (Mac).
- S6: the crossing between robust and OFDM, from the measured per-cell information; the connect
  pick from the Connect's own readings (rate.md, Open); the 500 Hz geometry (Mac, Windows).
- S7: chirpless bursts, the burst-length sweep, then the M5 gate matrix against v1.
- Chirp acquisition on fading: R1 found that from about -10 dB up both robust modems decode exactly
  the frames whose chirps were found, so acquisition is the robust floor's next limit (Mac, sync).
- First arrival on multipath (the split lock): a resolution-aware channel-response model and a
  session CFO reference, then a fresh pre-registered run on seeds 54201-55400 (sync.md, Open; Mac).
- The live sync report lags the call by about 657 ms (Codex's timing finding): sync's latency (Mac).
- link.md, Open: the step-down count (2 against 3) measured on whole calls; the link-lost timer
  in an engine test; turn hand-over after a file; the PA duty bound measured on a radio (Windows).
- The adaptive OFDM carrier mask for IF filters narrower than 2.8 kHz: designed and measured before
  it is built (link.md, Open).

### M6 Narrowband (500 Hz)

Gate: the 500 Hz matrix at or above v1, behind a 500 Hz IF filter too. The 500 Hz geometry as
configuration of the same code; the narrow robust modulation is not built; the narrow chirp is 2.2 s
(session.md, Open).

### M7 Session features

Gate: a three-station monitor test; file transfers with 500 ms VOX. Station ID, monitor mode, VOX
handling, carrier sense, manual accept (the operator keeps it). From session.md, Open: a hang-up
while the answer is on the air; the connect time against SPEC's 11.0 s (user decides whether the
target changes; the spread Connect study moves it); `C_max` measured on a Pi 5; the VOX attack bound
in `K_max`.

### M8 Frontends

Gate: the TNC compatibility suite and a GUI smoke run. GUI, TNC API and CLI on `engine` only; the
operator's setup note on the radio's IF filter (link.md, Open).

### M9 Parity and cut-over

Gate: SPEC's Definition of done. The full matrix (at least 5 seeds a cell); v1's on-air recordings
replayed; the hardware check (any radio, IONOS or Pi audio work needs the user's OK); then on the
air.

### Follow-ups (no milestone waits on them)

- The sweep tools' stations decode on a free budget; price them at the slowest station's costs
  (Mac).
- One definition of a "read" for every decode-cost row, then every row re-timed on the Pi 5 (Mac).
- The spread modem's carrier-SNR reading scatters (sd 1.4-2.5 dB on fading against 0.2-0.7 for the
  others) and its information curve does not collapse across channels (rate.md, Open; Mac).
- rate.md, Open: the offsets from tx's own levels; the curves' probe as a tool; calibrated DPSK LLRs
  on fading.
- dsp: an allocation-free FFT before the real-time receive path uses PocketFFT.
- #199 (overlap-add) waits for M5's timing residual.
- `tools/ofdm_fer/plan.cpp` readOption and readNumber exceed 50 lines; the lint does not check
  `tools/`.

### Seeds

Each study registers its seed block on its PR before it runs; no seed is used twice. Used through
75101; 54201-55400 are reserved for the first-arrival run; the next free block starts at 75201.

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
