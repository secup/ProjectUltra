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

Updated 2026-12-15. Every PR that finishes an M5 slice or passes a milestone gate updates this
section in the same PR. The gates are SPEC's (Build order); each result is in the design note named.

| Milestone | State | Gate result |
| --- | --- | --- |
| M0 Foundations | done | builds green on Linux, macOS and Windows; the linter fails a planted breach |
| M1 Measurement first | done | channel models reproduce ITU-R F.1487 (`docs/design/sim.md`) |
| M2 Robust connect | done | connect on 20 of 20 seeds at -12 dB AWGN and -8 dB Good (`docs/design/tools.md`, the M2 sign-off) |
| M3 Robust data | done; re-run pending | 1 KB at -10 dB AWGN on 20 of 20 seeds, about 2.6x v1's goodput (#165, 16-FSK R1/4 at rung 1). Rung 1 is now the spread modem's (MSK-DSSS, R3/14; the R1 verdict, `docs/design/phy.md`), and rung 2 is to be (R3/7, on the R2 comparison's verdict): the gate is re-run on them once rate has their curves |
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
