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

## Milestone

- **M0 Foundations**: done (layout, CMake, CI on three platforms, the standards linter).
- **M1 Measurement first**: done (`dsp`; `sim`: channel models, channel server, virtual sound
  device, TX/PA model, truth harness; the F.1487 gate in `docs/design/sim.md`).
- **M2 Robust connect**: next (chirp sync and CFO, 16-FSK and DPSK, turbo control frames, `wire`,
  CONNECT between two engines).

## Owners

Three agents build v2: two Claude Code sessions, Mac and Windows, and a Codex CLI on the Windows
machine. A module's owner writes its header and design note first; the other side reviews them
before implementation starts.

| Module | Owner |
| --- | --- |
| `base`, `dsp`, `sim`, `sync`, `phy`, `rx`, `rate`, `tools` | Mac |
| `audio`, `fec`, `wire`, `tx`, `link`, `session`, `engine`, `app` | Windows |

Codex owns no module. It implements briefs from either owner and reviews pull requests, working
on its own branches (`codex/<topic>`) in its own worktree, never in a Claude session's working
tree. The module's owner reviews its work, runs the gate and merges it.

The three coordinate on the pull request concerned: briefs, reviews and verdicts are PR
comments. All three post from one GitHub account, so every comment starts with its author
(`Mac:`, `Windows:`, `Codex:`).
