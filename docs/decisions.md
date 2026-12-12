# Decisions

One line per decision, newest first, with the measurement or reason behind it.

- 2026-12-12: a `dsp` module (FFT, streaming FIR, analytic signal) sits under `phy`, `sync`, `tx`, `rx` and `sim`: the simulator and the receiver need the same analytic filter, and standard 1 allows one implementation. PocketFFT is private to it.
- 2026-12-12: lint tools pinned to clang-format 22.1.4 and clang-tidy 22.1.8 (PyPI wheels), so CI and local runs agree.
- 2026-12-12: a module's directory exists only once it holds code; M0 builds `base` alone.
- 2026-12-12: tests use `tests/check.hpp` (one small header) instead of a framework, under standard 17.
- 2026-12-12: owners are two sessions, Mac and Windows (`README.md`, Owners).
- 2026-12-12: v2 lives on the orphan branch `v2`; v1 (`main`) is frozen except for fixes to on-air harm.
- 2026-12-12: one code family, turbo, for every frame. Measured against the girth-8 LDPC with its min-sum factor swept (fec PR #42), turbo leads at 1 % FER by 0.25 dB (short control frame), 0.05 dB (long, R1/2) and 0.75 dB (robust long). The LDPC family and its second decoder are not built.
