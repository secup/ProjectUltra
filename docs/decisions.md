# Decisions

One line per decision, newest first, with the measurement or reason behind it.

- 2026-12-12: v1 and v2 name the same channel this way. In `sim`, each radio has a dial error, and a path's offset is the sender's error minus the receiver's (the receiver hears the sender that far up). v1's gate `--cfo-hz D` is dial errors +D/2 on ALPHA and -D/2 on BRAVO: ALPHA hears BRAVO at -D, BRAVO hears ALPHA at +D. `frame_probe sim`'s default 7.3 Hz path is BRAVO hearing ALPHA at v1's default gate. A v1/v2 comparison sets the dial errors this way, and also runs at 0 Hz (a peer at 0 Hz is measured too).
- 2026-12-12: a DPSK frame refused after removing its residual CFO is decoded once more at the chirp's CFO (rx's first recovery hypothesis). Through `sim::Air`, 20 frames per point: DQPSK at AWGN 0 dB 9 -> 17, -1 dB 2 -> 5, +1 dB 17 -> 20, Good 0 dB 10 -> 12; unchanged on Good 3, Moderate 3/6 and Poor 6 dB. A gate on the residual reading alone was measured and rejected (phy.md): it stops correcting the chirp's multipath phantom.
- 2026-12-12: `tools` may use `audio` and `tx` (cmake/modules.txt): `frame_probe` transmits known frames for a real analog path and reads its recording, before any engine exists. It still holds no private copy of a modem stage.
- 2026-12-12: the channel SNR on the one scale is read from the chirp, never from the frame: the chirp's power (it leaves at PEP with a constant envelope) over the channel's noise in the chirp's silent gaps. The frame's noise bins hold tx's peak-control distortion (DPSK clipped 10-14 dB under its signal), which would cap a clean channel's reading near 12 dB. Measured through `sim::Air`: within +0.13 dB of truth from -14 to 20 dB AWGN, CFO within 0.01 Hz from -10 dB up.
- 2026-12-12: a `dsp` module (FFT, streaming FIR, analytic signal) sits under `phy`, `sync`, `tx`, `rx` and `sim`: the simulator and the receiver need the same analytic filter, and standard 1 allows one implementation. PocketFFT is private to it.
- 2026-12-12: lint tools pinned to clang-format 22.1.4 and clang-tidy 22.1.8 (PyPI wheels), so CI and local runs agree.
- 2026-12-12: a module's directory exists only once it holds code; M0 builds `base` alone.
- 2026-12-12: tests use `tests/check.hpp` (one small header) instead of a framework, under standard 17.
- 2026-12-12: owners are two sessions, Mac and Windows (`README.md`, Owners).
- 2026-12-12: v2 lives on the orphan branch `v2`; v1 (`main`) is frozen except for fixes to on-air harm.
- 2026-12-12: one code family, turbo, for every frame. Measured against the girth-8 LDPC with its min-sum factor swept (fec PR #42), turbo leads at 1 % FER by 0.25 dB (short control frame), 0.05 dB (long, R1/2) and 0.75 dB (robust long). The LDPC family and its second decoder are not built.
