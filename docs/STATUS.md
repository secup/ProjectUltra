# Status: now / next / done

One page, for reading on a phone. Plan: `docs/ARCHITECTURE_PLAN.md`.
Updated 2026-12-10.

## Mode
- Features are frozen. Bug fixes are allowed. The work is a step-by-step clean-architecture refactor.
- The Mac takes the receiver side (layers 1-5), Windows the call side (layers 6-9).

## Now
- One landing branch, `land-c`: landings 4+5 + the anchor fix, phase-wrap (B2), TX golden vectors (N1),
  the PING/PONG removal (the call opens with its CONNECT), Windows' env registry (N5), rate trace (N2),
  clock seam (N3), sender check (A1), SNR pool fix (A4) and cancelled-call fix, and the CI time-guard
  splits. Proof so far: replay corpus identical apart from PINGs; GUI pairs level; the third-caller bug
  fixed. TNC sweep running; lands on main through CI when green.
- B1 found and fixed on branch `radio-path` (7e2746d0): on a real radio the GUI stopped its capture at every
  transmit. That reset the decoders and made the sender drop the peer's next tone ACK as a duplicate (sim
  radio path, AWGN 20: 490 vs 880 bps). Now a keyed receiver gets zeros, like the TNC. New test option
  `gui_qso_scenario.sh --radio-path`. Proof running (radio path vs sim path, 7 cells x 3 seeds).

- B1 proven: paired GUI A/B, 7 cells x 3 seeds - the fixed radio path equals the sim path (21/21 PASS); before, the
  radio path lost 31 % and an MC-DPSK session at -3 dB through a CFO step failed on every seed.
- C1 fixed on `tx-air-end`: PTT stays down until the last sample is on the air (measured through a loopback: the GUI
  released ~100-275 ms early). Windows' engine record/replay (N2 tap) is ready. Both land as `land-d` after `land-c`.

## Next
- Plan change (operator): **rebuild, don't patch.** Where a design is wrong, build the new module and swap it in when
  it scores equal or better; old code gets only bugs that hurt on air today.
- Mac: scored replay (N4, the judge for a rebuilt receiver); then rebuild the transmit chain + audio/PTT as one module
  for GUI, TNC and tools; then the receiver orchestration.
- Windows: protocol harness (N3), A2, then the `Connection` rebuild.

## Done (latest first)
- 2026-12-10: nine-layer architecture review; plan written.
- 2026-12-10: main 6818c213: tail-ACK, landings 1-3 (Windows thread fixes, `prx`, monitor MC-DPSK join).
- 2026-12-09: main 0690e594: monitor tone CONNECT_ACK, 500 Hz marker fix.
- 2026-12-09: main 4f6d54d4: station identification (periodic IDENT, tone CONNECT_ACK).

## Waiting on the operator
- Any tag or release. Three wire breaks are unreleased on main: station-id, FILE_CANCEL id, callsign widening.
