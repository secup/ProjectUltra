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

## Next
- Mac: scored replay (N4); re-record the corpus without PINGs.
- Bugs: A2 (a third station's CONNECT cancels our call, Windows), C1 (PTT timing),
  BUG-HALF-OPEN-FALLBACK-DOUBLE-DELIVERY, BUG-OTASIM-TX-NOT-UNKEYABLE.

## Done (latest first)
- 2026-12-10: nine-layer architecture review; plan written.
- 2026-12-10: main 6818c213: tail-ACK, landings 1-3 (Windows thread fixes, `prx`, monitor MC-DPSK join).
- 2026-12-09: main 0690e594: monitor tone CONNECT_ACK, 500 Hz marker fix.
- 2026-12-09: main 4f6d54d4: station identification (periodic IDENT, tone CONNECT_ACK).

## Waiting on the operator
- Any tag or release. Three wire breaks are unreleased on main: station-id, FILE_CANCEL id, callsign widening.
