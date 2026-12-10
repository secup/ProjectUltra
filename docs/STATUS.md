# Status: now / next / done

One page, for reading on a phone. Plan: `docs/ARCHITECTURE_PLAN.md`.
Updated 2026-12-10.

## Mode
- Features are frozen. Bug fixes are allowed. The work is a step-by-step clean-architecture refactor.
- The Mac takes the receiver side (layers 1-5), Windows the call side (layers 6-9).

## Now
- Landings 4+5 plus the anchor fix (Windows), one branch at 9455a66c on main 6818c213: the Mac's proof is
  running (every GUI pair so far passes, level with main). It lands on main when green.
- PING/PONG removal (Mac): the call opens with its CONNECT. Branch `ping-removal` 88a17abc on 9455a66c,
  pushed; its proof is running (replay corpus, GUI A/B, third-caller runs, TNC sweep).
- Safety nets:
  - Mac: TX golden vectors (N1) on branch `tx-golden`, CI green; lands after the landings.
  - Windows: rate decision trace (N2) and the protocol clock seam (N3) on `win/engine-trace`, env registry
    (N5) on `win/env-registry`.

## Next
- Mac: scored replay (N4).
- **Bugs to test first:**
  - A1: in-session frames are not checked for the sender (Windows, test first).
  - A2: a third station's CONNECT cancels our call.
  - B1: on a real radio, the CFO lock is wiped at every transmit.
  - A4: frames not addressed to us feed the SNR pool (the double entry is fixed in landings 4+5).
  - C1: PTT timing.
- B2 (phase-wrap hang) is fixed on branch `phase-wrap` (23cdbc3f); it lands after the landings.

## Done (latest first)
- 2026-12-10: nine-layer architecture review; plan written.
- 2026-12-10: main 6818c213: tail-ACK, landings 1-3 (Windows thread fixes, `prx`, monitor MC-DPSK join).
- 2026-12-09: main 0690e594: monitor tone CONNECT_ACK, 500 Hz marker fix.
- 2026-12-09: main 4f6d54d4: station identification (periodic IDENT, tone CONNECT_ACK).

## Waiting on the operator
- Any tag or release. Three wire breaks are unreleased on main: station-id, FILE_CANCEL id, callsign widening.
