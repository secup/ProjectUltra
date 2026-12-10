# Status: now / next / done

One page, for reading on a phone. Plan: `docs/ARCHITECTURE_PLAN.md`.
Updated 2026-12-10.

## Mode
- Features are frozen. Bug fixes are allowed. The work is a step-by-step clean-architecture refactor.
- The Mac takes the receiver side (layers 1-5), Windows the call side (layers 6-9).

## Now
- Landings 4+5 plus the anchor fix (Windows): being rebased onto main 6818c213 as one branch. The Mac then proves it and lands it.
- The architecture plan is written: `docs/ARCHITECTURE_PLAN.md`.

## Next
- **Step 1, safety nets:**
  - Mac: TX golden vectors (N1), scored replay (N4).
  - Windows: rate decision-trace test (N2), protocol trace harness (N3), env registry (N5).
- **PING/PONG removal (Mac, already designed):** the call opens with the CONNECT. Its own gates.
- **Bugs to test first:**
  - A1: in-session frames are not checked for the sender.
  - A2: a third station's CONNECT cancels our call.
  - B2: possible phase-wrap hang.
  - B1: on a real radio, the CFO lock is wiped at every transmit.
  - A4: frames not addressed to us feed the SNR pool.
  - C1: PTT timing.

## Done (latest first)
- 2026-12-10: nine-layer architecture review; plan written.
- 2026-12-10: main 6818c213: tail-ACK, landings 1-3 (Windows thread fixes, `prx`, monitor MC-DPSK join).
- 2026-12-09: main 0690e594: monitor tone CONNECT_ACK, 500 Hz marker fix.
- 2026-12-09: main 4f6d54d4: station identification (periodic IDENT, tone CONNECT_ACK).

## Waiting on the operator
- Any tag or release. Three wire breaks are unreleased on main: station-id, FILE_CANCEL id, callsign widening.
