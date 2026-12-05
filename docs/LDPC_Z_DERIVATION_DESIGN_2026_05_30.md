# LDPC lifting-Z: derive in code via the BURST_HEADER descriptor (2026-05-30)

> **Note 2026-12-05 (historical design, left as written):** `SimulatedStation` was retired
> 2026-05-30 with `cli_simulator`; the `ULTRA_LDPC_Z` knob went 2026-08-02, the Z=81 receive paths
> 2026-11-29 and the last Z=81 plumbing 2026-12-04: Z=27 (n = 648) is the only lifting size, and
> the descriptor's payload byte still carries 27, unread (CHANGELOG 2026-12-04).

**Goal:** kill the 16 scattered `getenv("ULTRA_LDPC_Z")` reads. Replace them with ONE
code policy → the BURST_HEADER descriptor (the wire contract) → every consumer reads the
descriptor (RX) or the policy-set member (TX). Z stops being a process-global static flag
and becomes *derived in code* per burst.

## Why this is needed (the smell)
`ULTRA_LDPC_Z` is read at 16 sites across 6 files. Each consumer independently re-derives
Z (`atoi(env)==81 ? 81 : 27`) because the per-burst value isn't plumbed to all of them. The
TX chunker (connection) and the encoder (modem_engine) must agree on Z or you get the
truncation / 70%-zero-pad bug (`frame_v2.cpp:2563`, `connection.cpp:4355` comments). A
process-global env can't express "long LDPC for *this* file burst, short for *that* ACK" —
which is exactly what we want.

## The policy (user decision 2026-05-30): traffic-class-derived
```
selectBurstLiftingZ(ctx):
  if not OFDM            -> 27   // MC-DPSK always short
  if control frame      -> 27   // fast ACK turnaround
  if bulk / file burst  -> 81   // long LDPC (n=1944) — fade diversity where latency is free
  else (interactive)    -> 27   // short message, fast turnaround
```
- **Behavior-neutral for both validated paths:** `cli_simulator` short messages (no file) →
  27 (unchanged); GUI file transfer (`gui_qso_scenario.sh` ran `ULTRA_LDPC_Z:=81`) → 81
  (matches the validated harness). So this *codifies the de-facto state*, it does not flip an
  unvalidated default.
- Long codeword for bulk = principled: a 1944-bit block spanning ~1.8× the coherence interval
  at 0.1 Hz Doppler buys fade diversity; latency doesn't matter for a file. A short ACK wants
  Z=27 for turnaround. (See modem_engine.cpp:560 comment — Z=81 ⟹ cw_per_frame=2.)
- One discovery override (`ULTRA_LDPC_Z`) survives INSIDE `selectBurstLiftingZ()` only — a
  single labeled escape hatch for sweeps, not 16 scattered flags.

## Single source of truth
- **Wire contract (already exists):** BURST_HEADER descriptor `payload[5]` carries `lifting_z`
  (`makeBurstHeader` `frame_v2.cpp:468`; decode `frame_v2.hpp:600`). RX already calls
  `setActiveLDPCLiftingZ(bi.lifting_z)` (`streaming_ofdm_decode.cpp:771`) and caches
  `last_burst_descriptor_.lifting_z`.
- **TX authority:** the **connection** owns traffic class (`file_transfer_`, `use_burst_transport_`),
  so the policy lives there: `Connection::selectBurstLiftingZ()`. It sizes its own chunker and
  is pushed to the PHY encoder via the app (same path as `cw_count`, `app.cpp:949`).

## Data-flow after the change
```
TX:  Connection::selectBurstLiftingZ()  ── policy (traffic class) ───┐
        │ sizes chunker (currentDataPayloadCapacity, makeFixedDataFrame)
        └─ app pushes Z to modem  ─► StreamingEncoder::ldpc_lifting_z_
                                        │ encoder consumers read the member
                                        └─ makeBurstHeader(lifting_z) ─► descriptor payload[5]
WIRE:  BURST_HEADER.payload[5] = lifting_z
RX:  descriptor decode ─► last_burst_descriptor_.lifting_z (cached)
        └─ every RX consumer reads the cached descriptor value (NO env)
```

## Site classification (16 → 0 env reads on the data path)
| Site | Role | After |
|------|------|-------|
| `modem_engine.cpp:573` | TX decision | use app-pushed member (default 27); cw=2 coupling stays tied to it |
| `streaming_encoder.cpp:524,936,1154` | TX consumers | read `ldpc_lifting_z_` |
| `connection.cpp:1951,2214,2687,4355` | chunker sizing | `selectBurstLiftingZ()` |
| `frame_v2.cpp:2563` (`makeFixedDataFrame`) | frame builder | Z passed in as param (free fn) |
| `streaming_ofdm_decode.cpp:2734,2828,2898` | RX deinterleave | `last_burst_descriptor_.lifting_z` |
| `streaming_decoder.cpp:641` | RX decode | `last_burst_descriptor_.lifting_z` |
| `streaming_burst_interleave.cpp:463` | RX deinterleave | `last_burst_descriptor_.lifting_z` |
| `streaming_encoder.cpp:584` | TX descriptor | already uses member ✅ |

## C-policy LANDED 2026-05-30 — and the path-scoping that fell out of it
The flip is **gated on `use_burst_transport_`**, not just "file SENDING". Why: the file
transfer has TWO TX paths — the **default `SelectiveRepeatARQ`** path
(`use_burst_transport_=false`, `arq_.sendFixedDataWithFlags`) which emits **NO BURST_HEADER
descriptor**, and the **burst-group** path (`use_burst_transport_=true`, `formAndSendBurstGroup`)
which does. Long LDPC needs the descriptor (so RX learns Z=81) and the z=81⟹cw=2 coupling, so it
can ONLY ride the burst path. The first cut (gate = "file SENDING") broke the default path: the
chunker sized at Z=81 while the SR-ARQ frame builder stayed Z=27 → truncation. Adding
`&& use_burst_transport_` keeps the default path at Z=27 (its only consistent mode) and turns on
Z=81 only where the machinery exists.

**Proven:** 16→1 getenv (the 1 = the discovery override inside `selectBurstLiftingZ`). No
regression — `cli_simulator` short-msg PASS, `cli --file` default (use_burst=0) PASS at Z=27.
**Still pending the faithful GUI proof:** the Z=81 *burst-path* flip. `cli`'s burst harness
(`SimulatedStation`) is explicitly "not the faithful GUI gate" (it `(void)group_seq`s the
descriptor) and never set the encoder Z — so cli can't validate burst-Z81 (it was already
broken there by A+B; cli short-msgs never exercised it). The GUI burst path emits/decodes the
descriptor (the validated ~3.1 kbps path); the C-policy just changes the *trigger* env→policy on
that same machinery. Run `gui_qso_scenario.sh` WITHOUT `ULTRA_LDPC_Z` (so the policy decides) +
`ULTRA_BURST_TRANSPORT=1` to confirm the 27→81 flip delivers a file byte-exact before relying on it.

## Step-C findings (investigated 2026-05-30 — read before implementing)
1. **Dual TX architecture.** The GUI encodes via `ModemEngine`/`StreamingEncoder`
   (`modem_engine.cpp:573` sets Z); `cli_simulator` uses `StreamingEncoder` directly and
   sets NO Z (stays default 27 — its short `--test` msgs never hit the Z=81 burst path).
   This is *why* the 16 env reads exist: each path re-derived Z from the global env because
   there was no shared plumbed value. The connection is shared; the TX encoder is not.
2. **Step C is a BEHAVIOR CHANGE, not neutral.** Real no-env GUI today uses **Z=27 for files**
   (modem_engine static→27, chunker env→27). Z=81 only happens *with the harness env=81*. So
   the traffic-class policy *flips* real GUI files 27→81 — the intended change, but it must be
   validated on the faithful GUI, not assumed neutral. (A+B were neutral; C is not.)
3. **Step C is ATOMIC.** The chunker capacity (`connection.cpp` 1951/2214/2687/4355 +
   `makeFixedDataFrame` capacity) and the GUI encoder Z (`modem_engine:573`) must move off the
   SAME policy together. Split them and real no-env file transfers truncate/zero-pad 70% (the
   exact bug the 2563/4355 comments describe).
4. **Wiring surface:** `makeFixedDataFrame` has **10 callers** (all `connection.cpp` + 1 in
   `selective_repeat_arq.cpp`) — add a `lifting_z` param, pass `selectBurstLiftingZ()`.
   `modem_engine` needs a `setBurstLiftingZ()` setter + member; the **app** pushes
   `protocol_.currentBurstLiftingZ()` → `modem_.setBurstLiftingZ()` on change (guarded), since
   the connection has no encoder handle. The single env override lives ONLY inside
   `selectBurstLiftingZ()`.
5. **Decomposition to stay provable:** land **C-plumbing** first — `selectBurstLiftingZ()`
   returns *today's* env-behavior (`env==81?81:27`, no traffic class yet), wire all sites + the
   app push, prove byte-identical (neutral, like A+B). THEN **C-policy** — add
   `|| (isOFDM && file_transfer_ SENDING)` to the policy; prove the 27→81 flip on the GUI file
   transfer (multi-seed) + an interactive OFDM msg stays 27. Codex counter-check the C-policy diff.

## Build order (separately provable)
- **Step A — RX trust-the-wire (lowest risk).** RX consumers read the cached descriptor Z
  instead of env. Behavior-neutral in the harness (descriptor==env==81); strictly *more*
  correct (the `:2828` site is env-only today with no descriptor fallback — a latent bug).
  Proof: GUI file transfer Z=81 decodes byte-exact; `cli_simulator` Z=27 short-msg PASSES.
- **Step B — TX consumers read the member.** `streaming_encoder.cpp` consumers read
  `ldpc_lifting_z_` (modem_engine still sets it from env at this step). Behavior-neutral.
- **Step C — the policy authority (behavior-defining).** `Connection::selectBurstLiftingZ()`
  (traffic class, one env override inside) → chunker sites + `makeFixedDataFrame(z)` param +
  app pushes Z to `modem_engine` (replaces the `:573` env read). Remove the last env sites.
  Proof: cli short-msg → 27 byte-exact; GUI file → 81 byte-exact; an interactive OFDM msg →
  27. Multi-seed GUI, no regression.
- **Gate:** Tier-0 → Codex counter-check the full diff under the four-tier stack before merge.

## Invariants (must not break)
1. TX chunker Z **must equal** the encoder Z for every burst, or frames truncate / zero-pad.
2. RX deinterleaver block size **must equal** the encoder's, sourced from the descriptor.
3. Z ∈ {27, 81} only (defensive clamps already in `setLDPCLiftingZ`). Z=81 ⟹ cw_per_frame=2.
4. A frame decoded *before* its group's descriptor arrives falls back to Z=27 (legacy), not 81.
