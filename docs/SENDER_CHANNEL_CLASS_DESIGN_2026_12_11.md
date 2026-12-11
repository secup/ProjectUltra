# The sending station's channel class: design (2026-12-11)

Status: DESIGN, to implement on a win/* branch after the landing (cd63eb65 or later). Companion to
docs/CFAR_FADING_INDEX_DESIGN_2026_12_11.md (Addendum 3: the sender never measures; MODE_CHANGE's
fading byte differs between first send and retry). The receiver's side - publishing per-frame evidence
(each MC-DPSK frame's temporal index, each OFDM burst's LTS index and Doppler verdict) and one pool entry
per measurement - is the Layer 5 `RxEvidence` / `LinkObservation` work, not this document.

## What the sender actually uses the class for

The class reaches the sender's decisions through ONE physical quantity: the channel's coherence time
(design Doppler). `designDopplerForFadingIndex` (connection_policy_channel.hpp:27-29) gives 0.1 Hz for
AWGN and Good alike and 0.5 Hz only for Moderate, which reaches `coherenceAdjustedFadingIndex` only
through a VALID coherence verdict. AWGN vs Good therefore changes nothing on the sender; only
"Moderate, by a valid Doppler verdict" does (frames capped at Tc = 846 ms, resends paced on 0.5 Hz).

Today (Addendum 3) the sender's `fading_index_` is its 0.0 default and its verdict is never valid, so
every sender consumer runs at 0.1 Hz: the codeword count is the rung's baseline (every baseline frame
is 0.7-1.3 s, under 4.23 s: `recommendCWCountForFading`, connection_policy_timing.hpp:407-437) and
resends pace on Tc = 4230 ms.

## The rule

1. The sender has no channel measurement of its own: it hears its peer only as tone ACKs, and a tone
   ACK feeds nothing. Its channel class is UNMEASURED, never a 0.0 that reads as AWGN - the same
   sentinel error as BUG-PEER-CFO-ZERO-SENTINEL ("measured" is a flag, never a value).
2. A value both ends must agree on is computed from information both ends have (the wire), never from
   one end's own measurement. The codeword count is such a value: the sender announces it (burst
   descriptor `cw_per_frame`, MODE_CHANGE `cw_count`), and the receiver predicts it when it loses a
   descriptor (`channelFrameCodewordsFor`, connection_rate.cpp:1933, INV-DESC-RUNG-PRIOR-001, "both ends
   measure one channel" - false: only one end measures).
3. A local pacing choice with no measurement uses a declared design point, named as such.

## Per consumer (numbering of the consumer table, CFAR design Addendum 2)

| # | consumer | side | today | proposed |
|---|---|---|---|---|
| 9 | MC->OFDM crossing CW (connection_follow.cpp:390-394) | sender | coh(0.0) -> baseline | the rung's AGREED codeword count (rule 2): `agreedFrameCodewords(mod, rate, waveform)` |
| 10 | MODE_CHANGE CW (connection_handlers.cpp:1116-1120) | sender | coh(raw) -> baseline | same agreed function |
| 11a | startup-probe payload gate (connection_rate.cpp:797) | sender | coh(raw) | same agreed function |
| 11b | climb payload gate (connection_rate.cpp:847) | sender | coh(raw) | same agreed function |
| 11c | descriptor-lost rung prior (connection_rate.cpp:1933) | RECEIVER | coh(own reading) | same agreed function - it predicts the SENDER's choice, so it must use the sender's inputs |
| 12 | zero-progress resend hold (connection_rate.cpp:1415-1426) | sender | Doppler of coh(0.0) = 0.1 Hz | `pacingDopplerHz()`: this end's measured Doppler if it has one, else the declared design Doppler (ITU-R Good 0.1 Hz) |
| 13 | control retry spacing (connection_session.cpp:721, 785) | both | as #12 | as #12 (a receiver uses its own measurement once Layer 5 feeds it) |
| 10w | MODE_CHANGE fading byte (connection_handlers.cpp:1125) | sender | raw `fading_index_` first, gated `wireFadingIndex()` on retries | ONE value computed at the request (`pending_fading_index_`), used on the first send and every retry; an unmeasured end sends "unknown" (-1, shown n/a), never 0.00 AWGN |

`agreedFrameCodewords` = the rung's baseline (`recommendCWCount(mod, rate, waveform)`): no channel
input. On today's flow this is identity for every consumer above (they all evaluate at 0.1 Hz -> the
baseline), and it removes the hazard the Layer 5 fix would otherwise create: once the receiver's
verdict is fed and turns Moderate, today's #11c would predict a capped count while the unmeasured sender
keeps the baseline, and every lost descriptor would be decoded at the wrong codeword count.
**Ordering: this change lands with or before Layer 5.**

## The Moderate frame cap: a feature to earn back, not to keep by accident

The 0.5 Hz codeword cap exists in the code, but in a session it can bite only on a valid Moderate
verdict, which (Addendum 3) the protocol layer essentially never holds today. (A non-burst OFDM v2 DATA
feed can carry one; no log line shows the verdict state, so "never" is not proven.) Every GUI Moderate
result to date ran on baseline frames. Since 2026-12-03 the Wiener time interpolation is two-sided:
each frame's channel is interpolated between pilots, not extrapolated, which weakens the stale-CSI
premise of the cap. So:
- A/B first (GUI gate, ITU Moderate, coherent >= R1/2 rungs, the cap forced on both ends vs baseline,
  multi-seed). Only if the cap wins does it come back.
- If it wins, the cap is a function of the RECEIVER's Doppler verdict and must reach the sender. The
  tone ACK's 5-bit rung word has no spare value (1..12 OFDM with bit 4 the probe flag, 13..15 MC-DPSK)
  and its format is not this workstream's; the bit would be the tone-ACK owner's change. Doppler is a
  property of the path, reciprocal, so the receiver's verdict is valid for the sender's choice; the
  sender then announces the capped count in the descriptor as today, and #11c follows the bit, not its
  own reading.

## Wire bits

None for the proposed rule (identity). One bit (the receiver's "short coherence" verdict, tone ACK)
only if the Moderate-cap A/B wins.

## Implementation plan (after the landing)

1. `Connection`: the fading reading becomes optional (`fading_measured_` beside `fading_index_`, or NaN
   until measured); every consumer handles "unmeasured" explicitly. No behaviour change.
2. `agreedFrameCodewords` for #9, #10, #11a-c; CTest: for every rung, the sender's announced count
   equals the receiver's prior with the receiver holding a Moderate verdict and the sender none.
3. `pacingDopplerHz` for #12, #13 (identity: 0.1 Hz unmeasured).
4. MODE_CHANGE: one fading byte for every copy; CTest: first send and retry serialize the same payload.
5. Proof: steps 1-3 are identity on today's flow - replay every recorded session (the L7 slice-1 pinned
   decisions, the shadow mirror) and expect 0 changed decisions; step 4 changes only a display byte. Then
   one paired GUI A/B per behaviour change anyway (AWGN 10, Good 10, Moderate 15; 3 seeds), as
   requested.
