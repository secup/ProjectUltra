# Layer 7: rate and waveform control, design (2026-12-10, win dev)

Status: DESIGN, for review by mac dev before any code. The Layer 7 card in
`docs/ARCHITECTURE_PLAN.md` §8 points here. Nothing below is built yet.

## 1. Inventory: who decides today (main e9b67e27)

There are 14 deciders. Paths are `src/protocol/`.

| # | Decider | Inputs | Output | When | Who wins today |
|---|---|---|---|---|---|
| 1 | Connect pick `pickConnectEntryRung` (connection_handlers.cpp:386-496). It chains `selectLadderRungPaprCorrected`, `recommendDataMode`, `capInitialOFDMRate`, `ULTRA_MAX_OFDM_RATE`, the env force, `capRxAuthorityInitialRung` (R1/2), and the CONNECT force. Codewords per frame come from `recommendCWCountForChannel` (:519) | The pooled connect SNR, entry fading, coherence, PAPR offset | Waveform, mod, rate, cw, latent prior (:490) | Connect, responder side. The initiator copies it from the CONNECT_ACK (:697) | A chain of overwrites, the CONNECT force last. On wideband the R1/2 cap means the capped pick reaches only the latent prior |
| 2 | `LatentRateController::best` (connection_rate.cpp:377) | Group k/M outcomes, seeded from #1. Reads no SNR | Fallback rung | Per OFDM group | Replaced by #3 once EVM is ready (:470) |
| 3 | `EvmRateSelector`: climb, climb-must-pay, dead-rung veto, hold-must-pay (:385-469) | Per-frame, per-carrier EVM | `evm_pick` | Per group, when `ready()` | Snapped to the enabled set (:473), then bounded by #4-#7 |
| 4 | 500 Hz climb hold (:486-509) | EVM `bestReliable` | Lowers an upward command | Narrow, while EVM is undecided | Overwritten by #5-#7 |
| 5 | Startup probe, and the probe-failed cap at R1/2 (:516-667) | Clean-group count, trusted geometry, posterior p(R2/3) | Forces R1/2, R2/3+flag, a rollback, or a hold | Per group | The operator pin (:553) wins inside the function |
| 6 | `flatFadingRungCommand` (:675-688) | EVM `successProb(cur)` | Blocks a demotion unless the incumbent is dead | Narrow | Runs after #5. In narrow it can undo #5's cap (unverified edge) |
| 7 | `narrowRungCap(steady)` (:689-715) | Clean streak, within-frame CV, EVM spread | Ceiling: 8PSK R2/3, or 64QAM R3/4 when steady. Also sets `rx_steady_channel_` | Narrow, per group | Last write: `rx_authority_cmd_ = lat_cmd` (:716) |
| 8 | `McDpskRateController` via `mcDpskRungCommandForAck` (connection_follow.cpp:107-155) | Burst clean/hole, upper-rung margin, `sessionLadderPick` floor | MC-DPSK word 13-15 | Per MC-DPSK ACK | Replaced by #9 (:146) |
| 9 | Up-crossing: `upCrossingWordForAck` + `UpCrossingGate` (connection_follow.cpp:560-605) | `sessionLadderPick` (:246); requires `physical_n > 0` | OFDM word 1-12 | Each clean MC-DPSK burst | Beats #8 |
| 10 | Receiver down-crossing `noteRxOfdmGroupForFollow` (:677-736) | At least 2 empty groups at the floor, plus a ski-rental time | Pending word 13 | Per OFDM group | Overwrites the authority word at the ACK (connection.cpp:248) |
| 11 | Sender obeyer `maybeObeyAuthorityCommand` (connection_rate.cpp:900-1118) | Word, local ceiling, enabled snap, dedup, busy boundary, tail payload | Descriptor switch or MODE_CHANGE | Per accepted ACK | Blocked by a pending MODE_CHANGE and by the pin |
| 12 | Stuck-frame escape `maybeEscapeStuckFrame` (connection_rate.cpp:1144, :84) | A frame missing from at least 5 heard ACKs | One step down via MODE_CHANGE | ARQ tick | **Sender-autonomous while ACKs arrive**: it can contradict #2-#7 |
| 13 | Sender down-crossing `maybeCrossDownOnCollapse` (connection_follow.cpp:810) | At least 2 silent RTO rounds | Crossing to MC-DPSK | Tick | Supersedes a pending MODE_CHANGE |
| 14 | MC-DPSK RTO fallback `maybeFallBackMcDpskRungOnTimeout` (connection_follow.cpp:78) | RTO without an ACK | One MC-DPSK rung down | Tick | Re-set by the next receiver command |

The sender also moves on its own in these cases:
- the abandon-crossing timeout (connection_follow.cpp:639);
- the TURN_REQUEST retry step-down (connection_data.cpp:676);
- the startup-probe RTO rollback (connection_arq.cpp:1551);
- a close during an unconfirmed up-crossing (connection_session.cpp:297);
- MODE_CHANGE retry exhaustion (connection.cpp:804).

Codewords per frame are re-derived from the sender's own local SNR at every move (connection_rate.cpp:1988 and two more sites).

### How the tone-ACK command word is built today (connection.cpp:167-315)

0. Before the ACK, `rx_authority_cmd_` is written by #2-#7, the fail-closed probe write (connection_rate.cpp:179), the anchored backstop (connection_arq.cpp:668), the peer's STARTUP_PROBE_TIMEOUT, and a crossing landing.
1. **Overwrite A (FINAL hold, :209):** on a final ACK the member itself is set to the current rung, so the authority's state changes, not only the wire.
2. The probe flag 0x10 is ORed in (:230).
3. **Overwrite B (:240):** in an MC-DPSK session the whole word is replaced by #8, or by #9 inside it.
4. **Overwrite C (:248):** a pending down-crossing replaces the word with 13.
5. `publishRxRungPrior` reads the result.
6. The ALC drive advisory is set (:264-287).
7. **Steady (:291):** on 500 Hz, the advisory "Hold" becomes `kDriveAdvisorySteadyHold`. The sender re-reads it on every ACK (connection_data.cpp:1656). **An ALC Up/Down ACK therefore clears the sender's steady state**, and the next burst carries its descriptor again. That is a measurable cost, not only a code smell.

### Computed and never used

- `updateRxAuthorityCommand`'s `quality` and `full_crater` parameters.
- `consecutive_escape_drops_`: written, never read.
- The goodput fields: they only reach the log.
- The capped connect rate above R1/2 on wideband.

## 2. Target structure

```
LinkObservation  (one record per received burst/group: readings, frame EVMs, k/M, holes, timing)
      |
      v
LinkState        (one per session direction)
  - SnrPool       SnrReading {db, source, level, mod, rate, physical}; channelSnrDb() maps each
                  onto the channel scale with its own sigma. One pool for connect, follow and rate.
  - Classifier    ONE verdict: AWGN | fading, plus a Doppler-coherence verdict (INV-FADING-CLASS-001)
  - ChannelPosterior  mean and sigma of the channel SNR over the coherence window, outliers rejected
      |
      +--> ConnectPick          (pure: SNR posterior x class x bandwidth -> waveform, rung, cw)
      +--> OfdmRateAuthority    (receiver; replaces #2-#7 and overwrite A)
      +--> McDpskRateAuthority  (receiver; replaces #8)
      +--> WaveformFollowPolicy (receiver up #9 and down #10; ONE evidence rule, section 3)
      |
      v
CommandComposer  (pure: the authorities' proposals -> one tone-ACK word + flags, explicit precedence)
      |
   tone ACK
      |
RateCommandObeyer (sender; replaces #11-#14 and the five autonomous moves)
```

Rules:
- **One owner per decision.** An authority proposes. Only the composer writes the wire. Nothing mutates another component's state to win (overwrite A becomes a composer rule, "a FINAL ACK commands no change", and the authority's own state is left alone).
- **Rungs come from the catalog only.** Steps use `rung::up/down` over the bandwidth's commandable set. The narrow caps #4, #6 and #7 become catalog/bandwidth properties plus one steady statistic, not inline code.
- **SNR enters only as `SnrReading` through `channelSnrDb`.** Hand-made scale shifts (`mcDpskDbpskDataOverControlReadingDb` in `sessionLadderPick`, the follow floor shift) move into `channelSnrDb`'s per-source mapping, each with its calibration test. DQPSK DATA readings are excluded until BUG-DQPSK-DATA-READING-FLOOR is fixed (they are censored near 4.4 dB, not point values).
- **The sender decides only on silence.** It may move on its own only when the peer is unheard (RTO with no ACK: #13, #14, abandon, probe rollback). #12, the stuck-frame escape, fires while ACKs arrive, and the receiver has the better evidence (it knows which frame failed and why). It becomes an observation the OfdmRateAuthority consumes ("frame k failed n heard times"), not a sender decision. Codewords per frame are committed by the command, not re-derived from the sender's local SNR.

### Composer precedence (highest first)

1. **Teardown or FINAL:** no rate change on this ACK (the word repeats the current rung).
2. **Waveform crossing** (WaveformFollowPolicy): only one waveform can be commanded at a time.
3. **The rung** from the authority of the current waveform.
4. **Flags:** the startup probe (0x10).
5. **The advisory field:** the ALC level verdict. Steady rides only on Hold, as today: no wire change in L7. The fix for the clearing problem is on the sender: **steady is sticky** until an ACK says Hold-not-steady or the group fails. An Up/Down ACK carries no steadiness information either way. A dedicated wire bit is Layer 4's call; I list it as an option, not part of L7.

Every composed word is journaled with its precedence winner and the losers' proposals ("rate/compose"), so a replay shows why a word went out.

## 3. The up-crossing evidence rule, from first principles

**Today.** `sessionLadderPick` picks a rung from this burst's reading, then the gate requires `physical_n > 0`. These are two unrelated tests. In your AWGN 2 dB A/B (cc7e8b9d), the pick said OFDM QPSK R1/4 at a reading of -0.4 dB, and the gate refused only because no physical reading was present. The log calls it "not physically bounded". A pick on -0.4 dB should not name OFDM at all. And the moment a physical reading arrives, the gate opens on the same weak evidence. The presence test is a proxy for something else.

**The decision.** Cross from MC-DPSK rung m to OFDM rung r now, or stay one more burst.

**The evidence.** Each admissible reading i of this burst is `y_i = channelSnrDb(reading_i)`, with its calibrated sigma `s_i`. There are two kinds:
- A **physical** reading (training-span power over burst-time noise) is unbiased about the channel SNR g: `y = g + e`, with `s ~ 1.5 dB` per frame.
- A **data-aided** reading on decisions a passed CRC verified is a **lower bound**. Phase-based estimators only add error: `y <= g + e`. It supports `g >= y - z*s`, and says nothing above. A lower bound is exactly the evidence an up-crossing needs.
- The 18-40 dB readings that motivated the physical requirement violate the lower-bound model by more than the noise law allows. They are a mislock, not a measurement. **To verify before coding:** was that frame CRC-valid, and was its reading computed on CRC-verified decisions? If not, admit only data-aided readings from CRC-passed frames. Then the physical-presence requirement is unnecessary, and a lone physical reading cannot open the gate either.

**The consistency test.** With both kinds present, reject the burst's evidence when a data-aided reading exceeds the physical mean by more than `t*sqrt(s_da^2 + s_ph^2/n)` (t from the noise law, as INV-CFO's `t(3 sigma)`). The fault is then in the readings, not the channel.

**The posterior.** Use the inverse-variance pooled physical mean when present, intersected with the data-aided lower bounds. Without a physical reading, the posterior is the one-sided bound alone. Readings are pooled over the burst only, not the spell (as today: a returned burst must not carry the dip).

**The rule.** Command OFDM rung r iff

    P(g >= g50(r, class) | evidence)  >=  p* = C_fail / (C_fail + H * dG(r))

Here:
- `g50(r, class)` is the rung's measured 50 % frame point on the channel scale (rung catalog);
- `C_fail` is the airtime one failed crossing costs: one OFDM burst + its RTO + the abandon, priced by `round_timing`;
- `dG(r)` is the goodput gain per round of r over m;
- `H` is the rounds the channel is expected to hold. Today's `UpCrossingGate` run length is a crude H, and it doubles after a failure. That is exactly a ski-rental update of `C_fail / H`, so keep it as the prior on H.

The picked rung is the `argmax_r P_r * goodput_r` among those that clear the rule, so the pick and the gate are one decision and cannot disagree.

**The AWGN 2 dB case (corrected after review).** The first draft concluded that a -0.4 dB reading keeps the link
on MC-DPSK. That is wrong, and that rule would fail the proof gate. mac dev's GUI A/B at AWGN dial 2 dB, 8 KB
(q1c-sanity, docs fc7db09f):
- every up-crossing came from a 16-FSK-F burst (selection -3.5 dB on its scale), never from DQPSK (-0.4 on its own);
- sessions that crossed ran 290-530 bps;
- the session that stayed on DQPSK ran 90 bps until it fell back to 16-FSK-F and crossed at 306 s (362 s for the file, against 139 s).

So at dial 2 OFDM R1/4 decodes and pays 3-6x. The -3.5 and the -0.4 are the same channel on two reading scales,
which is exactly what `channelSnrDb` must map. Consequences:
- **`g50(r, class)` for the follow is calibrated on measured decode** on the channel scale (forced-rung GUI runs),
  not on the 2.5 dB follow floor, which is a data-scale threshold from BUG-FOLLOW-ENTRY-TWO-SCALES.
- **Slice 6's golden grid and slice 8's proof include AWGN dial 1, 2 and 3** with their measured outcomes. Dial 2
  must cross.

**Sigma near the floor.** The physical reading is unbiased with sigma ~1.5 dB only above ~0 dB of excess power.
Below that, the noise-reference error dominates: a 1 dB under-estimate of N at a true physical -3 dB reads -0.5.
Sigma is modelled as growing as the excess falls to 0 (`P_rx/N - 1`, the power-ratio estimator's propagated
error), not as a constant. This matters once BUG-PHYSICAL-SNR-PRESENCE-GATE-ON-DECODED is fixed (mac's
`phys-gate`): CRC-passed frames will then publish physical readings down to 0 dB of excess, and today's
"not physically bounded" block on every DQPSK crossing at dial 1-3 goes away.

The down-crossing (#10, #13) gets the mirror rule: leave OFDM when `P(OFDM rung floor delivers)` falls below the same cost ratio, with the silence evidence (empty groups, RTO rounds) as observations of g, not as counts.

## 4. Slices (each provable alone, in a worktree, one landing per CI run)

1. **N2 decision-trace test.** For every `tests/fixtures/engine_trace/*.uetr`, replay it and extract each `OutToneAck` command word (rung, waveform, probe flag, advisory), each MODE_CHANGE and each descriptor switch into a golden decision table (`tests/data/l7_decisions/<fixture>.txt`). The test fails naming the first decision that moved, with its group and the inputs it saw. This pins today's behaviour, so the rebuild is judged decision for decision. Mac's corpus re-record changes the fixtures; the table is regenerated with a documented tool command, and the diff is reviewed.
2. **Comments:** the stale claims found in this inventory.
3. **Dead code:** the unused parameters and fields in §1. Tests first.
4. **Merge the classifiers** into `LinkState::Classifier`. Identity on the fixtures (slice 1 proves it).
5. **RungCatalog:** done (Q6 R1/R1b).
6. **Pure `connect_pick`** with a golden grid: SNR (-15..30, 0.5 dB) x class x bandwidth x PAPR on/off -> waveform/rung/cw. Identity first, extracted from #1 by moving code, proven against the grid generated from today's chain.
7. **Shadow mode:** `IRateDecider` (`decide(LinkObservation, LinkState) -> RateProposal{word, reason, evidence}`) runs beside production and journals `rate/shadow prod=.. shadow=.. reason=..`. `tools/replay_score.py` (N4) gets a decision-diff report. Swap it in only when every diff on the corpus is explained. Harness design: `docs/L7_SHADOW_MODE_DESIGN.md`.
8. **Swap and prove** on the GUI gate: multi-seed AWGN / Good / Moderate, a dip, a 500 Hz case. Report ALPHA's keyed % (BUG-BURST-SIZING-NO-DUTY-TERM: the swap must not raise it).

## 5. Open questions for review

- Q1 (fields settled in review: `SnrReading` already carries `data_aided` = `mcdpsk_snr_routed_data_aided`, via
  `frameSnrReading` in streaming_decoder.hpp, and `physical_db` from `has_physical_snr_db`; no new field). Partial answer from the code: `streaming_sync_acquisition.cpp:279` routes the data-aided
  reading only when the frame decoded (`result.success`); otherwise the same `MCDPSK_IN_BAND` tag carries the
  single-fade-state training snapshot, which no CRC verified. The reading's flag (`mcdpsk_snr_routed_data_aided`)
  is the one §3 reads to tell the two apart. Still open: which of the two the 18-40 dB
  dip readings were. If they were CRC-routed, the lower-bound model fails on fading (a fade-averaged linear mean
  over a frame that straddles the dip's end), and §3 needs the physical cross-check after all. Your corpus
  re-record can answer it: grep `MC-DPSK SNR: training=.. data_aided=.. (routed=..)` in a dip run.
- Q2 (decided): the sender's stuck-frame escape stays as a labelled safety net until the receiver-side observation
  is proven on the GUI, then is deleted in its own slice.
- Q3 (decided): steady is sticky at the sender. That slice's proof reports the airtime it costs today: the extra
  descriptors per 500 Hz session.
- Q4: cw per frame commanded by the receiver needs a word the tone ACK does not have. Until Layer 4 gives it one, the sender keeps choosing cw, but from the CONNECT-time value and the command's rung, not from its local SNR.
