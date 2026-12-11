# Layer 7 slice 7: the shadow-mode harness, design (2026-12-10, win dev)

Design only; nothing here is implemented. It waits for mac dev's one-scale SNR rework, because the shadow's
SNR inputs are the two quantities that rework defines. Parent: `docs/L7_RATE_CONTROL_DESIGN.md` §2 (target
structure) and §4 slice 7.

## 1. What the harness is for

A candidate rate/waveform controller has to be judged decision for decision against production before it
is swapped in (slice 8). The harness runs the candidate as an `IRateDecider` beside production. Production
keeps the wire. The candidate's proposal is journaled next to the word production sent, with the evidence
each side used. Two rules:
- **The shadow is a pure function of observations.** It cannot read `Connection` state, mutate anything,
  or reach the wire. Whatever it needs must be in its observation. That is how the harness also tests
  whether the observation is complete.
- **Every diff gets a reason.** The swap gate is "every diff on the corpus is explained by a reason from a
  closed list, and the GUI gate agrees". It is not "the diffs look better".

## 2. Inputs: two SNRs and the impairments

Per mac dev (2026-12-10), the controller's SNR inputs are exactly two quantities per frame. Nothing else
carries SNR into the decider.

1. **Channel SNR.** A power ratio (MC-DPSK physical; OFDM LTS meter) minus that frame span's measured level
   below the TX peak, on the gate dial scale. It answers *which waveform and rung family the channel can
   carry*: crossings, the connect pick, the floor. It is valid on any frame whose span was found, decoded or
   not, so it is the only SNR a lost frame has.
2. **Decoding SNR.** MC-DPSK data-aided, or OFDM EVM / MIESM, clip included. It answers *how much margin this
   rung has here*: the climb within a waveform. Only frames whose decisions a CRC verified produce it (§3 of
   the parent design: a lower bound on the channel, never above it).

The impairments come beside them. None of them is an SNR:
- **Fading class:** AWGN or fading by fade depth (`fadingIndexClassInput`), with Good/Moderate only from the
  Doppler-coherence verdict (`DopplerCoherenceEstimator::coherenceScore` / `coherenceArea`,
  INV-FADING-CLASS-001). The class is `ChannelClassification` (slice 4's single classifier).
- **Doppler:** the per-frame pilot lag-1 estimate the Wiener prior already computes
  (`channel_equalizer_pilot.cpp:180-189`, Jakes inversion in [0.1, 1] Hz). As far as I found, it is not
  exported to the protocol today. mac dev will export it on `DecodeResult` with the impairment metrics in the
  channel-SNR slice; until then it is `MISSING_INPUT`.
- **Channel SNR censoring (mac dev, 2026-12-10):** the OFDM LTS meter is certified only up to a ceiling on
  the production TX, about 28 dB wideband and 20 dB at 500 Hz (BUG-OFDM-LTS-METER-CLIP-FLOOR). There it is a
  lower bound, carried as `AT_CEILING`, not a point value. Below a 0 dB per-carrier SNR it gives no reading
  (BUG-OFDM-LTS-METER-LOW-CENSOR), so an OFDM frame can decode with no channel SNR: `channel_valid = false`.
- **Selectivity:** `classifySelectivity` (`ofdm/frequency_selectivity.hpp`), with `UNDETERMINED` kept as a
  value, never mapped to a class.

```cpp
struct FrameSnr {            // one per frame span found, decoded or not
    float channel_db;  float channel_sigma_db;  ChannelSnrSource channel_src;  // MCDPSK_PHYSICAL | OFDM_LTS
    bool  channel_valid;                 // false: an OFDM frame below the LTS meter's 0 dB per-carrier floor
    Censor channel_censor;               // NONE | AT_CEILING (LTS meter ~28 dB wideband, ~20 dB at 500 Hz)
    bool  decoded;                                                             // its CRC passed
    float decoding_db; float decoding_sigma_db; DecodingSnrSource decoding_src;// valid only if decoded
};
struct Impairments {
    ChannelClassification fading;        // AWGN | GOOD | MODERATE (MODERATE only from the coherence verdict)
    bool coherence_valid; float coherence_score;
    bool doppler_valid;   float doppler_hz;
    SelectivityClass selectivity;
};
struct LinkObservation {     // one per received group (or per silence event), receiver side
    enum class Event { Group, EmptyGroup, AnchoredNoGroup, Rto } event;
    WaveformMode waveform; uint8_t rung_id; uint8_t cw; uint8_t frames_m; uint8_t delivered_k; uint16_t mask;
    FrameSnr frames[16]; uint8_t n_frames;
    Impairments imp;
    bool final_ack, teardown, startup_probe_due;
    uint8_t rx_level_verdict;            // the ALC advisory input (Hold / Up / Down / steady)
    uint32_t t_ms;                       // session time (engine clock, replayable)
};
struct RateProposal {
    uint8_t word;                        // the tone-ACK word it would send (rung | waveform | probe)
    uint8_t advisory;
    ReasonCode reason;                   // closed enum, below
    char evidence[96];                   // the numbers it decided on, for the journal
};
struct IRateDecider {
    virtual const char* name() const = 0;
    virtual void reset() = 0;            // session start
    virtual RateProposal decide(const LinkObservation&) = 0;  // may keep its own history; no I/O
};
```

The decider keeps its own history (posteriors, dwell, the ski-rental H). `LinkState` from the parent design
lives inside the decider, not inside `Connection`, until the swap.

## 3. Two ways to run it

**Offline (the primary mode): over engine traces.** The N2 fixtures (`tests/fixtures/engine_trace/*.uetr`)
already replay record for record. A new `ObservationExtractor` walks a replay and builds each
`LinkObservation` at the point production composed an `OutToneAck`. It feeds the shadow and pairs each
proposal with the `OutToneAck` that went out. This is deterministic, runs in CTest, and adds no code to the
production path. Today's traces carry most of the inputs (`FrameEvms`, `MeasuredSnr`, `PhysicalStats`,
`ChannelQuality`, `ChannelCoherence`, `RxLevelVerdict`, `BurstGroup`). The two-SNR split needs one appended
record kind (`FrameSnr = 56`, the struct above, append-only per `engine_trace.hpp`) once the rework defines
the values. The fixtures are then re-recorded and the L7Decisions goldens regenerated (slice 1's tool command).

**Online: in the GUI gate.** A const tap after the composer in the ACK emit (`connection.cpp`, off-limits
until the SNR rework lands) builds the same observation and journals
`rate/shadow t= prod=<word> shadow=<word> reason=<code> ev=<evidence>`. It has no side effects, costs one
`decide()` per group (seconds apart), and is enabled by a Diagnostic-class env switch registered in
`env_registry.hpp`. It is needed only for what traces cannot show: long sessions and live channels.

## 4. The completeness test: a production mirror

The first decider is not a candidate. It is `ProductionMirror`, today's rules (#2-#10 and overwrites A-C of
the parent design's inventory) re-expressed as a function of `LinkObservation` alone. It must reproduce every
golden word in `tests/data/l7_decisions/*.txt`. Where it cannot, the observation is missing an input
production reads. That is fixed by adding the input, never by letting the mirror read `Connection`. When the
mirror matches every golden, the observation is complete, and any diff a real candidate then shows is the
candidate's own decision.

## 5. Off-policy: what a diff can and cannot say

After the first decision where shadow and production differ, the trace continues under production's rung.
Every later observation is what production's choice produced. The harness therefore reports:
- **The first divergence per session, exactly:** same inputs, different word, with both evidence strings.
- **Later divergences as conditional:** "given production's history". They are counted but not scored as
  wins or losses.
- **A counterfactual estimate, labelled as one.** Within a waveform, a frame's decoding SNR on rung r
  predicts its decode on rung r' through the per-rung EVM thresholds. Those are the same on Good and Moderate
  to 0.1-0.3 dB (`docs/EVM_RATE_SELECTION_2026_11_08.md`), so the estimate does not need the class. Across
  waveforms (a crossing) only the channel SNR transfers, through `g50(r, class)`. Known biases: pilot density
  and clip depth differ by rung; a frame that failed has no decoding SNR. The estimate ranks candidates; it
  never replaces slice 8's GUI proof.

## 6. Reason codes (closed list)

Every diff is tagged with exactly one code. Unknown is a failure of the harness, not a category.

| Code | Meaning |
|---|---|
| `SCALE` | the two sides read the same frame on different SNR scales (expected while legacy offsets live) |
| `EVIDENCE_RULE` | the up/down-crossing rule of the parent design §3 decided differently on the same posterior |
| `DWELL` | production's dwell or run-length gate held; the shadow's H prior did not (or the reverse) |
| `PRECEDENCE` | the composer precedence differs (FINAL, teardown, probe) |
| `CAP` | a narrow cap or catalog bound applied on one side only |
| `MISSING_INPUT` | the mirror could not reproduce production: an observation gap (§4) |
| `CONDITIONAL` | after the session's first divergence (§5) |

The report (`engine_trace_replay --shadow <decider>`, next to `--decisions`) prints per fixture: decisions,
diffs by code, the first divergence in full, and the counterfactual estimate's sign.

## 7. Slices

- **D1:** the types plus `ObservationExtractor` over the existing records, offline only. Test: the extractor
  emits one observation per golden `ack` line.
- **D2:** `ProductionMirror` matches every golden. This proves §4 and lists the missing inputs. Done 2026-12-10 as an extraction, not
  a copy (win/l7-d2-authority): production's rung decision became `OfdmRateAuthority`
  (`src/protocol/ofdm_rate_authority.{hpp,cpp}`) and the mirror (`tests/test_l7_mirror.cpp`) runs that same
  class on the observations: 18 match, 0 diff, 14 not modelled (FINAL hold, up-crossings, MC-DPSK) over the
  32 recorded ACKs. MISSING_INPUT: the latent seed rung (not recorded at connect).
- **D3 (after the SNR rework):** the `FrameSnr` record, re-recorded fixtures, the mirror still matching.
- **D4:** the first candidate (the parent design's evidence rule), with the reason-coded report.
- **D5 (after the rework frees `connection.cpp`):** the online tap and its journal line, GUI gate runs with
  the shadow on.
- Then slice 8: swap and prove on the GUI gate.

## 8. Constraints honoured

- No new SNR consumer in production until mac dev's rework lands. D1-D2 read only what the traces already
  record, offline. D5 adds the tap.
- No wire change. The proposal is a tone-ACK word the current wire can carry. A candidate needing more
  (cw per frame, the parent design's Q4) is flagged `CAP` and waits for Layer 4.
- The shadow consumes the decoding SNR only from CRC-passed frames, and the channel SNR with its sigma,
  which grows as the excess falls toward 0 dB (parent design §3).

## 9. MC-DPSK's rung decision: map and McDpskRateAuthority design (read-only, 2026-12-10)

Line numbers are at win/l7-d2-authority (b10b0dab). This is a map only: the consumer slice rewrites what
these paths read, so no code moves until it lands.

### 9.1 Where it lives

| Piece | Where | Role |
|---|---|---|
| `McDpskRateController` | `connection_policy_rungs.hpp:190-262` | The decision: down one rung on a loss at the commanded rung (never below `lowest_allowed`, back-off x2 up to 8x); up one rung after `probe_after_` clean bursts at the commanded rung that also passed the margin test. Already pure: no Connection, no clock. |
| first-probe price | `connection_policy_rungs.hpp:301` `mcDpskFirstProbeAfterCleanBursts` | The first run's length from the frame timing of the start rung and the one above (config: carriers, sps, cw). |
| reset | `connection_rate.cpp:1286-1297` (in `applyDataMode`) | `reset(start_rung, first_probe)` on every negotiated MC-DPSK mode; also clears the burst counter, the sender's command ordering and probe cap. |
| burst verdict | `connection_follow.cpp:107-155` `mcDpskRungCommandForAck` | Called from the ACK composer. A verdict only when frames arrived since the last command AND the ACK closes the turn or reports a hole. clean = closes turn and no hole; margin from the decoder; `lowest_allowed` = 0 if the session pick names 16-FSK, else 16-FSK-F. |
| frame-lost evidence | `connection_follow.cpp:157-187` `noteRxMcDpskFrameLost` | A loss applied at once (not at the ACK). Ignored when the frame is unattributed and an up-crossing is commanded (the peer's OFDM burst). Same `lowest_allowed`. |
| decoder hooks | `connection.hpp:647-674`: `noteRxMcDpskModulation` (counter + last rung), `noteRxMcDpskMargin` | The margin is `mcDpskUpperRungMarginTest` (first frame re-decoded at 4x noise), `streaming_ofdm_decode.cpp:1840-1845, 1876-1882`, only at a rung with one above. |
| composer | `connection.cpp:239-244` | In an MC-DPSK session the word replaces the OFDM authority's bits. |
| precedence | `connection_follow.cpp:144-153` | An up-crossing word (`upCrossingWordForAck`, `:560`) replaces the rung; a repeat of a pending/commanded crossing returns `rx_command_.word()`. Follow-owned. |
| sender side (not the decision) | `connection_follow.cpp:17-69` apply, `:78-105` timeout fallback, `:189-222` obey | The sender applies the command (pin, `carries`, probe cap) and drops a rung on a silent RTO (into 16-FSK only on the second). |

### 9.2 Which SNR it reads

Exactly one input: `lowest_allowed`, from `sessionLadderPick()` (`connection_follow.cpp:246`), i.e.
`rateSelectionSnrDb(burst_ms)` (pool, data-aided flag), the physical pool mean, the handshake fading index (or
the follow spell's), `connectSelectionSnrDb`, coherence, and the MFSK-to-data-scale shift. Everything else is
outcome: clean/loss, the margin test, the rung frames decoded at. So the consumer slice changes the floor and
nothing else; the up/down rule is SNR-free.

### 9.3 McDpskRateAuthority (proposed, same shape as OfdmRateAuthority)

```
struct McDpskBurstObservation {   // one per verdict-bearing ACK
    int  rung;            // rung the burst decoded at (-1 none)
    bool closes_turn;     // tone_ack_group_complete_context_
    bool reports_hole;    // sack bitmap != 0
    int  margin;          // -1 no test, 0 failed, 1 passed
    int  floor_rung;      // lowest_allowed: today from sessionLadderPick, the one SNR-derived input
};
class McDpskRateAuthority {
    McDpskRateController ctl_; uint32_t frames_since_command_; int margin_; int last_rung_;
  public:
    void reset(int start_rung, int first_probe_after);
    void noteFrame(int rung); void noteMargin(bool);            // the decoder hooks
    bool frameLost(int rung, int floor_rung, bool up_commanded); // applied at once
    std::optional<int> burstVerdict(bool closes_turn, bool reports_hole, int floor_rung); // nullopt: no verdict
    int command() const;
};
```

Connection keeps: computing `floor_rung` (the consumer slice's input), the follow precedence (up-crossing and
repeat words), the composer, and the whole sender side. Identity proof as D2a: the dip/floor fixtures replay
record for record (they carry `McDpskModulation` 4/23, `McDpskMargin` 2/8, `RxFrameMcDpsk` 5/24 per BRAVO
session; no `McDpskFrameLost` yet: the re-recorded corpus should include a session that loses frames).

### 9.4 Mirror coverage it would add

The 9 MC-DPSK ACKs D2b marks NOT_MODELLED become modelled, given one MISSING_INPUT: `floor_rung`. It is not
recorded; until record 56 carries the readings it needs, the mirror can try both values (0 and 16-FSK-F) as it
does the OFDM seed. The extractor needs the margin and frame-lost records in the observation (both exist in the
trace format: kinds 50 and 46).
