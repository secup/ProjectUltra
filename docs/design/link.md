# link

Selective-repeat ARQ on the robust waveform (M3): which frames go in each burst, what the tone ACK
says, when either side keys, and the file transfer. Drafted before the code; nothing here is built
yet. All times are sample counts on the acting station's clock (docs/design/engine.md).

`link` depends on `base`, `wire`, `rx` and `tx` (cmake/modules.txt). It reads `rx`'s events and
`decidedThrough()`, and gives the engine `tx::TxJob`s, as `session` does. It never reads samples.

## What v1 did, and what changes

v1 (main, `SelectiveRepeatARQ` and `Connection`; surveyed 2026-12-12) on MC-DPSK:

- window `mcDpskWindowSizeForTiming`: the largest N in 1..3 whose burst stays within 19 s of air
  (`kMcDpskMaxWindow` 3, `kTargetContinuousBurstMs` 19000); 16-FSK runs 1, 16-FSK-F and DQPSK 3.
  Its burst formula counts one member's training and reference once for N members.
- one chirp per burst, compact frames at fixed places, the last frame stamped PHYSICAL_BURST_END;
  the receiver ACKs on that frame, so a lost last frame means no ACK and the sender's timeout.
- the tone ACK is cumulative: group = (the receiver's next expected seq - 1) & 0x3F, mask bit i =
  seq base + i received, an epoch echo, a rung word and a drive advisory.
- a hole is resent only when its own retransmit timer fires: 18 s at the floor, 24-45 s at
  window 3 (`computeMCDPSKAckTimeoutMs`: n frames' air and decode, the ACK, a hold, + 3 s). The
  ACK frees slots for new frames and nothing more.
- a rung drop on a retransmit timeout (into 16-FSK only on the second in a row); the receiver
  commands rung changes in the ACK.
- a frame fails after 10 sends; a failed file disconnects.

v2 keeps the cumulative ACK, the epoch and the rung command, and changes four things, each from
what the receiver and the sender know on the air (review on #120):

1. **Every burst has exactly `W` slots.** The receiver needs no count and rx no `endBurst`: the
   burst ends `W` frames after its chirp on both ends, so the ACK answers every burst whose chirp
   was found, and a lost last frame no longer costs a timeout.
2. **The sender knows when an ACK is missing.** The reply's start lies in a window fixed by the
   burst's end (below), so the sender decides "no ACK" at that window's decision, not at a
   timeout sized with margins. The retry keys at the next opportunity.
3. **Holes go first in the next burst.** The ACK's mask names every lost member; the next burst
   carries them, then new frames. v1 waited out each hole's timer (18-45 s) with the slot held.
4. **A frame's content never depends on its slot,** so every copy of a seq is the same codeword
   and rx joins the failed copies (rx.md, Held receptions): at -8 dB on ITU Good a 42 % FER frame
   with its second copy reaches about rung 1's FER at rung 2's air time.

## The burst

- **Shape:** the rung's data shape (rx.md, Data shapes): a 480-bit information block on every
  robust rung, so a rung change never re-cuts the stream and a hole resends at any rung as it is.
- **Window** `W`: the largest N <= 16 (the ACK's mask) with `tx::burstSamples(modulation,
  air_bits, N)` (one chirp, N members each with its own reference, the tail) at most 19 s
  (912,000 samples): v1's continuous key-down bound, kept as the PA duty limit until measured.
  v1 capped it at 3; the larger windows are measured against 3. A rung change recomputes it at the
  next burst.
- **Contents:** the unacknowledged frames among the `W` oldest (holes, then frames whose ACK was
  missed), then new frames, so every seq in a burst lies within `W` of the oldest. Slots left over
  repeat the oldest unacknowledged frames, oldest first: bit-identical copies, free diversity. A
  burst with nothing due is not sent. One `TxJob{shape = RobustBurst}` (#128), every frame
  `wire::packData`, then `sealInfoBlock` under `dataKey(pairKey(me, peer), the call's seq)`, then
  fec-encoded for the rung.
- **Header:** seq (16 bits, from 0 each call), the move epoch, `epoch_rebase` on a frame whose seq
  is the sender's window base after an epoch change, `partial` on the stream's last frame. No
  slot index, count or turn flag (wire's #118 header loses them in a follow-up).
- **The first burst** keys no earlier than the peer hears again after its ConnectAck
  (`session::CallControl::peerFreeAt`: its end, its announced deaf-after, the guard).
- **not_before:** after an ACK, `link::replyNotBefore(ack_end, d_receiver)`. After a missing ACK,
  the later of the window's decision and `replyNotBefore(window.latest + L_ack, d_receiver)`,
  `L_ack` the ACK's length: an ACK sent at the latest start may have failed its check, and its
  sender is deaf for its announced deaf-after past its end (CONNECT's retry waits the same way,
  call_control.cpp's `timeOut`).
- **rx's expectation:** set when the acceptance changes (Connected, a new call) and at a rung
  change (the member shape and `W` live in it), never per burst, so rx's epoch holds across the
  transfer and its copies join. A rung change's new epoch costs nothing: copies join only within
  one shape.

## The tone ACK

- **Content** (`wire::AckWord`): `group` = the receiver's next expected seq & 0x3F; `frame_mask`
  bit i = seq next + i held (i < 16); `type` Ack, or Close (below); `rung` = rate's command for
  the next burst (`kNoRung`: keep); `drive`; `move_epoch` = the epoch of the frames it acknowledges.
  The word is the receiver's whole state, so a lost ACK loses nothing the next one does not carry.
- **Sealed** under `ackKey(pairKey(receiver, sender), the call's seq)` (wire.md).
- **When:** `e` = the burst's chirp start + tx's full air length for its rung's shape and `W`
  (peak control's tail included), the same number on both ends: the sender's is its own burst's
  end, the receiver's comes from its chirp's evidence (`link::RungCommander::burst`) with the
  length in its own samples (rx's `heard()` through its clock ratio: 154 samples at 200 ppm over a
  16 s burst). The rung is the one the burst's chirp mark names (Rung changes). The
  receiver keys its ACK at `link::replyNotBefore(e, d_sender)`, `d_sender` the deaf-after the
  sender announced, within `kMaxAnswerLateness` after that.
- **The sender's window:** `link::replyWindow(e, d_me)` =
  `[e + d_me, e + d_me + 2 kReplyGuard + kMaxAnswerLateness]` on its own clock (`rx::AckWindow`):
  the receiver's reading of `e` is off by up to the guard either way. rx decides the window at its
  latest end plus `decisionLag()`; an event with `decoded == false` is "no ACK".
- **The next burst's envelope:** the sender's burst answering an ACK is due at
  `replyNotBefore(ACK end, d_receiver)` and late past `kMaxAnswerLateness` after the later of
  that and the ACK's decision. A window decided at its latest end decides `G + decisionLag() - d`
  from the prompt ACK's own limit, so every sample of the station's path after it (control's
  period, the card, keying, rendering) would otherwise count as lateness: Codex measured a
  default station 68 samples past it and a slow one ~0.8 s, with nothing rendered. rx decides a
  strong ACK at its own end (its sync above what noise reaches anywhere in the window), so the
  decision-relative bound binds only on weak ACKs. It costs the peer nothing: its burst reader
  has no time window, and its only timer is link loss, which spans about six worst turns (a
  19 s burst, both deaf-afters at their 2.55 s cap, the window, the ACK and the answer's
  envelope: ~28.5 s).
- **Once per burst:** the 6-bit group cannot tell a current word from one 64 seqs old, so a word
  counts only as the answer to the burst in flight: the engine gives each burst's ACK window to
  the sender once, and `link::ArqSender` takes one answer per burst (an ACK, or `onNoAck` when the
  window decides none) and refuses any word with no burst awaiting one. A word still in the air
  that is bit-identical to a valid answer for the current burst (an old ACK 64 seqs back, landing
  in the new window) cannot be told apart: assumed not to happen. A late local event can be: the
  engine tags each window with its call generation and turn, and drops an event of an older one
  before it reaches link (Codex on #142).
- **The sender reads it:** base = the seq in its outstanding span whose low 6 bits are `group`
  (the span is at most `W` <= 16 seqs); an ACK whose base falls outside the span, whose epoch
  differs, or whose mask claims an unsent seq is ignored. Every seq below base and every mask bit
  retires its frame.
- **Close: the receiver's hang-up** (Codex on v2-engine-data ce5382d8). A receiver is heard only in
  its ACK turn: a Disconnect keyed on its own clock lands in the sender's retry. So a connected
  receiver that hangs up keys no Disconnect, DATA heard or not. Its operator sees the call end at
  once, but it answers the call's next bursts with a word of type Close, sealed under the call's
  ACK key and timed exactly as an ACK (VOX lead and release included). A Close counts only when it
  passes the call's ACK-key CRC. The sender's transfer then fails (`TransferEnd::PeerClosed`), and
  its Disconnect, timed after the receiver's recovery, confirms; only the call's own Disconnect (its
  seq, to this station) does, one of an earlier call is ignored. A missed Close costs one burst: the
  retry gets another.
- **A closing call never keys its Disconnect; its lifetime is fixed at the hang-up.** No silence
  proves the sender stopped: a fade can hide any number of retries, and a lost first burst looks
  like a caller with nothing to send. Nor can a DATA event extend the closing: an unrelated chirp on
  the expected mark is one too, and nothing in a failed decode proves it was the sender's. The
  sender's own link-lost timer runs from what it last heard of this station; while closing, all this
  station sends is Close, and a Close the sender hears ends its transfer, so only an answer from
  before the hang-up can have restarted that timer. Such an answer starts within one burst of the
  hang-up; the timer then runs 180 s, and the last burst begun before it ran out ends within the
  longest burst after it. So 237 s after the hang-up's step (180 s + `3 x kMaxBurstSamples`) is the
  inclusive cutoff on a burst's chirp start: the closing call ends locally, no Disconnect sent, once
  rx's decided progress passes it (never the input cursor: a burst still open may yet be answered)
  and every Close planned for a burst begun by then has been handed to playout. A caller with
  nothing to send ends on its own timer too. Until then any DATA event of the call is answered with
  Close, one past the live call's 180 s evidence bound included; none past the lifetime is.
- **A marked burst that fails to decode still gets its Close inside the lifetime** (settled with
  Mac, 2026-12-13; do not reopen without new evidence). It is most likely the sender's own retry,
  faded: a Close is exactly what ends that transfer, and the sender accepts it only after the call's
  ACK-key CRC. For any other station a Close fails that CRC like noise, so a foreign chirp on the
  expected mark costs one ACK-length transmission and nothing else, and with the lifetime fixed at
  the hang-up there is no unbounded tail. Not answering would leave a faded retry unanswered until
  the sender's own timer ran out. Known gap: no engine test plays a foreign chirp on the mark (the
  station-pair harness drives real audio only; it needs an RX-event injection seam, or a
  deliberately undecodable robust frame rendered on the mark). "Nothing else" is on the key: on the
  air the Close is still a transmission, and if the peer's undecodable Disconnect falls on the mark,
  the Close is timed for a turn the peer may already spend on another call. The lifetime bounds how
  long that can happen. A burst begun inside the lifetime keeps its Close: the closing ends only
  once no Close is left to key. The key itself is tested: a Close sealed for another call is noise
  (`tests/engine/test_station_close_key.cpp`). A station whose only job is that held Disconnect is
  settled (`StationCore::settled`); a job queued behind it, or an answer planned, is not.
- **A new call ends the closing one.** A Connect from the peer under a new seq ends the closing at
  once and is answered as any call. A redial queued while closing waits behind the held
  Disconnect. On the confirming Disconnect, every job to that peer, queued or issued later, keys
  no earlier than its end plus the peer's announced deaf time and the guard
  (`CallControl::holdJobsUntil`). A call to another station also waits behind the held
  Disconnect, up to the closing's end (rx decided past the 237 s cutoff and every Close planned
  by then handed to playout, with the confirmation lost), then for playout to be free: the
  channel is the closing call's until then. A Close is not expired once its turn has passed
  (known gap: a reply delayed past `kMaxAnswerLateness` by a busy transmitter still keys, for
  every ACK alike); nor does a station whose capture has stopped end its closing, as nothing
  decides past the cutoff.
- Close exists where the ACK is the sealed block; the bottom rung's tone ACK (rx, to come)
  reserves its own word for it.

## Timeouts and failure

- **No ACK:** the burst goes again, the same frames (resends are bit-identical; the receiver
  keeps one copy per seq).
- **Two windows in a row with no usable answer** step the sender down one rung on its own, to the
  slowest at the lowest (`kUnheardTurnsToStepDown`, v1's two missing ACKs): its mark flips and
  its sends restart, as for a command. This was refused before the mark (#130), because the
  receiver could not predict the new geometry; now the flip tells it, and rx tries every robust
  data shape. It is needed (Codex on #137): two marks tell only two rungs apart, so a receiver
  whose rung is two changes from the sender's (a lost command, then misreads) keys every ACK from
  the wrong end, and no command can reach the sender. One lost ACK is ARQ's; a word heard, even
  one that carries nothing, restarts the count; an unusable word counts as unheard, and so does
  a word commanding the sender's own rung: a receiver never commands the rung it holds the
  sender at (Codex verified the invariant on #137), so the word says the two ends disagree about
  the sender's rung, and that it was keyed from another rung's end, inside the window only by
  the overlap of two rungs' windows (rungs 2 and 3 end 6,144 samples apart, the window is 72,960
  wide). It does not say which reading was wrong: a lost up-command and then a misread mark make
  a working link step down one rung (rate's to win back; `aStaleCommandCanStepAWorkingLinkDown`).
  Counted as heard, those words held a sender at a rung that did not carry until its sends ran
  out.
- **A frame fails** after 10 sends at one rung (`kMaxSends`, base's; v1's count; an obeyed rung
  command restarts it); the transfer fails and the call ends with a Disconnect. rx drops a held
  data member once `kMaxSends` later bursts of its shape have passed: each carried a copy of every
  frame it could have been while that frame was unacknowledged.
- **No progress** (Codex on #141): 30 bursts in a row with no frame newly acknowledged
  (`kMaxBurstsWithoutProgress`: a frame's 10 sends at each of the 3 robust rungs) fail the
  transfer whatever the rung changes in between. A rung change restarts the sends, so a loss
  pattern that keeps changing rungs (the chirp lost at one rung, the members at another) could
  otherwise run on with nothing delivered while the ends still hear each other. Progress is a frame
  acknowledged for the first time, cumulative or masked (a hole above the base bounds how often
  that can happen: at most 15 others fill): a repeated word, a duplicate or an empty ACK is
  activity, not progress. 30 is a policy bound, not a measured worst case (Codex on #142): nothing
  makes the sender visit every rung, so a cycle between the upper two can spend it without trying
  rung 1. In a timed call the link-lost timer usually ends a stalled transfer first (an answerer
  decoding nothing hears no qualifying evidence; 30 turns at rung 1 last over 390 s); the bound is
  protection beside it. Which ends first, and how often a working link is cut, is to measure
  (abort reason, time and rungs visited on paired traces). The sender's Disconnect then ends the
  call; if it is lost, the answerer ends on link lost, 180 s after its last qualifying evidence.
- **Link lost:** nothing from the peer (no decoded frame, no ACK) for 180 s (v1's bound); the
  session ends.

## The receiver

- Holds a window of 16 seqs from its next expected seq; delivers in order; a seq already held is
  a duplicate and is not stored again; a seq below the base is acknowledged again, not delivered.
- An epoch change from the sender: deliver what is held in order, then re-anchor on the frame
  marked `epoch_rebase`, acknowledging nothing until it arrives.
- **File transfer:** the stream's first 8 payload bytes are the file's length and CRC-32C
  (big-endian); the transfer is complete when that many bytes are delivered and the CRC matches.
  A name and a transfer id wait for a control frame (later milestone).

## Rung changes

`rate` decides the command from the burst's evidence, on goodput (fading floors are soft: at -8 dB
on ITU Good rung 2 carries more than rung 1 at 42 % FER); `link` carries it in the ACK. Every
robust rung's block is the same 480 bits, so a frame already sent resends as it is at the new rung,
same seq: no epoch change.

The two ends must agree which rung a burst used, or its end (and the ACK's `e`) differs by whole
slots: 245,760 samples between rung 1 (W 1) and rung 2 (W 3), against a reply window of 72,960
(Codex on #120). Settled by a mark in the burst's chirp (rx: the chirp mark, its sweep order, read
whenever the chirp is found, at no air cost):

- **The receiver chooses the rung.** The sender applies a commanded rung that differs from its
  own at the next burst it builds, and flips its mark (the parity of its rung changes). A missed
  ACK resends with the same rung and mark. The chirp is the burst's most robust part, so a burst
  whose chirp is found and whose members all fail lets the receiver command the drop itself; one
  whose chirp is lost gains nothing from a lower rung. The sender's one move of its own is the
  step-down after two windows with no usable answer (Timeouts and failure): the backstop for a
  receiver that misnames its rung, where no command can reach it. A drop the chirp's loss caused
  costs a rung until rate commands it back up on decoded frames.
- **One command outstanding.** The receiver holds a rung for each mark: the current one for the
  same mark, and for the flipped mark the command or, with none outstanding, the rung last left
  (`RungCommander::rungFor`). Every ACK repeats the outstanding command until a member of this
  call decodes at the commanded rung; only then is it settled and may the receiver command again.
  A decode at any other rung than the one held retires it too: the sender moved on its own. Between
  robust rungs that move also flips the mark; between OFDM rungs the mark stays, and without this
  a command the sender missed before stepping down would be repeated two rungs above it.
  Between OFDM rungs a decoded descriptor settles its burst outright, so it retires a command it
  did not carry (`RungCommander::retire`, called by the engine before rate's wish): a missed
  command is said again only if that burst's own evidence wishes it again, and every climb on the
  air has its own eligible burst behind it (rate.md, The OFDM controller).
- **A decoded member is the sender's rung** (Codex on #137): the shape a DATA member of the call
  decoded at names the sender's rung beyond doubt, whatever the mark said, and the receiver
  follows it (DATA-proven). So rx tries every robust data shape on every chirp of the call, for
  both orders: then the first decoded member re-synchronises the receiver's rung after any run
  of misread marks or lost commands; the mark it was read with is its parity, so a run of
  correct marks re-aligns a parity faults inverted (a predicted parity would lock an inversion
  in). What this cannot reach, a sender at a rung that does not carry, the sender's step-down
  does (Timeouts and failure). `tests/link/rung_command_model.py` checks the states: 40 turns
  of missed chirps (10 %), misread marks (1 % or 30 %) and lost ACKs (30 %), then 160 clean, on
  a channel whose fastest carrying rung moves, every start, the draws paired across designs:
  4,500 runs per cell, none stalled 30 bursts after the faults with the rules built, also with
  wrong-end ACKs in the window; without the stale-command rule 27 at 30 % misreads, and the
  previous rules (b0228a96) 3 and 33. A state check: no clock, send budget or link-lost timer.
  The cost is
  rx's: Mac measured one member attempt at 10-20 ms on one Mac core (rungs 1-3), all three
  shapes per chirp about 0.85 % of that core on top of the detector's 0.4 %; a Pi 5 (3-4 times
  slower, an estimate until measured) about 3-4 %.
- **The mark names the rung; e comes from it.** Mac measured the mark (#130, sync.md's per-cell
  table): of 4,200 chirps sent (AWGN, Good and Moderate, -14..-8 dB, both orders), 3,905 found,
  0 reversed and 0 extra: a one-sided 95 % bound of 0.077 % on a reversal, not a guarantee. A weak
  chirp is missed, not misread; a stray sweep that would steal half of a real chirp loses to the
  stronger of the competing pairs (Codex on #130). So the ACK keys from the end of the rung the
  mark names: the sender's own end, whether it applied the command or missed it.
- **A mark alone settles nothing** (Codex on #123): a command settles on a DATA member of this
  call decoded at the commanded rung's shape (its CRC is sealed with the call's data key). A
  control frame under the same chirp settles nothing (Codex on #130). One misread flipped mark
  then never strands the sender's real retries at the old mark.
- **An up step nothing decoded at is commanded back** (Mac): a flipped mark with every member
  failed at a faster rung is taken on the mark's word, and the receiver commands the rung it last
  settled, a new flip, so nothing deadlocks. Never a third rung: the mark's parity tells only two
  apart. A misread heals: a sender still at the old rung sends the old mark, which is that
  command applied.
- **A down step nothing decoded at is adopted provisionally, then confirmed** (Codex on the
  robust rate controller): rate steps down one rung at a time, and a fade can be deeper than that
  step. Kept outstanding, the command blocked every lower one and repeated a dead rung until the
  frame's sends ran out. Now a flipped mark with every member failed at a slower rung is taken on
  the mark's word, with the old rung kept as what a flip back names; the command slot stays
  closed until the next burst confirms that mark, so a flip still names one of two rungs. Then
  rate may command lower: a real fade costs one more burst at the dead rung. Such a rung is
  mark-confirmed, never DATA-proven (`provisional()` until confirmed). A flip back instead was a
  misread: the old rung is current again and the command stands. A failed return from an up step
  is a down step too.
- **An obeyed command restarts the send count:** each unacknowledged frame gets a fresh 10 sends,
  so a fade at the step ends in a command back, not a failed transfer.
- **A flipped mark with no command outstanding** adopts the rung last left, provisionally, as an
  uncarried down step is: the next burst at that mark confirms it, a flip back restores the old
  rung with no command. A sender misreads left behind, or one whose parity the receiver holds
  inverted, is then answered at its own end, and rate's next wish is about the rung it is really
  at (Codex on #137: answered without moving, with the receiver's own rung commanded back, a
  sender at a rung that did not carry heard usable empty words for good). A misread costs one
  ACK in the wrong place and one burst before rate may command. At a call's start nothing is on
  the other mark, and such a flip with nothing decoded is not answered.
- **Exactly one reading per physical burst:** the engine gives the commander each found chirp of
  the call once, with `decoded_at` only for a DATA member of the call; a duplicate event, a
  control frame or a stale observation must not count as a second confirmation (Codex on #137).
- **Each call starts at mark 0** and the call's first rung.

## Built (#123)

Pure, on seqs, words and sample times: no audio, no waveform.

- `link::ArqSender` / `ArqReceiver` (`link/arq.hpp`): the no-progress bound
  (`burstsWithoutProgress`, `kMaxBurstsWithoutProgress`), W slots with repeats, the cumulative word,
  one answer per burst.
- `link::cutFile` / `FileAssembler` (`link/file_stream.hpp`).
- `link::replyNotBefore` / `replyWindow` (`link/turn_timing.hpp`), on `wire/reply_timing.hpp`.
- `link::SenderTurns` / `planAck` (`link/turns.hpp`): each burst's plan (slots, not_before, rung,
  mark), its ACK window, its answer; the window per rung from the engine's `WindowRule`.
- `link::RungCommander` (`link/rung_command.hpp`): one command outstanding, e from the mark,
  a rung per mark (`rungFor`), a decoded member followed whatever the mark said, an up step
  nothing carried commanded back, a down step nothing carried adopted provisionally and confirmed
  by the next burst's mark, the rung left adopted the same way on a flip with no command.
- `SenderTurns`' step-down after two windows with no usable answer, or with one commanding its
  own rung (`kUnheardTurnsToStepDown`).

## Open

- The engine's wiring: data frames sealed with `wire::packData` under the data key, the rung's
  shape from `rx::robustDataShape`, the burst rendered by tx with the mark, rx trying every
  robust data shape on the call's chirps (the decoded shape is `decoded_at`), the ACK rendered
  by `tx::renderAck` (fec 56 -> 240, then #109's `phy::ackModulate`).
- wire's data header without index, count and the turn flag: #129.
- The PA duty bound (19 s key-down, from v1) measured on a radio.
- rate's side of the fresh send count: a command restarts it; link's no-progress bound ends a
  churn (Timeouts and failure), and rate keeps it rare by commanding up only on decoded frames
  (progress) and down only toward the slowest rung (finite); not re-probing an up step at once
  after one was commanded back is rate's to pin.
- Turn hand-over (TurnOver/TurnRequest) after a file: M3 sends in one direction.
- The step-down's count, 2, measured (Codex on #137): on the reported ITU Good ACK FER (phy.md),
  independent losses give a spurious drop within 20 turns 77 % of the time at -10 dB (30 % FER),
  8 % at -6 dB and 1.4 % at -4 dB; at 3, 31 %, 0.6 % and 0.04 %. A spurious drop costs a rung
  until rate commands it back (one burst plus a turn, Mac); a needed one costs one more turn per
  extra count. To settle on the GUI gate, paired seeds and channel traces, 2 against 3: drops not
  needed, time to recover, bytes per occupied second, exhaustion, timeout; and the measured
  P(next ACK lost | this one lost), fading correlates them.
- Progress across rung changes: each change (commanded or a step-down) restarts the sends, so a
  loss pattern that repeats (chirps missed at the upper rung, DATA lost at the lower) can cycle
  with no frame delivered; the bound is the link-lost timer (180 s of nothing from the peer) and
  rate commanding up only on decoded frames. The fixtures do not run the timer: an engine test
  must, across a burst, with which events refresh it on each end (an ACK sent is no evidence of
  the peer's progress).
- The engine test Codex asked for: rate, `RungCommander`, `SenderTurns` and `ArqSender` driven
  together through a fade deeper than one step, the transmitted rung and mark fed back, delivery
  required before the send limit; again with a lost command and a spurious flipped mark. rate
  only gets the evidence `decoded` means here: DATA members of the call at the mark's shape.
- **An adaptive OFDM carrier mask** (agreed with Mac 2026-12-13; M6-scale, designed and measured
  before it is built). Behind a radio IF narrower than the wideband carriers (140-2859 Hz) the edge
  carriers are erased: 8 of 59 behind 300-2700 Hz, which costs 64QAM R3/4 4-9 dB and floors it on
  ITU Good (Mac's IF sweep, phy.md). The first candidate: the receiver reads each carrier's SNR from
  the OFDM frames it already demodulates (the LTS and the pilots, per carrier), and its ACK names
  the edge carriers it cannot use; the sender drops them from the next burst. It costs no
  sounding air (the feedback itself is counted, below), and it follows a filter changed
  mid-call. Not from the connect chirp: kWideChirp sweeps 300-2700 Hz (sync/chirp.hpp), so it
  never excites the carriers the mask has to judge. Link's part: a mask field in the ACK word or
  a control frame, the descriptor naming the mask a burst was sent with, and the epoch rule for
  a mask change (a changed mask changes the member shape, as a rung change does).
  **A mask never changes a member's duration** (Mac, 2026-12-13, on Codex's review of
  422551b0): a receiver that hears the anchor but loses the descriptor and every member cannot
  tell which length was sent, so the burst's end, and the ACK keyed from it, must not depend on
  whether the mask feedback got through. Keeping 2592 cells by adding symbols is out (51
  carriers take 61 symbols, not 53: 13 members end 119,808 samples, 2.5 s at CP 128, later,
  more than the ACK window); phy's part (phy.md) is the codeword shrinking with the carriers at
  fixed symbols, or another mask-independent-duration form, measured then. The design must also
  meet (Codex): a masked burst fits 19 s, every allowed shape counted as rendered; a widened IF
  stays observable (masked carriers carry no pilots, so a full-band reference, the LTS, keeps
  measuring them); the ACK's 32 bits are all assigned (wire.md), so the feedback costs a field
  or a control frame, counted in the airtime claim; and the regression: feedback delivered and
  erased, the next descriptor and members erased, the receiver never keys early, and 2.8 -> 2.4
  -> 2.8 kHz within one call with repeated feedback loss. Until it exists the wide mode requires
  an IF of at least 2.8 kHz (SPEC), and behind 2.4 kHz it runs degraded, the rate controller
  choosing lower rungs.
- **The operator's setup note** (app, after the M4-M7 gates, SPEC's milestone order): "set the
  radio's filter to 2.8-3.0 kHz for the wide mode; with a narrower filter use 500 Hz or accept
  lower speed".

## OFDM bursts (M5, agreed with Mac 2026-12-13; measurements pending)

The robust burst's rules carry over: every burst has exactly `W` slots, holes go first, a frame's
content never depends on its slot, leftover slots repeat the oldest unacknowledged frames, the
tone ACK is the same word. What differs follows from two facts of the OFDM frame (phy.md, OFDM):

- **Every OFDM rung's frame lasts the same time on a geometry.** One frame is one turbo codeword
  in a fixed number of data cells (2592, frozen by phy and pinned by its test, a wire break to
  change: 53 symbols wideband with the LTS, 1.27 s at CP 128; about 151 at 500 Hz, 7.05 s) at one pilot
  spacing per geometry (8 wideband, 6 at 500 Hz), whatever the rung. The 500 Hz frame spans
  several fades on ITU Moderate (time diversity for the code); the M5 gate reports its FER there
  against a 4-codeword frame before the frame is final. So a burst's end
  does not depend on its rung: a receiver that finds the burst's start (the descriptor, or the
  anchor before it) keys its ACK at the sender's end whatever the rung (Descriptor lost, anchor
  heard, below). One that finds only members needs a member's index (wire.md, OFDM data frames:
  open, with chirpless bursts). The robust rungs needed the chirp's mark for that (Rung changes: rungs 1 and
  2 end 245,760 samples apart); OFDM does not.
- **Every OFDM rung carries a different payload.** 2592 cells hold 1296 information bits at QPSK
  R1/4 and 11,664 at 64QAM R3/4: 9x. So, unlike the robust rungs' shared 480-bit block, a frame
  cut for one OFDM rung cannot be resent at another, and neither can a robust frame after a
  crossing.

### The burst

- **Shape:** an optional anchor (the dual chirp), the descriptor (wire's short frame, on the OFDM
  control rung, QPSK R1/4: 9 symbols wideband, 0.21 s; about 21 at 500 Hz, 0.98 s), then `W`
  members back to back, each its own LTS pair and data symbols (tx.md, The OFDM burst). The
  burst's end, the instant the receiver keys its ACK from, is the key-down's rendered end: the
  descriptor's start plus the descriptor, `W` frames and the in-band filter's trailing half,
  `e = d + rho x (Ld + W x Lf + Ltail)`, with Ltail = (taps - 1) / 2 of `tx::filterBand`: 886
  samples wideband (T 100, 1,773 taps), 1,768 at 500 Hz (T 50, 3,537 taps; 897 was T 100's,
  Codex on 2309949d). Without Ltail the end falls at the last symbol, 886 / 1,768 samples early, more than the 480-sample reply guard (`wire::kReplyGuard`), so an answer with no
  other delay could key inside the sender's own window (Codex on 748d29d3). The whole interval is
  converted once with the measured clock ratio rho; from an anchor's chirp the anchor's duration
  joins it. The filter's precursor and any VOX lead-in come before the anchor (or the
  descriptor) and are never in it: adding the full key-down length to an observed chirp would
  count the precursor twice.
- **Window** `W`: the largest N <= 16 with `tx::ofdmBurstSamples` at most 19 s (912,000 samples,
  the same PA duty bound as the robust burst), counted with the anchor so that `W` is one number
  per geometry, counted as rendered (anchor, descriptor, members, and the in-band filter's
  support once, taps - 1: its precursor and tail, 1,772 samples wideband at T 100, 3,536 at 500 Hz at T 50;
  `tx::filterBand`, Codex): 13 wideband (57,600 + 10,368 + 13 x 61,056 + 1,772 = 863,468; 14
  would be 924,524;
  the wide symbol is 1,152 samples since the CP became 128, phy.md, Mac 2026-12-13: the 9-symbol
  descriptor 10,368, the 53-symbol member 61,056; at CP 96 it was 14), 2 at 500 Hz (105,600 +
  47,040 + 2 x 338,240 + 3,536 = 832,656; 3 would be 1,170,896: the 500 Hz anchor's sweeps last
  1 s, `sync::kNarrowChirp`, 2 x 1.1 s; Codex). The VOX lead-in counts too:
  `tx::ofdmBurstSamples` is the rendered key-down (precursor and tail included), and the
  burst's end that link keys the ACK from is the rendered end, `e` above, the tail counted once. v1 capped wideband
  OFDM bursts at 8.6 s, raised to 11.5 s on clean groups (an env-clamped tuning, 5-12 s, never a
  duty measurement); v2 starts from the duty bound and measures `W` against goodput on the M5
  gate (a lost descriptor or ACK costs the whole burst's round, so the optimum on fading may be
  below 13): `W` of 4, 8 and 13 wideband, 1 and 2 at 500 Hz, on AWGN, Good and Moderate at two
  SNRs each, chosen by goodput with no case losing.
- **The anchor heads every burst until the chirpless detector is built and measured** (rx, M5):
  no v2 floor exists to derive the rule below from. Then the anchor
  precedes the descriptor only when the sender has no evidence the receiver can find
  the burst without it: the first OFDM burst of a call or after a crossing up, the burst after a
  missing ACK (the receiver may have lost the session's CFO certificate in a fade), and every
  burst of a rung whose operating SNR (its 10 % FER point, phy.md) lies below the chirpless
  detector's reliable floor (rx's measurement). Never a rung list: v1 kept the anchor on 500 Hz
  rungs whose latent threshold was under 3 dB (`rateSwitchCarriesAnchor`), the same rule with
  the floor guessed. The anchor costs 1.2 s, 6 % of a full wideband burst.
- **Contents and headers:** as the robust burst, each frame sealed under the call's data key; its
  header carries the stream offset (wire.md, OFDM data frames and the descriptor).
- **Descriptor lost, anchor heard.** The descriptor starts a fixed time after the anchor's end
  and `W` is one number per geometry and anchor, so the receiver still places every member, at
  rho x (Ld + k x Lf) from where the descriptor would start, and the burst's end (the same
  `e`, Ltail included), and keys its ACK on time. What it lacks is the rung and the window base:
  - the rung: the first member is tried at each rung the sender can be at (the current one, the
    commanded one, one below after two unheard windows: at most 3 decodes); the first that
    decodes names the rung for the rest, as a robust burst's first frame does (rx.md, Bursts). A
    burst none of whose members decodes costs 3 decodes a member; its ACK carries the receiver's
    unchanged base and an empty mask, which is true;
  - the window base: the members' seqs are in their headers; a seq the sender abandoned (a re-cut)
    stays a hole until the next descriptor moves the base. Its ACK asks for nothing the sender
    still holds, so this costs nothing but the hole's slot in the mask.
  The cost is CPU: an OFDM member decode is not yet measured (robust: 10-20 ms on one Mac core).
  Gated on the measured P(descriptor lost | anchor heard) on the M5 gate: if it is small, one
  hypothesis (the current rung) may do.

### Rung changes and crossings

- **The receiver commands; the descriptor settles.** The command rides the ACK's rung field as
  on the robust rungs. The sender applies it at the next burst it builds, and that burst's
  descriptor names the rung, sealed with the pair key: a decoded descriptor proves the sender's
  rung, so no mark and no provisional adoption are needed between OFDM rungs (`RungCommander`'s
  parity rules stay the robust rungs'). A command is settled on the first decoded descriptor
  naming it; a burst whose descriptor is lost settles nothing and its end is still known.
- **A change re-cuts only what is unacknowledged.** The sender keeps every frame the ACKs have
  acknowledged (cumulative base and mask) and cuts the bytes of the holes and of the unsent stream
  into frames of the new rung, with new seqs after the newest seq it has sent; the receiver places
  every frame by its offset, so a frame held above a hole is never resent. A frame carries one
  contiguous interval of the stream (wire.md): two holes are never packed into one payload, each
  starts a frame of its own, the last of its frames short (`partial`). Acknowledged ranges stay
  delivered when their seqs are abandoned. Cutting again from the base
  instead would resend up to `W` - 1 = 12 held frames (15 s wideband) at each change; v1 changed
  rungs every few groups on fading.
- **Abandoned seqs, and what an ACK may retire** (Codex, on the merged design: without these
  rules a re-cut moved the sender's base on its own, the receiver's 6-bit group and the 2-bit
  epoch aliased after four unconfirmed changes, and a current-turn empty ACK retired 8 frames
  that never arrived):
  - **The base moves only on an ACK.** A re-cut abandons the holes' old seqs, but the sender's
    base stays the receiver's last acknowledged next expected seq; the abandoned seqs stay in
    its span until an ACK passes them. The receiver's next then lies in the sender's span
    (base .. newest sent), and the group names it uniquely while the span is under 64.
  - **The span stays under 64, and at most four generations are open.** A re-cut that would take
    the span (newest seq sent minus base, plus one) past 63, or open a fifth unconfirmed epoch
    (the 2-bit field names four), is not made: the sender keeps its rung and resends until an
    ACK confirms. With `W` = 13 that allows three unconfirmed re-cuts (13 + 3 x 13 = 52 seqs, a
    fourth would make 65); reaching the cap by step-downs takes six unheard windows, about two
    minutes of wideband bursts, inside the link-lost timer's 180 s.
  - **An ACK is read in its own epoch.** The sender keeps, for each open epoch, the seqs that
    epoch's frames carry; an ACK's lead and mask are applied to the epoch it names, and an ACK
    naming no open epoch is unusable (counted unheard). Only an ACK whose epoch field names a later
    epoch confirms it and closes the earlier ones, and its group must be a legal next value in
    that epoch (its first seq up to one past its last sent). A group alone never confirms: with
    epoch 0 sent as 0-12 and epoch 1 starting at 13, group 13 under epoch 0 says epoch 0 is
    complete, not that the receiver adopted epoch 1 (Codex); it frees no epoch slot.
  - **The receiver adopts a re-cut from the descriptor, once per epoch.** The descriptor's window
    base is the first seq of the sender's newest epoch (not its ARQ base, which waits for an ACK),
    13 bits on the wire. Only a descriptor whose epoch differs from the receiver's adopted one is
    adopted: its base is expanded to the 16-bit seq nearest the receiver's next inside the live
    span (the receiver's next up to next + 63), and the receiver latches that epoch and its
    origin. A descriptor repeating the adopted epoch is idempotent: its base is not read, even
    when its 13 bits lie just ahead of next (Codex: after 8190 frames of one epoch its base field
    0 expands to 8192, two ahead, and read again would abandon two live seqs that an empty ACK
    then retires). A new epoch may start exactly at next (zero displacement, its preceding ACK
    lost). On adoption every seq below the base is abandoned, its held frames' bytes kept by
    offset: next moves there, nothing below is delivered, the bytes they stood for arrive under
    new seqs, placed by offset. Without the
    descriptor the receiver holds only seqs within 16 of its next; a frame beyond is lost, never
    misplaced. On the robust rungs the frame marked `epoch_rebase` does the same.
  - **A member of an epoch not yet adopted is staged, never delivered** (Codex, on e8a0113b). Its
    header names its epoch; until that epoch is adopted (its descriptor, or `epoch_rebase`), the
    frame is kept apart from the adopted epoch's window: it does not move next, set a mask bit
    or deliver a byte, and the ACK still speaks for the adopted epoch. Delivering it would move
    next past the adopted epoch's last legal value: epoch 0 sent as 0-12, its ACK lost, epoch 1
    re-cut from 13 with its descriptor lost and member 13 decoded; delivered, next becomes 14,
    the epoch 0 ACK says group 14 (past 13, its last legal next), and the retry's descriptor
    (base 13) has no expansion in [14, 77], so the new epoch could never be adopted. Staged, the
    ACK stays at 13 under epoch 0 and the descriptor is adopted at 13. One unadopted epoch is
    staged at a time, at most `W` frames (a member of another unadopted epoch replaces them: the
    sender keeps only its newest). On adoption the staged frames whose seqs fall in the new
    window are placed as if just received, a byte already delivered (by offset) is not delivered
    again, and the rest are dropped. A staged member never adopts its epoch by itself: it does
    not carry the base.
  - **Regression, the burst's end** (Codex on 748d29d3): one TX/RX/link fixture per geometry
    compares the rendered exclusive end with the end inferred from the descriptor and from an
    anchor with every decode erased; anchored and chirpless, zero and nonzero VOX lead, equal
    clocks and +-200 ppm; with no scheduling delay the reply lands inside the sender's window,
    and removing Ltail fails it even at equal clocks.
  - **Regression, at the ARQ boundary** (Codex's table): four changes 13 -> 9 with descriptors,
    members and answers lost, then the receiver's real empty ACK: zero bytes retired until the
    new base is established; exact delivery after recovery; again across seq wrap; and a bounded
    failure (link lost) if no ACK ever confirms. Then (Codex, on ee799250): 630 windows of one
    epoch (`W` = 13) to next 8190, a repeated descriptor (base field 0) with its members lost, and the empty
    ACK it draws: group 62, nothing retired; against it, a real change to epoch 1 at 8192 with
    the same 13 bits, adopted; a new epoch starting at next with the ACK before it lost; both
    across the 16-bit wrap; and the two empty ACKs with group 13 under epochs 0 and 1, only the
    second confirming epoch 1. Then (Codex, on e8a0113b): epoch 0 as 0-12 with its ACK lost,
    epoch 1 from 13 with its descriptor lost and one, then several, members decoded: the ACK
    stays at 13 under epoch 0, the retry's descriptor is adopted at 13, and the stream is
    delivered exactly once; again with the boundary across the 16-bit wrap.
- **The crossing** is a rung change between the robust rungs (1-3) and the OFDM rungs (4-13): the
  receiver commands it in the same field (v1's rung words 13-15 and 1-12, one catalog here), the
  sender's next burst is of the other waveform (an OFDM burst after a crossing up carries the
  anchor), and the re-cut rule above makes it lossless. The receiver listens for both waveforms
  (rx, dual listen). The sender's own step-down after two unheard windows goes from the lowest
  OFDM rung to rung 3. Up-crossings are on probation as in v1: the first missing ACK at the new
  waveform steps the sender back, which the step-down rule already does after two; whether one
  is better is measured on the gate, not assumed.
- **Built (M5 S3).** `ArqSender::recut` (the span and epoch bounds; abandoned seqs; an ACK read
  in the epoch it names, `ArqSender::onAck`), `ArqReceiver::adopt` and `receiveIn` (adoption
  once per epoch, one staged epoch of at most `W` frames), and `SenderTurns`' capacity rule: a
  command or a step-down between rungs of different capacities re-cuts, a refused re-cut keeps
  the rung, and the mark flips only at a change touching a robust rung. On an OFDM call the
  sender steps down on its own to rung 4 and no further: the step to rung 3 is the crossing
  (M5 S6). The engine's sender cuts each burst at its own rung's block and its descriptor
  carries the newest epoch and its first seq; the receiver adopts from each decoded descriptor,
  takes a member's block from its shape, and a decoded descriptor proves the burst's rung. The
  tests: `tests/link/test_arq_epochs.cpp` (Codex's ARQ-boundary table, across the wrap),
  `tests/link/test_step_down.cpp` (the OFDM step-down and a refused re-cut) and
  `tests/engine/test_station_ofdm_recut.cpp` (two ACKs lost end to end: the sender steps from
  8PSK to QPSK, B adopts the epoch and the file arrives exactly once).

### v1, kept and dropped

| v1 | v2 | Why |
| --- | --- | --- |
| Window 8 or 16 by rate, bursts of 6-16 frames by an airtime ceiling of 8.6-12 s | `W` slots per geometry from the 19 s duty bound, every burst full | The ACK end follows from the geometry alone; the ceiling was a tuning |
| Frame index and count in every data header | Dropped | The descriptor gives the start; slot-independent content lets copies combine |
| Descriptor N, modulation, rate, codewords, flags | Kept as wire's short frame under the pair key | One control frame format |
| 82 pinned bits on a retry decode | Head plus structural zeros, then per-rung templates (wire.md) | Every bit the receiver knows is a code gain |
| Descriptor skip on a steady 500 Hz channel | Not proposed | 0.98 s of a 16.3 s burst; to measure once the descriptor's FER is known |
| Group-start marker (the first LTS negated) | Dropped | The descriptor heads every burst; members are placed from it |
| Holes resent first in the next burst | Kept | The same rule as the robust burst |
| Rung change re-cuts from the window base | Re-cut only the unacknowledged bytes, offsets in the header | A rung change resends nothing held |
| Up-crossing probation | Kept, its count measured | Same physics: the new waveform may not carry |

## Proposal: the ACK's length follows the acknowledged burst (design only, not built)

Approved by the user on 2026-12-15, under four conditions: (a) work starts after rx's tone-ACK
timing fix lands, and every number here is re-measured with that receiver; (b) the length is keyed
to the acknowledged burst's rung; (c) the step-down round is the binding risk, with a margin derived
from each rung's operating SNR and the short ACK's loss measured one rung below; (d) the decision is
made at goodput, over several seeds. Codex reviews this note before anything is built.

**The starting point** (Mac's ACK study, `docs/study/bottom_rung/ACK.md` at 2bbba198, timing given:
the ACK window cut to +-256 samples around the true start, which bounds the fixed receiver).
Measured on 200 ACKs a point, seeds 56801-57000:

| ACK | Body / keyed s | E/N0 = SNR + | 10 % loss AWGN / Good | Fast-mode loss (AWGN +3, Good +5/+15, Moderate +5/+15, Poor +5/+15) |
| --- | ---: | ---: | ---: | --- |
| tone 12 + 60 (56/240), today | 1.536 / 1.579 | 36.04 dB | -11.90 / -7.07 dB | 0 at every point |
| tone 12 + 30 (56/120) | 0.896 / 0.939 | 33.74 dB | -10.45 / -3.45 dB (timing not given) | 1/200 at Good +5, else 0 |

- The short ACK carries 2.3 dB less energy. Its 10 % point is about 1.5 dB worse on AWGN and about
  3.6 dB worse on Good. At fast-mode SNRs it keeps 10-20 dB of margin.
- 0/200 bounds a loss rate only at 1.9 % (95 %). The rule below needs loss differences resolved to
  about a percent, so these numbers are a starting point, not evidence for the table.
- **The saving is 0.640 s of key-down a round.** A round is the burst, the ACK, and about 0.5 s of
  deaf-afters and guards. So the saving is 9.1 % of a 5 s burst's round, 5.3 % of a 10 s burst's
  and 3.0 % of a 19 s burst's. ACK.md's 5-15 % is for a 0.512 s MSK-DSSS ACK; that shape enters
  only if MSK-DSSS becomes a rung (ACK.md section 3: a coherent ACK gains on fading only with
  it). The design is a table of shapes, so it takes either without change.

**Which bursts get an ACK, and which can get a short one** (Codex on 1150ada5).
- A burst's start found is not an ACK sent. The data receiver can close a burst with no answer
  (`data_receiver.cpp:145-168`). An ACK can also be planned, but not keyed, or keyed outside the
  sender's window.
- A burst with a valid descriptor and every member failed is still answered. Those answers carry
  the step-down commands.
- A short ACK may be keyed only on proof of the burst's rung, accumulated over the whole received
  burst. That proof is the descriptor, or any member decoded at that rung. It is the proven rung
  that `data_receiver.cpp:155-160` already computes, never the tentative rung, the mark, or the
  closing member alone: a burst's last member can fail after an earlier one decoded.
- An anchor alone, with no proof, keys the full ACK. The full ACK is admissible on every rung.
- So the short ACK's risk lies where a short reply can actually be keyed. A stochastic detector
  has no hard floor, and the forward SNR (which lets the receiver key) need not equal the return
  SNR (which the ACK travels on).
- Every trial is logged in one stratum:
  - no reply;
  - full ACK by fallback;
  - short-eligible by the descriptor;
  - short-eligible by a member;
  - command down, or hold;
  - keyed inside, or outside, the sender's window.

**What a lost ACK costs** (corrected twice; Codex verified the second against link and arq).
- A lost ACK repeats its burst.
- Two unheard windows make the sender TRY to move down ONE rung (`turns.cpp:103-108`). It is not
  a bound on reaching a lower rung the receiver asked for:
  - `changeRung` fails when `ArqSender::recut` refuses (open epochs at their cap, or the sequence
    span full; `arq.cpp:65`);
  - a usable answer resets the streak;
  - a multi-rung drop the receiver commanded arrives one rung per streak.
- So the cost is the elapsed time and extra transmissions actually measured, never a fixed RTO
  and never a one-round bound.

**The admission rule: measured, not a formula.** The first version's inequality,
`p_short - p_full <= (1 - p_full) x Delta / T`, was right only for a fixed saving in every round.
It is not. A lost short ACK waits as long as the longest word, so even in the toy case the
short arm's mean round is `T - (1 - p_short) Delta`. Break-even is then
`(1 - p_full)(1 - p_short) Delta / T`, and delayed decisions, the full fallback and the
next keying's timing erode it further. Also, `turnSamples` (`data_geometry.cpp:85`) takes the
burst plus `max(acker_ready, the window's latest decision)`, not burst + ACK + 0.5 s.
- The rule is therefore an outcome of paired calls, not a plug-in formula:
  - each arm's measured time to the next permitted burst;
  - each arm's delivered bytes, with failed calls and retries included.
- Nominal and conservative timing are both reported, and no saving enters the rate forecast
  before it is observed.
- The per-rung table is admitted from those measurements. It is pinned by a test, like tx's clip
  table, and has no runtime switch. The full ACK stays admissible on every rung.

**Length ambiguity: an ACK accepted at the wrong length.** The full ACK as the common fallback
says which shapes to try. It does not make the short shape's timing safe.
- The seal binds the word and the key, not the air length. A full ACK accepted as short would end
  30 symbols (30,720 samples) early and release the sender's next burst onto the receiver's
  remaining ACK.
- The two codes are different rate-matchings: the channel permutation is seeded by the air
  length (`turbo_tables.cpp`, `buildTurboTables`), and the puncture pattern depends on N. So a
  full ACK's first 120 air bits are not the short codeword. That makes a cross-shape decode
  unlikely; it does not bound it.
- **The proposed disambiguation: a seal discriminator per shape** (Codex on 61346072).
  - Only the key's low 24 bits seal a block (`ack_word.cpp`, `kCrc24Mask`). So a new key domain
    would change the 32-bit key without guaranteeing distinct low 24 bits.
  - Instead, the full ACK keeps today's seed K, the low 24 bits of `ackKey(pair, seq)`. Each shape
    s seals under K XOR d_s, with d_full = 0 and fixed, distinct, nonzero 24-bit protocol
    offsets for the other shapes.
  - The offsets are wire constants, pinned by wire test vectors. They are never derived from array
    indices, air lengths, names or the admission measurement.
  - So the SAME sealed block can never pass under two shapes.
- **That does not exclude a DIFFERENT decoded block.** A full ACK's prefix fed to the short decoder
  can decode to an erroneous block B' that passes when syndrome(B') XOR syndrome(B_sent) equals
  d_short XOR d_full. The keys are related, so no general 2^-24 bound follows.
  - The code and the seal are therefore analysed together, low-weight structured errors
    included, and wrong-shape early release is measured directly.
  - A block with the right payload at the wrong length counts as a failure.
- Each decode is bound to one shape and that shape's expected seed, early attempts included.
  Both seeds are never tried on the same candidate. The check costs no extra waiting, and it is
  made before the window closes or any timer advances.
- Measured, and counted apart as wrong shape, false early release and wrong payload:
  - a full transmission's first 30 data symbols offered to the short decoder;
  - a short ACK refused, then the full one accepted at the same start;
  - a real short ACK followed by noise, or by the next burst;
  - crossing peaks, and ties between pushed chunks;
  - a short refusal that leaves the full hypothesis live;
  - the same sealed bytes offered under both shapes;
  - a CRC pass whose word then fails `openAck`;
  - a malformed or inapplicable word;
  - equal callback boundaries.
- The receiver freezes the outstanding full candidate's timing state, so the short check cannot
  consume the window or displace it. The window closes exactly once, with the winning shape and
  its own end.
- Every path that uses the ACK's length takes the winning shape: `missed`, `peerFreeBound`, Close,
  a queued hang-up, and `station_data.cpp:218` `retimeDisconnect`.
- False acceptance on noise, exact accounting (Codex). In a forced-refusal search, every offer b
  under hypothesis s records (crc24(content) XOR storedCRC) XOR d_s. Those values are unioned
  over both shapes, every start, pass and iteration, and deduplicated after d_s is undone.
  - The distinct count over 2^24 is then exact under a uniform independent K, if the search up
    to the first acceptance is independent of K. Raw syndromes, or the two shapes' means added,
    are not the exact union.
  - On real ACKs, direct trials are used, not that calculation.
  - Eligibility for an early decision is kept apart from this CRC-only analysis, and the combined
    early false-decision rate is re-measured on the fixed receiver. A smoke run's zero is no tail
    bound.

**Changes, by owner.** The ACK word and its 56 bits do not change. The seal takes the shape's
offset. This is a protocol change, with its own compatibility decision:
- If `kWireVersion` changes, `pairKey` itself changes. So byte identity is claimed only at an
  unchanged version and unchanged inputs.
- Mixed-version peers (Mac's call, delegated by the user): no shims. v2 is unreleased, so this is
  a clean wire break. `kWireVersion` is bumped, and a peer at another version is refused at
  connect, as today. Nothing negotiates old ACKs.
- There is one live table, and no runtime mode or compatibility knob.
- Layering (`cmake/modules.txt`: wire on base; phy on base and dsp): the shape discriminator is
  a stable protocol value in base, or routed by its owner as a value. Never wire on phy, or phy
  on wire.
- phy (Mac): the ACK's air shapes as one table (sync, air bits, samples) from which every sample
  limit is derived. `ackSamples` and `ackModulate` take a shape.
- rx (Mac): `AckReceiver` takes the window's shape set. It freezes each candidate's timing state
  and closes once, with the winning shape.
- wire (mine): the per-shape offsets d_s and their test vectors; sealing and checking under
  K XOR d_s.
- tx (mine): `kAckCode`, `renderAck`, `renderedAckSamples` and `ackEndOfSync` take the shape.
- link (mine):
  - `ackShapes(rung)`, the admitted table;
  - the receiver's choice, on the proven rung;
  - the sender's use of the winning shape, or the longest admissible one after a miss.
- engine (mine):
  - `AckWindow`, `AckEvent`, `AckJob`, control and the timing carry the shape set and the winning
    shape as values;
  - `turnSamples` and `fullRateBps` per rung;
  - `station_core.cpp:87`'s construction;
  - the ACK seeds for every shape, carried through the sender and the receiver, which today each
    cache one ACK key at construction (`data_sender.cpp:59`, `data_receiver.cpp:70`), and through
    queued Close jobs;
  - `station_data`'s rendering.
- Under the no-messy-code rule:
  - no runtime strategy switch;
  - no per-modulation branch;
  - no duplicated timing or statistics helper;
  - at the same wire version and the same inputs, the full-only path (its air and every trace)
    byte-identical. Mixed-version refusal is tested separately, and the experiment's control is
    full-only at the new version, so the A/B never measures the change of `pairKey` together
    with the change of ACK timing.
- Tests:
  - every shape's round trip;
  - rung unproven, full ACK keyed;
  - a last member failing after an earlier one decoded, still proven;
  - the sender decoding either shape;
  - every wrong-length case above;
  - the answer envelope and the next burst's due time per shape;
  - Close, hang-up and disconnect timing per shape;
  - the table's test;
  - lost-command transitions across the length boundary: a command to a short-admitting rung, and
    one away from it, each lost, then ignored, then lost with the next descriptor.
  - step-down paths: a lost multi-rung drop, a blocked recut, a usable ACK in between,
    consecutive misses, an exhausted retry budget, and recovery after a fade.

**Measurements, after the timing fix lands.** Seeds 58001-61000 (Mac).
1. A sizing pilot, on its own seeds, then an independent final sample. No top-up of the same data
   to a target count: that is a repeated look.
2. ACK loss for both shapes on the fixed production receiver, with whole seeds paired across every
   setting and both directions:
   - the four design channels, each geometry measured separately;
   - a predeclared SNR grid that always includes r and r - 1, and higher SNRs too (to catch a
     floor);
   - fade-down profiles, and forward / return SNR asymmetry in both directions.
   Every point keeps its own guardrail, never averaged away.
3. Paired calls (`transfer_sweep` / the call harness): the table against full only, with
   call-weighted goodput as the product decision. A falling level through the step-down region
   is mandatory, using Mac's scripted `--level` option. Without it, condition (c) stays open.
4. The estimand, fixed before the pilot (Codex):
   - For each scheduled call, g = useful verified bits / elapsed seconds. It is zero on failure,
     under a fixed timeout rule.
   - G is the weighted mean of g, with fixed weights over SNR, file size, direction and the
     falling-level profiles.
   - Each channel's statistic is G_short / G_full - 1.
   - The pooled statistic forms the two weighted means across the four channels first, with fixed
     channel weights, then their relative change.
   - Not used for the decision: a mean of per-call ratios, a mean of the four percentages, and
     total bits over total elapsed (paired_calls.py's estimator). The last may be reported
     descriptively, under its own name.
   - The weights (Mac's call): uniform over a predeclared grid, the neutral choice with no usage
     data. Codex may refine the grid before the pilot; then it freezes.
     - SNR: each channel's fast-mode operating band, in 3 dB steps from its OFDM entry floor to
       24 dB.
     - Files: 4, 16 and 64 KB.
     - Both directions.
     - Profiles: static, a slow falling ramp, and a drop through the step-down region. Static
       and falling weigh 1:1, so static 1/2 and each falling profile 1/4.
     - Channels: the four, equal.
   - The preflight manifest pins, before any short-arm result is seen (Codex):
     - Each channel c's N_c starting levels, with the production reference cited for its entry
       floor, and the exact list and endpoint convention where the floor is off the 3 dB
       lattice.
     - Each cell's pooled weight (1/4)(1/N_c)(1/3)(1/2) x profile mass (1/2, 1/4, 1/4), checked
       to sum to 1/4 per channel. Whole-seed calls are averaged within a cell first. Guardrail
       points (r, r - 1, asymmetric) beyond the product grid carry zero weight; a product level
       that coincides with a guardrail point keeps its product weight, counted once. Geometry is pinned separately.
     - Files of 4096, 16384 and 65536 payload bytes. Each cell's timeout in samples and initial
       rung. A failure counts as zero.
     - The elapsed time is calls.csv's elapsed_s: the call's start through both verdicts, or the
       timeout. It is not run.cpp's Connected-to-FileSent goodput, nor a delivered-only rate.
       At the default 1800 s, the 64 KiB file needs at least 291.27 bit/s over the whole call.
     - Both directions' SNR traces on one air clock: start, breakpoints, end behaviour, the
       reference instant, and the sign of any asymmetry. The endpoint roles are mirrored, with
       each physical path named.
     - Both arms see the same fade at the same air time, whatever their ACK speed. A call that
       finishes before the drop stays in the sample, and the counts reaching the drop and the
       step-down are reported.
   - Tooling still needed before the pilot (Mac's tools, at this commit): transfer_sweep sends
     A to B only, with the same SNR both ways (run.cpp:193-211); calls.cpp is wideband only;
     and `--level` is pending. An asymmetric role-swap and profile fixture is required. Where
     both geometries are needed, the 500 Hz ACK guardrail stays a separate, explicit gate.
5. Adoption: all five lower limits must pass, under simultaneous 95 % coverage.
   - **The margins are predeclared here, before the sizing pilot** (approved by the user on
     2026-12-15).
     - Each design channel (AWGN, ITU Good, Moderate, Poor): lower limit above -1 %.
     - Pooled over the four: lower limit above 0.
     - Strictly above: equality fails.
   - Coverage: one-sided alpha 0.01 for each of the five lower limits (Bonferroni, no independence
     assumed).
   - Whole seeds are paired, with the same draw across both builds, every profile and the pool. A
     bootstrap, if used, has its method, draws, stream, quantile convention, sparse-cell and
     failure handling, and coverage check specified before any data.
   - A zero baseline makes the relative change undefined: never an infinite gain, never an omitted
     cell. Invalid draws are kept at the adverse end, or the limit inverts the paired difference
     G_short - (1 + margin) G_full conservatively.
   - The admitted table is frozen before a genuinely independent validation sample, which is
     never reused to choose it.
   - A limit that fails is reported as such; the result is never stated as "no harm".
   - Zero discordant pairs gets a proper rare-event bound.
6. False acceptance on noise for the two-shape search, and the wrong-length counts, on the fixed
   receiver.
