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
   was found and whose end is known (The reply must fit), and a lost last frame no longer costs a
   timeout.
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
  (912,000 samples): v1's continuous key-down bound, kept as the nominal rendered burst (the
  OFDM Window below says what it bounds and what it does not).
  v1 capped it at 3; the larger windows are measured against 3. A rung change recomputes it at the
  next burst.
- **Contents:** the frames known missing or whose ACK was missed, oldest first; then new frames
  within the reach (below); then the frames the last ACK's mask could not report. Slots left over
  repeat the burst's frames from its first: bit-identical copies, free diversity. A
  burst with nothing due is not sent. One `TxJob{shape = RobustBurst}` (#128), every frame
  `wire::packData`, then `sealInfoBlock` under `dataKey(callPairKey(me, peer, the callee's callsign
  key), the call's seq)`, then
  fec-encoded for the rung.
- **Header:** seq (16 bits, from 0 each call), the move epoch, `from_origin`, the seq's distance from
  its epoch's first (0 to 30, 31 for further), `partial` on the stream's last frame. No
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

### The reach

The sender runs up to `2 W` seqs past its oldest owed frame (`kReachBursts`, `kMaxReach`), and the
receiver holds as many. A reach of one burst wasted air: with only the oldest frame lost, every
other one is held, no new frame fits the reach and the next burst is one frame `W` times.

The mask still reports 15 seqs past next. A frame beyond them is unreported: the sender counts it
neither held nor lost (`ArqSender::unreported`; the tail's member loss skips it), sends it again
only when nothing missing or new is left, and learns of it once the holes below it fill. A tail
burst therefore may repeat an unreported frame that had arrived: its slots would otherwise carry
copies. So the
wire format is unchanged. A model of the loop with bursty losses puts reach `2 W` within 2 % of
`3 W`, and a mask wide enough for `2 W` would lengthen every ACK.

Measured on whole calls (`transfer_sweep`, 24 KB, 7.3 Hz, 100 ppm, 12 seeds a cell, reach `W`
against `2 W` on the same channels; speed): Good 10 dB +13.1 % (se 2.4), Good 15 dB +8.1 (2.2),
Moderate 10 dB +28.4 (2.7), Poor 10 dB +19.4 (1.4), AWGN 15 dB identical. At weak signals, where the
oldest frame's fewer copies a burst could have cost sends (6,000 bytes, 12 other seeds): Good 0 dB
+19.0 (7.4), Good 5 +12.2 (3.7), Moderate 0 +19.9 (4.5), Moderate 5 +19.9 (2.6), Poor 0 +10.3 (1.1),
Poor 5 +13.3 (2.6), AWGN 0 and 5 identical; every call delivered in both arms.

## The tone ACK

- **Content** (`wire::AckWord`): `group` = the receiver's next expected seq & 0x3F; `frame_mask`
  bit i = seq next + i held (i < 16); `type` Ack, or Close (below); `rung` = rate's command for
  the next burst (`kNoRung`: keep); `drive`; `move_epoch` = the epoch of the frames it acknowledges.
  The word is the receiver's whole state, so a lost ACK loses nothing the next one does not carry.
- **Sealed** under `ackKey(callPairKey(receiver, sender, the callee's callsign key), the call's
  seq)` (wire.md).
- **When:** `e` = the burst's chirp start + tx's full air length for its rung's shape and `W`
  (peak control's tail included), the same number on both ends: the sender's is its own burst's
  end, the receiver's comes from its chirp's evidence (`link::RungCommander::burst`) with the
  length in its own samples (rx's `heard()` through its clock ratio: 154 samples at 200 ppm over a
  16 s burst). The rung is the one the burst's chirp mark names (Rung changes). The
  receiver keys its ACK at `link::replyNotBefore(e, d_sender)`, `d_sender` the deaf-after the
  sender announced, within `kMaxAnswerLateness` after that.
- **The sender's window:** `link::replyWindow(e, d_me)` =
  `[e + d_me, e + d_me + 2 kReplyGuard + kMaxAnswerLateness + 2τ]` on its own clock
  (`rx::AckWindow`): the receiver's reading of `e` is off by up to the guard either way, and the
  path's round trip delays the ACK as heard by up to `link::kRoundTrip` = 2 `wire::kMaxPropagation`
  on supported paths. The protocol allows 139 ms each way. Over a 40,030 km ground path, F2
  hops of 4,000 km at 350 km virtual height give 138.6 ms. Hops of 3,000 km at the same height
  give 140.3 ms, outside the supported envelope. The latest allowed reading and the full
  keying delay can consume the entire window, leaving no guard for extra propagation.
  Only the waiting station adds the round trip. The receiver times from what it heard,
  which already includes the outward delay. `link::replyWindowStarts()` counts the starts a
  search for the reply's first frame covers (sync's cost study). rx decides the window at its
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
  (the span is at most 63 seqs); an ACK whose base falls outside the span, whose epoch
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
  settled (`StationCore::settled`) if it owes no Ident and has no key-down report pending.
  An owed Ident, a job queued behind the Disconnect or an answer planned keeps it unsettled.
- **A new call ends the closing one.** A Connect from the peer under a new seq ends the closing at
  once and is answered as any call. A redial queued while closing waits behind the held
  Disconnect. On the confirming Disconnect, every job, even a call to another peer, keys
  no earlier than the trailing Ident's end plus the peer's announced deaf time and the guard
  (`CallControl::holdJobsUntil`). A call to another station also waits behind the held
  Disconnect, up to the closing's end (rx decided past the 237 s cutoff and every Close planned
  by then handed to playout, with the confirmation lost), then for playout to be free: the
  channel is the closing call's until then. An ACK, a Close too, that can no longer start within
  `kMaxAnswerLateness` is dropped: its turn has passed. It is judged once, when control hands it to
  playout (known gap: on a live card a handoff or render delayed after that still keys it late;
  `audio.md`, The late key, reports by how much). A station whose capture has stopped does not end
  its closing, as nothing decides past the cutoff.
- Close exists where the ACK is the sealed block; the bottom rung's tone ACK (rx, to come)
  reserves its own word for it.

## Timeouts and failure

- **No ACK:** the burst goes again, the same frames (resends are bit-identical; the receiver
  keeps one copy per seq).
- **Two windows in a row with no usable answer** step the sender down one rung on its own, to the
  slowest at the lowest (`kUnheardTurnsToStepDown`, v1's two missing ACKs): its mark flips and
  its sends restart, as for a command. Two more at an OFDM rung, no usable word between, take it
  straight to rung 3: each OFDM rung tried costs two whole turns of about 21 s, the last burst's
  late window included, and link lost is 180 s. The epoch bound allows three unconfirmed changes,
  so the last one it allows goes to rung 3 too, whatever used the others; a walk of single steps
  from rung 7 or above never arrived. This was refused before the mark (#130), because the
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
- **A frame's sends run out** after 10 at one rung (`kMaxSends`, base's; v1's count; an obeyed rung
  command restarts it). The sender steps one rung down on its own, across to rung 3 from the lowest
  OFDM rung, and the frame starts a new 10 there (`ArqSender::sendsSpent`). Answered bursts
  that carry one frame in ten never make two unheard turns, so without this step a call died at
  rung 4 with the robust rungs untried. At rung 1, or when the re-cut is refused, the transfer
  fails and the call ends with a Disconnect. rx drops a held
  data member once `kMaxSends` later bursts of its shape have passed: each carried a copy of every
  frame it could have been while that frame was known missing.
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

- Holds 32 seqs from its next expected seq (The reach; the ACK reports the first 16); delivers in order; a seq already held is
  a duplicate and is not stored again; a seq below the base is acknowledged again, not delivered.
- An epoch change from the sender: deliver what is held in order, then re-anchor on the epoch's first seq,
  as the descriptor or any frame near it names it (below).
- **File transfer.** One content item carries the file. Its first two big-endian words
  hold the stored byte count with bit 31 set for compression, then CRC-32C of the stored
  content. Only the low 24 bits hold length. A compressed item adds a third word for the
  original size. The sender uses raw DEFLATE only if it saves more than this extra word.
  The receiver checks the CRC before allocating the expanded buffer. It requires exactly
  one complete DEFLATE stream, all input consumed and exactly the declared output.
  The original size fits a raw item in the 24-bit stream and may be at most 1,032 times
  the stored length (a 258-byte match costs at least two bits). Overlaps compare the
  original encoded bytes even after delivery. A duplicate cannot trigger a second inflate.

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
  own at the next burst it builds, and flips its mark (the parity of its rung changes). A word
  commanding a rung the call's band lacks is unusable, its mask too. A missed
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
  mark names: the sender's own end, whether it applied the command or missed it, once a rung is
  proven or the end is the same at every rung the sender can be on (The reply must fit).
- **A mark alone settles nothing** (Codex on #123): a command settles on a DATA member of this
  call decoded at the commanded rung's shape (its CRC is sealed with the call's data key). A
  control frame under the same chirp settles nothing (Codex on #130). One misread flipped mark
  then never strands the sender's real retries at the old mark.
- **An up step nothing decoded at is commanded back** (Mac): a flipped mark with every member
  failed at a faster rung is taken on the mark's word, and the receiver commands the rung it last
  settled, a new flip, so nothing deadlocks. Never a third rung: the mark's parity tells only two
  apart. A misread heals: a sender still at the old rung sends the old mark, which is that
  command applied. A member that decodes at the faster rung after all, its copies joined, withdraws
  the command: it answered a burst that brought nothing, and the first ACK that gets through must
  not send the sender away from a rung that carries.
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
- `link::encodeFile` and `FileAssembler` (`link/file_stream.hpp`). `cutRun` cuts the prepared bytes.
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
  rate commanding up only on decoded frames. The timer across real bursts is pinned
  (tests/engine/test_burst_link_lost.cpp, Codex): each end expires at the first receiver decision
  past 180 s from the start of the peer's last qualifying frame (the caller's an answered ACK, the
  answerer's a call-keyed DATA member, staged epochs included, or a descriptor; both a Connect, ConnectAck or Ident
  session accepted), and chirps alone, the ACKs they prompt and a station's own key-downs refresh
  nothing.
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

The robust burst's rules carry over: every burst has `W` slots (but a short transfer's last, The
tail, below), holes go first, a frame's
content never depends on its slot, leftover slots repeat the burst's frames, the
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
  the same nominal bound as the robust burst), counted with the anchor so that `W` is one number
  per geometry, counted as rendered (anchor, descriptor, members, and the in-band filter's
  support once, taps - 1: its precursor and tail, 1,772 samples wideband at T 100, 3,536 at 500 Hz at T 50;
  `tx::filterBand`, Codex): 13 wideband (57,600 + 10,368 + 13 x 61,056 + 1,772 = 863,468; 14
  would be 924,524;
  the wide symbol is 1,152 samples since the CP became 128, phy.md, Mac 2026-12-13: the 9-symbol
  descriptor 10,368, the 53-symbol member 61,056; at CP 96 it was 14), 2 at 500 Hz (105,600 +
  47,040 + 2 x 338,240 + 3,536 = 832,656; 3 would be 1,170,896: the 500 Hz anchor's sweeps last
  1 s, `sync::kNarrowChirp`, 2 x 1.1 s; Codex). The 19 s bounds the nominal rendered burst:
  protocol geometry that sets `W`, the same at both ends, reading no station's keying. It is not
  the PA's on-time: a station's lead before the burst (a VOX attack, then the lead tone, which a
  render wait lengthens and which is on the air once the VOX trips) adds to it, and the duty meter
  reads that against the operator's rating (engine.md, Duty). A PA has no cliff at 19 s; its
  thermal load is duty over minutes. The lead lengthens the key-down's wall span
  (`engine::kMaxKeyDownSpanSamples`, the answer envelope's 72,000 plus the burst), which every
  timer that waits on the peer counts.
  `tx::ofdmBurstSamples` is the rendered key-down (precursor and tail included), and the
  burst's end that link keys the ACK from is the rendered end, `e` above, the tail counted once. v1 capped wideband
  OFDM bursts at 8.6 s, raised to 11.5 s on clean groups (an env-clamped tuning, 5-12 s, never a
  duty measurement); v2 starts from the nominal 19 s bound and measures `W` against goodput on the M5
  gate (a lost descriptor or ACK costs the whole burst's round, so the optimum on fading may be
  below 13): `W` of 4, 8 and 13 wideband, 1 and 2 at 500 Hz, on AWGN, Good and Moderate at two
  SNRs each, chosen by goodput with no case losing.
- **The anchor** (S7) precedes the descriptor unless the receiver has said it can find the burst
  without it and the rung clears the floor. The receiver says so in the ACK's `anchor_optional`
  (wire.md): set only when the next burst it expects is an OFDM burst on the wide geometry (the
  only one the acquisition study measured) and the path's CFO tracker, as the call's latest OFDM
  burst left it, bounds the CFO within `sync::kChirplessPriorBoundHz` at the ACK's reply window's
  last start (`rx::chirplessEligible`). Only after such an ACK does the receiver search that
  window for a burst without its anchor. The sender drops the anchor iff the answer to the burst
  just before was applied and said so, and the rung's operating SNR (its 10 % FER point on its
  carrier curve, `x50 + width ln 9`, phy.md) is at or above `kChirplessFloorDb`. So the anchor
  goes on a call's first OFDM burst and after a crossing up (no ACK yet, or an untaught tracker),
  after a missed or unusable answer (a resend included: the receiver may have lost the CFO in a
  fade), and after a word commanding the sender's own rung. A rung change is no exception:
  acquisition reads the fixed descriptor, whatever the rung. A station cannot tell a fading
  channel from a flat one, so the floor is the worst class's: a rung clears it only once every
  fading cell of its acquisition study passes, and rungs between measured ones follow by
  monotonicity. Until then the floor is +infinity and every burst keeps its anchor; a test sets
  its own (`StationSettings::chirpless_floor_db`). Never a rung list: v1 kept the anchor on 500 Hz
  rungs whose latent threshold was under 3 dB (`rateSwitchCarriesAnchor`), the same rule with
  the floor guessed. The anchor costs 1.2 s, 6 % of a full wideband burst. A burst without it
  is timed from where its anchor would have started (its descriptor's first sample less the
  anchor), so every length and window keeps its anchored form.
- **The anchor's length** (version 3, wire.md Chirp length requests): the ACK's bit 6 names it, by
  the receiver's own reading of the sender (rate). The sender sends the Short anchor iff the ACK
  it applied named it and the burst is no RTO resend nor the first burst after a failed round;
  every other anchor is Full. The receiver searches the Short anchor only in the window its ACK
  named Short, the Full one in every window.
- **Contents and headers:** as the robust burst, each frame sealed under the call's data key; its
  header carries the stream offset (wire.md, OFDM data frames and the descriptor).
- **Descriptor lost, anchor heard.** The descriptor starts a fixed time after the anchor's end
  and `W` is one number per geometry, anchor and announced stream (The tail), so the receiver still
  places every member, at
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

### The opening

- **When.** From the call's first burst until the peer's first usable answer, an OFDM burst that
  cannot carry all the transfer owes takes `kOpeningSlots` slots, not W, the oldest frames first,
  where that should pay (`engine::openingSlots`): one more member at the first rung moves fewer
  bytes in its air than rate's pick on the sender's own reading of the peer moves in the same
  time, its turns counted. Without a reading, or already near the rung the reading predicts, it
  fills W, since an early answer would then only cost a turn. It fills W too where a Connect
  follows an unanswered first burst (`DataSetup::restarts`): the stream starts over at seq 0, and a
  callee that read that burst acknowledges all it carried. An answer naming frames the sender
  has not sent again is no answer, and a shorter opening can lose the transfer to it.
  Where one burst can carry it all, the tail rule below sizes it. A robust burst keeps its W: it
  has no descriptor to announce fewer.
- **Why.** The first rung is chosen with margin on the setup's few readings, and the measured
  rung is often two to three times faster. A slot at the first rung costs the same air as one at
  the next and carries that much less, so the first burst should be only long enough to be read.
- **Measured,** two slots and four against a full first window (registered on #368): AWGN, Good
  and Poor at 5 to 20 dB, Moderate at 10 to 20, slowest station costs, 5,000 bytes on 48 seeds a
  cell from 100401 and 16,000 on 24 from 100501, every call delivered. Two slots deliver 2.84 s
  sooner (standard error 0.36) and 3.41 s (0.51); AWGN at 10 and 15 dB gains most, 10 to 13 s.
  At 5 dB on Good and Poor 5,000 bytes take about 3 s longer, within the noise. Four slots gain
  less and lose 7.7 s (3.3) on Poor at 5 dB.
- **Unheard,** the resend is as short. A receiver in the call that lost the descriptor answers
  from W's end, so the miss is charged from there, as for a tail burst. A caller's first burst
  pays no such wait: a callee that lost its header is in no call (session.md, A first burst).

### The tail

- **When.** Once one burst carries every frame the transfer still owes
  (`ArqSender::tailDue`: at most `W` frames, within the reach), the burst carries those m frames and their copies, n slots in all, n
  in [max(m, f), W]. The floor f is `engine::tailFloor`. On the wideband OFDM rungs it is, for
  one last frame, 1 behind a Short chirp and 2 behind a Full one, and 5 for more; on the 500 Hz
  OFDM rungs it is m, since a member (7.05 s) outlasts either chirp's report; on a robust rung it
  is `W` (no descriptor announces n). The five were the control wait's (rx.md,
  Short-window diagnostic), which a decoded frame now ends. One last wideband frame behind a Full chirp
  needs two slots for the slowest station's CPU: the chirp's report can come after a single member has ended (up to
  131,353 samples from the anchor on a station that takes full calls only), and the descriptor's
  and the member's reads queued behind it would start the answer past the envelope. Two members
  leave 71 ms at the slowest declared costs, a second read of the descriptor included. The Short
  chirp is reported within 39,725 samples of its start, before the descriptor and the member have
  passed, so one member alone leaves the same 71 ms (test
  `theSlowestFullCallOnlyStationAnswersAShortTailInTime`). The sender drops to one only where it
  can render that burst in time and keeps the anchor (`DataSender::aloneShort`); every resend goes
  behind a Full chirp, so it takes two. The answerer prices the rungs with the Full chirp's floor.
  The 500 Hz floor of one was measured against two slots always: 640 pairs behind a 1250-1750 Hz
  filter at the slowest costs, AWGN, Good, Moderate and Poor at -3, 3, 10 and 20 dB, seeds 13700001
  to 13700160 (ten a channel and level), `parity_call v2` at f386079b and bdcd45d3, every call
  delivered. Messages of 40 and 200 bytes took 23.6 % less time (95 % interval 21.4 to 25.8, over
  channel realisations), files of 1,000 and 4,000 bytes 3.4 % less (1.4 to 5.4).
  Lowering f for two to four wideband frames measured level on 1,500 bytes, so it stays. The copies go round-robin, oldest
  first (A B C A B C ...), so a piece's copies sit as far apart as the burst allows.
- **n.** The one minimising B(n) + P(n) x R (`link::tailSlots`; ties go to fewer slots): B the
  burst's air at n slots, R another round (a burst at the Full chirp's floor, the ACK at the rung, both
  stations' deaf-afters, two reply guards and the 72,000-sample answer envelope), P the chance
  some piece is lost in every copy.
- **P, assumption [C]: member losses along a burst are a first-order two-state chain.** p the
  chance a member is lost, q the chance it is lost when the member before it was. Then
  P(lost d slots later | lost) = p + (1 - p) x l^d with l = (q - p) / (1 - p), so adjacent
  copies share a fade and distant ones tend to p. P is exact for the chain (`link::tailLoss`: a
  pass over the slots carrying the last slot's state and the set of repeated pieces kept).
  Only the first min(m, n − m) pieces repeat. A loss of a piece sent just once rules out
  completion, so the pass discards that path immediately. A kept single copy still affects
  the next slot through the chain. The mask needs at most half the window width in bits.
  On a flat channel q = p and P is the independent product. Mac's ITU Good 20 dB demos (100 B, one piece
  in 13 copies, five seeds) lost members in runs of 3-11 (4-14 s, the channel's coherence time):
  p = 22/65 = 0.34, q = 17/20 = 0.85. Five adjacent copies are then all lost with
  0.34 x 0.85^4 = 0.18, where independence says 0.34^5 = 0.0045. Acceptance (M5 matrix, Good and
  Moderate): how often a tail piece is lost in every copy, against the chain's P. No
  correlation model beyond the first order.
- **p and q are the session's own** (`link::MemberLoss`, counted in `SenderTurns`). Each usable
  answer at the sender's rung counts the burst's slots whose frame went once in it: lost if the
  transfer still owes the frame once the answer is applied; q from neighbouring pairs of such
  slots. A send past the answer's mask is not counted, nor is a later send of that frame: which
  of them arrived is not known. Only the sent span can owe a frame. With more than 65,536 frames queued, a retired
  sequence number can already name an unsent frame a full wrap ahead. That frame contributes
  no loss. A copied slot says nothing about its own loss. The prior is the operating point's: a
  rung runs where its decode odds are 9 (rate's x50 + width ln 9), so p0 = q0 = 1/10, each
  weighted as `W` observations, one burst, the controller's unit of evidence. A rung change
  resets both. No call into rate.
- **The answer.** A receiver that decodes the descriptor reads n members and answers from the
  n end. One that lost it reads all `W` places (Descriptor lost, anchor heard) and answers from
  where `W` would have ended. So for a tail burst with n < W the sender searches two intervals
  (`rx::AckWindow::late`): the n end's reply window, then the `W` end's, the second only if the
  first's decision fails; the gap between them is never searched (rx.md). One miss is charged,
  at the late window's event, and the peer is free only past its latest start
  (`SenderTurns::sent(end, w_end)`).
- **A short stream's W.** Both ends hold the stream's announced bytes (`DataSetup::payload_bytes`),
  and a call carries that one stream. So for its OFDM bursts both take W as the slots those bytes
  need at the lowest OFDM rung, the floor f included, where that is less (`engine::streamWindow`):
  2 for one frame, 5 for up to five, then one a frame. The lowest rung's members carry the least
  and every rung's have the same air, so it is one number for every rung: a rung change or a retry
  needs no more, and the receiver need not know the sender's rung. The sender's copies stop there
  too. Before, a 40-byte message that lost its header waited out 13 members, some 17 s. No
  announced size, a saturated one, a robust burst and the 500 Hz band keep the full W, and a
  callee that has read no header of a first burst yet knows no size and searches the full W.
- **A short message, whole calls.** Three builds on the same channels: `0cbe74ee` (five slots for one
  last frame, frames 3 and 4 behind the full chirp), `9e72e545` (the tail of two) and `79a75e1d`
  (with the short frames 3 and 4 too). `transfer_sweep --arm commands --rung auto --file-bytes 20
  --seeds 20 --timeout-s 900 --dial-hz 7.3 --clock-ppm 100 --short-attempts 1,1`, plus the row's
  own arguments, for Good `--fading good --snr-db 10,20 --seed 81101 --out <a new directory>`; the
  builds are compared seed by seed. Means in seconds; the gain is paired, its standard error in brackets.

  | Channel (`--fading`, first seed) | SNR | Call: before | tail | both | Gain | Transfer: before | tail | both |
  |---|---:|---:|---:|---:|---:|---:|---:|---:|
  | awgn, 81001 | 5 dB | 21.48 | 17.66 | 16.04 | 5.44 (0.00) | 10.62 | 6.80 | 6.80 |
  | awgn, 81001 | 20 dB | 20.91 | 17.11 | 15.49 | 5.42 (0.00) | 10.05 | 6.25 | 6.25 |
  | good, 81101 | 10 dB | 21.76 | 19.65 | 16.78 | 4.98 (0.45) | 10.90 | 8.79 | 7.54 |
  | good, 81101 | 20 dB | 20.91 | 17.11 | 15.49 | 5.42 (0.00) | 10.05 | 6.25 | 6.25 |
  | poor, 81201 | 15 dB | 21.21 | 17.35 | 15.75 | 5.46 (0.12) | 10.28 | 6.42 | 6.38 |
  | poor, 81201 | 20 dB | 21.11 | 17.33 | 15.72 | 5.39 (0.10) | 10.17 | 6.39 | 6.35 |

  The tail shortens the transfer, the short frames the call's setup; at Good 10 dB resends move the
  transfer between the last two builds as well. Every call was delivered with
  no fallback, in all three builds.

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
  - **The span stays under 64, and at most four generations are open.** A re-cut with the
    span (newest seq sent minus base, plus one) already at 63, or one that would open a fifth
    unconfirmed epoch (the 2-bit field names four), is not made: the sender keeps its rung and
    resends until an ACK confirms. With `W` = 13 the three re-cuts always fit: at most 26 seqs (the
    reach) were sent before the first and 52 before the third, whose burst carries the 11 left and
    repeats of them; step-downs alone open two at most, the second across to rung 3, and
    where commands left one to open the first step goes there.
  - **An ACK is read in its own epoch.** The sender keeps, for each open epoch, the seqs that
    epoch's frames carry; an ACK's lead and mask are applied to the epoch it names, and an ACK
    naming no open epoch is unusable (counted unheard). Only an ACK whose epoch field names a later
    epoch confirms it and closes the earlier ones, and its group must be a legal next value in
    that epoch (its first seq up to one past its last sent). A group alone never confirms: with
    epoch 0 sent as 0-12 and epoch 1 starting at 13, group 13 under epoch 0 says epoch 0 is
    complete, not that the receiver adopted epoch 1 (Codex); it frees no epoch slot.
    An ACK naming a later epoch retires the earlier epochs' seqs but claims none of their bytes:
    the re-cut carries those again under the new epoch, and the receiver may hold none of them.
    `newlyAcked` (the call trace's Acknowledged) lists only the named epoch's cumulative prefix
    and mask; an ACK still naming the old epoch claims what it holds there (Codex's re-cut
    finding: across a re-cut the old frames' bytes were reported acknowledged though never held).
  - **The receiver adopts a re-cut from the descriptor or a member, once per epoch.** The descriptor's window
    base is the first seq of the sender's newest epoch (not its ARQ base, which waits for an ACK),
    13 bits on the wire. Only a descriptor whose epoch differs from the receiver's adopted one is
    adopted: its base is expanded to the 16-bit seq nearest the receiver's next inside the live
    span (the receiver's next up to next + 63), and the receiver latches that epoch and its
    origin. A descriptor repeating the adopted epoch moves nothing: its bits are only compared with
    the latched origin's (a mismatch stops the owed-name answers: The callsign item), never expanded
    again, even when they lie just ahead of next (Codex: after 8190 frames of one epoch its base
    field 0 expands to 8192, two ahead, and adopted again would abandon two live seqs that an empty
    ACK then retires). A new epoch may start exactly at next (zero displacement, its preceding ACK
    lost). On adoption every seq below the base is abandoned, its held frames' bytes kept by
    offset: next moves there, nothing below is delivered, the bytes they stood for arrive under
    new seqs, placed by offset. Without the
    descriptor the receiver holds only seqs within 32 of its next; a frame beyond is lost, never
    misplaced.
    A member names the same base: its seq less `from_origin`, all 16 bits, under the same rules.
    The distance is the same on every send of the frame, so its copies stay bit-identical and join.
    Two full windows of 13 lie within its 30, so whichever frame of an epoch's first two bursts
    decodes, the epoch is adopted. Descriptors are single copies: at AWGN -1.5 dB rung 4's was lost
    in 15 of 16 bursts whose members decoded joined, and a call that had crossed there got no credit
    for them. A member that contradicts what the receiver holds is refused: it proves nothing and is
    not staged. Its distance must be the one the held epoch's first seq gives; of a later epoch, 31
    is taken only from 31 to 62 past the receiver's next, where such an epoch can have sent it. So
    an old epoch's frame, decoded late from copies held, counts for nothing. A staged frame is not
    checked again on adoption: a wrong distance there is no sender's, and its bytes are placed by
    offset. After 65,536 frames of one epoch the distances recur, against the same first seq.
  - **A member of an epoch not yet adopted is staged, never delivered** (Codex, on e8a0113b). Its
    header names its epoch; until that epoch is adopted (its descriptor, or a frame near its start), the
    frame is kept apart from the adopted epoch's window: it does not move next, set a mask bit
    or deliver a byte, and the ACK still speaks for the adopted epoch. Delivering it would move
    next past the adopted epoch's last legal value: epoch 0 sent as 0-12, its ACK lost, epoch 1
    re-cut from 13 with its descriptor lost and member 13 decoded; delivered, next becomes 14,
    the epoch 0 ACK says group 14 (past 13, its last legal next), and the retry's descriptor
    (base 13) has no expansion in [14, 77], so the new epoch could never be adopted. Staged, the
    ACK stays at 13 under epoch 0 and the descriptor is adopted at 13. One unadopted epoch is
    staged at a time, at most 32 frames (a member of another unadopted epoch replaces them: the
    sender keeps only its newest). On adoption the staged frames whose seqs fall in the new
    window are placed as if just received, a byte already delivered (by offset) is not delivered
    again, and the rest are dropped. Only a frame further than 30 from its epoch's first seq is
    staged: it does not carry the base.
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
  (rx, dual listen). The sender's own walk down after unheard windows crosses to rung 3
  (Timeouts and failure). Up-crossings are on probation: two missing ACKs at the new
  waveform, the step-down rule's count, step the sender back to the rung it left. v1 went back
  after one. Where rung 4 begins to pay, a first copy fails and two joined decode, so one missing
  ACK ended every crossing just before the copy that would have carried it: at AWGN -1.5 dB calls
  that began on rung 3 crossed four times for one burst each and took 427 s for 5,000 bytes, where
  calls that began on rung 4 took 176 to 226 s.
- **Built (M5 S3).** `ArqSender::recut` (the span and epoch bounds; abandoned seqs; an ACK read
  in the epoch it names, `ArqSender::onAck`), `ArqReceiver::adopt` and `receiveIn` (adoption
  once per epoch, one staged epoch of at most 32 frames), and `SenderTurns`' capacity rule: a
  command or a step-down between rungs of different capacities re-cuts, a refused re-cut keeps
  the rung, and the mark flips only at a change touching a robust rung. A call has no type
  (M5 S6): any catalog rung may be commanded, and the sender's own walk down goes one OFDM
  rung, then across to rung 3, and on to rung 1, the floor of every call. An up-crossing
  is on probation: until a usable word answers at the new waveform, two unanswered windows step
  the sender back to the rung it left (`SenderTurns`, `crossesUp`). The engine's sender cuts each burst at its own rung's block and its descriptor
  carries the newest epoch and its first seq; the receiver adopts from each decoded descriptor,
  takes a member's block from its shape, and a decoded descriptor proves the burst's rung. The
  tests: `tests/link/test_arq_epochs.cpp` (Codex's ARQ-boundary table, across the wrap),
  `tests/link/test_walk_down.cpp` (the OFDM walk down and the epoch bound) and
  `tests/engine/test_station_ofdm_recut.cpp` (two ACKs lost end to end: the sender steps from
  8PSK to QPSK, B adopts the epoch and the file arrives exactly once).

### v1, kept and dropped

| v1 | v2 | Why |
| --- | --- | --- |
| Window 8 or 16 by rate, bursts of 6-16 frames by an airtime ceiling of 8.6-12 s | `W` slots per geometry from the nominal 19 s burst, every burst full | The ACK end follows from the geometry alone; the ceiling was a tuning |
| Frame index and count in every data header | Dropped | The descriptor gives the start; slot-independent content lets copies combine |
| Descriptor N, modulation, rate, codewords, flags | Kept as wire's short frame under the pair key | One control frame format |
| 82 pinned bits on a retry decode | Head plus structural zeros, then per-rung templates (wire.md) | Every bit the receiver knows is a code gain |
| Descriptor skip on a steady 500 Hz channel | Not proposed | 0.98 s of a 16.3 s burst; to measure once the descriptor's FER is known |
| Group-start marker (the first LTS negated) | Dropped | The descriptor heads every burst; members are placed from it |
| Holes resent first in the next burst | Kept | The same rule as the robust burst |
| Rung change re-cuts from the window base | Re-cut only the unacknowledged bytes, offsets in the header | A rung change resends nothing held |
| Up-crossing probation | Kept, two windows for v1's one | The new waveform may not carry; the second burst's copies join the first's |

## The ACK's length follows the acknowledged burst (built as identity; the table is the study's)

Approved by the user on 2026-12-15, under four conditions: (a) work starts after rx's tone-ACK
timing fix lands, and every number here is re-measured with that receiver; (b) the length is keyed
to the acknowledged burst's rung; (c) the step-down round is the binding risk, with a margin derived
from each rung's operating SNR and the short ACK's loss measured one rung below; (d) the decision is
made at goodput, over several seeds. Condition (a) is met: rx's fix is #243, on v2. Revised after
Mac's review (rx and phy owner): ONE ACK shape per rung, never a fallback shape on the same rung, and
a proportionate study. That removes the seal offsets per shape, the two-shape search, the
wrong-length and early-release classes and the union false-accept analysis below the first
version of this note.

**The starting point** (Mac's ACK study, `docs/study/bottom_rung/ACK.md` at 2bbba198, timing given:
the ACK window cut to +-256 samples around the true start, which bounds the fixed receiver).
Measured on 200 ACKs a point, seeds 56801-57000:

| ACK | Body / keyed s | E/N0 = SNR + | 10 % loss AWGN / Good | Fast-mode loss (AWGN +3, Good +5/+15, Moderate +5/+15, Poor +5/+15) |
| --- | ---: | ---: | ---: | --- |
| tone 12 + 60 (56/240), today | 1.536 / 1.579 | 36.04 dB | -11.90 / -7.07 dB | 0 at every point |
| tone 12 + 30 (56/120) | 0.896 / 0.939 | 33.74 dB | -10.45 / -3.45 dB (timing not given) | 1/200 at Good +5, else 0 |

- The short ACK carries 2.3 dB less energy. Its 10 % point is about 1.5 dB worse on AWGN and about
  3.6 dB worse on Good. At fast-mode SNRs it keeps 10-20 dB of margin.
- The short row's timing was not given; Measurements item 1 re-measures it on the production
  receiver with the timing searched (`ack_probe fer --ack short`).
- 0/200 bounds a loss rate only at 1.9 % (95 %). The rule below needs loss differences resolved to
  about a percent, so these numbers are a starting point, not evidence for the table.
- **The saving is 0.640 s of key-down a round.** A round is the burst, the ACK, and about 0.5 s of
  deaf-afters and guards. So the saving is 9.1 % of a 5 s burst's round, 5.3 % of a 10 s burst's
  and 3.0 % of a 19 s burst's. ACK.md's 5-15 % is for a 0.512 s MSK-DSSS ACK; that shape enters
  only if MSK-DSSS becomes a rung (ACK.md section 3: a coherent ACK gains on fading only with
  it). The design is a table of shapes, so it takes either without change.

**One shape per rung, and which bursts get an ACK.**
- The sender knows its own burst's rung, so it listens for exactly one length:
  `tx::ackShapeFor(band, rung)` (`ack_tx.hpp`), the `AckShape` {code, rendered samples, sync to end}. Its
  `rx::AckWindow` carries that shape's code, and `AckReceiver` times and decodes that code only. A
  reply of the other length is no ACK (rx's test), up to the chance CRC pass the noise guardrail
  measures; the seal stays as it is, with no per-shape offsets.
- The receiver keys the shape of the rung it has proved for the burst, accumulated over the whole
  received burst: the descriptor, or any member decoded at that rung (`data_receiver.cpp`, the
  proven rung; never the tentative rung, the mark, or the closing member alone).
- **No proof, no ACK, once shapes differ** (Mac's ruling). The anchor alone does not say which
  length the sender expects. While every rung shares one shape (today), that shape is keyed as
  before; once the table admits a short rung, a burst without proof is not answered. The sender's
  two unheard windows step it down, which is mostly what a down command in that ACK would have
  done. The study measures how often this happens and what it costs, per channel; a rung whose
  cost exceeds its saving keeps the full ACK.
- **The reply must fit** (Codex's two-station reproduction: the sender went 3, 3, 2, 2, 1, 1 with
  the first four lost; the receiver timed rung 1's burst from rung 3's end and keyed 1.65 s inside
  the sender's next burst). Two unheard changes restore a mark, and an up-crossing's probation
  step flips it once where the step-down through rung 3 flips it twice, so the mark cannot say
  which lower rung the sender reached. What holds: a sender climbs only on a command and every
  change of its own goes down, so without proof it is on the highest rung either mark names or
  any below: its second step from an OFDM rung goes to rung 3 at once. A burst with no proven rung
  is answered only when all of those rungs share one chirp-to-end and one ACK shape
  (`engine::unprovenAckShape`): at the floor with nothing above it named, never above it today.
  Otherwise it settles, its readings go to rate, and the sender's unheard windows step it down.
- A burst with a valid descriptor and every member failed is still answered, at its proven rung:
  those answers carry the step-down commands.
- Every path that uses the ACK's length takes the burst's shape: the window, `missed`,
  `peerFreeBound`, the answered end, Close, a held hang-up (`HeldTeardown::ack_samples`) and
  `turnSamples`.
- Every trial is logged in one stratum: no reply; unproven, not keyed; proven by the descriptor;
  proven by a member; command down, or hold; keyed inside, or outside, the sender's window.

**What a lost ACK costs** (corrected twice; Codex verified the second against link and arq).
- A lost ACK repeats its burst.
- Two unheard windows make the sender TRY to move down ONE rung (`turns.cpp:103-108`). It is not
  a bound on reaching a lower rung the receiver asked for:
  - `changeRung` fails when `ArqSender::recut` refuses (open epochs at their cap, or the sequence
    span full; `arq.cpp:65`);
  - a usable answer resets the streak;
  - a multi-rung drop the receiver commanded arrives one rung per streak, or overshoots to rung 3
    at the second.
- So the cost is the elapsed time and extra transmissions actually measured, never a fixed RTO
  and never a one-round bound.

**The admission rule: measured, not a formula.** The first version's inequality,
`p_short - p_full <= (1 - p_full) x Delta / T`, was right only for a fixed saving in every round.
With one shape per rung, a lost short ACK also costs less: the sender waits for its own rung's
shape only, so on a short rung the window's latest decision and the missed wait (`peerFreeBound`)
each shorten by 30,720 samples, and there is no full fallback. The saving is still not fixed: a
loss repeats the burst, and the step-down's timing and the next keying's erode it. Also,
`turnSamples` (`data_geometry.cpp`) takes the burst plus `max(acker_ready, the window's latest
decision)`, not burst + ACK + 0.5 s.
- The rule is therefore an outcome of paired calls, not a plug-in formula:
  - each arm's measured time to the next permitted burst;
  - each arm's delivered bytes, with failed calls and retries included.
- Nominal and conservative timing are both reported, and no saving enters the rate forecast
  before it is observed.
- The per-rung table is admitted from those measurements. It is pinned by a test, like tx's clip
  table, and has no runtime switch.
- **Both ends must hold the same table** (Codex on e222f6ce): the one-shape premise is that the
  receiver keys the length the sender listens for. So the first admitted rung is a protocol change:
  `kWireVersion` is bumped with it, and a peer at another version is refused at connect, as today
  (no shims; v2 is unreleased).
- **One length searched is not a proof that no other length passes.** A reply of the other length
  is read as noise by the window's code; it can still pass the CRC by chance, at the rate the noise
  guardrail (Measurements item 1) measures per window, never assumed from the 2^-24 bound.

**Built, by owner** (identity: every rung maps to the full ACK, so calls are byte-identical; the
short shape is defined and admitted nowhere).
- tx (Codex, `v2-codex-short-ack-tx`): `AckShape`, `ackShapeFor(rung)`, `shortAckShape()`
  (56/120 air bits, 45,056 samples rendered, 44,032 from the sync; the full one is 56/240,
  75,776 and 74,752); `renderAck` takes the shape. The admitted rungs are one table, pinned by a
  test, with no runtime switch.
- rx (Mac, `v2-rx-ack-shape-window`): `AckWindow::code`; `AckReceiver` keeps a decoder per code.
- engine and link (mine): the sender's shape from its last burst's rung; `AckJob` carries the
  receiver's shape, none when unproven under a mixed table; the held teardown and `turnSamples`.
- tools (Mac): `ack_probe --ack full|short`, through tx's shapes.
- "Every rung shares one shape" is judged today over the whole catalog: exact under the identity
  table. With the first admitted rung it narrows to the rungs this call may send (its expectation's
  shapes: the named burst, the other bursts it may step to, OFDM if agreed), never to the waveform
  of the shape rx read an unproven burst at: that is rx's guess, and a sender that stepped from
  OFDM to robust would break it.
- Tests: `tests/engine/test_ack_shape*.cpp` (Codex) pin the fixed table's lengths across rung
  changes, a lost command, a blocked recut, a usable ACK between misses, a lost multi-rung drop and
  a held teardown; the same tests run privately with a mixed table. Still to add with the first
  admitted rung: unproven under a mixed table keys nothing; an exhausted retry budget; recovery
  after a fade.

**Measurements** (proportionate: the saving's ceiling is known, 0.64 s a round, 3-9 %, and the
risk sits only where a short ACK runs thin at r and r - 1). Seeds 58001-61000 (Mac). The protocol
and the seed split go on the PR before any data.
1. Per-shape ACK loss on the fixed production receiver (`ack_probe`, cheap): the four design
   channels at each rung's r and r - 1, and the forward / return asymmetry. These admit or refuse
   each rung's short ACK; every point keeps its own guardrail.
   Beside them, false acceptance on noise per window for each shape (`ack_probe noise --ack
   short`), which must stay at the full ACK's level: the short word is 42 symbols, not 72, so the
   window's noise law, its early-decision threshold and the rate at which blocks reach the check
   all differ, and the 2^-24 bound per block does not settle the rate per window.
2. One paired `transfer_sweep` A/B, the table against full only, 16 KB, the four channels at r,
   r - 1 and the falling ramp through the step-down region (condition c), plus one asymmetric
   forward / return check. Whole seeds paired; call-weighted goodput (useful verified bits over
   elapsed, zero on failure) is the product decision.
3. Adoption (the user's margins, 2026-12-15): each channel's lower limit above -1 %, the pooled
   lower limit above 0, over several seeds, one-sided, predeclared before the pilot; a sizing
   pilot on its own seeds, then an independent final sample, never a top-up.
4. The full grid (3 sizes x 3 profiles x both directions x an SNR lattice) and the role-swap
   tooling only if the pilot shows the falling ramp alone cannot decide.

## Delivery sized to the payload (M5-M7; Mac's proposal for review by Windows and Codex)

SPEC, Delivery: the least expected time to deliver this payload, not the most throughput. Issue
#368 holds the arithmetic. This section plans every wire field at once, so that no frame has to
grow later: M5's fields in one `kWireVersion` bump, M7's in its own (Versions, below). In every
field zero means "none". The parse rule stays: unused bytes are zero.

### The budget (wire.md, Layouts)

| Frame | Used today | Spare | Proposal |
| --- | --- | --- | --- |
| Connect | 23 of 36 bytes | 13 | `payload_bytes` (2); `transfer_token` (8, M7 resume); 3 left |
| ConnectAck | 24 of 36 | 12 | `payload_bytes` (2, the answerer's own queue); M7 resume: state (1), `resume_from` (3), `prefix_crc` (4) |
| ShortConnect | 14 of 16 | 2 | `payload_bytes` (2) |
| ShortConnectAck | 14 of 16 | 2 | `payload_bytes` (2, the answerer's own queue) |
| Descriptor | 15 of 16; flags bits 1-7 | 1 byte, 7 bits | none: kept spare |
| TurnOver | 9 of 16 (no fields today) | 7 | turn (2), attempt (1), rung (1), deaf-after (1, 10 ms ticks), Grant or Empty (1); 1 left (M7) |
| Tone ACK | 32 of 32 bits | none | the frame mask's bit 0, false by definition, names the next anchor's chirp length (v3, wire.md Chirp length requests) |
| Stream header | 8 bytes: length, CRC-32C | length bits 24-31 (`kStreamLimit` is 2^24) | the item flags and kind |

None of this costs air. Every field rides in spare bytes of frames whose code length is unchanged.

**Versions (the user, 2026-12-18: v2 is in development).** Every wire change bumps `kWireVersion`,
and stations of different versions decode none of each other's frames (it enters the pair key).
There is no cross-version support and no capability bit. M7 adds its fields in its own bump. The
table plans where they go, so that no frame grows, but nothing in M5 parses or sends them. Item
kinds past 2 are refused until a version defines them.

The distinction between predictable bits and the ones the station uses matters for M5.
- The first Connect and ShortConnect have predictable kind and destination. The
  station leaves their bits free. Neither request's `payload_bytes` is predictable.
- For the expected ShortConnectAck, the caller pins the header and two padding
  bytes on the negotiated code. See engine.md for when this applies. The long
  answer helper `knownConnectAck` still has no production caller.
- When M7 fills the answers' fields, the caller pins them only where it knows them: the long
  answer's ten variable bytes cost up to 80 known bits (248 to 168), the short answer's two bytes
  16 (88 to 72; Codex). Measured then, with the connect probe, on the decoder's actual masks, not
  the template counts.

### The stream: items (M5)

A transfer's stream is a sequence of items: messages, files, and the caller's callsign. Each item
is its header, then its content:
- bytes 0-3: the content length in bits 0-23; bit 31, compressed; bit 30, "more": this content
  continues in the next item (the next chunk of the same message or file); bits 24-27, the item
  kind; bits 28-29 zero;
- bytes 4-7: CRC-32C of the content as sent;
- bytes 8-11, only when compressed: the original length.

Kinds:
- 0: content: a message, unless a metadata item before it says otherwise;
- 1: callsign, the sender's 10 packed bytes (wire.md, Callsign). It is never compressed, so it is
  always 18 B; a parser refuses kind 1 with bit 31 set;
- 2: metadata for the content item that follows (below). It is in the M5 bump so that the app's
  Send (M8) needs no wire change;
- 3-15: reserved, refused.

Rules:
- **Compression.** Each content item is deflated (miniz), with a published preset dictionary if the
  sample-corpus measurement keeps one, and sent raw unless `compressed + 4 < raw`. The receiver checks the CRC, then inflates into exactly
  the original length; anything else fails the transfer. Before any allocation, the original length
  is bounded by a fixed ratio times the content length and by a hard cap.
- **Metadata (kind 2).** One record describes the next logical content, including every chunk
  through its terminator. It never applies to the following message or file.
  - Its content: a type byte (0 message, 1 file, 2 opaque bytes; any other value is refused), a
    name-length byte, then the name, at most 255 bytes of UTF-8. A file needs a name; a message or
    opaque bytes may have none.
  - The name is checked as UTF-8 and must hold no path separator (`/`, `\`), no control character
    (U+0000-U+001F, U+007F), and must not be `.` or `..`. The app writes files from it, so a name
    that fails is the item's failure, not something to sanitize.
  - It is never compressed: it is tiny, and it is parsed before its item. A parser refuses kind 2
    with bit 31 set.
  - The item after it must be content (kind 0). Two metadata items in a row, a metadata item
    before a callsign item, or one at the stream's end fails the stream. A content item sent in
    chunks has one metadata item, before its first chunk.
  - Judge metadata with the first content record. Reject either failure with Close. Bind the
    type and name across chunks, turns and retries. Only the start of a new content without
    metadata defaults to a message. Queue the metadata and its content as a unit.
  - Its 8-byte header, type and name length cost 10 bytes plus the name. A 20-byte name adds 30.
- **Batching.** The items queued for one peer when the call opens share one stream, so one setup
  serves them all.
  - For a finite batch, `encodeItem` prepares each logical item before the dial. `ContentQueue`
    uses the same FIFO walk to plan its encoded size and to take that prefix. The accepted dial
    gets the exclusive end of each logical item. Session adds the caller item only on a short
    connection and the sender shifts the ends by that prefix once.
  - Bound the sum of original content bytes in a batch at `kStreamLimit` as well. A single
    missing header can otherwise release many large compressed items in one reply turn. Defer
    the first item exceeding either budget and everything behind it to the next call. The
    receiver checks the running original-byte sum before allocation, even across bursts.
  - `FileAssembler` interprets the contiguous prefix once, in offset order. It keeps encoded
    bytes for overlapping retries. It stages each completed item through the end of its burst.
    A failure discards that group. A previously released group is never repeated or revoked.
    An exact count must end on a content boundary. A saturated count permits more records after
    the first such boundary at or beyond 65,535. A frame held behind a gap or staged for a
    new epoch can already prove that the batch continues. Remember the largest end it proves.
    The batch stays open until the parser reaches at least that offset on an item boundary.
    Only ARQ release supplies bytes to the parser. Earlier items keep their receipts.
    A single finite item without an announcement gets its end from its own header. A turn after
    the call's first announces nothing and may carry any number of items: its stream is complete
    at the end of each, until a frame proves that it goes on.
- **The stream's size (Codex P2-b).** The sender plans the exact encoded stream, every header and
  the callsign item included, before it accepts a batch: it never exceeds `kStreamLimit` (2^24, the
  frames' offset reach), so no offset wraps. Items join in queue order while they fit; the first
  that does not waits for the next stream, and the items behind it wait with it (no reordering). An
  item too large to fit even alone, with its headers and the callsign, is refused when it is
  queued, never cut. `payload_bytes` saturates at 65,535 and plays no part in this limit.
  - A payload that fits the long call alone but not with the short call's 18-byte callsign item
    goes long; the call type is chosen before the call, on what is known then, never on a reading
    taken during setup.
  - Live chunks reserve the 8-byte terminator before a chunk is accepted. The preceding chunk's
    continuation bit distinguishes a terminator from a real empty item.
  - A compressed item past the receiver's expansion cap goes raw, or is refused before it is
    queued.
- **Acceptance and receipts (Codex P1-b).** An item is accepted when its bytes are complete and
  every earlier item's are too (its header parsed, so its boundary is known), its CRC passes, and
  a compressed item inflates to exactly its original length. The receiver judges every item the
  burst completes before it keys that burst's answer:
  - all accepted: the answer is an Ack, as today;
  - any failed: the answer is a Close. The transfer fails at both ends: `FileCorrupt` at the
    receiver; at the sender every Close is a terminal failure, never `FileSent`, as
    `station_send.cpp` already ends it. The sender does not guess the cause from what is still
    owed (Codex: a failed early item leaves bytes owed, and an operator's hang-up between the last
    member and its Ack closes a complete mask). If the app must tell a refusal from a hang-up,
    the Close carries a reason: frame mask bit 0, which no ordinary mask sets, used only in a
    Close. A Close's mask is never applied as progress.
  The receiver keeps its verdict for the transfer, across re-cuts, retries and late frames: a
  resend of that burst (its answer lost) gets the same Close, never an Ack. A burst that completes
  a valid item X and an invalid Y delivers neither: the batch's deliveries are deferred until
  every item it completes is judged. A sender's timeout is unknown delivery, not proof of none;
  the lost final Ack and the lost Close are tested apart. The worst aggregate judging time (one
  missing frame releasing many items) is measured against the answer envelope, not one item's.
  Frames are acknowledged as they arrive, as today; only an item's completion is judged, so a long
  item never holds the window.
- **The receipt** follows the bytes the receiver has passed to its assembler. An item is
  received when those intervals cover `[0, its end)`, header included, and the receiver answers
  with an ACK. No receipt field is needed.
  - A set mask bit proves the receiver holds a piece. A gap in sequence numbers can keep it
    out of the assembler even when a previous epoch supplied every byte in the gap. For example,
    an earlier ACK covers [0,152). After a re-cut the receiver holds [150,180) behind two
    missing copies of earlier bytes. It still has to release the last piece and judge the item.
  - `ArqSender::newlyReleased` follows the receiver's cumulative point. When the peer adopts
    a new epoch, include previously acknowledged pieces the old window held. Skip every hole
    that adoption retired without a claim. `newlyAcked` still records the original ACK for the
    air audit, including selective claims as soon as the sender learns of them.
  - `link::ReceiptTracker` takes the logical items' exclusive ends in the encoded stream. They
    increase strictly from above zero up to the stream limit. An empty file still has its header.
    An empty list tracks only the prefix. Keep one tracker per transfer across all its epochs.
  - After a usable ACK, give `acknowledge` the sender's `newlyReleased()`, including releases
    on an ACK commanding the sender's own rung. A miss or a Close supplies no releases. The
    tracker merges overlapping and adjacent runs above the prefix. Filling a hole can advance
    the prefix through several runs and return several item ends, each once and in order.
    A late claim from an older open epoch can overlap a re-cut. Both claims count the same
    bytes once.
  - The single-file receiver checks the CRC as soon as the last missing bytes arrive. On
    failure it answers the completing burst and its retries with Close. This includes a file
    completed partway through a burst. The sender ignores the mask on Close and reports
    `PeerClosed`. A valid file keeps its ordinary ACK when the sender retries.
  - Judging inflates an item inside the answer's deadline. Inflate runs at hundreds of MB/s, and an
    item's original length is capped before any allocation, so the bound is measured against the
    answer envelope with the cap fixed (engine, Windows).
- **The callsign item** opens a short call's stream, replacing the long Ident ahead of DATA. That
  Ident cost 7.37 s; the callsign costs 18 bytes of the first frame.
  - Its rules are the Ident's (session.md, Identification), bound to the call (Codex): the current
    call's stream bytes `[0, 18)` must parse as a raw kind-1 item of length 10 with its CRC, a
    canonical packed callsign that hashes to `from` (and equals the full name, if already known).
    Until they do, the callee keeps DATA provisional: no receipt, no resume entry, no delivery,
    no `PeerIdentified`. It still answers, so the name comes again on the next burst and not
    after a timeout: an Ack to a proven burst (its descriptor or a member decoded), and only while
    nothing arrived in order since the epoch's origin (`ArqReceiver::atOrigin`), so the word owns
    to the hole at offset zero and can claim only later frames. Any other burst gets silence. The
    descriptor carries the pair's key and not the call's: one of an earlier call draws an Ack
    under this call's key, which the earlier call's sender refuses. Such a descriptor could also
    set the epoch's origin; a repeat of the epoch that names another base silences the callee
    until the next epoch. One that is never contradicted is not detected: the design assumes that
    no other exchange of the pair is on the air in this call's DATA turns. The callee sets no
    bound of its own on a name that never arrives. It cannot see which answers were heard, so its
    count could cut off a sender still making progress; the sender's limits (No progress, above)
    and link lost end the call. A conflicting prefix fails the call; a late public Ident does not
    release an absent or malformed one. The short call's initial Ident and its re-keyed retry are retired for this
    mode.
  - Stream offset 0 is the oldest due, so it leads every burst until acknowledged; a re-cut gives
    it another seq, so the rule is on the offset, never on seq 0. It is a first-DATA rule: once
    acknowledged, later bursts and retries go without it. A lost prefix is resent like any frame;
    the transfer fails only by link's progress rules.
  - It identifies; it does not authenticate. The hash and the frame checks address and detect
    errors; a displayed callsign is the peer's claim.
  - It is the station's on-air identification ahead of DATA (the user's decision, 2026-12-18, as
    US 97.119(b)(3) allows identifying in the data emission). Anyone with the spec reads it: DATA's
    whitening is keyed by plain head bytes, and only the CRC needs the call's key. The public
    spread Ident stays for a station that only keys ACKs, and for closing.
- **Content boundaries.** Only kind 0 may set bit 30 ("more"). A finite message or file clears it.
  A live sender sets it on each independently compressed chunk. The next record must then be
  kind 0. An empty, raw kind-0 record with the bit clear after a set bit terminates that content.
  Reject a nonempty or compressed terminator. An empty finite item outside a continuation is a
  real payload. Reassemble these records by offset before interpreting any flags.
  - A host may finish a message and leave its connection open. A typed "K?" can be a complete
    message. Publish a message or file only after all its records pass acceptance.
  - An opaque byte stream (`payload_bytes` unknown) exposes each accepted contiguous chunk to the
    host once, before yielding. Keep a delivered-byte cursor across duplicate frames and turns.
    Signal end at the terminator and report interruption explicitly. An earlier chunk already
    read by the host cannot be rolled back. A live stream has no cross-call resume.
  - A delivery receipt confirms receiver acceptance, independent of application reads. Track
    chunk progress separately from the final receipt for the logical content. Keep the expansion
    limit across turns. An empty queue and a turn yield produce no user bytes.

**Read in part.** A listener misses frames and cannot ask again (monitor.md), so `ItemSearch` gives
each item whose bytes are whole, wherever it lies. At a known boundary (the stream's start, an
item's end) the header there is believed, and one still incomplete ends the search, so nothing
inside a file is taken for an item. Behind a hole every byte is tried as a header until its length
fits what is held and the content's CRC-32C passes; an empty item is taken only at a boundary, since
eight zero bytes are one. A file that itself holds a recorded stream can so give an inner item when
it is entered behind a hole. Each byte is tried once: a head whose record is not whole waits for the
frame that reaches its end. Its check costs under 130 bytes read however long its record claims to be
(`StretchCrc`): others decide what is on the air, and heads that all end together would otherwise
cost the square of their bytes. A record whose checksum is right and whose content does not open
gives nothing, nor does what lies inside it. An item whose preceding record was not read is given at once, marked
undescribed: holding a message back until its call ends would cost a listener more than a missing
name. If its metadata comes later, as a repeat, the name and type are given then. `FileAssembler` and `ItemSearch` share one parser (`item_record.hpp`).

### The first rung (M5)

The callee reads the caller's `payload_bytes`, the compressed stream with its headers.
- **The reference** is `connectPick`'s own rung, priced for every burst of the stream.
- **The candidates** are offered rungs that carry the stream in one burst. On either call length,
  session takes the estimated member loss `p = 1 - rate::connectOdds` at that rung from the
  request's chirp SNR. The estimate below charges at most one retry per burst. A challenger must
  therefore at least have one member's success as likely as loss. Otherwise an independently
  retried member alone expects more than one retry, `p / (1 - p) > 1`. This is a provisional
  limit of the model. It gives no guarantee of success for a burst with several members. The
  reference remains available on any reading, and keeps an exact tie.
- **The short and long calls share a pick.** Both offer the catalog and the caller's configured
  rung. The answerer applies `connectRung` to the request's chirp SNR and offered mask. It
  refuses an empty offer. The caller's offered forced rung takes precedence over the answerer's
  setting and the automatic estimate. Apply the size comparison only to an automatic pick.
- Session compares expected times, including the reference. A robust-only offer keeps the
  reference for a 1,024-byte stream. Each robust frame carries 50 stream bytes (60 less 4 for
  the CRC and 6 for the DATA header), so the windows of 1, 3 and 6 carry at most 300 bytes.
  An unknown count (0) leaves only the reference. A saturated count (65,535) already exceeds
  every single burst in the catalog.

`link::deliveryCost` prices one rung in samples. For `m = ceil(bytes / capacity)` frames and
the call's window W at that rung, including any measurement cap, there are
`f = floor((m - 1) / W)` full turns before the last burst. The last burst owes
`d = m - f × W` frames, a full W for an exact multiple.

The caller chooses the last burst's n slots with `tailSlots` and its own fresh
`MemberLoss{}.chain(W)` prior. This is exact for a first burst and an estimate for a later
tail, where the caller will have learned from ACKs. The callee prices those n slots at its
estimate p. With three frames, W 13 and floor 5, the sender can choose five slots when a
choice at p = 0.25 would have bought six.

Let `P(d, n) = tailLoss(d, n, {p, p})` for independent member losses. A retry costs R as in
The tail, with its floor bounded by W. The full turn T includes the wait to start another
burst. Delivery ends at the final burst, so the estimate charges that wait only between bursts.

`f × (T + P(W, W) × R(W)) + burst(n) + P(d, n) × R(d)`, R(d) at the floor for d frames due.

The one certain resend is an approximation: at rung 4 a 40-byte message at 0 dB took one to 1.3 more
bursts (forced rung, 40 seeds a channel). Multiplying each retry by the sends connectPick counts for
a lost frame, its copies joined, was measured and not taken (#368, 4,032 calls): 40 bytes at -3 to 3
dB -0.10 s a call (standard error 0.15), 200 bytes at -1 to 8 dB +0.59 s (0.14), AWGN at -1 and 0 dB
3.4 s slower. It counts copies, and a lone frame's burst carries two.

With each frame sent once, every member must survive and `P(W, W) = 1 - (1 - p)^W`.
The loss calculation follows that single path without allocating a table of received subsets.

### Turn hand-over (M7): both stations send within one call

Exactly one station holds the turn: it alone may start a transmission. The other only answers. The
caller holds the first. A call its caller did not ask to keep open ends as before, with the
Disconnect behind its last receipt, and pays nothing for any of this.

**A turn is a transfer of its own.** When it passes, both ends publish a new data setup with the
roles swapped, and what belonged to the last turn (sender, receiver, windows, expectation) goes as
it goes when a call is renewed. A sender never becomes a receiver; ARQ and the rate controller know
nothing of turns. Each turn has a number, two bytes, counted up through the call and mixed into its
DATA and ACK keys beside the call's seq: a late frame or tone ACK of an earlier turn fails like
noise. A call whose numbers run out closes.

**One frame, TurnOver**, carries the turn, the attempt, the rung its sender wants the peer's next
first burst at, its deaf-after, and which of two things it says:

- **Grant:** the peer has turn `turn`, for one bounded span.
- **Empty:** the answer to a grant by a station with nothing to send. It echoes turn and attempt,
  gives nothing, and leaves its sender receiving.

**The states.** k is the last turn number used.

| State | May key | Leaves it on |
| --- | --- | --- |
| Sending k | DATA, its Ident | every byte acknowledged: kept open, to Granting k + 1; else the Disconnect |
| Receiving k | the answer to a burst heard: ACK, Close, Ident | a Grant of k + 1, to Granted; link loss |
| Granting k | nothing until the span is over, then the Grant again, one attempt higher | a burst of k read, or its answer due, to Receiving k; Empty of k at this attempt, to Holding k; the last attempt's span over: the Disconnect |
| Granted k | its first burst and one retry inside the span, or one Empty | a usable ACK of k, to Sending k; Empty keyed, to Waiting k; the span over, to Silent k |
| Silent k | nothing | a Grant of k at a higher attempt, to Granted; link loss, which ends the call unkeyed |
| Holding k (the peer said Empty) | DATA of k + 1, a Grant of k + 1, its Ident, the Disconnect | data queued, to Sending k + 1; the poll due, to Granting k + 1; idle too long: the Disconnect |
| Waiting k | the Ident an Ident heard asks for; a hang-up's Disconnect between two polls | DATA of k + 1, to Receiving; a Grant of k + 1, or of k at a higher attempt, to Granted; link loss |

A Disconnect heard ends the call from every state.

**What keeps two stations from keying at once:**

- **Taking the Grant gives the turn away.** From the moment its key-down is handed to the
  transmitter the granter sends no DATA of its own, whether or not its report says the frame left
  whole. Its receiver for turn k is armed at that same moment, before the fastest answer.
- **The span** is S = dA + G + L + D1 + Q1 + J + D2 + Q2 from the Grant's end on the air, with Q_i =
  dB + 2G + L + 2P + a_i + dA + G. G is the guard, L the answer lateness, P the one-way path, D_i
  attempt i's longest anchored burst, a_i the longest answer, d the deaf-afters, and J the longest
  from that bound to the retry's start. Both ends compute it from the rung and the deaf-afters. The
  grantee counts it on its own clock from the Grant's measured end. A key-down whose last reply
  opportunity does not fit is dropped before PTT or VOX, queued work included.
- **The granter waits all of it**, plus both paths, the clocks' worst ratio, the end's error, the
  peer's deaf-after and the guard, and has every pending decision drained, before it grants again.
  It listens first; safety does not rest on that.
- **The last attempt is fenced like every other.** Only the peer's word ends a grant early: not a
  hang-up, an idle or a link-lost timer, nor a redial. A granter that hangs up listens on. An Empty
  of that attempt gives the turn back, and the Disconnect goes. A burst makes it a receiver, which
  answers with Close. The peer's Disconnect ends the grant too. With none of them the Disconnect
  goes when the same bound has passed.
- **A burst read ends the grants of its turn**, or an answer due to one it could not read: the
  granter is the receiver from then on, whatever becomes of that answer and even if it claims no
  byte.
- **Whoever does not hold the turn starts nothing**, link loss included: from the first Grant on it
  ends such a call without a Disconnect. An Ident it still owes goes on a quiet channel, once the
  holder's longest silence between two bursts has passed as well.
- **Two ends that both lost the call** (both answers to a first burst lost) may both owe an Ident.
  The grantee, Silent, counts its link-lost time from the Grant, the last it heard. The granter,
  Receiving, counts from its last evidence or the end of its last Grant, the later: it can have
  answered a burst it never read, which is no evidence. It adds the longest Ident at its latest
  start, both paths, the deaf-after, the guard and the clocks' stretch over the wait, so its place
  starts after the other's has ended. A place the channel's noise or a stall used up is not taken
  late: the Ident stays owed to the next transmission. A redial waits as long as the Ident would,
  and past the answer the peer, still in the call, may give to it.
- **Only a usable ACK of this turn lifts the bound.** A stale one, a duplicate Grant, or carrier
  sense never does.

**A repeated Grant means that nothing of the turn was read.** Once the granter has read a burst of
turn k it grants k no more, whatever becomes of its answer. So each attempt starts the transfer
afresh at both ends, the same frozen bytes from their first, at the rung that attempt names: one
more robust than the last, down to the most robust. Nothing can be delivered twice, and no window,
epoch or receipt has to outlive an attempt.

**The rung a Grant or an Empty names** is `connectPick` on its sender's latest reading of the peer's
chirp. A station that has heard only tone ACKs since then uses the last chirp's. Never zero, always
one the band carries. The first burst goes behind the Full chirp, and both ends size its window as
for a stream of unknown length, so new input never changes the shape one end looks for.

**Losses.**

- *The last ACK of a turn:* the sender does not know it is done, holds the turn and sends again; the
  receiver answers, delivers nothing twice, and stays so until it reads a Grant.
- *The Grant:* one span, then the next attempt.
- *An Empty:* the same; its sender may answer the next attempt with data. A station that keyed one
  listens for DATA of k + 1, at the rung it named, from the moment the Empty is handed over, and for
  a higher attempt of k beside it.
- *Every first burst of k + 1 after an Empty:* only the holder tries again, within a sender's usual
  bounds, and reports those items unconfirmed.
- *Both ACKs of a first burst and its retry:* the items may have arrived. The grantee reports them
  unconfirmed, once, and never queues them again by itself. It is Silent, the granter believes
  itself Receiving, and the call ends on the link-lost timers. A second grant here could meet a
  sender that did hear an ACK.

**What a turn sends.** A finite batch: the items queued for the peer when the turn starts, taken
once its callsign is proven, never by its address alone. A call kept open
is always made with the full Connect: its two frames prove both callsigns, which each side needs to
pick its queue and to deliver. Later input waits for the next turn. A grantee may use the answer
envelope to let its host reply before it says Empty.

**Idle.** The holder polls with a Grant at growing intervals, which a transfer resets, and closes
after ten minutes with no content sent either way. How soon it polls sets the other station's wait
against the air spent; to be measured, with the longest gap, a lost exchange included, inside the
link-lost time. The other station has no way to ask for the turn: two stations that may both start
can meet, and neither hears the other. Its Ident, when due, goes while it holds the turn and never
inside a grant's span: ahead of a burst, or of a Grant whose attempts and the poll behind it could
outlast the ten minutes, since a turn of short messages has no second burst to go ahead of. It
asks for the peer's as in a transfer: who asks follows the turn, not who called.

**Hanging up.** The holder keys its Disconnect. A receiver ends the transfer as it does today. A
station Granted answers with the Disconnect. One Silent keys nothing until its next Grant, or link
loss; nor does one that has sent in its grant, except that its last burst's usable ACK makes it the
holder. A redial waits behind that Disconnect.

One Waiting need not wait for a poll up to a minute away. Between two polls the holder listens, and
the other station knows how soon the next can come. So the Disconnect goes early (`closeEarly`), the
one frame a station keys without the turn, when all of this holds:

- Whatever the holder may send at once behind the Empty would have shown its chirp by now.
- The Disconnect, the Ident on the same key-down and the latest start of an answer all come before
  the poll. Else the station waits for that Grant.
- Nor does the key-down meet the grant's next attempt, which a holder that missed the Empty makes at
  the end of the span, once a reply's chirp would have shown.
- Nothing is heard, by the sensor where the station listens first.

*When the poll comes* is counted in turns, never in time since the last content: each end starts
such a clock at another frame, and a repeated ConnectAck or a long burst moves one and not the other
(by 27 s between slow stations). n turns after the last that carried content, or after the call came up, the holder
waits w(n) = 2 (w(n - 1) + F) from the Empty, at most 60 s, F being a Grant's length: 8.6, 26 and
60 s wide. A turn's number is on every Grant and Empty, and a frame sent again keeps it, so both
ends hold the same n (`TurnKeeper::idleTurns`). The holder counts from when it has read the Empty,
which only makes it later. The poll's time is also the only one at which it names itself or closes
an idle call.

*What the holder does meanwhile.* Only its operator can make it key between two polls, with new
items. It keeps off a frame it is receiving and off the next chirp behind that one
(`IdleListening`), no longer than the closing key-down, so false chirps cannot keep the turn. Items
queued before the Disconnect's chirp has shown (2.1 s wide, 4.1 s at 500 Hz) still meet it: nothing
acknowledged is lost by that, and the burst's retry gets a Close.

*What confirms it* is the holder's Ident, started inside the reply window behind that key-down. One
at any other time is the holder naming itself inside a call it still believes in. Without that
answer a second Disconnect stays held, and a redial behind it, as the answer to a Grant, until the
poll's three attempts are over. So a lost Disconnect ends the call at the next poll; if that Grant
is lost as well, at the next attempt, a span later.

*Measured* (hang-ups every 9 s over the first two polls, each frame of the opening and of the turn
exchange lost once). No two key-downs met, wide or at 500 Hz: fast stations, with a redial queued
and without, slow ones (500 ms recovery, 200 ms card buffers each way), 500 ms VOX, listening first. How long the other station stayed in the call, mean and longest:

| Lost | Wide | 500 Hz | Slow, wide | Slow, 500 Hz |
|---|---|---|---|---|
| nothing | 11.8 / 31.0 s | 15.4 / 35.4 s | 11.9 / 32.0 s | 16.2 / 36.4 s |
| ConnectAck | 11.3 / 30.3 s | 14.9 / 34.7 s | 12.1 / 31.3 s | 15.7 / 35.6 s |
| Grant | 30.9 / 54.7 s | 39.3 / 63.8 s | 34.5 / 58.5 s | 43.2 / 67.6 s |
| Empty | 12.0 / 40.5 s | 16.3 / 39.7 s | 14.0 / 44.0 s | 16.4 / 42.0 s |
| Disconnect | 91.8 / 179.8 s | 120.7 / 209.6 s | 96.7 / 189.8 s | 111.5 / 210.5 s |
| Ident | 12.9 / 35.8 s | 16.8 / 40.2 s | 11.2 / 27.8 s | 17.6 / 41.2 s |

With a redial queued the lost Disconnect costs up to 194 s wide and 214 s at 500 Hz. The longest are
hang-ups too close to a poll to go early: the Disconnect answers the Grant, that answer is lost, and
nothing is held for the attempts behind it. The other station then ends the call itself after its
third attempt.

**Not carried.** A callee cannot ask for a turn on a call its caller did not keep open: it calls
back.

### Resume (M7)

Codex's review of the first form (a whole-stream CRC as the id) found that it cannot be computed
from an interrupted prefix, is no second check when compared twice, aliases a repeated identical
message, and shifts every offset when a redial drops the callsign item. Resume separates three
things: the transfer's identity, the held prefix's agreement, and the content's check.

- **Which transfers.** Only the caller's initial stream on a long call, with its size known, can
  resume. Choose the long call before setup whenever the application requests resume. Its Connect
  identifies, so the stream has no callsign item. Later turns have no token. A short-call
  transfer starts again on redial. The remote rate estimate arrives too late to select a call type.
- **Identity: a token.** A nonzero 64-bit `transfer_token`, drawn at random when the transfer is
  queued, rides every Connect of that transfer; 0 means "not resumable". It is independent of the
  content, so two sends of one message are two transfers. Its scope is the pair of callsigns. The
  sender never reuses a token: a restart draws a fresh one. 64 bits, not 32 (Codex): with N live
  tokens per peer, the collision odds are about 1 - exp(-N(N-1)/2^(b+1)). At 32 bits that is
  0.0116 % at 1,000 and 1.16 % at 10,000; at 64 bits, about 2.7e-12 at 10,000. The Connect's 13
  spare bytes hold it with `payload_bytes`, and 3 are left.
- **A frozen stream.** The sender serializes the stream once (items, compression, headers) and keeps
  those bytes until the transfer is delivered or abandoned. Every call of the transfer sends the
  same bytes at the same offsets. A frozen stream identifies by a grant (Periodic identification),
  never by a callsign item in the middle of it.
- **What the callee keeps.** The contiguous prefix it verified from byte 0 and nothing above its
  first hole: a suffix kept past a hole could be stale. Its retention is an operator-set size and
  age per peer. The cache is reset once per new call of a token, never because offset 0 repeats
  inside a call.
- **The answer.** A callee holding that token from that peer answers in the ConnectAck:
  - **none** (0): it holds nothing from byte 0 (a hole at 0 included);
  - **partial** (1), iff 0 < `resume_from` < the stream's exact length: `resume_from` is the first
    byte it lacks (24 bits; 0xffffff is valid when the length is 2^24), and `prefix_crc` is the
    CRC-32C of its bytes below it;
  - **complete** (2): it delivered the transfer. `prefix_crc` is then the CRC of the whole frozen
    stream, and the offset slot carries the exact length less one. Without that check an unrelated
    cached COMPLETE under the same callsigns and token would "succeed" with no content check
    (Codex, P1). Zero is a valid CRC.
- **Agreement: the prefix check.** The sender resumes at `resume_from` only when it lies inside its
  frozen stream and `prefix_crc` equals the CRC of its own bytes below it. It reports a complete
  as sent, without keying data, only when the length and the whole-stream CRC both match. That
  outcome is separate from a resume. This check is independent of the token, so a stale cache or a
  token collision fails it. On any mismatch the sender restarts from 0 under a fresh token.
- **Resuming.** A resumed sender starts its seqs over at 0 at the absolute offset, and seeds its
  coverage with the agreed prefix. Every DATA frame carries its stream offset (wire.md, Data
  frame). The receiver reassembles a header or a deflate stream split at the offset from the
  prefix it kept. Holes past `resume_from` are sent again: a mask is not worth its bytes.
- **Content.** The per-item CRCs check the content when each item completes, as in any transfer.
- **Duplicates.** The receiver keeps a per-item delivery record across the calls of a token, so a
  resumed transfer never delivers an item twice. The boundary has no persistent id: when a final
  Ack is lost and the sender restarts, e.g. a short call redialled long, an item already
  delivered can be delivered again. The app is told it may see a duplicate there.
- Tests (Codex):
  - holes at 0, mid-header, mid-compressed-item and the stream's last byte;
  - a hole followed by a stale suffix;
  - a stale cache and a token collision;
  - a cached COMPLETE of another transfer (the same token, another content);
  - a duplicate completion;
  - a short call redialled long;
  - a length of exactly 2^24.

### Periodic identification (M7)

Each station identifies at least every ten minutes of its own transmissions in a contact.
- **The DATA's sender** keys a public Ident ahead of a burst, in its own turn, after the peer's
  recovery and guard: never into the stream, never while a burst awaits its answer. The answer
  before it named the next burst's chirp and anchor for its own reply window, which has passed:
  that burst goes behind the Full chirp.
- **The callee** keys only ACKs, so it cannot name itself on its own clock without landing in the
  sender's retry. The sender's Ident asks for it: the callee keys its own once, in the reply
  window. The sender goes on once that Ident's sender hears again, or, unheard, at
  `afterLatestAnswer(replyWindow(end, dA), Ident, dB)`.
- No grant frame, no wire change, and one mechanism on every rung. A TurnOver with `grant`
  Identify, the earlier proposal, would add a frame to say what the Ident itself says.
  When it is due and what a lost one costs: session.md, Inside a long contact.

### Expected time and giving up (M8)

- After the call's pick, the engine gives the expected delivery time: setup plus each burst plus
  P(failed round) x R. The app shows it before and during the send, and warns on a large file at
  a low SNR.
- Giving up stays link's progress rules (Timeouts and failure), which already scale with what is
  left. The operator's cancel is `FileCancel`.

### Acceptance checks for the build (Codex's list)

- With both hosts open, send a question and require a reply generated by a host read before
  either socket closes. Repeat with a lost ACK. Pass opaque chunks once and in order. Queue
  a named file, a plain message and a real empty file. Split within metadata and force a recut.
- Poll from an empty queue, then lose an Empty. Queue a reply at the non-holder just
  before and after identification. Check exclusive keying and bounded time to a DATA grant.
  Send DATA immediately after an Empty and require an ACK. Put identification between live
  chunks and inside a frozen transfer. Lose the Ident and check unchanged offsets and receipts.
  Delay an ACK report past a yield and reuse its group and epoch. Require no new byte claim.

- The turn:
  - drop only the last forward Ack, then separately the TurnOver, the return head and the return
    Ident;
  - lose the first reverse ACK, then both: no third burst, no regrant once an ACK was handed over;
  - an ACK at the last legal sample whose decode comes late; a renderer that stalls past the span;
  - turn 255 to 256, a duplicate attempt, and a call whose turn numbers run out;
  - repeat on a robust-only call, and with an Ident due;
  - check the keyed intervals, deaf-afters included, for overlap; recovery within the retry budget;
    and exactly-once delivery each way.
- Acceptance:
  - an item whose CRC passes but which inflates short or long;
  - a lost first item header with later bytes held;
  - the Close answering a failed item lost, then the resend;
  - an Ack lost after a successful acceptance.
  Each must show no false success and no duplicate delivery.
- The pick: unknown size; 1,024 B on a robust-only channel; a clean OFDM case; a restricted
  waveform mask; each compared with the original pick on time to delivery and failures.
- The stream's size: an exact fit; one byte over; the largest raw file plus the callsign item;
  two valid items that overflow together. No wrapped offset, no truncation, no duplicate after a
  deferral.

### To decide

1. Windows and Codex: this budget and the M5/M7 split. Is any field better elsewhere?
2. The receipt's granularity for the app: per item (this proposal) or per stream.
3. Resume: Codex's review of the redrawn form is folded in (the 64-bit token, a COMPLETE checked
   by its length and the whole stream's CRC, the kept prefix, resets, duplicates). Open to its next
   review.

Decided: the callsign item is the caller's identification ahead of DATA, so the short call's
saving reaches the data (the user, 2026-12-18).
