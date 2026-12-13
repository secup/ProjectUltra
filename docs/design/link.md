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

v2 keeps the window rule, the cumulative ACK, the epoch and the rung command, and changes three
things, each from what the receiver and the sender know on the air:

1. **The ACK answers every burst whose chirp was found.** rx reads every slot of the window and
   marks the last (`RxEvent::last`, `endBurst`), lost or not, so the receiver replies after the
   burst's last slot. A lost last frame no longer costs a timeout.
2. **The sender knows when an ACK is missing.** The reply's start lies in a window fixed by the
   burst's end (below), so the sender decides "no ACK" at that window's decision, not at a
   timeout sized with margins. The retry keys at the next opportunity.
3. **Holes go first in the next burst.** The ACK's mask names every lost member; the next burst
   carries them, then new frames up to the window. v1 waited out each hole's timer (18-45 s) with
   the slot held.

## The burst

- **Window** `W`: the largest N in 1..3 with `tx::burstSamples(modulation, air_bits, N)` (one
  chirp, N members each with its own reference, the tail: tx's single length function) at most
  19 s (912,000 samples). The 19 s is v1's continuous key-down bound, kept as the PA duty limit
  until measured. A rung change recomputes it at the next burst.
- **Contents:** the oldest unacknowledged frames first (holes, then frames whose ACK was missed),
  then new frames, at most `W`, all frames in flight within `W` seqs of the oldest (the receiver
  can place each by its seq). One `TxJob{burst = true}`, every frame `wire::packData` then
  `sealInfoBlock` under `dataKey(pairKey(me, peer), the call's seq)`, then fec-encoded for the rung.
- **Header:** seq (16 bits, from 0 each call), index and count in this burst, `last_of_turn`
  when nothing more is queued after it, the move epoch, `epoch_rebase` on a frame whose seq is the
  sender's window base after an epoch change. `partial` marks the stream's last frame.
- **not_before:** after an ACK, the ACK's end plus the receiver's announced deaf-after plus
  `kReplyGuard` (session's reply rule, the other way round); after a missing ACK, the ACK window's
  decision, since by then nothing of the receiver's can still be on the air.

## The tone ACK

- **Content** (`wire::AckWord`): `group` = the receiver's next expected seq & 0x3F; `frame_mask`
  bit i = seq next + i held (i < 16); `type` Ack (Nack is reserved); `rung` = rate's command for
  the next burst (`kNoRung`: keep); `drive`; `move_epoch` = the epoch of the frames it acknowledges.
  The word is the receiver's whole state, so a lost ACK loses nothing the next one does not carry.
- **Sealed** under `ackKey(pairKey(receiver, sender), the call's seq)` (wire.md).
- **When:** the burst's last slot ends on the air at `e` (rx's `FrameEvidence::end` of the last
  member). The receiver keys its ACK at `e + d_peer + kReplyGuard`, `d_peer` the deaf-after the
  sender announced, and no later than `kMaxAnswerLateness` after that (session's envelope).
- **The sender's window:** it expects the ACK to start in
  `[e + d_me + kReplyGuard, e + d_me + kReplyGuard + kMaxAnswerLateness]` on its own clock
  (`rx::AckWindow`), with its own announced deaf-after. rx decides the window at its latest end
  plus `decisionLag()`; an event with `decoded == false` is "no ACK".
- **The sender reads it:** base = the seq in its outstanding span whose low 6 bits are `group`
  (the span is at most `W` + 1 < 64 seqs); an ACK whose base falls outside the span, whose epoch
  differs, or whose mask claims an unsent seq is ignored. Every seq below base and every mask bit
  retires its frame.

## Timeouts and failure

- **No ACK:** the burst goes again, the same frames (resends are bit-identical; the receiver
  keeps one copy per seq). Two missing ACKs in a row drop one rung (v1's rule: into 16-FSK only
  on the second); an ACK resets the count.
- **A frame fails** after 10 sends (v1); the transfer fails and the call ends with a Disconnect.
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

`rate` decides the command from the burst's evidence; `link` carries it in the ACK, and the sender
applies it to the next burst it builds. A rung whose information block is the same size as the
old one resends a frame as it is, at the new rung, same seq: no epoch change. A rung with another
block size (another code rate on the same codeword) cannot carry the frames already cut: they are
dropped, the epoch moves, and the stream is cut again from the oldest unacknowledged byte, the
new window base marked `epoch_rebase` (v1's `setCodeRate`).

## Open

- The PA duty bound (19 s key-down, from v1) measured on a radio.
- `tx::burstSamples` and the ACK's renderer (`tx` from #109's `phy::ackModulate`) to be written.
- Turn hand-over (TurnOver/TurnRequest) after a file: M3 sends in one direction.
