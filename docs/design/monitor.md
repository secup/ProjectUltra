# monitor

Design, not built. A station that only listens and reads the calls between other stations. The
numbers marked [M] come from a scratch listener built on `rx` as it stands, unchanged, hearing whole
simulated calls through paths of its own (its dial 17 to 25 Hz off the senders', its card 80 ppm and
40 ppm off theirs). They are single calls: they show that the way works, not how often.

## How a call opens to a listener

Whitening is keyed by a frame's own head, so any converged block can be read. The key only seeds its
CRC. What a monitor lacks is the proof that a block is right.

| Heard | Sealed with | What it gives |
| --- | --- | --- |
| Ident | `publicKey()` | proves itself; both callsigns, and the call's seq, so every key |
| ConnectAck | the callee's callsign, which it carries | proves itself, and the Connect before it |
| OFDM descriptor | `pairKey` of the two hashes it carries | proves itself; both hashes, rung, epoch |
| ShortConnect, CallBurst, Connect | `callPairKey` | `keyOfBlock` is a **candidate** for that direction |
| ShortConnectAck | `callPairKey`, the other way | a candidate for the other direction, and its ACKs |
| Signature | none: its code needs the hash pinned | "a call opens"; named afterwards by frame 3 |

**A candidate is never proof.** The first DATA frame whose CRC passes under
`dataKey(candidate, seq)` proves it: the mix is not linear, so a wrong candidate passes at 2^-32 a
try. Two blocks that merely show the same key prove nothing: `keyOfBlock` is linear, so one error
pattern gives both the same wrong key. The monitor never accepts on that.

**The decoder's stop without a key** is a block that parses as a call request and is the same on two
iterations running. Stopping at the first parse took up to 9 % wrong blocks. [M, AWGN, 20,000 a row]

| Block | Es/N0 | FER with the key | Read right without | Wrong candidate |
| --- | --- | --- | --- | --- |
| ShortConnect, 224 bits | +1 dB | 33.8 % | 64.0 % | 2.6 % |
| ShortConnect, 224 bits | +2 dB | 4.1 % | 95.2 % | 0.9 % |
| ShortConnect, 336 bits | -1 dB | 1.4 % | 98.3 % | 0.3 % |
| CallBurst, 648 bits | -4 dB | 0.5 % | 99.3 % | 0.2 % |

A wrong candidate opens nothing: the call then stays unread until an Ident.

**Without frame 3 or 4**, in this order:
1. A remembered callsign whose hash fits, for the callee or, from the middle of a call, either
   station. The seq is then the only unknown: 65,536 DATA keys a callsign. The first frame that fits
   one only nominates it (131,070 keys: up to 5e-4 per unreadable frame, at 16 iterations). The next
   frame under that one key proves it. [M: 7 ms to build; joined 40 s into a call, all read.]
2. One direction's pair key known: the callee's 32-bit key by search, 2.1 s of one M4 core, on
   average 1.3 false ones beside it [M, 6 searches]. An ACK or control the other way decides. Once
   a call at most, off the receiver's thread.
3. Otherwise wait for an Ident. A long call has one from each station at least every ten minutes.

Until then the call is shown with its hashes, its bursts and speeds, and "not readable".

**False readings.** Every DATA check costs 2^-32 per key held. The busiest call made 55 checks a
second [M]. With 24 keys held that is 0.03 false blocks a day of unbroken traffic, and such a block
must still parse. An hour of noise through four receivers gave no chirp and so no check [M]. Other
modes' signals are not measured; slice 1 does it.

## What it reads

- **Joining late.** DATA carries its stream offset, and each item is compressed by itself, so an
  item whose header was heard is whole without the ones before it. The descriptor names rung, count
  and epoch; a robust frame's shape names its rung.
- **Holes.** The monitor places payloads by offset and cannot ask again. A resend fills a hole if it
  hears it. Behind one that stays, each byte is tried as an item header until its length and content
  CRC-32C fit. An item is shown or saved only if its CRC passes; any other as "heard 71 %".
  Live chunks (each complete by itself) go the same way.
- **Turns.** Offsets and keys restart with each turn. TurnOver names the turn; if it was missed, the
  next few turn numbers are tried.
- **ACKs.** `AckReceiver`, in the window after each burst, at the answerer's last CFO. With no frame
  heard from the answerer there is no CFO and no ACK is shown.
- **Both ends.** One keyless receiver a band reads either sender: every chirp brings its own CFO, a
  descriptor's burst its own channel pool. The clock model is the exception, one per receiver, so it
  starts anew when the sender changes. A receiver per direction could add what a station has beyond
  that: the descriptor's 72 known bits, the members of a burst whose descriptor was lost, evidence
  and copies across bursts, chirpless bursts. Slice 2 builds it only if it reads more.

What the keyless receiver read [M; pair and monitor at the same SNR unless said]:

| Call | Setup | DATA frames read | ACKs |
| --- | --- | --- | --- |
| Wide, 60 bytes, AWGN 15 dB | first burst | 1 of 1 | 1 of 1 |
| Wide, 1,500 bytes, Good 15 dB | short | 5 of 5 | 1 of 1 |
| Wide, 3,000 bytes, Good 15 dB | full | 9 of 10 | 1 of 1 |
| Wide, 30,000 bytes, Good 18 dB | first burst | 98 of 98 | 9 of 9 |
| Wide, 6,000 bytes, Good 14 dB, three calls | first burst | 100 of 101 | not tried |
| Wide, 9,000 bytes, AWGN 20 dB, rungs 1 to 4 | short | 67 of 67 | not tried |
| Wide, 400 bytes, AWGN -7 dB, monitor -6 dB | short, robust | 9 of 9 | not tried |
| 500 Hz, 600 bytes, AWGN 15 dB | first burst | 1 of 1 | 1 of 1 |
| 500 Hz, 600 bytes, Good 15 dB | full | 1 of 1 | 1 of 1 |

## Cost

Of one M4 core [M]: idle 0.7 % a receiver; on a busy call 3.8 %; ACKs 0.1 %; one push at most
0.16 s. The mark in the chirp's order cannot be predicted, and `rx` takes one order per expectation,
so the listener ran two receivers a band. With either order allowed it is one a band: about 4.5 % on
a call, 7 % on one it cannot read (6.3 % for the call's band, since every member is then tried
again), 8 % with a second receiver for a direction. The Pi 5 is not measured. Nothing here has a
deadline: the work runs on its own thread behind a ring, and samples lost to a full ring are shown.

## Shape

- **`monitor/`**, a new module above `engine` and below `app`, which it needs for the bursts' sizes
  and windows. `Monitor::push(audio)` gives typed events in air time and holds calls, keys and
  streams, bounded in count and bytes. No wall clock, no thread, no files, no transmit code.
- **One code for a recording.** `readRecording` becomes this monitor fed from the file; with
  callsigns given it starts with them remembered. `writeIdent` stays in `engine`.
- **`app`** adds the thread, UTC, the heard list, the remembered callsigns (a plain file) and saving,
  through `safeFileName` and `saveWhole`. A callsign is learned only from a frame whose CRC is
  proven. Received content is never opened.
- **No keying.** While it monitors there is no `StationCore` and no PTT line, and the card is opened
  for capture alone. Refused in a call. Afterwards the station starts on its settings as they were.

## Needed elsewhere

- `rx` (ours): an OFDM expectation for either chirp order; the clock model restarted without
  dropping the pools. Existing calls must give the same events, sample for sample.
- `link`: finding the next item behind a hole. `engine`: `stationShapes` made public, and
  `readRecording` moved. `audio`: capture without playback.
- The channel sensor (rx.md), for "on the air, not readable".

## Slices

1. `monitor/` with its test in `tests/`: full and short calls on both bands between two stations,
   heard by a third on its own path with its own fade, dial and clock (100 ppm apart). It must read
   every frame it could decode, scored against what was sent, and give the item back byte for byte.
   A foreign signal and an hour of noise give nothing. SPEC's M7 gate.
2. Late joins, holes, turns, remembered callsigns; the receiver per direction, if it pays; the Pi 5.
3. The recording reader and the command line on it.
4. `app`: thread, files, heard list, sensor, the switch from station to monitor. Then the window.
