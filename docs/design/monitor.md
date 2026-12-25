# monitor

A station that only listens and reads the calls between other stations. Slice 1 is built
(`src/monitor/`); what is not is named under Slices. The numbers marked [M] come from a scratch listener built on `rx` as it stands, unchanged, hearing whole
simulated calls through paths of its own (its dial 17 to 25 Hz off the senders', its card 80 ppm and
40 ppm off theirs). They are single calls: they show that the way works, not how often.

**Nothing on the air is encrypted.** Any listener can read every content, as the amateur rules ask.
What the code calls a "key" only seeds a frame's checksum, so that a station takes no frame meant for
another call. The monitor needs it to know that what it read is right.

## How a call opens to a listener

Whitening is seeded by a frame's own head, so any converged block can be read. The key only seeds its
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

A wrong candidate opens nothing. So the monitor holds several a call: a retry, a later request and
the answer each bring one, and the first DATA CRC chooses (`KeyRing`). DATA without a key is never
accepted: the decoder goes on to its last iteration, so a right key loses nothing to a wrong stop.
A DATA block the decoder gave twice running is set aside, bounded in bytes (`UnopenedBlocks`), and a
key that comes later opens it.

A request sealed with a key made from a callsign, one remembered or read in an Ident, needs no DATA to
prove it.

**Without frame 3 or 4**, whichever comes first:
1. A remembered callsign (`Names`) of the callee. Every frame of a call but its Ident and
   descriptors is sealed with the callee's key, so any one of them opens the call as the callee
   itself would. Where only DATA is heard the seq is the one unknown (`SeqSearch`): a DATA block is
   looked up among the 65,536 keys of its descriptor's two ends. One block fits by chance at 2^-16,
   so a seq becomes a candidate when two blocks fit it. The table is for the caller's DATA of turn 0
   only: of a call joined in a later turn, or while the called station sends, a control frame has to
   be heard first.
2. One direction's key shown, by the answer to a request that was lost: the callee's 32-bit key by
   trying them all (`CalleeSearch`), 2.1 s of one M4 core, on average 1.3 false ones beside it
   [M, 6 searches], all of them candidates. It runs only where a DATA block waits that this could
   open, once a path, 2^21 keys a step of 21 ms: 44 s of air. A recording's end finishes it at once.
3. The call's Disconnect, or a TurnOver: a candidate like a request, for its sender's direction. So a
   stranger's call joined late is read when it ends.
4. An Ident. A long call has one from each station at least every ten minutes.

Until then the call is shown with its hashes, its bursts and speeds, and "not readable". A robust
burst has no descriptor and stops at its first frame that no key opens, so what waits of it is that
one frame: a robust call opened late keeps holes that a remembered callsign would have saved it.

**False readings.** Every DATA check costs 2^-32 per key held. The busiest call made 55 checks a
second [M]. With 24 keys held, each tried for the three turns ahead of its own once proven, that is
0.03 to 0.11 false blocks a day of unbroken traffic, and such a block must still parse. A key that
comes late is tried on what was set aside in the 256 turns before the latest heard and no further:
a TurnOver read wrongly can say turn 65,000. Its turn moves its own candidate, never another's. An hour of noise through four receivers gave no chirp and so no check [M].

## What it reads

- **Joining late.** DATA carries its stream offset, and each item is compressed by itself, so an
  item whose header was heard is whole without the ones before it. The descriptor names rung, count
  and epoch; a robust frame's shape names its rung.
- **Holes.** The monitor places payloads by offset and cannot ask again. A resend fills a hole if it
  hears it. Behind one that stays, each byte is tried as an item header until its length and content
  CRC-32C fit. An item is shown or saved only if its CRC passes; any other as "heard 71 %".
  One whose name may have been missed is told so, and its name and type if they come later.
- **Live chunks** will be compressed behind the last 32 KiB of their turn: type 3 starts afresh, every
  64 KiB, and type 4 goes on from it. So the search will keep that history from a type 3 on. A type 4
  whose history has a hole is a chunk that cannot be read, not "no item": it is shown as a gap, and
  reading goes on at the next type 3. It waits for `link` to send them.
- **A live stream's end** will be a chunk of no bytes. A transfer that fails sends none, so a stream whose
  call ended, or was lost, before that chunk is shown as cut off, never as still running.
- **A long silence.** After 180 s without a sign a call is told as lost. The descriptor that comes
  next names both ends and no call: it is told as a call of its own until DATA names the call's seq.
  If that is the lost one, the two become one again (`CallResumed`), for two stations are in one call
  at a time; if not, it is another call.
- **What others can cost.** What a stream costs to search grows with its bytes, whatever its headers
  claim (link.md, Read in part). What the streams of all calls hold is bounded to 32 MB; past it the
  oldest is forgotten, not what was told of it.
- **Turns.** Offsets and keys restart with each turn. TurnOver names the turn; if it was missed, the
  next three turn numbers are tried. Each turn's stream is held and told by itself.
- **ACKs.** `AckReceiver`, in the window after each burst, at the answerer's last CFO. With no frame
  heard from the answerer there is no CFO and no ACK is shown: the callee of a first burst sends no
  frame of its own before its Ident or its turn, so its ACKs are missing until then. In its later
  calls they are read.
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

## What the gate holds it to

"What it could decode" is what a receiver **given** every key from the start reads of the same audio
(`tests/monitor/listened_air.cpp`). On clean paths the monitor loses nothing against it: first burst,
short and full calls on both bands, a robust call, calls one after the other, one amid another, two
that cross; every file back byte for byte, no call made up. The listener's card runs 100 ppm off the
caller's, each pair on its own fade and dial.

Near the limit it may lose the calls whose request the missing key costs it, at worst 2.2 in 100 (the
first row of the table above). Measured, 40 calls of 200 bytes a row, listener weaker than the pair:

| Call | Pair / listener | Frames readable | Lost |
| --- | --- | --- | --- |
| Wide, stations' pick, Good | 5 / 0 dB | 48 | 4, one call |
| Wide, stations' pick, AWGN | 8 / 2 dB | 64 | 0 |
| Wide, rung 2, AWGN | 0 / -5 dB | 122 | 0 |
| Wide, rung 2, AWGN | 0 / -7 dB | 120 | 0 |
| 500 Hz, stations' pick, Good | 5 / -2 dB | 23 | 0 |

In the lost call the request failed and the answer was read: what the search of the callee's key (2,
above) is for. The rows are from before it was built.

In the 0 dB rows the pair goes on to a rung that a listener 5 to 7 dB weaker cannot read, so its
calls stay without their end, keys or no keys.

**Against the called station itself**, which also joins the copies of a resent frame, knows bits of
the descriptor and asks for what it missed: 20 calls a row, all delivered, items whole.

| Call | Pair and listener | At the listener's place | From the station's own audio |
| --- | --- | --- | --- |
| Wide, 1,500 bytes, Good | 8 dB | 9 | 18 |
| Wide, 1,500 bytes, Good | 15 dB | 19 | 20 |
| 500 Hz, 600 bytes, Good | 8 dB | 16 | 19 |
| Wide, 200 bytes, rung 2, AWGN | -5 dB | 20 | not run |

The last column is what the monitor's receiver costs: 3 items of 60. The rest of what is missing at
the listener's place is its own fade: the call resends what its receiver missed, not what a listener
did.

Beyond the clean calls the gate holds: a call joined after its second burst, with the callee remembered and
as a stranger's; a request lost and its answer heard; both turns of a call kept open, and the second
alone; the items behind a stretch of silence (`tests/monitor/test_late_listening.cpp`).

Ten minutes of noise give nothing. Of twelve signals of other modes and our own pieces, 40 s each at
20 dB on both bands, none gave a frame or a call; voice gave two false chirps a band, told as unread.
Nine are told once as on the air and not readable. An ACK and a chirp are too short, and a flat
2.4 kHz signal that is there from the first sample is the band's noise to the sensor.

## Cost

Of one M4 core, both bands listened to, in periods of 10 ms [M; Good, 18 dB]:

| On the frequency | Mean | Busiest 10 s | Longest push | Furthest behind |
| --- | --- | --- | --- | --- |
| Noise | 1.5 % | 1.5 % | 8 ms | 0 |
| Wideband calls | 5.4 % | 11.3 % | 57 ms | 47 ms |
| 500 Hz calls | 2.6 % | 4.2 % | 167 ms | 157 ms |
| Both at once, on top of each other | 6.4 % | 9.4 % | 195 ms | 185 ms |
| One long call, heard from its start | 4.9 % | 7.3 % | 119 ms | 109 ms |
| The same, joined late, a stranger's | 9.5 % | 13.1 % | 172 ms | 162 ms |
| A call whose key is searched for | 8.1 % | 11.2 % | 152 ms | 142 ms |

A member that no key opens is tried to its last iteration, which is what a stranger's call costs. The
queue holds ten seconds, fifty times the furthest behind. The Pi 5 is not measured. Nothing here has
a deadline: the work runs on its own thread, and samples lost to a full queue are counted and shown.

One receiver a band: `rx` takes a chirp's mark in either order, since a listener cannot predict it.

## Shape

- **`monitor/`**, a new module above `engine` and below `app`, which it needs for the bursts' sizes
  and windows. `Monitor::push(audio)` gives typed events in air time and holds calls, keys and
  streams, bounded in count and bytes. No wall clock, no thread, no files, no transmit code.
- **One code for a recording.** `readRecording` becomes this monitor fed from the file; with
  callsigns given it starts with them remembered. `writeIdent` stays in `engine`.
- **`app`** holds the rest, for every frontend alike. A callsign is learned only from a frame whose
  CRC is proven. Received content is never opened.
  - `Monitoring` is the switch (`monitoring.hpp`). The station stands aside, refused in a call, and
    comes back as it was, answering as it did, or as chosen meanwhile. When the card fails, the station stays off: the
    operator asked for one that only listens.
  - `Listener` is the thread. The card's callback copies each period into a queue of ten seconds and
    never waits. What does not fit is lost and counted, and silence stands for it, so what follows
    keeps its time.
  - `HeardList` holds the lines, calls and stations in UTC, bounded. The lines stand by their time on
    the air: a frame is decided on seconds after others that began later. A name that comes late goes to
    its item. UTC is read off this computer's clock at each look, so the card's drift does not add up.
  - `NamesFile` is the remembered callsigns, one a line, written when one is learned and at the end. A
    line that is no callsign is left out and told; the file is then kept under another name before
    the first save, as is one that cannot be read or has more than the 4,096 the monitor remembers.
    While it listens a full list loses its least recently heard callsign to each new one.
  - `ReceivedFiles` saves, through `safeFileName` and `saveWhole`; a name already taken gets a number.
  - `monitor_words.hpp` has the one wording of what was heard.
- **Saving is off** unless the operator turns it on: nobody at this station asked for these files.
  Turned on, it is bounded on the disk too, in bytes a UTC day, counted anew when listening starts; an
  item past the bound is shown, not saved. Each file counts in whole blocks of 4 kB, an empty one as
  one. A file is saved as soon as it is read and its name known. One whose name was missed waits for
  it until its call ends, by its end or by 180 s of silence, or listening stops; one read after its
  call ended, its key known late, is saved at once.
- **The radio on CAT is read** (`RadioReader`, on a thread of its own), so that the frequency is
  shown: through `rig::Radio::openToRead`, which sends no PTT command, not even a release. Neither is
  it set from here, and the station refuses to test it meanwhile. One that does not answer is told
  and tried again every five seconds; it keeps nobody from listening, nor do settings of a radio that
  are not complete. The station closes its own connection before, and opens it again after.
- **No keying.** While it monitors there is no `StationCore` and no PTT line, and the card is opened
  for capture alone. Refused in a call. Afterwards the station starts on its settings as they were.

## Needed elsewhere

- `engine`: `readRecording` moved. `audio`: capture without playback.
- **What is not a transmission.** A tone ACK looks like a weak chirp to the detector often enough to
  fill a list (sync.md), up to half a second before the ACK and 33 dB or more under it, and nothing in the
  sweep tells the two apart. `Explained` holds the air that was read: frames, bursts to their
  computed end, and the ACK behind each burst, by its own span where it was read, else by the slot it
  must lie in. A chirp with no frame behind it that starts there, or lies there by half, is not told.
  Over 45 clean calls a band at 20 dB, 0.8 h wideband and 0.7 h at 500 Hz, it took 30 and 39 such
  lines away and left none [M]. No level is asked, so a weak station outside a call's transmissions is told as before. One whose
  chirp starts in the slot of an ACK that was not read is not: some three seconds, six where the
  call's opening was missed.
- **A frame sent again** brings no new byte: a resend of one that was read, or the copy that fills a
  short tail. It is told as "frame 13 again", and `frames_read` counts each frame once.
  `frames_missed` counts the members of its bursts that were not read, whatever came later.
- **What cannot be read.** `AirWatch` holds the frequency's sensor
  ([rx.md](rx.md#is-the-frequency-in-use)) against what the receivers read. A signal that went on
  for 5 s with no frame under way is told as "on the air for 15 s, not readable: 1200 Hz, 20 dB over
  the noise": another mode, a voice, or a call too weak. It is told once, when it is over, and
  `Monitor::air()` shows it while it lasts. A chirp is found seconds after it began, so only what the
  receivers have decided counts, 2.8 s behind the air on the wide band and 5.8 s at 500 Hz. Shorter
  signals are not told: a call's own ACKs are among them. The sensor costs 0.1 % of an M4 core.

## What a frontend does

One `Monitoring` beside its `StationController`, given the callsigns' file, from the same thread:

- `start(error)` and `stop(error)` on the operator's word. The station is off meanwhile, and starting
  it is refused.
- `update()` at every look, as often as the controller's. Then `on()`, and `fault()` when it stopped
  unasked.
- `heard()`: `lines()` through `heardText`, `calls()` through `callText`, `stations()` through
  `stationText`, each with `names()`. A line changes when a late name comes or its call turns out to
  be one told before, and `saved` says where its file went or why it did not.
- `airText(air())`: receiving, an unreadable signal, channel busy, or no signal heard.
- `filesProblem()` and `lostSeconds()`, shown when there is something to show.
- `radio()`: where the radio on CAT stands, as the snapshot's `radio` for a station.
- `takeHeard(block)`: the audio for a waterfall and the level, as the controller gives it.

The settings are the shared file's: `capture`, `input_channel`, `monitor_save` (off unless set), `monitor_folder`,
`monitor_mb_a_day`. `planMonitor` checks them, and `start` calls it: it asks for no callsign, output
or keying, and refuses an empty input, so no device is opened that nobody chose.
`StationController::configure` takes any settings without a callsign too, as long as the station is
off (`checkSettings`); turning it on asks for one. `takeSettings()` after a change listens on by it,
at once where nothing the monitor uses is another.

More for a frontend that shows the band:

- `constellation()`: whoever's OFDM is received, as the controller gives its own. Between its members
  the window says the same as for a station (`noMemberText`), by the speed of the call on the air
  (`HeardList::rungNow`).
- `heardItems(heard())`: the messages and files in one list, with what was heard of a turn that is not
  whole (`itemState`: "Verified", "73 %, unverified").
- `markedText`: a name that is only remembered is marked, until its station has given its callsign or
  a checksum has proved it (`HeardList::remembered`). A hash is 24 bits: another station can share it.
  So the callsign proved since stands before any remembered one, a call shows those its own frames
  proved, and where two were proved with one hash the name stays marked.
- `heardLog(heard())`: everything as one text. `clearHeard()` empties the list, not the names.
- `writtenOut` writes out what could deceive in a text others sent: control characters, those that turn
  the writing's direction, bytes that are no UTF-8. It is the one rule for a message shown whole
  (`shownText`, 64 kB at most), for messages and file names on one line, in the list, the saved log and
  the TNC's lines (`summaryText`), and for the name a file is saved under, where each stands as "_"
  (`safeFileName`). A saved file keeps its bytes. `namesProgram`: a system may run a file of
  this name.

## The window

"Station" and "Monitor" stand over each other at the left of the header. The switch is refused in a
call, with the reason, and the station comes back as it was, answering as it did.

- **At first sight:** "Monitor" with what is on the frequency now; the radio's
  frequency and mode where it is on CAT, to read and not to click; the waterfall and the
  constellation, where they were; the stations heard, the latest first, with their last time, best
  SNR and last speed; the messages and files, each with whether it is verified.
- **On demand**, a tab away: the calls, with their duration, the frames received and missed, how
  they ended and, chosen, what was heard of each turn; and all traffic, a line a transmission, with
  its SNR and frequency offset.
- **What is chosen** shows under the table. A message is there in full, a file can be saved, and
  viewed where it is text. A file that a system may run is marked in red. Nothing is ever opened.
- **The newest line** stays in sight until the operator scrolls away; a button leads back to it.
- **Save Log** writes `heardLog`; **Clear** asks first where something was read that is on no disk.
- **When the card fails** the window stays in the monitor with the reason and what was heard, and
  offers Start. The station stays off.
- **Saving files by itself** is on a settings page of its own, off, with its folder and the megabytes
  a day beside it. The header says "Auto-Save On" while it is.
- **Without a callsign** the window's lower half offers both ways: Set Up Station, or Start
  Monitor. Every setting can be changed and is kept.
- **With no input chosen** listening is refused, and the settings open on their Audio page.

## Slices

1. Built: `monitor/` and its gate (above), SPEC's M7 gate for the monitor.
2. Built: late joins, holes, turns, remembered callsigns, the callee's key search. Left: the receiver
   per direction, for at most the 3 items in 60 of the table above; the Pi 5's cost.
3. The recording reader and the command line on it.
4. `app`. Built: thread, heard list, files, wording, the switch from station to monitor, a card
   opened for capture alone, the sensor, the settings, the window.
