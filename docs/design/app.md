# app

## Purpose

What every frontend shares: the window, the host TCP interface and the command line build on this
one library, so a change here reaches all of them. It holds no modem logic and names no frontend.

## Interface

- **`app/operator_settings.hpp`:** `OperatorSettings`, in an operator's units (callsign, sound card
  names, VOX times, transmit level, band, whether to take calls, the rig's duty rating).
  `planStation` turns them into the engine's settings and the card's, or refuses them in plain
  words. It is the only such check: `station_live` runs it too.
- **`app/settings_file.hpp`:** the settings on disk, one `name = value` a line. A file with an
  unknown name or an unreadable value is refused whole; a value out of range loads, and
  `planStation` refuses it.
- **`app/station_controller.hpp`:** `StationController` owns the settings, the sound card and the
  `StationCore`. Commands: `configure`, `start`, `stop`, `stopAtOnce`, `sendText`, `sendFile`,
  `call`, `hangUp`, `takeCalls`. `update()` takes what the station did; `snapshot()`, `log()` and
  `notices()` show it.
- **`app/contact_log.hpp`:** every message and file, sent or received, and what became of it:
  queued, sending, delivered, or failed and why.
- **`app/received_constellation.hpp`:** `ReceivedConstellation`, the OFDM constellation being
  received, ready to draw (`StationController::constellation()`).
- **`app/card.hpp`:** `Card`, a sound card that runs or says why it does not (lost, moved, stalled,
  a bad period), and `Machine`, what a station needs of its computer: its cards, its threading, a
  seed. `thisMachine()` is the real one; a test gives the simulator's.

## Threads

One frontend thread calls the controller. The card's callback goes straight to `StationCore`, which
never waits for a look (engine.md, Threads). A lost card is seen at the next `update()`.

## The tracker

`CallTracker` reads the engine's events and decides nothing. A log entry's course:

- A queued entry goes to the core when its station is called. The batch is bounded by what its
  entries can take of the stream uncompressed, so the engine always carries it whole and the log
  knows which entries a call holds.
- It is Sending once the engine's sender took the batch: as this station's call comes up, or with a
  first burst before that. From there it is delivered, or failed: the engine never sends it twice.
- A dial whose sender never took the batch (nobody answered, or this station answered the other's
  crossing call) leaves it queued, and the core holds it for that station's next call. A station
  turned off loses its core's copy; the next one is handed the entry anew.
- A failed entry may still have arrived: only the receipt was lost.

## Tuning

`tuningOf(call)` is how far off the contact's other station is heard, by its newest decoded frame,
and `tuningText` says it: "+7.3 Hz off, corrected". It is a row of its own in the window.

- **Above 0** the other station is heard above this radio's frequency; it reads this one as far below.
- **Corrected** is always true of it: a frame decodes only once its offset is removed. A frame that
  failed changes nothing.
- **Another station's frame** never counts. Once this station's request is out, the receiver accepts
  only the called station's frames (`session::ControlCheck`); what was heard while the engine still
  held the call back is left out by the tracker.
- **Outside a contact, or before anything decoded in it,** there is no value and no row.
- **Retuning** is asked for in amber, "+62.0 Hz off, retune", though that too is corrected: from
  half of the range sync searches a chirp over (`sync::kMaxChirpCfoHz`, 100 Hz in both bands), so
  from 50 Hz: either radio may then still move as far again before calls are missed.

## Deleting and sending again

- **`remove`** takes entries off the log, any that nothing is happening to. An entry a call carries, or
  is about to take, is refused, and all those asked for with it: the operator hangs up first.
  `removeQueued` takes every queued entry, or one station's, and a notice says how many the call
  under way kept.
- **A deleted entry is never sent.** Where the core holds it from a call that never took it, the core
  drops all it holds for that station (`StationCore::dropItems`), and the entries that stay are
  handed anew at its next call, in the log's order. Commands are carried out in order, so no later
  call can overtake the drop. The tracker lets go of a dial's entries only on the engine's own word
  that it is over, or as this station is up as the answerer, or with a hang-up queued ahead of the
  drop: no dial still counts on them.
- **A full command queue removes nothing.** The log changes only once the core has every drop. A
  station whose drop went through before another's was refused has its entries handed anew.
- **`sendAgain`** queues a copy of what was sent, delivered or not, as a new entry; the old one stays.
- An entry's id is never given again, so a frontend may keep ids across a deletion.

## The constellation

`ReceivedConstellation` turns the engine's `MemberPoints` (engine.md, The constellation) into what a
frontend draws. It names no modulation: the ideal points and the view come from phy's table.

- **`latest()`** is the newest member's points and measurements, or null when there is nothing to
  show: no member yet, a robust frame decoded since, the station off, or the last member faded. A
  robust frame ends it at once, with no fading. A frontend then says there is none.
- **`members()`** are the recent members' points, the newest last, with `ageSeconds()` and
  `strength()` of each: how brightly it shows for its age. Any frontend may draw them its own way.
  `reach()` is the square to draw around the origin: past the outermost ideal point by as far as its
  nearest neighbour stands.
- **Time** is the station's clock. A member comes up over 0.25 s and fades by e in two of its own
  lengths, so 500 Hz members, over five times as long, stay as many members as wideband ones. At
  1/256 it is let go. Another modulation starts afresh.
- **In the window** it is a square right of the waterfall, as high as that and dragged with it
  (`HeardPanel`); Hide hides both. It takes at most two fifths of the width. Where fewer than eight
  text heights are left for it, 128 pixels at the usual size, the points of a dense constellation
  run together: the waterfall then has the whole width, as in the smallest window until its edge is
  dragged down. Without a member the same square is dark, with no rings and no axes, and says "Not
  OFDM" in small letters. It says so of what is heard only: while the station sends, or its radio
  does not hear yet, the last member fades and leaves the square dark and empty.
- **Its pixels** (`ConstellationImage`) are the display's own. Every received point is a round dot of
  its own, 1.7 pixels across at the usual text size and larger with it, placed to a fraction of a
  pixel; nothing is blurred, and nothing depends on the noise. The dots' light adds up, and L of it
  shows as L / (L + 0.55) of the way from the ground to their light blue: a dot alone shows well, and
  a cluster's core grows denser without going flat. A point outside the square is left out, a dot
  across its edge is cut. The ideal points are thin yellow rings, a hue no dot has.
- **A long burst does not fill it.** A member's dots dim by e for every 5 % of the square that the
  newer members' dots would cover side by side. A dense member, 2592 points or 14 %, leaves the one
  before it 6 % of its light, so 16QAM, 32QAM and 64QAM show little but the newest; of sparse members
  several stay. The rule knows the points and the square, not the modulation.
- **The dots are added up once** for the members that have come up fully, since those all fade alike;
  only a member still coming up is drawn anew each time.
- **The caption** over it (`memberText`) gives the modulation, the EVM as "error -18 dB", and whether
  the member decoded. A warning about the input's level goes first where there is no room for both.

## Stopping

`stop()` answers no more, hangs up and turns the station off once `StationCore::settled()`, so the
last frame leaves the card. A closing call can hold that for minutes (link.md, Close), so there is no
time limit: the operator's `stopAtOnce()` cuts it. A card fault turns the station off at once, since
nothing more can go out. A receiver that dropped samples hears no more but still transmits, so the
call is closed first.

## The window

`src/app/gui`, over the controller like any frontend; `app` itself never sees SDL or ImGui, and
without SDL2 only the window is not built.

- **`Desk`** is what the fields hold and the buttons do, with no window (`ultra_desk`, tested in
  `tests/app`). Every accepted change of settings goes to the settings file at once.
- **`View`** draws the snapshot, the log and the notices anew each frame and keeps nothing of the
  station's. A value the app layer has not got is not shown.
- **`Window`** is SDL2's: it draws at rest every 40 ms and never waits for the display's refresh. A
  hidden window is not drawn, and `update()` still runs. While the station is on, the computer is
  kept from sleeping.
- **The log's entries** are marked by click, Shift and Ctrl or Cmd, and deleted by button or key. One
  queued entry, or what was sent and is done, goes unasked; several queued, or anything received, is
  asked about once.
- **Closing** it stops the station first; closing again stops it at once.
- **Words and files** (`app/words.hpp`, `app/files.hpp`) are every frontend's: the state in words,
  the settings' folder, a received file saved only where the operator says, never over another
  unasked. Every file is saved by `saveWhole`: a replaced one is written beside, brought to the disk
  and renamed over, a new one is created under its own name, which no other file can then take, and
  removed again if it cannot be written whole.

## The waterfall

A picture for the operator to tune the radio and judge the band by. Nothing in the station decides on
it, or on anything computed for it.

- **The way there.** The card's callback copies each period into a queue (`HeardTap`, `SpscQueue`)
  and never waits: what the card delivered or, while the station sends, what it was given, never
  both, so the queue has one size, 200 blocks of 1.9 kB. When nobody has taken audio for two
  seconds, more is dropped, and the next block says so (`After::Loss`). The first block of a card
  just opened says that too (`After::NewInput`): the floor, the average and the level start afresh,
  since it may be another input. The station's own work is the same whether anybody looks
  (`aStationNobodyLooksAtDoesTheSame`). `StationController::takeHeard()` is any frontend's.
- **`Spectrum`** runs on the frontend's thread. A transform sees 85 ms through a Kaiser window
  whose leakage 35 Hz away is under -60 dB, every 17 ms, and is padded to twice its length: bins
  5.9 Hz apart, a carrier about 23 Hz wide. A line, twenty a second, averages six transforms and
  follows a connect chirp to within 110 Hz. The drawn spectrum averages 0.3 s more, and each bin a
  little with its neighbours.
- **`SpeckleFilter`** takes the grain off. Six transforms leave noise, and OFDM that sounds like it,
  with a spread of 2.4 dB. Where the levels within 0.15 s and 59 Hz vary by no more than noise
  must (computed from the window and the hop), a level gives way to their average; a steady carrier
  is averaged over the lines alone, and what moves is kept as it is. Measured before and after: a
  wideband OFDM burst at 20 dB 2.36 and 0.53 dB; a carrier 10 dB over its own bandwidth's noise
  21 Hz wide at -3 dB both times, its level within 0.1 dB; a chirp's peak where it was, one that
  stands 38 dB over the noise 269 and 291 Hz wide at -6 dB in a line, one of 10.6 dB lowered to 9.5.
  Fainter chirps lose more: one of 5.6 dB shows at 3.2, over a background that spreads 0.6 dB, not
  2.5. A line is drawn 0.15 s later for it.
- **The floor** every level is over is the median power of the station's band in the quietest
  hundredth of the last 30 s of lines, longer than the longest burst, so a signal that fills the band
  does not become its own floor. No level is absolute: the picture is the same at any input gain. A
  radio turned up in mid-session shows a bright picture until the old floor is 30 s past.
- **The band** is marked at the outer edges of its first and last OFDM carriers (`carriedSpan`, from
  `phy::ofdmOf`).
- **The station's own transmission** is shown while it lasts, from the sound it gives the card: not
  what leaves the antenna, which the radio's drive, ALC and filter change and this cannot see.
  `HeardTap` alone says whose a block is (`Sound`): sent, received, or neither while the radio
  transmits silence or does not hear yet (`deafAfter`), a plain dark red. A transform takes one's
  samples and silence for the other's, so no line is of both; at a turn at most one line is neither.
  A pause shorter than the window (85 ms) within a transmission is shown as part of it.
- **Its levels** are against a carrier at the operator's transmit level, so the picture is the same at
  any: OFDM that fills the wide band lies some 25 dB under it. They count for neither the floor, the
  average nor the received peak: the lines received before and after are the same to the bit whether
  it is shown or not (`whatIsSentLeavesTheReceivedPictureAlone`).
- **Its colours** (`sentColourOf`) go from dark red to light orange, lighter at each step like the
  received ones. The closest two of the two maps are the darkest, 20 apart in CIELAB, and 14 and more
  to a simulated reader without red, green or blue cones. A paler orange came within 1 of the
  received yellow for the first two.
- **`InputLevel`** is the one absolute reading: the peak against the card's full scale, a warning
  for two seconds once a sample reaches it, and one after a second of exact zeros. What is sent has a
  peak of its own, shown while it is ("Sending, peak -6 dB of full scale").
- **The pixels** (`paintRow`, `WaterfallPanel`): the texture has one pixel for each of the
  display's, a row painted once from the levels between two lines and two bins, before they become
  colours. The picture moves a pixel at a time with the audio, one line behind it, at 12 pixels a
  second at the usual text size: slow enough for a burst and its answer together, some 13 s in the
  usual window. The panel fills whatever width it is given.
- **Its height** is what the log with a message open and four entries over it (`logRoom`) and the
  readings leave; in a small window it gives way first. The operator drags the edge under it, and a
  double click there undoes that. The height is not kept past the window. The header over it has one
  height in every state, so the picture never moves by itself.

## What a look costs

On the frontend's thread, an Apple M4, Release, 25 frames a second, without the renderer:

| ms of processor a second | usual window | two pixels a point |
|---|---|---|
| spectrum, of it the speckle filter 1.2 | 1.9 | 1.9 |
| constellation's pixels, while it shows, its rings not counted | 1.9 | 6.4 |
| the whole window, a 64QAM file coming in | 5.8 | 12.3 |
| the whole window, sending that file | 3.0 | 3.4 |
| the whole window, nobody calling | 2.6 | |

The most is 1.2 % of a core; with the computer slowed on an empty battery everything took three to
four times as long.

## Open

- **Two dials before the core's first step.** The engine's events do not say which dial they are of,
  so the end of one given up at once ends the next one in the tracker, and what that one carries can
  be deleted from the log although it goes on the air. The events need the dial's number.
- The operator's PTT (CAT, RTS/DTR): `audio` has none yet, so a station keys by VOX.
- An incoming caller's name: the engine's events carry the 24-bit address alone. A station dialled
  before is known by name; any other shows none.

## Tests

`tests/app`: two controllers over `sim::Air`, VOX both ways, run in simulated time: messages and
files each way in separate calls, a call nobody takes, crossed calls, a hang-up mid-transfer, a stop,
a lost card, refused commands, a file whose receiver raises the speed, the constellation a file
comes on; the settings' refusals and their file. `thisMachine()` opens real devices and is not run in
a test.
`test_spectrum`: a carrier's bin and leakage, a chirp followed, one picture from -40 to +10 dB of
gain, noise calmed while a weak carrier and a weak chirp stay. `test_heard_audio`: a full queue,
clipping, silence. `test_sent_audio`: a sent chirp and a real OFDM burst where they belong, no line
of both, and the received picture untouched.
`test_constellation_image`: a dot on its value at any size and crisp, none from outside the square,
64QAM's clusters apart, one picture whatever was painted before, a ring as light wherever it falls.
`gui_pictures` draws the window's main states in memory over two simulated stations, among them each
constellation, one on a fading path, one at 500 Hz and a member that did not decode, at its usual
and its least size and at two pixels a point, drags the waterfall's edge and double-clicks it back,
and leaves its pictures in a folder when given one; `ultra_gui --self-test` draws a few frames over
a computer with no sound card. `gui_clicks` marks and deletes log entries by mouse and key, with no
window.
