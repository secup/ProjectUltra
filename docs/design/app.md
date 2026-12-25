# app

## Purpose

What every frontend shares: the window, the host TCP interface and the command line build on this
one library, so a change here reaches all of them. It holds no modem logic and names no frontend.

## Interface

- **`app/operator_settings.hpp`:** `OperatorSettings`, in an operator's units (callsign, sound card
  names, VOX times, transmit level, band, how calls are answered, the duty rating).
  `planStation` turns them into the engine's settings and the card's, or refuses them in plain
  words. The window and `station_live` use the same check. The optional `fields` output names
  the settings behind the first refusal, including every active term in a joint timing limit.
  These names match the settings file even when the operator entered a value in the window.
  On success the list is empty.
- **`app/settings_file.hpp`** reads one `name = value` per line. Blank lines and lines starting
  with `#` after whitespace are ignored. A value can contain `#` and `=`. An unknown or repeated
  name or an unreadable value fails the file. `SettingsSource` keeps the original line for each
  setting so a refusal can point to the value out of range. Overrides drop their source entry.
  `createSettings` writes commented defaults from the same list of fields as `saveSettings`
  and refuses even an empty existing file. An ordinary save still replaces the file.
  A device number counts from one in its direction's list. Only the full unique name is saved.
  `name:2` names a card called 2. Only settings the station acts on appear in the file.
- **`app/station_controller.hpp`:** `StationController` owns the settings, the sound card and the
  `StationCore`. Commands: `configure`, `start`, `stop`, `stopAtOnce`, `sendText`, `sendFile`,
  `call`, `hangUp`, `setAnswering`, `acceptCall`, `refuseCall`. `update()` takes what the station
  did; `snapshot()`, `callers()`, `log()` and `notices()` show it.
- **`app/contact_log.hpp`:** every message and file, sent or received, and what became of it:
  queued, sending, delivered, or failed and why.
- **`app/outbox.hpp`:** `Outbox`, what waits to be sent and what of it a call has a hold on
  (`StationController::outbox()`).
- **`app/received_constellation.hpp`:** `ReceivedConstellation`, the OFDM constellation being
  received, ready to draw (`StationController::constellation()`).
- **`app/radio.hpp`:** `Radio`, the card and the switch that keys the radio, opened and closed as one.
- **`app/card.hpp`:** `Card`, a sound card that runs or says why it does not (lost, moved, stalled,
  a bad period), and `Machine`, what a station needs of its computer: its cards, its transmit switch, its
  threading, a seed. `thisMachine()` is the real one; a test gives the simulator's.

## Threads

One frontend thread calls the controller. The card's callback goes straight to `StationCore`, which
never waits for a look (engine.md, Threads). A lost card is seen at the next `update()`.

## The outbox

`Outbox` holds what the operator queued for each station, and knows how much of it the core has. The
core takes and drops items in its own steps, a moment behind the frontend, so the outbox moves an
entry only on the core's word:

- **Queued** entries go to the core at once while the station is on, in the log's order. One queued
  during a call so goes at this station's next turn of it, whoever placed the call.
- **`ItemsTaken`** says how many of the first ones a call's sender took: those are Sending. A call
  that ends without it leaves the queue as it was.
- **A batch** is what one call's stream has room for (`link::BatchRoom`, the engine's own rule), on
  each item's encoded size, which is worked out once, when it is queued.
- A station turned off takes its core's queue with it; the next one is handed the entries anew.

Deleting and sending again:

- **`remove`** takes entries off the log. One a call carries, or has announced and is about to take,
  is refused, and all those asked for with it: the operator hangs up first. `removeQueued` takes
  every queued entry, or one station's, and a notice says how many the call under way kept.
- **A deleted entry is never sent unnoticed.** The core drops all it holds for that station
  (`dropItems`), and the entry leaves the log when `ItemsDropped` confirms it. What stays is then
  handed anew, in the log's order; nothing for that station is handed before. When a call's sender
  was faster, the entry stays, Sending, and a notice says so.
- **A full command queue removes nothing.** The log changes only for drops the core was given.
- **`sendAgain`** queues a copy of what was sent, delivered or not, as a new entry; the old one stays.
- An entry's id is never given again, so a frontend may keep ids across a deletion.

## The tracker

`CallTracker` reads the engine's events and decides nothing. It guesses nothing either: each call
placed has a number of this side's own, never used twice, and every event names the one it is of.

- **A dial** ends once: not taken, ended, crossed by the other's call, which is answered first, or
  not placed at all because another call was up. Only that last one leaves the call under way alone.
- **A batch** is found again by its dial and turn, or by its seq in a call that came in, which has no
  number. Each of its entries has one outcome: delivered, in order, or failed with the reason, and
  that may follow the end of its call. One call can carry several batches, from either station.
- A failed entry may still have arrived: only the receipt was lost.
- **Names.** A caller's callsign comes from the engine once it is proven, with the item received or
  the station's status. Until then the state names nobody, and "connected to" is not said.

## The constellation

`ReceivedConstellation` turns the engine's `MemberPoints` (engine.md, The constellation) into what a
frontend draws. It names no modulation: the ideal points, the view and the smoothing all come from
phy's table and the points.

- **`latest()`** is the newest member's points and measurements, or null when there is nothing to
  show: no member yet, a robust frame decoded since, the station off, or the last member faded. A
  frontend then says there is none.
- **`density()`** is a 256 x 256 texture of values in [0, 1], for a square of `reach()` around the
  origin. That reaches past the outermost ideal point by as far as its nearest neighbour stands.
  Each point is shared among the four cells around it and the whole blurred by a Gaussian. Its width
  is the usual rule for a density from samples (the scatter, from the median error, times
  n^(-1/6), n the points an ideal point has), at least 1.25 cells so that no dot shows the grid. The
  blur widens a drawn cloud by 6 % (QPSK) to 14 % (64QAM): the raw points and the EVM are the
  measure.
- **Time** is the station's clock. A member comes up over 0.25 s and fades by e in two of its own
  lengths, so 500 Hz members, over five times as long, stay as many members as wideband ones. Members
  in sequence average; only when none comes does the picture darken, and at 1/256 it is gone. Another
  modulation starts afresh.
- **In the window** it is a square right of the waterfall, as high as that and dragged with it
  (`HeardPanel`); Hide hides both. It takes at most two fifths of the width. Where fewer than eight
  text heights are left for it, 128 pixels at the usual size, the points of a dense constellation
  run together: the waterfall then has the whole width, as in the smallest window until its edge is
  dragged down. Without a member the same square says "No OFDM signal".
- **Its pixels** (`ConstellationImage`) are the display's own, one density value each, from a cubic
  B-spline between the cells, and only then a colour: the waterfall's map over the density's square
  root, which lifts the outliers out of the dark. The ideal points are thin rings, painted into the
  same pixels so that they are round on any renderer.
- **The caption** over it (`memberText`) gives the modulation, the EVM as "error -18 dB", and whether
  the member decoded. A warning about the input's level goes first where there is no room for both.

## Progress

`CallStatus::transfer` is the engine's count of the encoded stream (engine.md, Status), and names
the direction. A sender's stays at 0 until the other station's first receipt, and says that it waits
for one: a bar there would show a guess. A receiver has no whole to compare with when the turn
announced no size, and no bar.

`forecast(to)` is how long the next call to a station should take with what waits for it
(`engine::expectedSend`), at the SNR that station was last heard at, in a call or calling. Never
heard, the time is not known, and the words say so. It reads the sizes the items were encoded to when
queued and encodes nothing, and is worked out again only when they, the SNR or the settings change.
How soon the other station hears again after its own signal is not known before a call: it is
taken to be as soon as this one.

## Answering

A station answers nobody until its operator says so: Off, Ask or Automatic (session.md). Asked,
`callers()` lists every station that calls, with its callsign, how it is heard, its band and the
least time left before it calls again. No operator can answer inside the reply window, so an accepted
caller is answered at its next call, and stays listed until then. The operator's word goes to the
engine with the call's seq and band, so it never answers a later call of the same station. A refused
caller is not shown again while it goes on calling.

A settings file written before a station could ask says `take_calls = yes` or `no`: read as
Automatic and Off, and saved in the new form.

## Keying

The radio is keyed by its VOX, a serial port's RTS or DTR, or a running rigctld (audio.md, PTT): one
setting, from which the station's timing follows. `Radio` holds the card and the `PttLine` that
follows its PTT, for the window, the host interface and `station_live` alike, and lets the switch go
before the card stops.

Only the selected keying method sets the timing. A station on VOX keeps the command latency,
switching time and tail in the file without checking their ranges or converting them to samples.
Command keying treats VOX attack and hang the same way. Changing methods checks the values
that come into use. Every value must still parse when the file is read.

- **A radio that does not answer its release** may be transmitting: `may_transmit` stands and every
  frontend says "Unkey the radio by hand" above all else. The station ends its call but does not turn
  off by itself, since its line goes on trying. Stopped at once, it waits up to three seconds for a
  release, and a warning still true stands after the station is off, until the operator says the
  radio is released or the next start releases it. The window does not close on its own over it.
- **Any other fault** of the switch turns the station off, as a card's does, with the reason: the
  radio was released.
- **How long a command takes** is assumed until measured: `slowest_command_ms` is the longest so far,
  shown by the settings beside the value the operator can set.
- **A key-down** longer than the protocol's longest and the radio's own timing, by a second, is cut:
  something is wrong with the station.

No test opens a port: `Machine::open_ptt` is a test's own switch there.

## Recording and keeping a call open

Both are off until the operator says so. `recording` writes all that is heard and played into files in
the folder chosen (audio.md, Recording); without a folder the settings are refused. The state says
that it runs, how much a slow disk lost, and that it stopped when the folder took no more. The
station runs on either way.

`keep_open` goes with each call this station places: the call stays up once its items are received,
and what either station queues then goes at its next turn (link.md, Turn hand-over). The station that
calls decides; one that is called takes part in either case.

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
  and never waits: when nobody has taken audio for two seconds, more is dropped, and the next block
  says so (`HeardBlock::gap`). The station's own work is the same whether anybody looks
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
- **The station's own transmission**, and the time its radio takes to hear again (`StationCore::hears`), is
  a plain dark red, and counts for neither the floor nor the level.
- **`InputLevel`** is the one absolute reading: the peak against the card's full scale, a warning
  for two seconds once a sample reaches it, and one after a second of exact zeros.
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
| spectrum, of it the speckle filter 1.1 | 1.9 | 1.9 |
| constellation's pixels, while it shows | 2.1 | 6.4 |
| the whole window, a 64QAM file coming in | 5.1 | 10.3 |
| the whole window, nobody calling | 2.5 | |

A constellation's member costs 0.25 to 1.2 ms besides, once, when it comes. The most is 1 % of a
core; with the computer slowed on an empty battery everything took three to four times as long, 5 %
at the most.

## Open

- A test of the radio's switch: its button has its place in the settings, and does nothing yet.
- `station_live` cannot ask its operator about a caller: it answers all or none.

## Tests

`tests/app`: two controllers over `sim::Air`, VOX both ways, run in simulated time: messages and
files each way in separate calls and in one kept open, a call nobody takes, crossed calls, a dial
refused for another call, a hang-up mid-transfer, what is deleted during a call, a stop,
a lost card, refused commands, a file whose receiver raises the speed, the constellation a file
comes on; the settings' refusals and their file. `thisMachine()` opens real devices and is not run in
a test.
`test_keying`: a switch of the test's own, that fails and hangs. `test_recording`: a folder written
to, and one that cannot be. `test_outbox`: a core that answers late, spoken for by the test.
`test_spectrum`: a carrier's bin and leakage, a chirp followed, one picture from -40 to +10 dB of
gain, noise calmed while a weak carrier and a weak chirp stay. `test_heard_audio`: a full queue,
clipping, silence.
`test_constellation_image`: a dot where it belongs at any size, no trace of the
cells, a ring as light wherever it falls.
`gui_pictures` draws the window's main states in memory over two simulated stations, among them each
constellation, one on a fading path, one at 500 Hz and a member that did not decode, at its usual
and its least size and at two pixels a point, drags the waterfall's edge and double-clicks it back,
and leaves its pictures in a folder when given one; `ultra_gui --self-test` draws a few frames over
a computer with no sound card. `gui_clicks` marks and deletes log entries by mouse and key, with no
window.
