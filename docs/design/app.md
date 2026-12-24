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
- **Closing** it stops the station first; closing again stops it at once.
- **Words and files** (`app/words.hpp`, `app/files.hpp`) are every frontend's: the state in words,
  the settings' folder, a received file saved only where the operator says, never over another
  unasked.

## The waterfall

A picture for the operator to tune the radio and judge the band by. Nothing in the station decides on
it, or on anything computed for it.

- **The way there.** The card's callback copies each period into a queue (`HeardTap`, `SpscQueue`)
  and never waits: when nobody has taken audio for two seconds, more is dropped, and the next block
  says so (`HeardBlock::gap`). The station's own work is the same whether anybody looks
  (`aStationNobodyLooksAtDoesTheSame`). `StationController::takeHeard()` is any frontend's.
- **`Spectrum`** runs on the frontend's thread. A transform sees 85 ms through a Kaiser window
  whose leakage 35 Hz away is under -60 dB, every 17 ms, and is padded to twice its length: bins
  5.9 Hz apart, a carrier about 23 Hz wide. A line, twenty a second, averages six transforms. That
  brings one transform's 5.6 dB of noise under 3.3 and follows a connect chirp to within 110 Hz. The
  drawn spectrum averages 0.3 s more, and each bin a little with its neighbours.
- **The floor** every level is over is the median power of the station's band in the quietest
  hundredth of the last 30 s of lines, longer than the longest burst, so a signal that fills the band
  does not become its own floor. No level is absolute: the picture is the same at any input gain. A
  radio turned up in mid-session shows a bright picture until the old floor is 30 s past.
- **The band** is marked at the outer edges of its first and last OFDM carriers (`carriedSpan`, from
  `phy::ofdmOf`).
- **The station's own transmission**, and the time its radio takes to hear again (`deafAfter`), is a
  plain dark red, and counts for neither the floor nor the level.
- **`InputLevel`** is the one absolute reading: the peak against the card's full scale, a warning
  for two seconds once a sample reaches it, and one after a second of exact zeros.
- **The pixels** (`paintRow`, `WaterfallPanel`): the texture has one pixel for each of the
  display's, a row painted once from the levels between two lines and two bins, before they become
  colours. The picture moves a pixel at a time with the audio, a text's height a second, one line
  behind it. The panel fills whatever width it is given.

## Open

- The operator's PTT (CAT, RTS/DTR): `audio` has none yet, so a station keys by VOX.
- An incoming caller's name: the engine's events carry the 24-bit address alone. A station dialled
  before is known by name; any other shows none.

## Tests

`tests/app`: two controllers over `sim::Air`, VOX both ways, run in simulated time: messages and
files each way in separate calls, a call nobody takes, crossed calls, a hang-up mid-transfer, a stop,
a lost card, refused commands, a file whose receiver raises the speed; the settings' refusals and
their file. `thisMachine()` opens real devices and is not run in a test.
`test_spectrum`: a carrier's bin and leakage, a chirp followed, one picture from -40 to +10 dB of
gain. `test_heard_audio`: a full queue, clipping, silence.
`gui_pictures` draws the window's main states in memory over two simulated stations, at its usual
and its least size and at two pixels a point, and leaves their pictures in a folder when given one;
`ultra_gui --self-test` draws a few frames over a computer with no sound card.
