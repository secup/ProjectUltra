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
  lengths, so 500 Hz members, over five times as long, stay as many members as wideband ones. Members in
  sequence average; only when none comes does the picture darken, and at 1/256 it is gone. Another
  modulation starts afresh.
- **Cost, on the frontend's thread:** 0.25 to 1.2 ms a member, 7 to 25 us a look (Apple M4).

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

## Open

- The operator's PTT (CAT, RTS/DTR): `audio` has none yet, so a station keys by VOX.
- An incoming caller's name: the engine's events carry the 24-bit address alone. A station dialled
  before is known by name; any other shows none.

## Tests

`tests/app`: two controllers over `sim::Air`, VOX both ways, run in simulated time: messages and
files each way in separate calls, a call nobody takes, crossed calls, a hang-up mid-transfer, a stop,
a lost card, refused commands, a file whose receiver raises the speed, the constellation a file
comes on; the settings' refusals and their file. `thisMachine()` opens real
devices and is not run in a test.
`gui_pictures` draws the window's main states in memory over two simulated stations, and leaves
their pictures in a folder when given one; `ultra_gui --self-test` draws a few frames over a computer
with no sound card.
