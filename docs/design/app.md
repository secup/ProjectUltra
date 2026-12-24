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
a lost card, refused commands, a file whose receiver raises the speed; the settings' refusals and their file. `thisMachine()` opens real
devices and is not run in a test.
`gui_pictures` draws the window's main states in memory over two simulated stations, and leaves
their pictures in a folder when given one; `ultra_gui --self-test` draws a few frames over a computer
with no sound card. `gui_clicks` marks and deletes log entries by mouse and key, with no window.
