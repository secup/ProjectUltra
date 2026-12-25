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
  On success the list is empty. `checkSettings` is what may be kept: the same, but for a callsign or a
  sound device not chosen yet, which only starting asks for. `configure` asks it while the station is
  off: one who only listens has no callsign and no output.
  **No station runs on a sound device nobody chose:** an empty `capture` or `playback` is refused.
  The system's default is the computer's microphone and loudspeakers, and a station on it would play
  its signal into the room while the radio stays silent. Whoever wants that device names it. A card
  that opened any other device than the one named is closed again (`openedAsNamed`).
  A station made here listens before it calls (engine.md, Listening first) unless `listen_first` is
  off, and every frontend says so for as long as it is off.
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
  `sendData`, `call`, `hangUp`, `abort`, `sendOwedIdent`, `setAnswering`, `acceptCall`, `refuseCall`. `update()` takes what the station
  did; `snapshot()`, `callers()`, `log()` and `notices()` show it.
- **`app/event_feed.hpp`:** `EventFeed`, what the station did as one stream, in order
  (`StationController::events()`).
- **`app/contact_log.hpp`:** every message and file, sent or received, and what became of it:
  queued, sending, delivered, or failed and why.
- **`app/outbox.hpp`:** `Outbox`, what waits to be sent and what of it a call has a hold on
  (`StationController::outbox()`).
- **`app/received_constellation.hpp`:** `ReceivedConstellation`, the OFDM constellation being
  received, ready to draw (`StationController::constellation()`).
- **`app/radio.hpp`:** `Radio`, the card and the switch that keys the radio, opened and closed as one.
- **`app/monitoring.hpp`:** `Monitoring`, the station as one that only listens, and `HeardList`, what
  it heard ([monitor.md](monitor.md), What a frontend does).
- **`app/radio_reader.hpp`:** `RadioReader`, where the radio on CAT stands while the operator only
  listens: read, never keyed, released or set.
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
- **An entry that can never go** is refused when it is queued, with the reason: for this station
  itself, too large, or a file whose name cannot be sent. Only the first can come true later, when
  the operator takes another callsign: the entry then fails, with that reason, and the others go on.
  A full command queue is no reason: the entry waits for the next look.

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
- **Names.** A caller's callsign comes from the engine once it is proven, in an event of its own
  that is kept however late it is read. Until then the state names nobody, and "connected to" is not
  said.

## Events

`events()` opens a reader of its own; it gets everything the station does from then on, each event
once, in the order it happened. A frontend that must pass each change on, as a host interface does,
reads this; one that draws the state anew reads the snapshot. It is never polled out of a state, so a
frontend that looks away for a minute reads the same story as one that looks all the time.

- **A call** has a number, whoever placed it. Its first word is `Calling`, or `Connected` when it
  came in, and it has exactly one `Ended`, with the reason. A call that came in and was never
  confirmed was never told of.
- **`Connected`** says whether this station placed the call. The callsign of one that came in may
  not be known yet: `Named` follows once it is.
- **Items.** `Turn` starts this station's batch, and `Item` gives each entry's way: Sending, then
  Delivered or Failed. A failure can follow the end of its call. `Received` comes before that end,
  however many waited for a frontend that did not look. Each is booked to the call it names itself, by its station and seq, so neither a late
  look nor a missing event puts it in another call.
- **An offer** is a caller, its call's seq and its band. It ends in one `OfferGone`, or in its
  caller's `Connected`. `acceptCall` and `refuseCall` take the offer itself, so that a late word
  never answers a later call.
- **`IdentSettled`** answers `sendOwedIdent()`, once for all asked for until then and behind the end of
  the call it is owed for: the ID is on the air whole, or none was owed; with `ident_owed`, it did not
  go out.
- **`Keyed` and `Unkeyed`** come from the card's own thread (`KeyEdges`), which notes each edge with
  its time; the frontend's thread puts it in its place among the engine's events. They are the
  station's own transmission, not the radio's: whether that followed is `may_transmit`. Keyed by VOX,
  the sound's start and end stand for them, without the VOX's hang.
- **Not told, because the engine does not say it:** why a call ended when nothing was under way
  (`Over`: the other station hung up, it was lost, or all was done), and when the other station
  takes its turn.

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
  dragged down. Without a member the same square is dark, with no rings and no axes, and says why in
  small letters (`noMemberText`): "No signal" in a call whose mode is OFDM, while the
  station sends too; else "Not OFDM" of what is heard, and nothing while the radio does not hear.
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
- **The caption** over it (`memberText`) gives the modulation, the EVM as "EVM -18 dB", and whether
  the member decoded. A warning about the input's level goes first where there is no room for both.

## Tuning

`tuningOf(call)` is how far off the contact's other station is heard, by its newest decoded frame,
and `tuningText` says it: "+7.3 Hz, corrected". In the window it is
the row Frequency Offset.

- **Above 0** the other station is heard above this radio's frequency; it reads this one as far below.
- **Corrected** is always true of it: a frame decodes only once its offset is removed. A frame that
  failed changes nothing.
- **Another station's frame** never counts. Once this station's request is out, the receiver accepts
  only the called station's frames (`session::ControlCheck`); what was heard while the engine still
  held the call back is left out by the tracker.
- **Outside a contact, or before anything decoded in it,** there is no value and no row.
- **Retuning** is asked for in amber, "+62.0 Hz, retune", though that too is corrected: from
  half of the range sync searches a chirp over (`sync::kMaxChirpCfoHz`, 100 Hz in both bands), so
  from 50 Hz: either radio may then still move as far again before calls are missed.

## Progress

`CallStatus::transfer` is the engine's count of the encoded stream (engine.md, Status), and names
the direction. A sender's stays at 0 until the other station's first receipt, and says that nothing is
confirmed yet: a bar there would show a guess. A receiver has no whole to compare with when the turn
announced no size, and no bar.

Three numbers for a host interface, each with its source:

- **SNR:** `CallStatus::snr_db`, the last decoded frame's, in dB over the noise in 3 kHz. It is how
  this station hears the other, never how that one hears it.
- **`Speed::rung_bps`:** what the call's present rung carries with nothing lost, turnarounds
  counted. It moves with the rung, before anything is received.
- **`Speed::measured_bps`:** what was received whole, over the time since the transfer first showed.
  It moves at each receipt, and stands between two transfers of a call; another call
  (`CallStatus::number`) starts from nothing, however long nobody looked.

Both speeds count bits of the encoded stream, compressed: a text moves faster than they say. Outside
a call there is neither.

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

From this station's answer until the call is up there is no call to tell of: the phase stays Idle and
`CallStatus::answers` says so. The window then reads "Incoming Call", and `hangUp()` takes the
answer back.

`answering()` is what a call gets now, from the engine's own state. After an abort that is Off while
the setting stands; `setAnswering(settings().answering)` puts it back.

## Listening before a call

A station listens before it calls (engine.md, Listening first) unless the operator turned that off.
`StationSnapshot::frequency` is the engine's reading and, while a call or the station ID waits, for
how long; it is absent while listening is off.

- **The words** (`channelText`, `waitingText`): "Channel Busy: 1450 Hz, 12 dB over the noise", and of
  a call that waits "Channel Busy, 8 s", the signal then in Call Anyway's tooltip. A signal that fills
  the band has no frequency, and is named by its kind. Clear reads "No Signal Heard", never that the
  channel is free: some signals the sensor cannot hear.
- **Behind a call that still ends** (`StationSnapshot::call_waits`, session.md, Air time still owed to
  the previous call) the words are "Closing Previous Call, 38 s", counting down, without seconds
  while the end is not known. They come before the channel's, and Call Anyway is not offered: no
  word of the operator's shortens that wait.
- **`hangUp()`** takes a waiting call back with nothing sent. **`callAnyway()`** lets the one being
  placed go, its retries too, whatever is heard; the next call listens again. In the window it has
  Call's place while the call waits.
- **There is no bound** on a wait: the operator sees it and ends it. After 10 s of digital silence the
  call ends by itself, `CallEnd::NoAudio`, and the notice names the audio input, not the
  other station.
- **"Channel Check Off"** stands over the call, in amber, as long as it is off, also while the station
  is.

## The audio input's channel

`input_channel` names the one the radio is on, from 1; 0 hears them all, averaged. Averaged with a
channel that carries nothing of it, the radio has half its level and the other's noise. The Audio
page offers Mix, Left and Right; a higher one, of an interface with more, is set in the
file. The monitor hears by the same setting.

## New settings

`configure` works on a station that is on, if it is idle: the station is closed and opened again on
the new settings, sound card and all, and answers as it did, also when its operator had stopped it.
It is refused during a call, while anything is still going out, and while the station owes its ID,
which it would forget.

An operator who will not transmit any more, with the antenna gone or on a wrong frequency, is never
held by an owed ID: `stop()` turns the station off without sending it, also when it was asked for
and still waits, and new settings are then free. The refusal names that way out, and a notice says
that the ID was not sent.

A station has one callsign. Answering under a second one is not possible yet: the engine and the
session take one (`StationSettings::callsign`), whose key checks every frame to this station, which
its answers carry, and which it gives as its ID.

A settings file written before a station could ask says `take_calls = yes` or `no`: read as
Automatic and Off, and saved in the new form.

## Keying

The radio is keyed by its VOX, a serial port's RTS or DTR (audio.md, PTT), or its own command, CAT
(rig.md): one setting, from which the station's timing follows. `radio` names the radio CAT reaches,
in the texts `rig::RadioSettings` takes. A radio keyed by CAT must be named; one keyed by VOX, RTS or
DTR may be, and CAT then only reads and tunes it. `keying_port` is one port for both: RTS and DTR are
then lines of the CAT port itself. A keying interface on a port of its own is keyed there, and
`cat_port` names the radio's. Without Hamlib the build leaves `app` out.

`Radio` holds the card, the `PttLine` that follows its PTT, and the radio on CAT, for the window, the
host interface and `station_live` alike, and lets the radio go before the card stops. `open` takes
the card; `connect` reaches the radio, which on CAT may take seconds. The controller then does it on
a thread of its own: `start()` returns at once, `Power::Connecting` stands until `update()` finds the
station On, or Off again with the reason in `takeRefusal()`. Stopped meanwhile, it never runs.

A radio on CAT is in the snapshot as `rig::RadioState` has it, for every frontend. A silent one is
shown with its error and its last frequency, and the station goes on: what cannot be keyed ends it.

- **A call waits for the radio first, and for the frequency after it.** A station that listens first
  asks where the radio stands as the operator calls, since the knob may have been turned; then, some
  tenths of a second as a rule, the radio is ready (`rig::Radio::readyToCall`). The call is Calling
  meanwhile, with `waits_for_radio`, and can be hung up or stopped. After three seconds, on an alarm,
  or when another station's call comes first, it is given up: `takeRefusal()` says why, and the
  events tell of its one end (`CallEnd::NotPlaced`). Every dial passes the same gate (`place`), at
  once or after its wait.
- **A radio on another frequency or mode is listened to anew** (`Radio::followDial`,
  `StationCore::frequencyChanged`), once the radio itself has confirmed it, by a command or by its
  own knob. The first look after a start is no change. No call is placed until the station knows.
- **While a call waits for the frequency the radio goes on being asked** (`Station::use`), as long as
  its first key-down is further off than a caller's answer: nothing must be heard for seconds before
  it. So an operator who turns the knob to a free frequency has the listening start anew there, and
  the call goes out there. In its last 0.9 s, and before a call's later key-downs, which may come as
  soon as the frequency is clear, nothing is asked: a read would hold the key-up. `callAnyway()`
  waits for a read under way. A radio that turns out to transmit ends the call, `NotPlaced`.
- **New settings leave the radio's connection open** where they name the same radio and port
  (`RadioConnection`): opening a port may pulse its lines, and so key the radio. Another radio is
  reached as at a start, and the first one is let go before that.
- **`tuneRadio`** sets the frequency, the mode or both, with the station on and no call up.
- **`testRadio`** keys the radio for a moment with no sound, the station off, once the operator
  has said that it may (`RadioTest`). It asks only for what keys the radio (`planRadio`, which
  `planStation` shares): the callsign and the sound devices may still be missing. It is the
  station's own path, a `Radio` whose card plays nothing: 0.4 s from the radio's answer, released
  no later than 0.9 s after the key-up was sent, or as soon as a slower command returns.
  `Power::Testing` stands meanwhile. The result says what happened, how long the slower command
  took and what the radio reads after. VOX has nothing to test. While the monitor has the station's
  place it is refused, and no monitor starts during a test.
- **While the test keys it, the radio is asked whether it transmits** (`rig::Radio::transmitsNow`),
  again until it says so or the 0.4 s are over, and twice at least before a no is believed. An
  answer that takes longer is waited for within the 0.9 s, and one that hangs keeps no release from
  its time (rig.md, The test of the keying). A radio that took the command and says that it did not
  transmit is `RadioTestVerdict::Unsure`, shown amber, with the usual reasons: its USB SEND menu,
  its mode, transmit inhibit. Of a radio that cannot be asked, and of a line of the CAT port, whose
  state might pass for the radio's, the operator is told to check the radio.
- **After its release it is asked until it is sure** (`RadioState::receives`, or its alarm): one good
  answer may be of the moment before. A radio that stays unsure is `Unsure`, and to be checked.

Only the selected keying method sets the timing. A station on VOX keeps the command latency,
switching time and tail in the file without checking their ranges or converting them to samples.
Command keying treats VOX attack and hang the same way. Changing methods checks the values
that come into use. Every value must still parse when the file is read.

**The card's latency** enters every reply's timing, and no program can read it. Unset, the input's is
one period of the card, 10 ms, the least it can be, and the output's the card's own buffering, 30 ms.
The output's may be next to nothing, so all of it is spread (audio.md, Playout).
A station that takes them longer than they are answers too early, perhaps while the caller is still
deaf. Taken shorter, the reply is only late by as much. Over two virtual cables on a Mac a round trip took 107 to 143 ms, a value of
its own each time the cards opened; at 30 ms each way the stations had counted on 120.

- **A radio that does not answer its release** may be transmitting: `may_transmit` stands and every
  frontend says "Radio may be transmitting. Unkey it manually." above all else. The station ends its
  call but does not turn off by itself, since its line goes on trying. Stopped at once, it waits up
  to three seconds for a release. A warning still true then stands until the operator says that the radio is released:
  nothing else ends it, neither other settings nor closing the window again, which stays open and
  says why. No station starts before that, on this radio or another. A start that fails says the
  same of a switch that did not answer.
- **A radio on CAT warns by itself too** (`rig::RadioState::alarm`): it says that it transmits though
  it was released, or it did not take a release. That raises the same `may_transmit`, with the radio's
  words in `alarm`, and ends when the radio has shown otherwise. As long as its switch answers, the
  station stays on, but places no call and does not tune. Once it is off, only the operator's word
  ends the warning, as above. A radio that cannot be asked whether it transmits can only warn of a
  release it did not take: its page says so, and to set the radio's time-out timer.
- **Any other fault** of the switch turns the station off, as a card's does, with the reason: the
  radio was released.
- **How long a command takes** is assumed until measured: `slowest_command_ms` is the longest so far,
  shown by the settings beside the value the operator can set.
- **A key-down** longer than the protocol's longest and the radio's own timing, by a second, is cut:
  something is wrong with the station.

No test opens a serial port: `Machine::open_ptt` is a test's own switch there, and CAT reaches a
rigctld that the test runs itself.

## Recording and keeping a call open

Both are off until the operator says so. `recording` writes all that is heard and played into files in
the folder chosen (audio.md, Recording); without a folder the settings are refused. The state says
that it runs, how much a slow disk lost, and that it stopped when the folder took no more. The
station runs on either way.

`keep_open` goes with each call this station places: the call stays up once its items are received,
and what either station queues then goes at its next turn (link.md, Turn hand-over). The station that
calls decides; one that is called takes part in either case.

## Stopping

`abort()` is the operator's stop, the window's red button: off the air by the card's next period, in
the middle of whatever is sent (engine.md, Abort). The call ends without a word to the other
station. The station stays on and listens, answers nobody, and may owe its ID: the window says both,
each with a button (`setAnswering`, `sendOwedIdent`). `sendOwedIdent` may follow an abort at
once: it is refused only when the engine did not take it. Whatever happens, it ends the transmission:

- **The control thread is behind:** the card's own thread cuts the transmission and does not wait.
- **The command queue is full:** the station is turned off.
- **The radio does not follow:** nothing more is played into it, its release is tried on, and
  `may_transmit` says so above all else.
- **The station is stopping already:** it is turned off now.


`stop()` answers no more, hangs up and turns the station off once `StationCore::settled()`, so the
last frame leaves the card. A closing call can hold that for minutes (link.md, Close), so there is no
time limit: the operator's `stopAtOnce()` cuts it. A card fault turns the station off at once, since
nothing more can go out. A receiver that dropped samples hears no more but still transmits, so the
call is closed first.

## The TNC

`src/app/tnc`: the program `ultra_tnc`, the operator's station for a host program that speaks the
VARA HF command interface over TCP. It runs the same `StationController`, settings file and
`Monitoring` as the window, and holds what a host says and hears and nothing of the modem. What each
command must do is the table in [tests/tnc](../../tests/tnc/README.md); this is what the station
makes of it.

- **Parts:** `LineReader` and `readCommand` turn bytes into commands. `Session` carries them out and
  tells the host what the station did, from `EventFeed` and the snapshot; it knows no socket and no
  clock. `Changes` is what MYCALL and BW change, `Outgoing` the host's stream, `KeptFiles` the files
  received. `Server` moves bytes between a `Session` and two TCP ports. `main.cpp` runs them, one
  thread, a look every 20 ms at the longest.
- **Settings:** all in the one file. `host_address` (127.0.0.1) and `host_port` (8300, data on the
  next port), `ident_after_abort` (on), `received_folder` (empty: files from the air are not kept).
  `planHost` checks the first two for the TNC alone, so a wrong one never keeps the window from
  starting: one of these four whose value does not parse stands at its default there, and the window
  names its line (`SettingsSource::host_fault`). The host's MYCALL and BW change the running station,
  not the file. Two settings are the interface's own: a call this station places is always kept open,
  and nobody is answered before LISTEN. The program refuses to start on a setting no station can run
  on, naming its line; only the callsign may be missing, for the host to give. Where there is no file
  it writes the commented defaults and ends.
- **One host at a time.** A command connection is the host from its first valid command on. It then
  takes the place of the last one, whose connections are closed, but for a data connection opened
  after the new command connection, which is the new host's. A program that only looks whether the
  ports answer changes nothing. A data connection waits for its host, stands through any number of
  calls, and gives way to another once it is closed. What a call brought and no connection took is
  dropped when the next call is up.
- **Who can connect.** There is no password. 127.0.0.1 keeps other computers out, not this one's:
  every program on it can transmit, and a browser would carry any web page's request to these ports.
  So a command connection that begins as an HTTP request is closed before it is anything, and a data
  connection that begins with an HTTP request to that very port, by its Host line, puts nothing in a
  call. Another address lets anyone who reaches it transmit, and the program says so.
- **A host that vanishes** (its command connection ends, or it leaves 1 MiB unread) takes its call
  with it: the call is hung up in good order, unsent bytes are dropped, nobody is answered any more
  and the monitor is left. A radio must not go on working for nobody. The hang-up is the orderly
  one, not an abort, so that the other station is told and hears the callsign.
- **MYCALL and BW** restart the station and are answered once it runs, which behind a radio on CAT can
  take seconds. What it runs on already is OK at any time. While it ends a call or owes its ID, a
  change is checked, answered OK and made afterwards: the ID goes out first, under the old callsign,
  again if the frequency stayed busy. A CONNECT waits for that change without a limit, an ABORT ends
  the wait, and LISTEN takes effect with it. With `ident_after_abort` off nobody sends an owed ID, so
  a change is WRONG until a call has carried the callsign.
- **A change no station runs on** is WRONG, and the station has its former settings again. Where OK
  was said before it failed, nobody is answered, and LISTEN and CONNECT are WRONG until a MYCALL or
  BW is OK. A station that does not come back is tried every 5 s, and at each command that needs it,
  which is WRONG as long as it stays off.
- **Other commands** that find the station busy are tried for 4 s. What a WRONG was about is in the
  program's own output.
- **ABORT** acts whenever the station has a call, answers one or transmits, also for a host that came
  after that call began. It waits for no other command: one that waits gets its answer first, WRONG,
  or OK for settings already taken. `BUFFER 0` if bytes waited, then DISCONNECTED. The station answers nobody until its ID
  has gone out (`ident_after_abort`) or was given up, within a minute, and then as the last LISTEN
  said. The window's red button never sends by itself: there an operator has just stopped the
  transmitter by hand.
- **PENDING** comes once the station answers a call, or on ACCEPT; then CONNECTED, once the caller's
  callsign is proven, or CANCELPENDING. The engine's state can be a step ahead of its events, so an
  answer whose call is up already still counts as one (`CallStatus::answers`). ACCEPT and REJECT are for the call that was shown and for no
  later one of the same station (`Offer`). A crossed call is DISCONNECTED, then PENDING and
  CONNECTED for the other station's.
- **Received files** go to `received_folder`, which must take one when the program starts. One it does
  not take later is kept in memory and tried every 10 s, and once more at the end.
- **Reports:** PTT from the station's own keying, SN and BITRATE as they change in a call, BUSY from
  the channel sense while `listen_first` is on, BUFFER, and IAMALIVE every 60 s. STATS says `none`
  for the frame counts, which the station does not keep.
- **What a program prints** (`app/program_output.hpp`, for the window and `station_live` too) goes out
  by a thread of its own: a terminal that is stopped or a log nobody reads costs the oldest lines, and
  a reader that is gone is no signal that ends the program. The end waits a second for it at most.
- **The end** (`app/stop_signals.hpp`, for `station_live` too)**:** the first signal hangs up and lets
  the last frame out, a second one stops at once; both leave the radio released. After
  Ctrl+C the second is the operator's to give. A first signal nobody at a keyboard gave counts as the
  second after a fixed time, for the system then kills the program, and a radio keyed by CAT would
  stay keyed: 15 s for SIGTERM and SIGHUP (a service manager may wait only 20 s), 2.5 s for a closed
  Windows console (some 5 s). The program ends by itself, with the reason and a failure code, when its station does; a radio that does not answer
  its release keeps it running and trying, and saying so.

**The stream.** The host's bytes go as contents with no name (link.md, metadata type 2) through the
outbox, 4096 bytes at most in each, which needs nothing new on the wire. They wait until the host has
written nothing for 0.5 s, or 2 s since the first, for one line written in pieces would else cost a
turn each. At most 64 KiB are taken and not yet confirmed; more stays in the host's connection.
`Outgoing` is the only place that knows this: a live stream in the engine (engine.md) takes its place
there.

- **Order, no loss, no duplicate:** the outbox keeps the order across turns, and the receiver takes
  each content once, whole. A content that fails ends the call in the engine, so no byte follows a
  hole. Messages and files keep their place between the bytes.
- **BUFFER** counts the host's own bytes until the other station has confirmed them, so 0 in a call
  means that all arrived. When a call ends otherwise, DISCONNECTED comes first and `BUFFER 0`, for
  an emptied queue, behind it.
- **What cannot be known:** when a call ends before a confirmation is heard, the last bytes may have
  arrived or not. The program says how many. Nothing is sent again in another call: that is the
  host's to decide.
- **DISCONNECT** lets everything written before it arrive first, and half a second more for bytes
  still between the two connections. ABORT cuts that short.
- **Not carried:** an end-of-stream mark. A host sees the end of the call only.

**The monitor.** MONITOR ON gives the card to `Monitoring`; each line is `MONITOR`, the time in UTC
and the words of the window's list. MONITOR SAVE needs a folder that a file can be made in: that is
tried.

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
- **The monitor** takes the station's place at a switch in the header, and a window without a callsign
  offers it ([monitor.md](monitor.md#the-window)). `Desk` holds the `Monitoring`; the callsigns it
  remembers are in `heard.callsigns`, beside the settings.
- **The settings** are on six pages (`SettingsPanel`): Station, Audio, Radio, Transmit &
  Recording, Monitor, and TNC, which the window keeps for `ultra_tnc` and does not use itself. A page shows what an operator must set; the times few ever do are under its
  Advanced bar, each beside its default, and show from the start only where one is not that. A page with a
  value no station may run on has its tab marked and says why, as `planStation` puts it: `faultsIn`
  asks `checkSettings`, `planMonitor` and `planHost` about the whole draft, and marks every page that holds one of
  the settings they name. The sound's latencies and the radio's times share one limit, so past it
  both pages are marked. Save then turns to such a page, if none is shown. No page scrolls at the
  least window size.
- **The radio's page** (`RadioPage`, `RadioChooser`) shows only the rows that the chosen radio has. Its
  radio is one of Hamlib's list, found by typing any part of its name; one this program cannot use, or
  that no command keys, says why. Another radio takes nothing over from the one before but a port of
  the same kind.
- **The radio's dial** is in the header (`DialPanel`), and only with a radio on CAT that has said where
  it is: grey once its reading is old, the mode amber where it is not an upper-sideband one. A click
  sets the frequency, as a number in MHz, kHz or Hz (`app/frequency.hpp`), and the mode. In the
  monitor it is only read. The title before it (`drawTitle`) takes the room that is left, on two lines
  where one is too narrow.
- **The log's entries** are marked by click, Shift and Ctrl or Cmd, and deleted by button or key. One
  queued entry, or what was sent and is done, goes unasked; several queued, or anything received, is
  asked about once.
- **Closing** it stops the station first; closing again stops it at once.
- **How it speaks.** Labels, buttons, headings and states are in Title Case, nouns or a verb and a
  noun, with the terms of radio and desktop software: Callsign, TX, RX, PTT, CAT, SNR, EVM. Notices,
  faults and refusals are one short clause in sentence case, the fault before what to do about it. A
  tooltip is one sentence, only where an operator could choose wrongly; explanations are the guide's.
  One thing has one name everywhere, the settings file's comments and the guide included. The
  monitor's traffic (`heardText`, `whatText`) is what the TNC sends its host too, word for word.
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
  transmits silence or does not hear yet (`StationCore::hears`), a plain dark red. A transform takes one's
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
  peak of its own, shown while it is ("TX Peak -6 dBFS").
- **The pixels** (`paintRow`, `WaterfallPanel`): the texture has one pixel for each of the
  display's, a row painted once from the levels between two lines and two bins, before they become
  colours. The picture moves a pixel at a time with the audio, one line behind it, at 12 pixels a
  second at the usual text size: slow enough for a burst and its answer together, some 13 s in the
  usual window. The panel fills whatever width it is given.
- **Its height** is what the log with a message open and four entries over it (`logRoom`) and the
  readings leave; in a small window it gives way first. The operator drags the edge under it, and a
  double click there undoes that. The height is not kept past the window. The header over it has one
  height in every state, so the picture never moves by itself.

## The window on the screen

SDL's own first choice on Windows, Direct3D 9, left the window black on a real computer, where
Direct3D 11, OpenGL and the software renderer drew it. So the window asks for Direct3D 11, and where
there is none takes any other but Direct3D 9, the software renderer last. `SDL_RENDER_DRIVER` in the
environment goes before that; the other systems keep SDL's choice.

`ultra_gui --check-window` tells whether a computer's renderer draws the window. It opens the real one for a
moment, with default settings and the station off, reads back what the renderer drew and compares
the mean colours of 24 x 18 areas with the same window drawn in memory by the software renderer. It
prints the renderer, the size, the scale and the verdict, and ends with 0 or 1. No sound card and no
port is opened, and no settings are read or saved. On Windows the program has no console: send what
it says to a file (`ultra_gui --check-window > check.txt`). CTest runs it on SDL's dummy display.

It does not see the screen. The picture is read before it is presented, and Direct3D 9 draws the
right one and loses it after that. So the check fails on that renderer by its name, and on any other
only a look at the window tells that the picture arrives.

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

- The TNC has not run against a real host program, on Windows, or on a real radio. CONNECT through a
  relay (VIA) and more than one callsign are refused.
- A test of the radio's switch: its button has its place in the settings, and does nothing yet.
- `station_live` cannot ask its operator about a caller: it answers all or none.

## Tests

`tests/app`: two controllers over `sim::Air`, VOX both ways, run in simulated time: messages and
files each way in separate calls and in one kept open, a call nobody takes, crossed calls, a dial
refused for another call, a hang-up mid-transfer, what is deleted during a call, a stop,
a lost card, refused commands, a file whose receiver raises the speed, the constellation a file
comes on; the settings' refusals and their file. `thisMachine()` opens real devices and is not run in
a test.
`tests/tnc`: the TNC's lines and commands, whole calls between two hosts over the simulated card,
the TCP connections on this computer's own address, the program itself with a reader that is gone or
stuck (`test_program.py`), and the driver of a host's transcripts against
`tnc_pair`, two such stations in one program.
`test_keying`: a switch of the test's own, that fails and hangs. `test_cat`: a radio on CAT, by rig's
fake rigctld. `test_recording`: a folder written
to, and one that cannot be. `test_outbox`: a core that answers late, spoken for by the test.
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
a computer with no sound card. `test_frame`: a black window, a missing panel and swapped colours
are no picture; a softer letter is. `gui_clicks` marks and deletes log entries by mouse and key, with no
window.
