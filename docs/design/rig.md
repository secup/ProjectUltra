# rig

## Purpose

The radio on CAT, through Hamlib (SPEC, standard 17): it keys the radio, reads its frequency and
mode, sets them, and lists the radios Hamlib knows. It never decides when to key: `audio::PttLine`
does (audio.md, PTT). It is the only module that sees Hamlib, and the build leaves it out where
Hamlib is missing.

## Interface

- **`rig/radio.hpp`:** `Radio::open(config, use, beside, error)` gives two ends of one connection.
  - `keying`, an `audio::PttSwitch` for `PttLine`. Every command, reads included, runs on the line's
    thread. The connection closes with the line.
  - `radio`, for the frontend, from any thread: `state()` (connected, frequency, mode, the
    reading's age, an error in plain words, `alarm`, `warning`), `refresh()`,
    `tune(frequency, mode)`, `readyToCall()`, and `transmitsNow(within)` for the test of its keying.
- **`Radio::openToRead(config, error)`** is for one who only listens. Every other opening sends the
  release; this one sends no PTT command at all, on any keying, nor when the connection is made
  anew. The lines of a CAT port are held as the settings say, as for a station.
- **`rig/radio_config.hpp`:** the radio as its operator describes it. `RadioKeying`:
  - `Cat`: the radio's own PTT command, on the input `RadioAudio` names where the radio can choose;
  - `Rts`, `Dtr`: a line of the CAT port itself, which one program can open only once;
  - `Elsewhere`: `beside` keys it (a line of another port), or its VOX does. CAT then only asks. A
    VOX station's `PttLine` keys nothing and gives the reads their thread.
- **`rig/radio_models.hpp`:** every radio with its maker, name, Hamlib's status, what it is reached
  by, and whether CAT can key it. Ports come from `audio::listSerialPorts`.
- **`rig/radio_settings.hpp`:** the same as text, for a settings page, a file or a command line.
  `radioConfigOf` reads the settings below, `radioNamed` one radio, `radioTitle` writes it.
- **`rig/radio_use.hpp`:** `radioUse(station)`, the one rule for when the radio may be
  asked. The frontend passes it as `use`.

A rigctld is Hamlib's network radio, `kRigctld`, at `host` and `tcp_port`: the same path.

## The settings

| Setting | Text | Left empty |
| --- | --- | --- |
| `radio` | Hamlib's number, the maker and model as listed, or the model alone | an error |
| `keying` | `vox`, `rts`, `dtr`, `cat` | `cat` |
| `keying_port` | a serial port; for a network radio `host:port`, `host` or `[IPv6]:port` | this computer, at the port that radio's server usually has |
| `keying_baud` | the serial port's speed | the radio's own |
| `keying_audio` | `data`, `mic` | the data input where there is a choice |
| `cat_lines` | `low`, `high` | `low` |
| `cat_port` | with `rts` and `dtr`: the radio's CAT port, as `keying_port`, where it is another | `keying_port` |

Capitals, blanks and dashes in a radio's name do not count: `ft891` is the Yaesu FT-891. A title or
name of several radios or of none is never guessed at: the error lists the radios of that name, or
the five nearest. `rts` and `dtr` with a radio are lines of its CAT port, unless `cat_port` names
that one: the config is then `Elsewhere`, and the frontend opens `keying_port` as `beside`. Without
a radio, `vox`, `rts` and `dtr` are `audio::openPtt`'s, with no CAT at all.

## How long a command takes

A switch may block for `audio::kLongestCommand`, one second. Hamlib's defaults for rigctld are ten
seconds and five repeats, so each connection sets them:

- `timeout` 400 ms an answer; `retry` and `timeout_retry` 0. The line repeats a release itself;
- `poll_interval` 0, or Hamlib asks the radio every second from a thread of its own, and
  `cache_timeout` 0, or an old reading passes for a new one.

After a timeout on a network connection the late answer would be taken for the next command's: a
release believed that never happened. The connection is dropped, and the next command makes a new
one. A serial port, which Hamlib empties before each command, stays open through silence and garbled
answers: opening it again would move its lines (`losesConnection`). Only an error of the port
itself, as when its plug is pulled, gives it up.

Hamlib's own connect has no time limit. `audio::TcpClient` connects first, within 300 ms, to the
address looked up at the start, and Hamlib is only sent where that was accepted. A new connection
that took too long leaves the command to the line's next turn, 50 ms later.

Measured against a fake rigctld (`noCommandTakesASecond`); on macOS Hamlib's own with its process
stopped agrees within 30 ms. The Windows machine was under load, and before `kAnswerConnecting` went
from 250 to 200 ms:

| The other end | macOS | Windows |
| --- | --- | --- |
| Answers at once | 0.06 s, of which Hamlib sleeps 0.05 s after the command | not measured again |
| Takes the command, never answers | 0.62 s: 0.4 s, and Hamlib sleeps 0.2 s as it closes | 0.64 s |
| Accepts the new connection, never answers | 0.74 s | 0.90 s, 0.75 s expected now |
| Dies in mid command | 0.22 s | 0.22 s |
| Is gone, the connection closed | under 1 ms | 0.31 s: a closed port is not refused at once |
| Is back: connecting and the release | 0.17 s | 0.17 s |

**A mode counts as set once it is read back.** Hamlib reports success without sending it when a
rigctld's mode lock is on, and may do so when the rigctld does not know the lock command, since it
then reads a variable it never set. So the mode is read before and after
(`aModeTheRadioDidNotTakeIsSaid`). That takes 0.62 s with a silent radio and 0.40 s with a rigctld
that does not know the lock: Hamlib reads a second line after the lock's, and a refusal has none.
Five things are asked for one mode, so a network radio needs five times its answer's delay, 0.28 s
at 50 ms each. It happens only on the operator's wish.

**A computer whose timers are late** adds to each of Hamlib's waits, and nothing here can prevent
it. On a hosted virtual Mac a plain sleep of 10 ms took up to 88 ms and one of 50 up to 195, and a
key command 0.06 to 0.19 s, the same with Hamlib 4.7.1 and 4.7.2 and with the same questions asked.
So the tests hold what is ours everywhere: how much is asked in one turn, the time that is given,
and what comes of it. The clock is judged only where a sleep of 10 ms ends less than 25 ms late all
through the test (`tests/on_time.hpp`).

**Not bounded by this:** a new connection asks about six things in turn, 200 ms each at most. A
rigctld that answers each in over 150 ms takes up to 1.3 s to connect again. One that takes longer
than 200 ms fails that connection, and each further try to release the radio waits twice as long, up
to the 1 s an answer that the first connection had (`aSlowFarEndIsReleasedOverANewConnection`). That
happens only after a failure, with the warning already standing, and the release follows. A serial port that is no
longer there costs 0.5 s on macOS and Linux, where Hamlib tries it once more, and nothing on
Windows. One that is there and cannot be opened, as when another program holds it, costs up to 2 s
on macOS and Linux; on Windows only one that fails between its two openings does. A serial radio's
backend may send several commands for one, each with its own timeout: `PttFault::CommandHangs` is
the net under both.

## The lines of the CAT port

Many radios' menus can key by DTR or RTS. A line left up on such a radio would transmit from the
moment of connecting, with no CAT release to end it. So `linkSettings` holds every line that does
not key: low, or high by `cat_lines` for an interface that takes its power from them
(`kCatLinesHelp` is the setting's text). What it does by system, read in Hamlib 4.7.1's source and
tried on no port:

| | macOS, Linux (`serial.c`) | Windows (`termios.c`) |
| --- | --- | --- |
| At the opening | The system's driver raises both lines on Linux, as Hamlib's own comment has it; taken to be so on macOS | Hamlib's `SetCommState` lowers both by itself |
| Unless told, Hamlib then | lowers the line that is its PTT, and leaves the others up | leaves them low |
| What our settings do | lower the others | nothing more with `low`; `high` raises them |

One line cannot be held: RTS of a radio with hardware handshake, 54 of Hamlib's models, the FT-891
and FT-991 among them. The port moves it by itself on every system, and Hamlib refuses the setting.
`RadioState::warning` says that its menu must not key by RTS.

**The pulse at opening** cannot be avoided from outside, and comes at every connection. On macOS and
Linux Hamlib sleeps 50 ms between opening the port and setting the lines, and 100 ms more after
setting one, before it lowers its PTT: a line is up for 50 ms at least, the PTT line for up to
150 ms. Holding the port first does not help on Linux, which raises the lines again at the second
opening. On Windows every connection is two openings: Hamlib opens the port and closes it to see
whether it is free, then opens it to use it. Whatever the driver does to the lines at an opening
happens twice, the second time until the first `SetCommState`: short, and no setting reaches it. On
closing, macOS and Linux are told to leave the lines as they are (`HUPCL` off).

**An open port is never opened again**: `HamlibLink::open` leaves it as it is, and a missed answer
is only told. A connection that was lost has to be opened again, by itself or for a key command, and
the pulse may have keyed the radio. So the next command is the release, whatever the station does by
then, repeated every five seconds until it is taken. Then the radio is asked twice, 0.3 s apart,
whether it transmits, even while the reads by themselves are paused. A radio keyed elsewhere is only
asked.

**The alarm** catches a stuck transmitter whatever its cause: at the opening and in turn with the
other reads the radio is asked whether it transmits, always after it was released. Two readings in a
row, since a VOX radio may still hang, set `RadioState::alarm`, which a frontend shows over all
else. For a radio it cannot ask Hamlib answers with what it last sent itself: `RadioModel::tells_ptt`
is false there, no reading is given, and only a release that was taken counts.

Two readings count as two when they are 0.3 s apart: nearer, both may see one relay that falls late.

**`RadioState::receives`** is the other certainty: the radio said twice in a row that it receives,
since it was last connected, keyed or released. One reading, or the lack of an alarm, is no word of
it.

**A release that was not taken** leaves a radio that may be transmitting. The alarm says so until a
release is taken or two readings in a row say that the radio receives, whatever else it answers in
between, and no frequency or mode is set before that. The operator's word that the radio is unkeyed
is the app's to ask for and to keep: here only what the radio did counts.

**Before the first connection** the operator:

1. sets the radio's USB SEND or PC KEYING menu to off, or to the line the settings name;
2. connects a dummy load, or turns the power to its least;
3. connects, and sees that the radio stays in receive;
4. only then keys the test transmission.

## The test of the keying

A radio may take the key command and transmit nothing: its USB SEND menu is off, its mode is wrong,
its transmitter is inhibited. `Radio::transmitsNow` asks it while it is keyed, which nothing else
does. The caller's thread asks, since the line's follows the station's PTT and `PttSwitch::rest` is
only for a released radio. One lock keeps the two apart, so a release waits for the answer, and
`within` bounds that wait with the release itself:

- the answer has what is left of `within` after a lost connection's 0.47 s, 0.4 s at most. A serial
  port is never lost by silence and has it all;
- with less than 0.1 s left, or a key command that took over half of it, the radio is not asked: an answer given up on a network
  connection costs the connection.

With a rigctld that hangs at this one question the radio is released 0.80 s after it was asked with
0.9 s given, and 0.52 s with 0.6 s (`aHangingAnswerLeavesTheReleaseItsTime` holds both). A far end
that hangs altogether takes no release either, and the line's fault says so.

`tellsWhenKeyed` is false for a radio keyed by RTS or DTR of its own CAT port: for some drivers
Hamlib answers with the line it raised, and that passes for no word of the radio's.

## When the radio is asked

A key-up waits for a read under way, and paying for that in `command_latency` would slow every
turn. So the radio is asked only while the station is idle: no call, no frame on its way in,
nothing left to send. From the last idle moment to the answer's key-up, on a station with no delays
of its own (`anIdleStationLeavesItsRadioTimeBeforeItAnswers`):

| Band | Answered at once (short call) | After the operator accepts (Connect) |
| --- | --- | --- |
| Wideband | 0.94 s | 6.05 s |
| 500 Hz | 1.05 s | 7.96 s |

`StationStatus::receiving` rises when the chirp's second sweep is known (engine.md, The status);
from the detector's verdict on it, 0.28 s and 0.13 s were left.

- **By itself**, twice a second, it is asked the frequency, the mode and whether it transmits, the
  frequency every other time. With `Answering::Automatic` (`RadioUse::Soon`) a read may take 0.45 s,
  half of `kAnswerRoom`. A longer or failed one stops the reads for two minutes, longer than a
  caller waits between two of its calls: no caller meets two. `refresh` starts them at once. A read
  that fails takes 0.62 s and is over before an answer is due, so reads keep the commands' own time
  limit: on a network connection a shorter one would only drop a slow radio's connection.
- **`RadioState::live`** is false once the frequency is over 2.5 s old, as in every call: a frontend
  shows it grey, with its age.
- **Behind a command that hangs** a key-up waits, since nothing stops a command inside Hamlib. Each
  answer has its 0.4 s, so only a driver that sends many commands for one, or a port whose system
  calls do not return, takes longer. Past one second the state says that the radio cannot be keyed.
- **What the operator asks for** (`refresh`, `tune`) runs whenever the station is idle, one command
  at a time. A caller answered in that moment may miss the start of the answer. A wish the station
  cuts short is dropped, and the state names what was not set: a tune cut in two leaves the new
  frequency on the old mode. That, a refusal and a mode not confirmed stand until the next wish. No
  second wish is taken before the first one's last answer.
- **Placing a call** is a key-up out of idleness: a frontend waits for `readyToCall()` first,
  true once no wish is left and nothing is under way; only then is the radio held for the call.
  Nor is it true after a first answer that the radio transmits: it is asked again 0.3 s later,
  which either raises the alarm, and the frontend places no call, or clears it.
- **A fault ends by a success of its own kind.** Silence ends with an answer, a release that was not
  taken as said above, a failed key-up with one that works, a wish's with the next wish. A good
  reading hides none of the others. The error shows them in that order.
- **`RadioState::connected`** says that the connection is open. An error beside it is a radio that
  did not answer the last time; it goes with the next answer.
- **A lost connection** that keys the radio is tried again at once and then every five seconds while
  idle: without it no caller is answered. Beside another keying path it waits for the pause to end
  too.

## Limits

- A rigctld whose radio has no PTT command still answers that it keyed it. Only a test
  transmission shows that.
- Setting an open port up again lowers both lines on Windows, and so would unkey a radio keyed by one.
  Nothing here sets an open port up again, and a lost one is opened again only to release the radio
  or while it is released.
- The input can be chosen by CAT on the 13 models whose driver has both PTT commands and through a
  rigctld (`RadioModel::chooses_audio`). There the data input is the default. All others, the
  FT-891, FT-991 and IC-7300 among them, get the plain PTT: which input they send is their own
  mode's and menu's, and a data mode is usually what takes the rear or USB input.
- A rigctld takes the PTT that names an input for any radio. A far end that refuses it gets the
  plain one, unless the operator chose the input. Whether the radio behind a rigctld can choose is
  not told.
- Hamlib ignores SIGPIPE for the whole process once it has opened a network radio.

## Packaging

Hamlib is LGPL and linked as a shared library. Windows takes the project's own 4.7.1 package from
`thirdparty/hamlib-windows`; `ultra_ship_hamlib(program)` puts its four DLLs and its licence beside
a program. macOS and Linux link the system's.

The oldest Hamlib supported is 4.5.5, Ubuntu 24.04's: module `rig` builds with its headers and passes
its tests on it. Read in its source and compared with 4.7.1's list of radios:

- It cannot say that another program has the serial port: the operator reads "no connection to" it. It
  tries a port that does not open for 2 s, also one that is no longer there.
- It asks a rigctld eight questions at a new connection, 4.7.1 five. With answers slower than some
  110 ms each, a reconnection takes longer than the second a command may.
- It knows 263 radios and 4.7.1 311, and cannot key the Icom IC-703 by CAT.

## Tests

Hamlib's dummy radio, and a fake rigctld that answers, is slow, is silent, refuses, dies while
keyed, transmits by itself and comes back. The lines are tested as what Hamlib is told, on every
serial model of its list. No test opens a serial port, so no test has seen a line move.