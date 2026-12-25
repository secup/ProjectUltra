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
    reading's age, an error in plain words), `refresh()`, `tune(frequency, mode)`, `readyToCall()`.
- **`rig/radio_config.hpp`:** the radio as its operator describes it. `RadioKeying`:
  - `Cat`: the radio's own PTT command;
  - `Rts`, `Dtr`: a line of the CAT port itself, which one program can open only once;
  - `Elsewhere`: `beside` keys it (a line of another port), or its VOX does. CAT then only asks. A
    VOX station's `PttLine` keys nothing and gives the reads their thread.
- **`rig/radio_models.hpp`:** every radio with its maker, name, Hamlib's status, what it is reached
  by, and whether CAT can key it. Ports come from `audio::listSerialPorts`.
- **`rig/radio_use.hpp`:** `radioUse(station, answering)`, the one rule for when the radio may be
  asked. The frontend passes it as `use`.

A rigctld is Hamlib's network radio, `kRigctld`, at `host` and `tcp_port`: the same path.

## How long a command takes

A switch may block for `audio::kLongestCommand`, one second. Hamlib's defaults for rigctld are ten
seconds and five repeats, so each connection sets them:

- `timeout` 400 ms an answer; `retry` and `timeout_retry` 0. The line repeats a release itself;
- `poll_interval` 0, or Hamlib asks the radio every second from a thread of its own, and
  `cache_timeout` 0, or an old reading passes for a new one.

After a timeout on a network connection the late answer would be taken for the next command's: a
release believed that never happened. The connection is dropped, and the next command makes a new
one. A serial radio keeps its port, which Hamlib empties before each command.

Hamlib's own connect has no time limit. `audio::TcpClient` connects first, within 300 ms, to the
address looked up at the start, and Hamlib is only sent where that was accepted. A new connection
that took too long leaves the command to the line's next turn, 50 ms later.

Measured on macOS against a fake rigctld (`noCommandTakesASecond`), and the same within 30 ms
against Hamlib's own with its process stopped:

| The other end | Time |
| --- | --- |
| Answers at once | under 1 ms |
| Takes the command, never answers | 0.62 s: 0.4 s, and Hamlib sleeps 0.2 s as it closes |
| Accepts the new connection, never answers | 0.88 s |
| Dies in mid command | 0.21 s |
| Is gone | under 1 ms |
| Is back: connecting and the release | 0.17 s |

**A mode counts as set once it is read back.** Hamlib reports success without sending it when a
rigctld's mode lock is on, and may do so when the rigctld does not know the lock command, since it
then reads a variable it never set. So the mode is read before and after
(`aModeTheRadioDidNotTakeIsSaid`). That takes 0.62 s with a silent radio and 0.40 s with a rigctld
that does not know the lock. Hamlib asks nine or ten things for one mode, so a network radio that
takes 100 ms an answer needs 0.96 s, and a slower one more than a second. It happens only on the
operator's wish.

**Not bounded by this:** a new connection asks about six things in turn, 250 ms each at most. A
rigctld that answers each in over 150 ms takes up to 1.6 s to connect again. That happens only
after a failure, with the warning already standing, and the release follows. A serial radio's
backend may send several commands for one, each with its own timeout: `PttFault::CommandHangs` is
the net under both.

## When the radio is asked

A key-up waits for a read under way, and paying for that in `command_latency` would slow every
turn. So the radio is asked only while the station is idle: no call, no frame on its way in,
nothing left to send. That is not enough when callers are answered at once. From the last idle
moment to the answer's key-up, on a station with no delays of its own
(`onlyACallThatWaitsForItsOperatorLeavesRoomForACommand`):

| Band | Answered at once (short call) | After the operator accepts (Connect) |
| --- | --- | --- |
| Wideband | 0.28 s | 5.38 s |
| 500 Hz | 0.13 s | 6.45 s |

A failing read takes 0.62 s, so with `Answering::Automatic` the radio is not asked by itself. With
`Ask` and `Off` it is: frequency and mode in turn, one every half second. The cause is that
`StationStatus::receiving` rises some 0.8 s after a wideband short call's chirp has ended. If it
rose with the chirp's end, about 1 s would be left there and a read would fit; 500 Hz is to be
measured.

- **What the operator asks for** (`refresh`, `tune`) runs whenever the station is idle, one command
  at a time. A caller answered in that moment may miss the start of the answer. A wish the station
  cuts short is dropped, and the state says so. A refusal stands until the next wish.
- **Placing a call** is a key-up out of idleness: a frontend waits for `readyToCall()` first.
- **At the opening** both are read once, before the station runs, so a station that answers at once
  shows where the radio was, and `age_s` says when.
- **A lost connection** that keys the radio is tried again every five seconds while idle. Beside
  another keying path it waits for `Free`, or for the operator to ask.

## Limits

- `PttFault::CommandHangs` times the key commands, not what `rest()` asks. A read that hangs leaves
  the radio released, but a key-up due then waits without a warning.
- A rigctld whose radio has no PTT command still answers that it keyed it. Only a test
  transmission shows that.
- The radio is keyed with Hamlib's plain PTT. Some radios then take the microphone and not the rear
  input unless they are in a data mode.
- Hamlib ignores SIGPIPE for the whole process once it has opened a network radio.

## Packaging

Hamlib is LGPL and linked as a shared library. Windows takes the project's own 4.7.1 package from
`thirdparty/hamlib-windows`; `ultra_ship_hamlib(program)` puts its four DLLs and its licence beside
a program. macOS and Linux link the system's.

## Tests

Hamlib's dummy radio, and a fake rigctld that answers, is slow, is silent, refuses, dies while keyed
and comes back. No test opens a serial port.
