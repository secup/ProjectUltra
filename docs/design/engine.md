# engine

## Purpose

`StationCore` builds one station's modules and runs them on the audio's sample clock. It is the
only interface the frontends (`app`), the tools and the simulator see. It holds no algorithm.

## Interface

- **`engine/station_core.hpp`:**
  - `StationCore(StationSettings)`;
  - `period(heard, played) -> ptt`: the sound card's callback;
  - `start()` / `stop()`: Threads only;
  - commands `call(to)` and `hangUp()`;
  - `poll(events)` for `StationEvent`s;
  - `now()`.
- **`StationSettings`:** callsign, transmit peak, keying (`audio::KeyingTiming`), threading, and
  the decode bound `C_max`.
- **`StationEvent`:** `Calling`, `Connected`, `CallFailed`, `Disconnected`, `FrameHeard`, each
  with its sample time, peer, and the frame's kind (decoded or failed), modulation and
  `rx::FrameEvidence`.

## One step function, two threadings

Every station is driven the same way: the card calls `period(heard, played)` once per period, on
its own clock, and gets the PTT line back. A real card's callback does it; the simulator's
`sim::CardClient` adapter does it. Nothing in the engine reads wall time; `now()` is the count of
samples delivered (SPEC, standard 8).

- **Inline** (simulator, tests, tools). Within one `period()`:
  1. the heard samples go to the receiver (zeros where `Playout::deaf`), which emits its
     `RxEvent`s;
  2. the control step runs on the events at least `decode_bound` old and on the timers due by
     the period's end;
  3. any `TxJob` it queues is rendered (`tx::renderJob`) and submitted to `audio::Playout`;
  4. the playout fills `played`.
  A run is a pure function of the audio in and the settings: exact per seed, and as fast as the
  machine runs.
- **Threads** (a real card). `period()` only copies `heard` into the receiver's ring and runs the
  playout; the receiver and control threads run the same steps (SPEC, Threads and clock).
  Between them, every hand-off is an `audio::SpscQueue`:

| From -> to | Queue of | Producer | Consumer |
| --- | --- | --- | --- |
| audio -> receiver | samples | callback | receiver |
| receiver -> control | `rx::RxEvent` | receiver | control |
| control -> audio | `audio::KeyDown` (rendered `TxJob`) | control | callback |
| audio -> control | `audio::KeyDownReport` | callback | control |
| frontend -> control | commands | frontend | control |
| control -> frontend | `StationEvent` | control | frontend |

**The threadings differ only in latency, and Inline models it.** Threaded, control sees a frame's
event when the receiver has decoded it: within the design bound `C_max` of the frame's last
sample. Inline holds each event `decode_bound` before control sees it, so a reply timed for a
receiver faster than the bound fails in the simulator, not first on a rig. A reply's instant is
set by the protocol (when the peer hears again, from its announced deaf-after), never by how fast
a thread ran; `not_before` carries it. The real-time gate checks that real decodes stay inside
`C_max` (SPEC, Real-time gate).

## What is built (M2)

`StationCore` runs Inline; `Threading::Threads` comes with the real-card engine (asserted until
then). One `period()`:
- the heard samples go to `rx::RobustReceiver`, zeroed where `Playout::deaf`;
- its events wait `decode_bound` with the `decidedThrough()` they were emitted at, then reach
  `session::CallControl`: a decoded block is opened and parsed with `wire` (`Heard`), a failed one
  is only a `FrameHeard` station event;
- each `KeyDownReport` becomes a `Sent`, commands become `call()`/`hangUp()`, and the held
  `decidedThrough()` values become `advance()`;
- a change of `CallControl::acceptance()` becomes `RobustReceiver::setAcceptance` from the period's
  end: `wire::firstContactAccepts` with the station's hash, `wire::infoBlockAccepts` with
  `pairKey(peer, me)`, or nothing;
- the jobs are rendered (`tx::renderJob`, a VOX lead-in of `vox_attack` + 10 ms) and submitted.

The receiver is built with every control shape a call can carry: 16-FSK and DBPSK, 320/1296 and
160/648; the acceptance decides what counts. `CallSettings::deaf_after` is
`audio::deafAfterBound(keying, period)` for the first period's size, and `reply_slack` the decode
bound, this station's key-up, one receiver step, a bound on the analytic filter's delay (2048
samples, until rx publishes its own) and one period. `StationSettings` adds `take_calls` and the
run's `seed`.

A test runs two stations on one audio wire: A calls, each decodes the other's one frame, and both
end Connected after the two frames; a station not taking calls never answers.

## The control step

One event loop: `session`, then `link` and `rate`. It takes:
- `RxEvent`s;
- `KeyDownReport`s: when its own key-down went out and when PTT released;
- commands;
- timers in `SampleTime`, through the state machines' next deadline.

It produces `TxJob`s and `StationEvent`s. `session` is a pure state machine: events, reports and
the time in; jobs and station events out. Its interface comes with its M2 PR.

## Deafness

A half-duplex station hears nothing from its key until it hears again: the receiver gets zeros for
every heard sample `Playout::deaf` covers (air time: the card position minus its input latency).
A rig's USB audio may carry its own transmit monitor; the receiver must never decode it.

## Invariants

- **The callback never allocates, frees, locks or logs.** Key-down buffers are rendered on the
  control thread and freed there after their report returns them.
- **The control thread is the only writer of session state.** The frontends see events and, later,
  snapshots.
- **One clock: the station's sample count, referred to the air.** Report times, event times and
  `not_before` are when audio is on the air at this station's radio, not when a callback ran:
  the card's input and output latencies are applied where audio enters and leaves.
