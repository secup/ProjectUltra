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
- **`StationSettings`:** callsign, transmit peak, keying (`audio::KeyingTiming`), threading.
- **`StationEvent`:** `Calling`, `Connected`, `CallFailed`, `Disconnected`, `FrameHeard`, each
  with its sample time, peer and the frame's `rx::FrameEvidence`.

## One step function, two threadings

Every station is driven the same way: the card calls `period(heard, played)` once per period, on
its own clock, and gets the PTT line back. A real card's callback does it; the simulator's
`sim::CardClient` adapter does it. Nothing in the engine reads wall time; `now()` is the count of
samples delivered (SPEC, standard 8).

- **Inline** (simulator, tests, tools). Within one `period()`:
  1. the heard samples go to the receiver, which emits its `RxEvent`s;
  2. the control step runs on them and on the timers due by the period's end;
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

**The threadings differ only in latency.** Inline, a reply can leave in the period after the one
whose audio decoded the frame. Threaded, it leaves after the receiver and control threads catch
up: bounded, and absorbed because every `TxJob` names `not_before`. A reply's instant is set by
the protocol (the peer's announced release plus the turnaround), never by how fast a thread ran.
The session must therefore set `not_before` with room for the threaded latency: a design limit
the real-time gate checks (SPEC, Real-time gate).

## The control step

One event loop: `session`, then `link` and `rate`. It takes:
- `RxEvent`s;
- `KeyDownReport`s: when its own key-down went out and when PTT released;
- commands;
- timers in `SampleTime`, through the state machines' next deadline.

It produces `TxJob`s and `StationEvent`s. `session` is a pure state machine: events, reports and
the time in; jobs and station events out. Its interface comes with its M2 PR.

## Invariants

- **The callback never allocates, frees, locks or logs.** Key-down buffers are rendered on the
  control thread and freed there after their report returns them.
- **The control thread is the only writer of session state.** The frontends see events and, later,
  snapshots.
- **One clock: the station's sample count.** Times in a report, an event and `not_before` are all
  on it.
