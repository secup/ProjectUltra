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
- **Threads** (a real card). `period()` only masks `heard` (deafness), copies it into the
  receiver's 10 s ring and runs the playout; `start()` runs the receiver and control threads,
  which run the same steps as Inline (SPEC, Threads and clock). A thread with nothing to do waits
  on an atomic counter the producer bumps: no lock, no clock.
  - **A receiver 10 s behind is a fault, never a gap.** From the first sample the ring has no room
    for, the callback queues nothing more: every later sample is dropped and counted
    (`droppedSamples()`, for the frontend to show), and the receiver never decodes across a hole.
  - **An acceptance change** goes to the receiver with the stream sample it holds from (the card
    position of the control step), and counts as made only once queued.
  - **`caughtUp()`**, for tools and tests that drive a card faster than real time: control has
    finished a step that saw the card's latest position, every command queued and every result
    of every sample queued. Control publishes those positions after the step, not when it pops.
  - Playout's `busy()` and `readyToKey()` read the callback's state through atomics ordered so
    that control never sees a key-down in neither the queue nor the transmitter.
  Between the threads, every hand-off is an `audio::SpscQueue`:

| From -> to | Queue of | Producer | Consumer |
| --- | --- | --- | --- |
| audio -> receiver | samples | callback | receiver |
| receiver -> control | `rx::RxEvent` | receiver | control |
| control -> audio | `audio::KeyDown` (rendered `TxJob`) | control | callback |
| audio -> control | `audio::KeyDownReport` | callback | control |
| frontend -> control | commands | frontend | control |
| control -> frontend | `StationEvent` | control | frontend |
| control -> receiver | the acceptance, from its next push | control | receiver |

**Where a job leaves session.** Inline hands Playout a job in the period it keys, so a hang-up up
to the key edge revokes it. Threads runs control beside the callback, so it hands Playout a job
up to two periods before it keys: a hang-up in those last two periods (20 ms at the default
10 ms callback) no longer reaches it. Either way a job waits in session while Playout cannot key
it (`Playout::readyToKey`: the transmitter busy, or PTT's low period after a release).

**The threadings differ only in latency, and Inline models it.** Threaded, control sees a frame's
event when the receiver has decoded it: within the design bound `C_max` of the frame's last
sample. Inline holds each event `decode_bound` before control sees it, so a reply timed for a
receiver faster than the bound fails in the simulator, not first on a rig. A reply's instant is
set by the protocol (when the peer hears again, from its announced deaf-after), never by how fast
a thread ran; `not_before` carries it. The real-time gate checks that real decodes stay inside
`C_max` (SPEC, Real-time gate).

## What is built (M2)

`StationCore` runs Inline; `Threading::Threads` comes with the real-card engine (asserted until
then). Every period has the first one's size. One `period()`:
- **Clocks.** rx works in stream positions (card capture positions); session and Playout work in air
  times. The heard sample at card position j left the air at j - `input_latency`. The engine
  converts at the boundary: the deaf mask, `Heard.start` and the `decidedThrough()` progress are air
  times. A test pins the answer's start on the air to the rule within 64 samples, with a 4800-sample
  capture delay at the answerer.
- the heard samples go to `rx::RobustReceiver`, zeroed where `Playout::deaf` (air time);
- its events wait `decode_bound` with the `decidedThrough()` they were emitted at, then reach
  `session::CallControl`: a decoded block is opened and parsed with `wire` (`Heard`), a failed one
  is only a `FrameHeard` station event;
- each `KeyDownReport` becomes a `Sent`; commands (`call`, `hangUp`) run in the order given; the
  held `decidedThrough()` values become `advance()`;
- a change of `CallControl::acceptance()` becomes `RobustReceiver::setAcceptance` from the stream's
  next unconsumed sample: `wire::firstContactAccepts` with the station's hash,
  `wire::infoBlockAccepts` with `pairKey(peer, me)`, or nothing. A chirp found before keeps the
  acceptance it was found under. A change to a peer's frames (a call begun or answered, or a
  renewed call: the same peer, another call seq, `CallControl::callSeq`) opens a session:
  `RobustReceiver::newSession` from the same sample, so the drift model starts again for the
  peer's sound card and no earlier burst teaches it (`engine::applyAcceptance`, on whichever
  thread owns the receiver);
- a job is taken from session only in the period Playout keys it, so a hang-up or an answer still
  revokes it until the key edge (`CallControl::nextJobAt`); it is rendered
  (`tx::renderJob`, a VOX lead-in of `vox_attack` + 10 ms) and submitted.

The receiver is built with every control shape a call can carry: 16-FSK and DBPSK, 320/1296 and
160/648; the acceptance decides what counts. `CallSettings::deaf_after` is
`audio::deafAfterBound(keying, period)`. `reply_slack` is the protocol's answer envelope,
`session::kMaxAnswerLateness` (1.5 s): a caller cannot know its peer's timing, so every station
keeps its own worst answer lateness within it. `engine::answerLateness(settings, period)` sums
capture latency, a receiver step and the analytic delay bound (2048, until rx publishes its decision
lag), the decode bound, two periods, the PTT lead or the VOX lead-in, and output latency. It is
asserted at the session's start, and a test holds the slowest supported station (200 ms card
buffers each way, 2048-sample periods, a 500 ms CAT command or VOX attack) within the envelope. `StationSettings` adds `take_calls` and the run's `seed`.

The tests run two stations over a simulated air: each card plays into it output-latency late while
its PTT is up (VOX keys on the audio) and captures it input-latency late, its own transmission
included (a TX monitor). Covered: a call; unequal delays (a 9600-sample output buffer) connecting
at the first attempt; a station not taking calls; a hang-up's Disconnect decoded by the peer; an
answer not yet keyed revoked by a hang-up; the answer's start on the air; calls crossed on the air;
and no station ever finding a frame that starts on its own transmission.

## The control step

One event loop: `session`, then `link` and `rate`. It takes:
- `RxEvent`s;
- `KeyDownReport`s: when its own key-down went out and when PTT released;
- commands;
- timers in `SampleTime`, through the state machines' next deadline.

It produces `TxJob`s and `StationEvent`s. `session` is a pure state machine: events, reports and
the time in; jobs and station events out. Its interface comes with its M2 PR.

## The data path (M3, to agree before it is built)

Once a call is Connected, the control step drives a transfer from caller to answerer (M3 sends in
one direction; link.md, Open). Each module keeps its own rule; the engine only moves evidence
between them, converts clocks at the boundary (rx's stream positions to air times, as for
control) and gives every module the same lengths. Nothing here decides a rung, a window or a time.

**One length function, one window rule.** `tx::robustBurstSamples(modulation, air_bits, W)` is a
data burst's air length; `link::WindowRule` (link.md, Window: the largest W <= 16 within 19 s) is
computed once from it per robust rung and shared by `SenderTurns`, rx's expectations (each
`BurstExpectation`'s member count) and rate's `FullRate`. `RungCommander`'s `BurstLength` is the
same function at that W. A rung's ends and windows therefore agree on both stations by
construction.

**The sender's turn** (the caller):
1. `SenderTurns::next(now)` gives the `BurstPlan` (seqs, not_before, rung, mark).
2. Each seq's payload is sealed (`wire::packData` under the call's data key) and coded at the
   rung's shape (fec); the `TxJob` is `TxShape::RobustBurst` with `order` from the mark (#138).
3. The key-down's report gives the burst's end on the air: `SenderTurns::sent(end)` returns the
   ACK's window, which becomes `rx::AckReceiver::expect` (stream positions, the session's CFO, the
   call's ACK key).
4. The window's `AckEvent`: decoded, `wire::openAck` then `SenderTurns::acked(word, ack_end)`;
   not decoded, or a word `openAck` refuses (a rung the catalog does not hold),
   `SenderTurns::missed(ack_samples)`. Rung changes and the step-down are link's.

**The receiver's turn** (the answerer):
1. Before each burst can start: the `rx::Expectation` from the commander (`burst` the shape of
   `rungFor(false)`, `down_up_burst` of `rungFor(true)`, `other_bursts` every robust data shape),
   applied as acceptances are, from the next unconsumed sample.
2. A burst's events up to the one marked `last`: each decoded DATA member of the call goes to
   `ArqReceiver::receive(seq, payload)`; `decoded_at` is the events' shape's rung if any did.
3. Exactly once per closed burst of the call: `e = RungCommander::burst(chirp_start, mark,
   decoded_at)`; nullopt: no ACK. A lone control frame under a chirp is no burst.
4. rate weighs the burst at the rung of the shape its events carry (rx reports a burst's
   events at one shape: the decoded one, else the named one), not the rung the commander now
   holds, which an adoption or a healed flip may have moved: `readingOf` gives readings only
   under the rung the frames were read at (Mac on #141). Every event of the closed burst goes
   through `readingOf` (a control frame or another shape drops out as nullopt); a member that
   decoded but `wire` refused is passed as not decoded. Then `RobustRate::burst(rung,
   readings)`, and its answer to `RungCommander::want`.
5. `link::planAck(arq, e, timing, commander.ackRung(), drive)` gives the word and its not_before;
   `tx::renderAck` the job. Delivered payloads go to `link::FileAssembler`.

**Timers.** Link lost (link.md): 180 s with nothing from the peer. The sender counts a decoded
ACK of the call, the receiver a decoded DATA member or control frame of the call; an ACK or burst
a station sent itself counts for nothing. Checked on the sample clock in the control step.

**Tests that gate it** (link.md, Open; Codex on #137):
- rate, `RungCommander`, `SenderTurns` and `ArqSender` driven together over the simulated air
  through a fade deeper than one rung, with a lost command and a spurious flipped mark: delivery
  in order before the send limit;
- a loss pattern that keeps changing rungs with nothing delivered, run past 180 s: the call ends
  on the link-lost timer, on both ends;
- the step-down's count, 2 against 3, on paired seeds over the GUI gate's channels;
- SPEC's M3 gate: a 1 KB file at -10 dB AWGN on every seed, goodput within 10 % of v1 or better.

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
