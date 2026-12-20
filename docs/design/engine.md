# engine

## Purpose

`StationCore` builds one station's modules and runs them on the audio's sample clock. It is the
only interface the frontends (`app`), the tools and the simulator see. It holds no algorithm.

## Interface

- **`engine/station_core.hpp`:**
  - `StationCore(StationSettings)`;
  - `period(heard, played) -> ptt`: the sound card's callback;
  - `start()` / `stop()`: Threads only;
  - commands `call(to)` and `hangUp()`. A false return means the command queue was full.
    A queued call to this station's own hash produces `CallFailed` without a transmission.
  - `poll(events)` for `StationEvent`s;
  - `now()`.
- **`StationSettings`:** callsign, transmit peak, keying (`audio::KeyingTiming`), threading, and
  the decode bound `C_max`.
- **`StationEvent`:** `Calling`, `Connected`, `CallFailed`, `Disconnected`, `FrameHeard`,
  `FrameSent`, and for a transfer `FileSent`, `FileReceived`, `TransferFailed` and `AckHeard`, each
  with its sample time, peer, and the frame's kind (decoded or failed), modulation and
  `rx::FrameEvidence`.
  What a sweep reads of a call without the call trace:
  - `ControlSent`: one per control frame on the air, with its `session::ControlJob` kind. Frames
    3 and 4 carry the short code they went at. A retried Connect and a re-keyed Ident each get
    their own.
  - `PeerIdentified`: once per call, when the peer proves its callsign, with the call's seq (a
    renewed call emits it ahead of the old call's Disconnected: match by seq, not by order).
  - `FrameHeard`: the code rx read the frame at. A decoded answer signature or ShortConnect also
    carries the code it names for the next frame, and a decoded call or answer signature its
    fields (`signature`: kind, station, deaf-after class, reply code), parsed once and shared with
    session's delivery. A decoded descriptor carries the rung it announces (`data_rung`; kNoRung
    on every other frame), so a study reads the rung heard without joining the call trace.
  - `FrameSent`: the DATA frames its key-down carried (0 for control and ACK key-downs), so a
    burst missed whole still counts as sent, and the burst's rung (`data_rung`, kNoRung for control
    and ACK key-downs).
  - `Connected`: the call's setup, the same at both ends: the Connect's seq, the first DATA rung,
    and a short call's frame 4 code (`short_call` when there is one).
  - `DecodeWork`: what one receiver push decoded (`rx::DecodeWork`, the receiver's `work()`), one
    per push that did any, FrameHeard or not, on the inline and the threaded path alike. It rides
    the push's progress item through the receiver's queue, after the push's events, so control
    takes it in order (inline at the push's release, threaded at the control step that pops it,
    which may hold several). transfer_sweep's trace and study events skip it.
- **`TransferEnd`:** `TransferFailed` says why, for its own end. `SendsSpent` (a frame sent
  `kMaxSends` times unacknowledged) and `NoProgress` (`kMaxBurstsWithoutProgress` answered bursts,
  no frame newly acknowledged) are the sender's. `LinkLost` (nothing from the peer for 180 s, by
  signal starts on the station's air clock) is either end's. `FileCorrupt` (the assembled file
  failed its check) is the receiver's. `PeerClosed` is either end's: the receiver answered with
  Close (link.md), or a Disconnect or new Connect from the peer ended the call mid-transfer (as
  link loss judges one: a sender's, or a receiver's from its first DATA heard until it holds the
  whole file). Every transfer that ends says so: one
  the peer's frame ends used to drop with only `Disconnected`. A sweep classifies on it, not on
  event timings.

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
    of every sample queued. Control publishes those positions after the step. `workerProgress()`
    reads the same three counter pairs independently. A watchdog can show which target still
    lags while the simulated card waits. The readings can change during observation. Inline
    has no workers and reports zeros. The threaded transfer test delays the receiver past a card
    period, and a separate test keeps it held to check the sample backlog diagnostic.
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

**Decode costs.** `StationSettings::decode_costs` declares, in samples of real time, the most this
station takes for one OFDM read after a member's last sample (a front end and a refused decode,
per CFO hypothesis: `ofdm.read`) and for the re-read of a failed one (`ofdm.reread`). A failed
member can take three reads: the primary, the alternate CFO grid when the first read's CFO was
off its prior, and the re-read. rx gives member m the budget end(last) + decode_bound - end(m),
end(last) being the burst's last place, rounded up (rx.md, Read budget), whether the descriptor
decoded or not: a burst fills every place, so its last member is the last place either way;
the primary always runs, and the alternate and the re-read each run only while the costs already
spent plus their own bound fit it. A rule from settings, never from a clock, so Inline replays
exactly. Every member before the last has its successor's air behind it; only a slow station's
last member skips (and is resent the next round).
- **The default costs nothing**: the simulator's station reads everything, as before the rule. A
  real station sets its platform's costs; the app's come from a measurement like the one below.
- **Where it applies.** Every frame the station expects carries its budget (`readBudget(settings)`:
  its decode bound and both modems' costs). A call's data: given to its `DataReceiver`, which puts
  it on each `rx::Expectation`, robust call or OFDM. Every other frame (a Connect, an answer, the
  call's control frames): on the expectation each acceptance sets (`callExpectation`), with
  decode_bound alone, since a control frame heads no burst; a Connect's other CFO reading and a
  retried one's join are reads like any frame's, and decode_bound promises every answer. The
  default's zero costs fit any budget (rx refuses a read only when what it has spent plus its cost
  exceeds what is left), so one path serves every station.
- **The slowest supported station** (`kSlowestStationDecodeCosts`, a Pi 5): measured with
  `ofdm_fer` in Release on one thread, ITU Poor, rung 13, every first read failing, 400 frames per
  geometry, four such processes loading the four cores (65 C, not throttled). Worst cases: front
  end plus refused decode 235.7 ms (500 Hz; wideband 210.2), re-read 249.3 ms (wideband; 500 Hz
  222.2); load moved them by a factor of about 1.09. The margin is the throttled clock: the Pi 5
  falls from 2.4 to 1.5 GHz hot, a factor of 1.6. So ofdm.read = 1.6 x 236 ms = 378 ms (18 144
  samples) and ofdm.reread = 1.6 x 249 ms = 399 ms (19 152).
- **The robust frames** (rx's iterative demapping): each robust modem has its own row of
  `DecodeCosts::robust`, rx's `RobustCostTable` (rx.md, Decode costs per modem), in
  `phy::kRobustModulations`' order: `read` is every shape's first decode and `pass` each further
  demapping pass, which rx's pass loop runs only while the costs already spent plus one more pass
  fit the same budget (a rule from settings, as the OFDM re-read). A frame is charged its own
  modem's row; an OFDM modulation has none. The slowest station's rows, measured on the Pi 5
  loaded and never throttled, each x 1.6 at 48 samples a ms, rounded up (rx.md has the runs):

  | Modem | read | pass | Measured |
  | --- | --- | --- | --- |
  | DQPSK | 2 816 | 963 | rung 3 itself, AWGN -5 and -4.5 dB, 250 ppm and ITU Good: read 36.66 ms (the deciding push, both CFO readings), pass 12.53 ms (one outlier in 7 684; p99 2.65 ms), the loaded worsts |
  | spread | 13 838 | 785 | rung 1 DATA, AWGN, 250 ppm and ITU Good: read 180 ms, pass 10.2 ms, the loaded worsts |

  A spread frame's read and seven passes is 13 838 + 7 x 785 = 19 333, over
  decode_bound: as a burst's last frame it runs five passes (17 763), the sixth (18 548) not. A
  refused DQPSK frame, both CFO readings and seven passes each, is 2 x 2 816 + 14 x 963 = 19 114,
  over the bound by its one worst pass: the second reading runs five of its seven (17 188; a sixth
  would be 18 151). The row bounds two readings, so worstWork's 2 x read counts them twice: never
  under (rx.md, Decode costs per modem).
- **Checks.** A member's worst chain, 2 x ofdm.read + ofdm.reread (1.155 s at the slowest), fits
  within one member's air (1.272 s), so reads never queue (asserted by rx on its expectation).
  A station's decode bound covers one first read of every kind (the OFDM read and every robust
  modem's), so its last member's primary and its robust frame's first decode never answer late, and its costs are not negative (`validStationSettings`, asserted at construction: rx always
  runs the primary). The slowest station, declaring decode_bound = ofdm.read, answers inside
  the envelope (`test_answer_envelope`); its alternate and re-read do not fit there and are
  skipped. A station with ordinary buffers and CAT has about 1 s.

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
- a change of `CallControl::acceptance()` becomes `RobustReceiver::setExpectation` from the stream's
  next unconsumed sample. The call and the DATA receiver use `session::ControlCheck`
  for control frames, including their code and pair key. DATA keeps the key derived
  from the call sequence. A chirp found before keeps the
  acceptance it was found under. A change to a peer's frames (a call begun or answered, or a
  renewed call: the same peer, another call seq, `CallControl::callSeq`) opens a session:
  `RobustReceiver::newSession` from the same sample, so the drift model starts again for the
  peer's sound card and no earlier burst teaches it (`engine::applyAcceptance`, on whichever
  thread owns the receiver);
- a job is taken from session only in the period Playout keys it, so a hang-up or an answer still
  revokes it until the key edge (`CallControl::nextJobAt`); it is rendered
  (`tx::renderJob`, a VOX lead-in of `vox_attack` + 10 ms) and submitted.

The receiver is built with both spread control shapes, 320/1344 and 160/672.
The acceptance decides what counts. `CallSettings::deaf_after` is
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

**Identification at the end of a contact** is session's (session.md, Identification); the engine
tells it what session cannot see: every DATA and ACK key-down's report (`keyedWithoutCallsign`,
neither carries a callsign), and, closing in its ACK turn, the sender's Disconnect, whose
key-down ends one long frame later with the sender's Ident (`disconnectKeyDownEnd`). Every
redial waits for that key-down and the sender's recovery, even to a different peer. A cut
control report supplies the planned end as well as what played. A held Disconnect with no
identification debt or other work permits `settled()`. An outstanding key-down report, an owed
Ident behind that Disconnect or a deferred job keeps the station unsettled.

## The data path (M3, to agree before it is built)

A call's transfer runs from caller to answerer (M3 sends in one direction; link.md, Open). Each
module keeps its own rule; the engine moves evidence between them, converts clocks once at the
boundary and gives every module the same lengths. Nothing here decides a rung, a window or a time.

**The call's data setup, published before DATA can come** (Codex on #141). The answerer is
Connected only on its ConnectAck's report, a period or more after the audio played, and a fast
caller may start its first burst at the ConnectAck's end plus the announced deaf-after and the
guard: under control's acceptance, that burst would be lost. So session publishes, when it commits
the ConnectAck (the answerer) or accepts it (the caller), one `DataSetup`: the role, the call (its
peer, seq and a local generation that changes on every new call), the first rung (robust rung 1
until a connect-time pick exists: the ConnectAck's rung word is `kNoRung` today), both announced
deaf-afters, the peer-free time and the peer's CFO from the accepted frame. The answerer installs
its data expectation from it at once, effective at a stream position before the earliest legal
first chirp; the caller builds `SenderTurns` with `peerFreeAt()` and mark 0. A changed
expectation is installed only when its geometry changed (either mark's rung, or the window), and
never reinstalled the same: each install opens a combining epoch (link.md). The drift model is
reset only for a new call.

**One length function, one window rule.** `tx::robustBurstSamples(modulation, air_bits, W)` is a
data burst's nominal air length; `link::WindowRule` (link.md, Window) is computed once from it per
robust rung (wideband check values: W 1, 3, 6 for rungs 1, 2, 3; lengths 550,144, 795,904 and
802,048 samples) and shared by `SenderTurns`, rx's `BurstExpectation`s and rate's `FullRate`.
`RungCommander`'s `BurstLength` is that nominal length converted once into the receiver's samples
with the clock ratio rx captured at the chirp (`FrameEvidence::clock_ratio`, on every event of
the burst; never read live from rx on the control thread), rounded to the nearest sample.

**The call's band.** Every length, window, shape and expectation of the data path takes the
call's band (`session::DataSetup::band`, from `CallSettings::band`): both ends compute them from
the band and the rung alone, so the window agrees at both ends. A band carries every rung
wideband and the OFDM rungs at 500 Hz (`bandCarries`), and every rung it carries renders one
member within the nominal longest burst (`kMaxBurstSamples`, link.md, Window): the window is at
least 1. The descriptor's code is the same on both bands (`tx::kDescriptorCode`); its cells
are the band's geometry's. A station accepts `Band::Wide` alone until a 500 Hz call is built.

**ACK times** (Codex on #141): link bounds when the rendered ACK audio starts; rx times its sync;
the burst sender's report is in air time, rx's stream in capture positions (input latency I):
```
w         = turns.sent(report.frame_end)
from, to  = tx::ackSyncOfAudioStart(w.earliest) + I, tx::ackSyncOfAudioStart(w.latest) + I
shape     = tx::ackShapeFor(the burst's rung)   (window.code = shape.code)
ack_end   = event.start - I + shape.sync_to_end
missed    = turns.missed(shape.rendered_samples)
chirp_air = evidence.start - I
```
Both receivers take the same deaf-masked stream from one origin, idle periods included.
`AckReceiver::expect` must be applied before the stream passes `from` by `kIdleHistory`; later is
a fault, reported, and the window closes once as a miss. The window's outcome is the event for
`to` plus the ACK's length plus `decisionLag()` (and Inline's decode hold); a chirp receiver's
progress never decides it. Both receivers' events are published before the progress item.

**The sender's turn** (the caller), one job outstanding:
1. `SenderTurns::next(now)` gives the `BurstPlan`; it charges sends, so the plan is kept until
   Playout takes its job (or the transfer is cancelled).
2. Each payload: `wire::packData`, sealed with `dataKey(callPairKey(A, B, callee), seq)` (the
   setup's `keys.callee`), coded at the rung's
   shape; the job is `TxShape::RobustBurst` with `order` from the mark (#138). The file is cut once
   (`link::cutFile`, 53 payload bytes a frame).
3. Reports are tagged by job kind, call generation and turn: only control reports go to
   `CallControl::sent`; a stale one drains without opening a window.
4. The window's `AckEvent`: decoded and opened (`wire::openAck`, a rung outside the call's robust
   set refused), `SenderTurns::acked`, which returns whether the word answered the burst; not
   decoded or refused, `SenderTurns::missed`.

**The receiver's turn** (the answerer):
1. Events are grouped by call generation and chirp start into one burst, closed by the event rx
   marks `last` for that burst's settled shape. rx owns the closure (Codex on #141): only it
   knows a burst was found and which geometry it settled on (on rung 1 the one member's event is
   the only one), so every found burst of the call ends in exactly one `last` event, all members
   failed included, within `RobustReceiver::closureLag(expectation)` past the burst's last place,
   plus the engine's push cadence; that bound is counted in `answerLateness`. A chirp inside a
   decoded frame ends with no event: no burst, no ACK. The engine never infers a
   burst from elapsed time; late evidence for a closed burst makes no second ACK or rate reading. A
   lone control frame is no burst.
2. DATA members of the call (data key, this epoch) go to `ArqReceiver::receive`; a duplicate still
   proves the rung. `decoded_at` is the settled shape's rung if any DATA member decoded.
3. Exactly once per closed burst: `e = RungCommander::burst(chirp_air, mark, decoded_at)`.
4. rate weighs the burst at the rung of the shape its events carry, not the rung the commander now
   holds (Mac on #141): every event through `readingOf`, a member `wire` refused passed as not
   decoded; `RobustRate::burst(rung, readings)`, its answer to `want`. The next expectation is
   snapshotted now.
5. With an end: `link::planAck(arq, e, timing, commander.ackRung(), drive)`, sealed with
   `ackKey(callPairKey(B, A, callee), seq)` and rendered once by `tx::renderAck` (with the VOX lead-in, as any
   job). Delivered payloads, in order, go to `link::FileAssembler`; length and CRC decide Complete.

**Activity is not progress** (Codex on #141). Link lost (180 s with nothing from the peer) ends a
silent call. It counts, on the sample clock from the qualifying frame's air time, only this call's
evidence in its own direction: at the caller an ACK that answered its burst (`acked` true), at the
answerer a DATA member of the call (any epoch: a member of an epoch not yet adopted is staged, and
still the peer's, sealed under the call's key) or a control frame session accepted (its Ident
included: `CallControl::lastPeerStart`). Churn is not
silence: a loss pattern that keeps changing rungs can keep both ends hearing each other with
nothing new delivered, and then expire one end's timer and not the other's. That bound is link's,
on progress: a limit on turns with no frame newly retired (the caller) or delivered (the
answerer), across rung changes. To design in link before the engine relies on it.

**Tests that gate it**:
- the earliest legal first burst, asymmetric periods, no capture latency at the answerer: a
  first-turn ACK; then a lost ACK, a combine across the unchanged retry, and a change of only the
  other mark's rung;
- real rendered ACKs at both window ends, unequal latencies, both drift signs, PTT and VOX; an
  `expect` applied exactly `kIdleHistory` late and one sample more;
- `test_robust_recovery.cpp` drives rate, `RungCommander`, `SenderTurns` and `ArqSender` over
  half-duplex audio. A rise in noise, to -14.5 dB where only rung 1 carries (rate.md, The
  curves), forces a drop from rung 3 to 1. With the first command erased, a delayed, mistuned
  chirp overlaps the wanted sweeps in the opposite order. Both mark errors reach the receiver
  with the sweeps absent and with them 30 dB down. The test checks DATA back on rung 3 and
  in-order delivery before the send limit.
- silence and one-way churn apart: the call ends on both ends, by link lost or by link's progress
  limit; duplicate-only DATA and repeated unchanged ACKs;
- completion: the file byte for byte with its CRC, the sender's queue empty, a lost final ACK, a
  corrupt completion, send exhaustion, a hang-up and a redial with an old event queued;
- the step-down's count, 2 against 3, on paired seeds (link.md, Open), apart from file correctness;
- SPEC's M3 gate: a 1 KB file at -10 dB AWGN on a fixed seed list, goodput within 10 % of v1, on
  the production two-engine path.

## Turn timing (M5 S4, to agree before it is built)

**The problem.** The control step renders a job in the period before it keys (`submitJobs`,
`submitData`: `tx::renderJob` once `keysNow`), so a hang-up still revokes it. A robust job or an
ACK renders in milliseconds. An OFDM burst does not. Measured on the Windows desktop (one core,
MSVC Release, `ofdmBurst` from member airs; Mac's Pi 5 is ~3-4x slower):

| Burst | Members alone | Whole burst | Air |
| --- | --- | --- | --- |
| wideband rung 4, 13 members | 408 ms | 1,189 ms | 17.8 s |
| wideband rung 9, 13 members | 436 ms | 547 ms | 17.8 s |
| wideband rung 13, 13 members | 328 ms | 589 ms | 17.8 s |
| 500 Hz rung 9, 2 members | 372 ms | 490 ms | 16.4 s |
| 500 Hz rung 9, 4 members | 751 ms | 933 ms | 30.5 s |

"Whole burst" adds the anchor, the descriptor and the join pass (`assembleMembers`). The join pass
alone, 13 wideband members:

| Rung | Join pass | Runs | Reached | PEP / level | Reference samples cut |
| --- | --- | --- | --- | --- | --- |
| 4 | 563 ms | 16 | no | 1.0071 | 5 |
| 5 | 571 ms | 16 | no | 1.0110 | 5 |
| 7 | 77 ms | 8 | yes | 1.0047 | 0 |
| 9 | 32 ms | 1 | yes | 1.0042 | 0 |
| 11 | 34 ms | 1 | yes | 1.0000 | 0 |
| 13 | 137 ms | 11 | yes | 1.0045 | 0 |

At rungs 4 and 5 it never reaches the PEP: all 16 runs over the whole burst, then `ofdmBurst`'s
`holdPeak` scales the whole burst down (0.06-0.1 dB) and 5 reference samples are cut. tx.md's
join figures (x1.010 before, x1.0048 after) were 4-member bursts. Why it stalls (rung 4, one seed):
- The joins' input peaks spread 0.96 to 1.11 over the 12 joins (1.0098, 1.0084, ..., 1.1099 at the
  7th). Four members saw at most 1.01 by chance: the x1.010 figure is a small sample, not a bound.
- The 1.11 peak sits in the next member's LTS (a reference span), where the previous member's
  filtered tail adds to it. The limiter may cut only the reference samples found over the level
  (5 here), so the secant drives their run level to its floor, 0, within 3 runs, and the peak still
  holds 1.0071: a few samples cut through the band filter's ~35-sample main lobe cannot remove it.
- From run 8 nothing changes (data within tolerance, the references' level at 0): runs 9 to 16
  repeat run 8 exactly, ~0.3 s for nothing.
So the join pass needs two fixes, S4's either way: stop at a run that changes nothing; and correct a
join's excess where it comes from, the previous member's last data symbol and tail, which the
limiter may cut, rather than the reference it spills onto.

What that costs:
- **The envelope.** `answerLateness` has no render term, and it must stay within
  `kMaxAnswerLateness` (1.5 s). The slowest station already spends about 1.46 s with PTT. A
  Pi rendering a wideband burst after the ACK starts its chirp 2-4 s late. The receiver hears it
  anyway (its burst expectation has no time window), so the cost is dead air: ~5-20 % of a turn.
- **The simulator hides it.** Inline renders inside the period it keys, in zero modem time, so
  every simulated goodput is optimistic by the render time, and the gate cannot see it.
- **Control is blocked** for the render: frontend commands and receiver events wait behind it.

**The design** (Mac reviewed it; his four points are in it, and Codex's on the descriptor).
1. **Members are rendered when their frame is planned, not when the burst keys.** A member's
   audio is a pure function of (geometry, rung, air bytes, clip settings): rendered alone and
   limited alone (tx.md, Member joins), and cached as rendered alone. A resend reuses it (tx.md
   already says so; not built). The joins' cuts depend on the neighbour, so they go on a copy in
   the assembled burst, never into the cache: a resend lands next to another neighbour.
   - **When** (Mac): during our own key-down, ~17 s of air with our receiver deaf. Never during
     the peer's ACK, which is when the receiver must hear and decode it: on a 4-core Pi the render
     worker runs below the rx worker, and yields while an ACK window is open.
   - **What:** the next W frames past the window's end, the most the next burst could carry, at the
     current rung, speculatively; the holes the ACK leaves are already cached. An ACK that changes
     the rung voids the new members' audio (that burst pays the render, as today).
   - **Built** (tx `OfdmRenderCache`, `DataSender::ahead`, `station_render.cpp`): right after a
     DATA burst is queued, control renders the next burst's head and its never-sent frames
     (`ArqSender::unsent`, up to W) at the current rung and epoch into the station's cache; every
     OFDM burst then renders through it. Nothing is invalidated: the cache is keyed by content,
     a frame by (geometry, rung, its air bytes), a head by (geometry, the descriptor's air, chirp
     order), and the air bytes carry seq, offset and epoch. An ACK that moves the rung or the
     epoch (a re-cut) gives the next burst other air, so it misses and renders; an ACK that
     changes only which frames are due changes the burst's membership, not its frames' air, so
     the held frames hit. Wrong audio would need a key missing an input of the render: the peak
     is the cache's (one per station), the clip, limit and taps follow from rung and geometry.
     A frame unused for 2 bursts is dropped. Tests: `theNextBurstIsTheOneRenderedAhead` (the
     next burst's frames and descriptor are the ones named ahead; with them rendered, the burst
     renders nothing new and is the same audio), `aRungCommandLeavesTheAheadUnused`. Until the
     render worker (point 4) this runs in the control step, during our own key-down: the burst's
     whole audio is already with Playout (the callback plays it; PTT is the callback's), but the
     burst's ACK window is asked for only at its report, so the renders must end before the burst
     does. They are budgeted (`framesRenderedAhead`): the head and members at
     `StationSettings::frame_render_bound` (default 0.25 s, the slowest station's with margin)
     within a full burst's air (every OFDM burst fills its W slots); a burst too short for the
     head and a member renders nothing ahead. A wideband burst covers all W at the default.
2. **The descriptor head is rendered ahead too** (Codex). `DataSender::descriptorOf` takes the
   window base from `arq_.origin()`, the epoch's first seq, not the sliding base, and every burst
   carries W frames (`ArqSender::nextBurst` pads with repeats). So at one rung and epoch the
   descriptor's air is fixed, and the head (anchor and descriptor) is a function of (descriptor
   air, geometry, chirp order, peak, clip settings): cached by exactly those, rendered again on a
   rung or epoch change, never taken from join-modified samples.
3. **After the ACK, only the join pass, and it is local** (built: `limitJoins`, tx.md Member
   joins). Each member meets the PEP alone, so only the samples around each join (the previous
   member's last symbol and tail, the next one's LTS precursor, the filter's support) can pass it;
   a run that would change nothing stops the pass (built first). 13 wideband members at rungs 4/5:
   0.04-0.05 s against 0.31-0.55 s, the LTS-to-data scale within 0.041 dB against 0.59, a tenth of
   the distortion, the same LTS samples cut. The plan was to cut the excess at its source, never
   the reference; measured, that costs the previous member's last symbol 1.4 dB (or 20 dB solved
   for least energy), against -37 to -43 dB of the LTS cut where it is over, so the references keep
   the final limit's rule. The PEP is still missed on most bursts at rungs 4/5 (to x1.0175,
   `holdPeak` then 0.15 dB), so the pin is properties, not equality (Mac).
4. **Key once and append the frames in order** (proposed, audio.md, Playout). A job stays
   revocable until the existing `keysNow` decision. There control commits the job and starts
   the key and the render together. The first playable prefix includes the effect of the
   head's join to the first member. A change of rung can re-cut the bytes and epoch, so time
   a new descriptor and first member from the actual ACK. Never send a speculative descriptor
   or charge a send twice. Hold each later member's end until its join with the next is
   final (tx.md, Streaming a join). The last member includes its filter tail.
   - **Inline (S4a)** renders synchronously and models availability in card samples. The
     bound covers dispatch through publication of the first safe prefix, including joins,
     copies and checks. Use the same rule for DATA, control frames and tone ACKs. A complete
     short job is one prefix. Once measured, use the provisional slowest-station R in
     the gate stations alongside the decode costs. Reserve zero for unit tests that
     explicitly pin immediate rendering. Report goodput changes against the zero-R trace.
   - **Threaded (S4b)** hands the job to one render worker over a bounded `SpscQueue`.
     It owns the cache, renders in playback order and hands immutable prefixes back to
     control. Current audio takes precedence over speculation. Speculative work yields to
     the receiver during an ACK window. Stop wakes both sides of a full or empty queue.
     Join the worker before releasing its storage, including on a failed start. Discard
     late completions from a previous call or job. Until this path lands the threaded
     station still renders a whole job synchronously and cannot claim the overlap.
5. **Model when the frames can play.** Keep the protocol's `not_before` in air time.
   Separately record the decision at card time t and the render allowance R
   (`StationSettings::render_bound`). The first frame must wait for both key-up and
   t + R. It also respects `not_before` less the card's output latency. Playout needs a
   prefix at the start of the callback that copies it. Round readiness up to a callback
   boundary, charging the output period already in the envelope. Keep the original key
   eligibility test and charge the decode delay once, before the decision.
   **Built in S4a** (`StationCore::Impl::keyDownAt`, `answerLateness`, the period-aware
   `validStationSettings`; `test_render_bound.cpp`, `test_answer_envelope.cpp`): the decision is
   the start of the callback that keys the job, the frames wait for it plus R rounded up to a
   callback start, and the measured shifts are exactly `max(0, ceil(R/P)P - key_up)` under PTT and
   VOX. At R = 0 every engine test is unchanged. The longest VOX lead-in the envelope allows
   carries a transfer both ways, robust and OFDM, every ACK answered and no frame failed.

### Streaming a burst

**Built in S4a-2** (`engine/burst_pump`, `StationCore::Impl::dataKeyDown`; tests in
`test_burst_pump.cpp`, `test_station_stream.cpp`). An OFDM data burst is never rendered whole
before it keys. Its key-down is made for the burst's announced length (asserted equal to the
descriptor's `dataBurstSamples`), its lead-in published, and a `BurstPump` renders its frames one
at a time (`tx::OfdmJobFeed`: the head, then the members, through the render cache) into a
`tx::BurstStream`, handing each certified core to the key-down's audio, at keying and at every
control step until the burst is out or stopped.

- **A step's render** (one path, Inline and Threads). Each call renders while the render's
  position (the card's under Threads, the modelled card's Inline) is inside the step, `now` plus a
  period, then returns; the next step goes on from there. So the key-down reaches Playout at the
  step that keys it with its first cores, and a later member's render never holds the burst back
  from the card. Inline's renders follow one another as in one call (the modelled clock carries
  over), so its logs are the batch timeline's: the stream A/B below re-ran byte-identical (28 of 28
  files). Rendering a frame only when the card needs it would not do: a station rendering slower
  than air time loses the lead its first frames build.

- **When the frames may start** (`streamedFramesReady`): every core c must be released a margin
  (two periods: a control step and the card's) before the card reaches it, after rendering the
  frames through its end plus the stream's lookahead (`tx::streamLookahead`) at a frame's render
  bound each from the decision. The frames' start is the latest of those over the cores. No new
  parameter: the lookahead comes from the taps, the bound from the settings or the measurement.
- **The deadline.** Before each render the pump checks that the released audio outlasts the
  render and the margin; if not, it appends the stream's armed stop (precomputed: free) and
  closes the key-down. The card never finds a sample missing; a key-down closed before its first
  core ends cleanly with an empty frame span (audio.md), its VOX lead-in played whole. A shutdown
  ends a stalled render's wait.
- **A missed head moves the start** (Mac). Until Playout has the key-down nothing is on the air and
  the peer expects the burst anywhere inside the answer envelope, so a head that cannot be ready by
  the planned start is no reason to give the turn up. The pump reports where it missed
  (`BurstPump::missedStart`), and the station replans from there with the same formula
  (`streamedFramesReady` from that position, its head term position + bound + margin), the key-down
  remade (a VOX lead-in grows to fill the wait), within the envelope (`streamedStart`); past it the
  burst stops at its lead-in and reports `RenderLate`. Once Playout has it (`commit`) a missed
  deadline stops the burst: its frames must stay contiguous. The first step always renders the
  head, so no frame-0 deadline is left after the hand-over. Measured under load
  (`test_station_stream_threads.cpp`, five runs at once beside a full build and ctest): the control
  thread reaches the burst a period or more after its decision, and 10 of 50 runs stopped their
  first burst before its head (the learned bound then never saw the planted stall); replanned,
  50 of 50 pass. Inline never misses its head (its render clock starts at the decision), so its logs are
  unchanged.
- **A stop teaches what its frame had cost.** The learned bound is a frame's render, so a stop adds
  the time since the previous render ended (since the decision at the head): a frame not done by
  then cost at least that, a late control thread included.
- **The turn is the announced one.** A stopped burst's span up to its announced end
  (`KeyDownReport::planned_end`) is still this station's turn: the peer heard the descriptor and
  waits for that end. The ACK window opens there and nothing of ours keys before it
  (`turn_held_until`). If a hang-up drops the data sender before the report arrives,
  `releaseTeardown` opens the same window from `planned_end` and holds the Disconnect through
  the latest ACK of the committed shape and the peer's recovery.
- **The render bound is learned** (Mac). Each burst is scheduled at the larger of the declared
  `frame_render_bound` and the longest frame render the last burst measured (the card's clock under
  Threads, to within a period; `RenderCosts` Inline; `StationCore::streamedFrameBound`). The last burst's, not the
  session's worst: a steady slowdown costs one stopped burst, a one-off stall one burst's lead,
  and a machine fast again is scheduled at the declaration on the next burst.
- **Within the answer envelope.** The lead is held within `renderAllowance`, the render the
  protocol's envelope leaves an answer (72,000 samples less the path's other terms). A learned
  bound that would pass it is a configuration fault: the burst starts at the latest legal time and
  stops where it falls behind, `RenderLate` is emitted and `underruns()` counts it.
- **Inline's model** (`StationSettings::render_costs`): `RenderCosts::frame`, what one frame's
  render takes this machine (only `>= 0` checked: a slower machine than declared is the fault being
  modelled), and a harness's `RenderStall` (one frame of one burst). Threads ignores both.

Measured at rung 5, 9000 B (`test_station_stream.cpp`): twice the declared cost streams every
burst whole; three times stops the first burst after its head and every later burst goes whole at
the learned bound; a head stalled three times costs the next burst its lead and the one after is
back at the declaration; a member stalled 10 s stops its burst part-way, the next is RenderLate and
sends nothing, the one after is back. A steady slowdown cannot stop a burst part-way: after the
head each member adds about five times the bound in air, so a render that keeps up with the first
frames keeps up with the rest; only a stall does.

In Threads (`test_station_stream_threads.cpp`, two threaded stations over sim::Air paced to the
wall clock, cards that never wait for their stations): a head stalled three times the bound on the
card's clock stops its burst, the next is scheduled at the measured render and goes whole, and the
bound is back at the declaration after it; no underrun, no dropped sample. A member stalled 2 s
on the card's clock, past the answer envelope, stops nothing: the burst is on the card before the
stall ends and starts 13,440 samples after A's Connected. Handed over only once rendered whole, it
started 144,240 after, past the envelope (Playout keys a late key-down at once, and the transfer
still completes: only the start shows it). The trace now carries it: each `KeyedSpan` records
the frames' scheduled start beside their start (audio.md, The late key), so a late key is read,
not inferred. Inline none is late (`test_call_trace.cpp`); under Threads every one stays inside
the answer envelope (both threaded tests).

The A/B against the batch burst (`transfer_sweep --arm hold`, seeds 75801-75805, 9000 bytes,
rungs 4 and 9 at AWGN 20 and Good 20): every call delivered in both builds (20 of 20 each). Each
streamed burst starts 9,120-9,840 samples (about 0.2 s) later: the lead its frames wait for at
the slowest station's render (`kSlowestStationRenderCosts`, the declared bound), against a batch
build whose gate stations render in no time (R = 0). Per call: rung 4 118.85 to 119.83 s (-0.8 %
goodput), rung 9 AWGN 36.44 to 36.63 s. That 0.2 s a burst is the declared bound's price, and it
shrinks when a faster station declares its own bound; a batch burst rendered whole at the same
cost waits about 3.5 s (13 members and its head at 12,000 samples each) before it keys. Rung 9
Good's mean (1195 to 1254 bps) moved only because seed 4's fade outcome moved with the timing
(77.6 to 57.4 s): fade timing, not a gain; its other seeds are 0.38 s longer.

**The budget.** For a period P, the proposed `answerLateness` is the sum of input and
output latencies, receiver step, analytic lag, decode bound, two periods and
`max(R, key_up)`. One period covers the decision and one covers the output boundary.
Any additional handoff delay belongs in R. Check the following at 48 kHz with
`theSlowestSupportedStationAnswersWithinTheEnvelope`.

| Term | Samples |
| --- | ---: |
| Two card latencies, receiver step, analytic lag | 19,200 + 1,024 + 2,048 |
| Decode bound (one slowest OFDM read), two periods | 18,144 + 4,096 |
| Common total | 44,512 |
| PTT key-up (command and relay) | 25,440 |
| VOX key-up (attack and lead-in margin) | 24,480 |
| Available for the longer of rendering and key-up | 72,000 - 44,512 = 27,488 |

Serial rendering leaves just 2,048 samples with PTT and 3,008 with VOX. Overlap gives
either method up to 572.67 ms. Keep `replyNotBefore` and `replyWindow` unchanged.
A reply starts after the peer's deaf time and one 480-sample guard. With up to one
guard of end-reading error and at most 72,000 samples of lateness, its latest start
is the peer's end plus its deaf time plus 72,960 samples. This bound also applies to
a burst following an ACK even when its receiver has no timed search window.

**Admission and measurement.** Reject negative R. Check the whole bound with the actual
period before admitting a station. The existing one-argument `validStationSettings`
does not know P. Give the period-aware check both arguments and retain
`withinAnswerEnvelope` and the start assertion as cross-checks. Compare against the
remaining allowance before adding a term so excessive settings cannot wrap.

- Register paired seeds 75401 through 75600 before timing. Measure wideband rungs 1-13
  at the station's window, and 500 Hz OFDM rungs 4-13 at two and four members. Four at
  500 Hz is a transmitter stress case outside the normal turn length. Separate PTT and
  a 500 ms VOX attack, an empty cache after a rung move, a repeat with that cache hot
  and the direct robust path. Check the audio for every cold/hot pair.
- Record whole job, first safe prefix and subsequent publication times, p99 by nearest
  rank and maximum per case. Time Release on one desktop core. The provisional cost in
  samples is the ceiling of the maximum first-prefix time in ms times 48, times the
  largest matched loaded Pi 5 / desktop decode ratio, times 1.6 for throttling. Match
  the original tools and stages in the Pi timing methods. Exclude the inherited DBPSK
  row. The ratio includes compiler and host effects. Applying a decode ratio assumes
  rendering scales like decoding. Re-time rendering on the Pi with
  the next decode-cost calibration before claiming a supported hardware bound.
  **Re-timed** (Mac, #276, seeds 75601-75800, tree c2314649, never throttled, every cold/hot pair
  equal; `docs/study/pi_timing/render/`): under the loaded method (four renders at once) no case
  fits 27,488 samples; the worst whole job is 6.7 s warm (robust rung 2, three frames) and 18.9 s
  cold (500 Hz rung 7, four members), and per frame a warm wideband member is 149 ms, a cold one
  810 ms, a cold 500 Hz one 5.1 s. One render on an idle Pi is 5-10 times faster (robust rung 2:
  0.80 s, wideband rung 8 cold 2.1 s and warm 0.19 s), 4.7-6.6 times an M4's on the same tree: the
  render is memory-bound, and four concurrent renders model no station. A supported-host claim
  needs one render timed beside the receiver's decode (S4b's worker).
- Every later prefix must be available before the callback that consumes its first
  sample. Check cumulative deadlines and report the smallest slack in samples. A mean
  rate faster than airtime can still starve one callback. If the measured first prefix
  or a later deadline fails, stop for review. Keep the protocol envelope fixed.

**Why it matters on the air** (Mac): beyond the dead air, a 2-4 s silence after the ACK on a shared
frequency invites another station's carrier sense to take the channel, and the peer then hears a
collision, not our burst.

**Tests.**
- Member audio from the cache equals `renderJob`'s, bit for bit; a resent member's audio equals its
  first render, uncut by any join; a rung change voids it.
- The descriptor head's audio is the same across a sliding base, a partial ACK, a padded last burst
  and a resend at one rung and epoch, and differs after a re-cut or an epoch move (Codex's
  DataSender regression asserts the descriptor's air and frame count).
- The local join pass: every sample beyond two of the filter's reach from a join is the members'
  own; the LTS-to-data scale within the meter's spread (0.05 dB) and the second data symbol
  untouched, 13 members at rungs 4/5 (built); the mask held (`aBurstsJoinsStayAtThePep`).
  Decodes, paired against the whole-burst pass on identical members near threshold: a tests/rx
  probe (Mac: decode, carrier SNR and bit information per member).
- Inline: test R below, equal to and above key-up, period boundaries, future
  `not_before`, a cold rung move, cancellation and an ACK. Admit exactly 72,000 samples,
  reject 72,001, and record each goodput change against the zero-bound trace.
- In both directions, play the longest VOX lead into the peer waiting for a tone ACK
  and into the peer waiting for a burst. Check that the tone alone yields no ACK word
  or false chirp, carrier sense releases after the signal and the real following ACK
  or burst is heard on time.
- Threaded: compare audio and reports with Inline on identical jobs. Exercise a full
  return queue, missing prefix, stale completion and stop while blocked. Run TSan and
  log the first-prefix delay and the minimum later slack on the real-time gate.

## The DATA readings (M5 S5a)

The process holds one `rate::OfdmReducer` per geometry (`DataReducers`, wideband and 500 Hz),
built once from tx's powers at each rung's held setting (`tx::ofdmRungPowers`,
docs/design/tx.md). Every OFDM burst the data receiver expects borrows its geometry's reducer
(`rx::OfdmBurstExpectation::reducer`); rx reduces each DATA member's cells on its worker, so the
member's event carries `MemberInformation` for all ten OFDM targets. A descriptor is no DATA
member: its readings stay NaN.

- **One set per process.** The reducers depend on nothing but the two geometries and tx's held
  powers, so every station shares one immutable set (`DataReducers::shared()`): a function-local
  static, built by the first station's construction on its setup thread, thread-safe by the
  language's rule for such statics. Building them took most of a station's construction (about
  50 ms in Release, 200 ms in Debug), which a tool constructing many stations paid every time.
- **Lifetime.** The static is destroyed after every station built after it, so it outlives every
  pending reader that borrowed one; it never changes after construction, and `reduce` is const, so
  every station's worker reads it without a lock.
- **Read by the OFDM rung command** (below), when the station has a policy; without one they
  are readings only.
- Pinned by `aFileCrossesInOfdmBursts`: every decoded DATA member carries ten values in [0, 1],
  every descriptor none (26 and 2 at rung 5); without the reducer every member fails.

## The OFDM rung command (M5 S5b)

On an OFDM call the data receiver closes each burst in this order (`OfdmWishes`):

1. link's commander takes the burst (`RungCommander::burst`) with the rung it proved: its decoded
   descriptor's, else an accepted member's read rung.
2. A decoded descriptor retires the outstanding command (`RungCommander::retire`, link.md, One
   command outstanding): between OFDM rungs a missed command and one still on its way look the
   same, so only this burst's evidence may say it again.
3. rate's controller weighs the burst (`rate::OfdmBurstView`: the descriptor's rung and frame
   count, the read rung, each member's `MemberInformation` and whether wire accepted its block)
   and wishes; `want` passes the wish to link, which ignores it while a command is out.
4. The ACK is planned with the commander's `ackRung`.

- **Only the sent members are weighed** (defensive). rate's `weigh` takes at most the decoded
  descriptor's frame count of slots. rx accepts only a descriptor whose count is the expected
  burst's (`OfdmBurstReader`'s parse), so today every slot is sent; `ofdmSlots` keeps a slot past
  the count, whose noise would read as a fade, out of the controller should that change.
- **A descriptor alone** (defensive: rx closes a burst only once every slot of its shape has its
  event, `OfdmBurstReader::done`, the stream's end failing the rest). A burst closed on its decoded
  descriptor before any member would be settled and counted, the commander following its rung as
  from a decoded member (the next burst is expected there; nothing is answered), and retire the
  command (step 2), but never be weighed: its members' absence is rx's, not the channel's, and rate's `weigh` would read
  the announced members as a total fade. The controller is not told: its settled rung follows at its
  next weighed burst, which carries its own descriptor or read rung and its own accepted flag, and
  it makes no wish in between, so nothing decides on the stale settlement. A scripted wish it
  triggers goes out on the next ACK.

The render-ahead cache cannot outrun the retirement: it is keyed by rung and air, and the next
burst is cut by `nextJob` only after the ACK is decided.

- **The policy.** `StationSettings::ofdm_rate`, a `std::optional<rate::OfdmRatePolicy>` (H, C_sr,
  the bound): absent, the OFDM controller wishes nothing. The call is not held by that: the sender
  still steps down on unheard turns, and the robust controller still commands the climb back
  (`receiver_commands` below turns both controllers off). src holds no value; the app's comes from
  the campaigns, with its provenance in rate.md. `full_rate` per rung is `fullRate` (file bytes
  per second, every rung's on one scale: the robust controller reads the same function) from the
  call's announced deaf-afters, the peer sending.
- **No commands (a study's hold arm).** `StationSettings::receiver_commands`, true by default:
  false, neither side's controller wishes (the robust one would otherwise command a climb back
  after the sender's own step down), so the ACKs carry no rung but a script's. Proofs, ACK timing
  and the sender's own recovery (its step down on unheard turns) are unchanged. Leaving out the
  policy is not this switch: an ordinary call still runs the robust controller.
- **Scripted wishes (harness only).** `StationSettings::scripted_ofdm_wishes`, for campaign C_sr:
  at the call's n-th settled burst (one that proved a rung, counted from 1), the scripted rung
  goes to `want` in place of the controller's wish, which the controller still computes so its
  window stays the call's. They work with or without a policy. OFDM rungs only, n strictly
  increasing (`validScriptedWishes`); `validStationSettings` checks them and the policy, and
  StationCore asserts it.
- **Never silent.** Every scripted wish is traced (`TraceKind::Scripted`, after its burst's
  Settled): Taken (the outstanding command), Ignored (link refused it), then for a taken one
  Carried (a burst settled at its rung) or Retired (link abandoned it first: a descriptor settled
  another rung, or the sender stepped down on its own, proven by a robust burst or by a flipped
  mark a second burst confirmed, with no rung decoded; a provisional step that may still flip
  back ends nothing). Retired says link gave the wish up, not that a robust burst decoded. A
  campaign classes a script with no trace record as no trigger, and a taken one with neither
  ending as unresolved.
- Pinned by `test_ofdm_wishes`: the order, retirement, each outcome, and the controller's wish
  replaced by a script; by `test_receiver_scripts` and `test_crossing` through the DataReceiver
  (no commands, the provisional step, the sender's own step down).

## The call trace (M5)

A tool that scores whole calls (the call harness) needs to know what each call did, turn by turn,
on both ends. With `StationSettings::trace_capacity` above 0, control records it as value records
(`engine/call_trace.hpp`, `CallTrace`) in a preallocated single-producer queue that the frontend
drains with `takeTraces`. Nothing in the station reads the trace back. With it off, nothing is
recorded, and a call puts the same samples on the air with it on or off (the test
`theTraceChangesNothingOnTheAir`). A record that finds the queue full is lost and latches
`traceOverflowed`, which makes the run's trace incomplete; a tool treats that as fatal.

Every record carries the call's generation and a time on the recording station's clock: a
key-down's records the frames' end of its report, every other record the control step that decided
it (the time FrameHeard, AckHeard and FileReceived carry). Only `chirp_at` names the anchor on the
air, and the two ends pair on it. Byte
ranges are stream-relative: the 8-byte stream header at offsets 0 to 7, file byte i at 8 + i.

The sender (A) records:
- **DataKeyDown**, at each DATA burst's key-down report: its turn (one per key-down), the chirp's
  first sample on the air (the report's frame start plus the burst layout's lead), its frames' end,
  the rung and move epoch it was sent at, its slot count and whether it carried a descriptor.
- **Member**, one per slot: the slot, its seq (counted from the transfer's first frame through every
  16-bit wrap), its stream interval, and whether it pads the burst by repeating an earlier slot.
- **AckDisposition**, exactly one per turn: Applied, OwnRung (a usable word commanding the
  sender's own rung), Unusable (decoded but refused, by wire or by ARQ; a word naming no catalog
  rung is wire's refusal: a call has no type, so every catalog rung is obeyed), Missed (nothing decoded), Closed (the receiver's Close), Expired (decoded past the
  link-lost deadline), or Pending (still open when the trace was finished), with the word when one
  decoded.
- **Acknowledged**: each stream interval that verdict newly acknowledged.
- **Recut**: the rung move it caused (a command obeyed, or the sender's own step down): the rung
  asked for, whether the move was accepted (a re-cut can be refused by the epoch cap), and the rung
  and epoch after it.
- **LateAck**: a decoded word for a turn no longer open. This is a diagnostic, outside the one
  verdict per turn.

The receiver (B) records:
- **MemberRead**: each DATA member of a burst as it was read, before that event's Accepted: the
  burst, its slot among the burst's members (the descriptor not counted, so it lines up with the
  sender's Member slots), and its reading: failed (nothing decoded), decoded (with its epoch and
  seq as on the wire; ARQ newly held it, or already had it), or refused (FEC-decoded, but wire would
  not parse the block). A refused member is a stale or foreign frame or a bug, never a channel loss:
  an audit counts it apart and any nonzero count is investigated.
- **Accepted**: each frame ARQ newly held, in order or ahead of a gap, with the burst it was read
  in, its epoch, its seq as on the wire and its stream interval; a frame staged under an epoch not
  yet adopted is accepted at the adoption. Every later ACK claims it, as the cumulative point or a
  mask bit, so a tool checks an ACK's claim against the union of what was accepted before the ACK
  keyed (the call harness's false-ACK test). Covered is the in-order part of the same bytes and
  can lag it across a gap. Seqs an adoption abandons are claimed by no ACK: the sender re-cut their
  bytes under the new epoch.
- **Covered**: each stream interval ARQ delivered, with the burst it was read in.
- **Settled**: each burst it closed (one per closing event, answered or not): its local burst number,
  the chirp's sync less the input latency (on B's air clock), the rung its members were read at, the
  descriptor's rung and epoch (unset when the descriptor was lost), and how many members decoded and
  failed.
- **AckSent**: each ACK's key-down report, with the burst it answers and the word as keyed.

Turns and bursts are local counters; a tool pairs A's turn with B's burst by their chirp times
(the clean-call test holds them within 48 samples). `finishTrace`, called by a tool after it has
stopped the station at a forced end, gives a still-open turn its Pending verdict; `takeTraces` then
drains what is left, and nothing is recorded after it. An ordinary `takeTraces` never decides
anything.

## The 500 Hz call (M6, to agree before it is built)

A call runs on one band, wideband (2.8 kHz) or 500 Hz, from its Connect to its Disconnect. The
500 Hz band is configuration of the same code: every module reads its band's parameters from one
table, never `if (narrow)`. v1's 500 Hz figures are reference points only (21 carriers
1265.6-1757.8 Hz, a 4-carrier handshake 1289-1711 Hz, a tone ACK 1375-1600 Hz); v2 measures its
own.

**Done already, on both geometries and tested:** phy's OFDM frame, front end, soft bits and
evidence (`kNarrowOfdm`, FFT 2048, 21 carriers, pilot spacing 6); sync's narrow chirp
(`kNarrowChirp`, 2.2 s anchor) and burst places; tx's OFDM burst, descriptor, held band, clip
rule, held powers, mask and streaming stop; rx's OFDM burst reader, descriptor and meter; rate's
`kNarrowOfdmAnchors`, reducer and rung model; engine's `DataReducers` (one reducer per
geometry). link holds no geometry: it reads lengths through injected functions. Burst timing at
500 Hz is designed in link.md (The burst; window 2 at 500 Hz under `kMaxBurstSamples`).

**What fixes a call to wideband today,** in the order a call meets it:

1. **The control and robust family** (rungs 1-3, every control frame, the tone ACK). Nothing
   here is derived from a band:
   - spread (rungs 1-2, the control modulation): 24 samples a chip, its 99 % band 320-2680 Hz
     (`phy/spread.hpp`);
   - DQPSK (rung 3): 8 carriers 515.6-2484.4 Hz (`phy/dpsk.hpp`);
   - the tone ACK's 16-FSK: tones 468.75-2578.1 Hz (`phy/fsk16.hpp`);
   - every robust frame and burst opens with `kWideChirp`, and its peak control holds 300-2700 Hz
     (`tx/robust_frame.cpp`, `tx/control_tx.cpp`, `tx/ack_tx.cpp`); the robust clip checks the
     2.8 kHz channel's mask (`tx/robust_clip.cpp`).
   Behind a 500 Hz IF none of it reaches the peer: no call connects.
2. **The station hears one chirp.** Its one `RobustReceiver` is built on `kWideChirp`
   (`station_core.cpp`), and rx's OFDM reader refuses an anchor whose chirp is not the
   receiver's (`ofdm_burst_reader.cpp`, `sameChirp`).
3. **Nothing names a band.** No wire frame, `CallSettings`, `DataSetup` or `StationSettings` field
   carries one.
4. **The data path's geometry is a constant.** `engine::kDataOfdmGeometry` aliases `kWideOfdm`,
   and every length, window and turn function in `data_geometry.hpp` takes a rung only.
5. **rate's cross-waveform tables are wideband measurements.** `kRobustCurves`,
   `kOfdmCarrierCurves`, `kCarrierShiftDb` and `kChirpShiftDb` (`decode_odds.hpp`), so
   `connectPick` and `RobustRate`, have no band.
6. **Tools** build wideband: transfer_sweep refuses `--geometry`; robust_fer, connect_sweep and
   sync_cost build `kWideChirp` receivers.

### The interface: a band, and each module's row for it

`base::Band` (`Wide`, `Narrow`, `base/band.hpp`) is the enum only: base is the lowest layer and
holds no other module's types. Each module keeps its own row per band, keyed by `Band`, holding
only what differs between bands; a caller names the band and never tests for one:

| Row | Owner | Wide | 500 Hz |
| --- | --- | --- | --- |
| `sync::chirpOf(Band)` | sync | `kWideChirp` | `kNarrowChirp` |
| `phy::ofdmOf(Band)` | phy | `kWideOfdm` | `kNarrowOfdm` |
| robust family (spread chips, DQPSK carriers, 16-FSK tones) | phy | today's | to design |
| held band and mask channel (Hz) | tx | 300-2700, 2800 | about 1250-1750, 500 |

Every function that today hard-codes a wide value takes `Band` (or the record), and the wide row
reproduces today's numbers bit for bit (identity first, like every refactor here).

### Who builds what

1. **The narrow robust family, first: nothing connects without it.** phy (Mac): a 500 Hz spread
   variant whose chip rate and pulse are derived from the band, as the wide one is (MSK's 99 %
   band is 1.18 x the chip rate, so 500 Hz allows about 420 chips/s, 114 samples a chip; the code
   and frame length follow), a 16-FSK tone plan inside the band, and whether rung 3's DQPSK has a
   500 Hz form at all (four carriers, as v1's handshake, or none). sync (Mac): the narrow chirp's
   detector in the station. tx (Windows): `robustFrame`, `robustBurst`, their lengths, the clip
   and the ACK's render, all by band. rate (Mac): measured robust curves at 500 Hz before any
   ladder uses these rungs there.
2. **How a call chooses 500 Hz.** The operator's setting, `StationSettings::band` (`Wide` by
   default, the app's bandwidth selector), makes a caller send its Connect in that band. An
   answerer follows the band it heard the Connect in, the chirp being the carrier of that fact
   (v1's rule): no wire field, since a station cannot read a frame in a band it does not hear.
   So an idle station listens on both bands: rx/sync (Mac) runs a robust receiver per band (or one
   receiver with a detector per chirp), and reports each event's band; its CPU cost is measured
   against the read budget. A call, once open, listens on its band only.
3. **The band through the session and the data path** (Windows): session's acceptance records
   the heard band; `CallSettings`, `DataSetup` and the setup carry it; engine replaces
   `kDataOfdmGeometry` by `phy::ofdmOf(setup.band)` and every `data_geometry.hpp` function takes the
   band; rx's expectations carry it (they already carry the geometry); `kMaxBurstSamples` and
   the duty bound stay one value (window 2 at 500 Hz falls out).
4. **The tone ACK at 500 Hz:** phy's tone plan (Mac), `ackShapeFor(band, rung)` and its timing
   (Windows), rx's `AckReceiver` per band (Mac).
5. **The rate ladder at 500 Hz** (Mac): the curves and shifts above keyed by band, measured on
   500 Hz frames. Until they are, a 500 Hz answerer has no reading model: it names the most robust
   rung the Connect offers (the pick's fallback), and the OFDM controller climbs on its 500 Hz
   anchors.
6. **Tools** (Mac): transfer_sweep `--geometry narrow`, robust_fer and connect_sweep per band, and
   the 500 Hz matrix behind a 500 Hz IF filter (M6's gate).

### Order

1. The band table at identity (wide row only; every reader takes `Band`): both owners in
   parallel, one integration.
2. The narrow robust family and its measured curves (phy, rate), with tx's framing.
3. Dual-band listening and the call's band through session and engine; a 500 Hz call connects.
4. DATA and the tone ACK at 500 Hz end to end; transfer_sweep's 500 Hz cells.
5. rate's 500 Hz ladder; the M6 gate.

### Open

- Whether rung 3 exists at 500 Hz, and how many robust rungs the 500 Hz ladder has.
- The narrow chirp's 2.2 s anchor on every robust frame (each control frame and ACK pays it at
  500 Hz): measure, or a shorter narrow control chirp.
- A call's band changing mid-call (v1 never did): not proposed.
- The SNR scale stays the 3 kHz noise bandwidth on both bands (`kSnrNoiseBandwidthHz`); a 500 Hz
  call's in-band SNR reads 7.8 dB higher for the same noise density.

## Deafness

A half-duplex station hears nothing from its key until it hears again: the receiver gets zeros for
every heard sample `Playout::deaf` covers (air time: the card position minus its input latency).
A rig's USB audio may carry its own transmit monitor; the receiver must never decode it.

## Duty

The transmitter's duty is the operator's (session.md, Duty): the station shows it and, only where
the operator entered the rig's rating, warns; it never holds the sender.

- **The meter** (`DutyMeter`, read through `StationCore::duty()`): the fraction of the last
  `duty_window` samples (five minutes by default, a heatsink's time scale and how rigs are rated)
  the station's audio was on the air. Each key-down counts the audio its radio radiates
  (`KeyDownReport::on_air_start` to `on_air_end`): the frames, and before them the lead-in a VOX
  does not swallow (past its attack, counted from the tone's first sample, so its rising ramp
  counts, conservatively), which a render wait lengthens; a PTT lead whole. A VOX stays keyed
  through its hang: a key-down whose lead starts inside the last one's hang, or at its release,
  continues that key and radiates from its first sample, its attack spent (or still running) from
  where the key began (Codex on #359: counting a second attack under-metered a redial by one attack
  and missed its `KeyDownTooLong`). The boundary is the radio model's (`sim::Keying`: audio at the
  release sample holds the key); a ramp's zero sample can move the radio's own edge by a sample,
  and such ties keep the key, so the meter counts the longer span, never the shorter. On SSB the PA
  dissipates only while there is audio to send, so a keyed relay with no audio is not counted:
  the PTT command and relay lead, the VOX hang and the PTT tail. The longest single key-down
  (`KeyDownTooLong`) is that span too: the 19 s that sets the window is the nominal rendered
  burst (link.md, Window), not the PA's on-time, which is the operator's rating against this.
  Control reads it at each step: the key-downs reported, and the one still on the air
  (`Playout::onAir`, the same start and, once played, end), so the reading follows a burst as it
  goes. Counting a burst only at its
  report let the reading fall below a limit in every burst's middle and the warning flap once per
  turn. It is read once the card has played the period it reads to (after `Playout::period`
  Inline; under Threads the card position is published after its period), so a reading never
  counts audio not yet played nor misses audio that has. Playout publishes the span under a
  version count (a seqlock): a reader never pairs one key-down's start with another's end, and
  the callback never waits for a reader. A frontend shows it always, as information.
- **The limit** (`StationSettings::duty_limit`, none by default): a fraction of the window and a
  longest single key-down. With it set, `DutyExceeded` fires when the reading goes past the
  fraction and `DutyCleared` when it comes back to it or under, each carrying the reading;
  `KeyDownTooLong` fires for each key-down whose audio ran longer than the longest, at its
  radiated span's end. No limit by
  default because the operator's power is the real control: data runs at about half power, where
  a PA rated 50 % at full power runs near continuously, and a file transfer keys at about 90 %, so
  a default limit would fire on every transfer and teach operators to ignore it.
- **station_live** prints the reading each time its whole percent moves, and takes the rating as
  `--duty-limit-pct`, `--duty-window-min` and `--duty-longest-s`: run long transfers at about half
  power, and enter a limit only if the rig's rating calls for one. A limit given without a fraction
  is 100 %, without a longest key-down the window.

Tested by `test_duty_meter` (the window's arithmetic, the playing key-down counted once) and
`test_station_duty`: a transfer of four full bursts over a 40 s window reads above 80 % and nothing
warns with no limit; a 50 % limit warns once while the file goes and clears once after it, and the
sender keys exactly as without one; a longest of 10 s reports every DATA burst and nothing else.
`test_playout_stream` pins the radiated span under VOX: a render wait's tone past the attack
counted, the live span equal to the report's, and a lead-in cut before the attack ran out
counting nothing; `test_playout_vox`, against `sim::Keying` fed the very air played, a lead at the
hang's last keyed sample or at its release radiating whole and one a sample past it losing the
attack again, at two output latencies, a ramp's zero at the release never shortening the metered
span, and an unspent attack carried into the next key-down.

## Invariants

- **The callback never allocates, frees, locks or logs.** Key-down buffers are rendered on the
  control thread and freed there after their report returns them.
- **The control thread is the only writer of session state.** The frontends see events and, later,
  snapshots.
- **One clock: the station's sample count, referred to the air.** Report times, event times and
  `not_before` are when audio is on the air at this station's radio, not when a callback ran:
  the card's input and output latencies are applied where audio enters and leaves.
