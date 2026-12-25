# audio

## Purpose

The sound card, PTT and the modem's only clock (SPEC, Modules). `audio` moves samples and keys
the radio. It makes no DSP or protocol decision.

## Interface

- **`audio/spsc_queue.hpp`:** `SpscQueue<T>`, the lock-free single-producer, single-consumer
  queue every thread hand-off uses (`docs/design/engine.md`).
  - `tryPush` / `tryPop` move one element;
  - `pushSome` / `popSome` copy a block;
  - every slot is allocated at construction.
- **`audio/playout.hpp`:** `Playout`, the transmit side of the callback.
  - `submit(KeyDown)` and `takeReport(KeyDownReport&)`: control thread;
  - `period(now, played) -> ptt`: callback.
  - `deaf(t)`: whether the receiver is deaf at air time `t`, for the engine to mute it;
    capture arrives late, so `t` may lie in an earlier key-down's span: the last eight spans
    are kept, a key-down before the receiver recovered joins the span before it;
  - `KeyingTiming`: the radio and card as configured, in samples: output and input latency, PTT command
    latency, T/R delay and tail, VOX attack and hang, receiver recovery.
- **`audio/wav_file.hpp`:** WAV in and out, for recordings and the rig probe.

- **`audio/sound_card.hpp`:** a real card, duplex at 48 kHz mono float, on miniaudio (SPEC 17;
  `thirdparty/miniaudio`, device I/O only, no other part of it compiled in).
  - `SoundCard::open(config, callback)`: capture and playback by their whole names
    (`card_choice.hpp`, `cardDeviceNamed`; empty for the system default), `period_samples` and the buffering
    `periods`. A missing card stops the start: no other is taken for it, since on a VOX radio
    playing to the wrong device transmits. Two devices of one name refuse too. A name as typed is
    resolved once before (`pickCardDevice`: the whole name, else the one name holding it; none or
    several refuse, naming the candidates).
    `capture_only` opens no playback device, for a station that only listens.
    `input_channel` hears one of the input's channels, below.
    A direction the operator did not name opens by an id: the backend's default by its id,
    listed or not (the backends find a device by id at open), else the enumerator's lone flag
    where its flags speak for the direction (ALSA's `default` PCM; ALSA is never queried, nor is a
    named direction; never on CoreAudio, which flags a duplex output default as an input too). With neither it opens
    with no id only where nothing moves it afterwards (WASAPI, its automatic routing off; ALSA),
    and is refused where a null id follows the system default (CoreAudio tracks the whole duplex
    device if either id is null; PulseAudio moves an unpinned stream): the operator names it
    (`defaultOpen`). The listing puts the default first when a listed device is it (`soleDefault`:
    the enumerator's flags can be wrong, a duplex output default flagged as an input on CoreAudio).
  - `loss()`: the backend stopped the device unasked or rerouted it. Terminal: from the first
    period that sees it (before or after the station renders) the card plays silence, keys
    nothing (its PTT line falls once lost) and never calls the station again. Not recalled: audio
    the backend already queued or replays, the output latency, a VOX hang.
    The callback (`CardCallback::period`, the station's) runs on miniaudio's audio thread with
    exactly `period_samples` each way; a period of another size is zero-filled, counted
    (`badPeriods`) and never reaches the station.
  - `bufferedSamples()`: the card's buffering each way, a lower bound on the station's latency;
    the driver's and the radio's own (its IF filter, its USB codec) are unknown, as on any rig,
    and the protocol's guard absorbs them.
  - `listCardDevices()`: the names, the default first when it is known (`capture_default`,
    `playback_default`).

- **`audio/input_channel.hpp`:** one channel of the input, below.
- **`audio/ptt.hpp`, `audio/ptt_line.hpp`:** the radio's transmit switch, below.

## One channel of the input

`SoundCardConfig::input_channel` is 0 for all of the input's channels, or one of them, from 1.

- **All of them** is miniaudio's own mix to one channel, their plain average. Measured on a virtual
  cable: a level on one channel of 2 comes in at a half, on one of 16 at a sixteenth. Where the
  system mixes before miniaudio does (ALSA, PulseAudio), the mix is the system's.
- **One of them** opens the input with all the channels it has and copies that one out on the audio
  thread (`InputChannel`), which allocates nothing there. A period of another length gives no samples
  and so stays a bad period.
- **A channel the input lacks** refuses the start, naming how many it has (`hasInputChannel`):
  asked for more channels than there are, miniaudio makes them up. An input that does not tell
  refuses too, as an ALSA device that converts to any number does; PulseAudio, tried before ALSA,
  tells. So does one that opens with another number than it told.

## PTT

A radio is keyed by its VOX, by a serial port's RTS or DTR line, or by CAT through Hamlib
(`PttKind`; the last is module rig's, `rig.md`, a running rigctld included). The keying method
follows from that choice (`keyingMethodOf`), and `keyingAgrees` refuses settings where the two
differ. `openPtt` gives the command path, a `PttSwitch`; a `PttLine` drives it from
`SoundCard::pttEdges()` on its own thread, since a command may block and the callback never may.

- **Fail safe.** The line decides from outside the station (`PttGuard`). It releases the radio,
  for good, when no card period comes for the stall bound while keyed, or when a key-down passes
  the station's longest with its margin. A lost card lowers the line itself. After any
  fault the radio is keyed again only by a new line.
- **A short release.** Playout may lower the line for one period only, shorter than the line's
  thread can count on seeing. `pttEdges()` counts every rise and fall, so a release missed between
  two looks still goes to the radio, ahead of the next key-up.
- **A failed command.** A refused or unanswered key-up may still have keyed the radio, so a
  release follows it. A release that fails is retried every 50 ms while the line lives and for two
  seconds as it closes. `PttFault::ReleaseFailed` stands until one gets through, and `close()`
  returns false if none did: the radio may still be transmitting, and only its operator can stop
  it. A frontend shows this above everything else.
- **A command that hangs.** A switch may block for `kLongestCommand`, one second. While a command
  is out for half as long again, `fault()` says `PttFault::CommandHangs`, from any thread: the
  radio may be transmitting, and nothing else can reach it through the path that hangs. An answer
  that comes later than that counts as a refusal. From then until a release has got through,
  `fault()` says `ReleaseFailed`: the warning never lapses in between. `close()` waits for the command, so a switch must
  keep its own time limit.
- **What no program can do.** If this process is killed, the system closes the serial port and
  the lines drop; a radio keyed by CAT stays keyed. The radio's own transmit time-out
  should be set.
- **Serial.** The port opens with RTS and DTR low, and only the chosen line moves. A POSIX open
  raises both for a moment before the program can lower them, and a USB adapter may pulse them
  when plugged in. The port is held for this program alone, so CAT needs another one, or keys by the
  line itself (`rig.md`).
- **Asking the radio.** While the radio is released the line calls `PttSwitch::rest()`, where a CAT
  path asks for the frequency. A key-up waits for its return, so the path does so only while the
  station keys nothing. That time is left out of `slowestCommand`.
- **Command latency.** `KeyingTiming::command_latency` must cover the slowest command, and
  `command_spread` how much sooner one may act. How fast a real switch may be is not known, so
  `keyedThrough` gives it no least time: the line falls only once the audio and its tail have
  passed. With too small a latency the start of a frame is lost. `firstCommandLatency` gives a
  starting value: 20 ms for a serial line, 200 ms for CAT. `PttLine::slowestCommand` reports
  what was measured, polls included. For CAT it includes the radio's answer, so it can read
  higher than the true keying delay.

## Recording

`createWav` exports one mono recording to a free name. It opens the destination exclusively and
writes through that same handle. Only the writer that claimed the name removes a partial file on
write or close failure. `writeWav` still replaces its destination. Both use the growing recorder's
PCM conversion and WAV header.

`Recorder` writes what a station hears and plays, whole, so that a test on the air can be studied
and replayed afterwards. Off unless `engine::StationSettings::record_to` names a folder.

- **The file:** WAV, 48 kHz, 16-bit, two channels: the card's input as it came (before the station
  masks its own key-downs) and its output. Both follow the card's clock. An hour a file, some
  700 MB, named by the UTC time it begins. Two stations may share the folder: a file is made only
  if its name is free, in one step. No callsign is in the name.
- **The callback only queues** blocks into an `SpscQueue` with room for ten seconds. The writer
  thread does the rest.
- **A slow disk** loses blocks, never audio on the air. Silence of the same length stands in for
  them, so every sample keeps its time, and `lost()` counts them for the operator.
- **A disk that fails** stops the recording (`failed()`), and the station runs on.
- **A crash or a power cut** costs about the last second: the header's length is brought up to date
  every second.

## Playout

- **Air time.** A sample written at card position p reaches the radio at p + output latency, or up
  to `output_spread` sooner where the latency is only a bound. A frame that must not start early
  (and the PTT ahead of it) is timed by the soonest, a key-down's end by the latest.
  Every time Playout reports is an air time on the station's clock, and `not_before` is one too.
  `period(now, ...)` handles the card positions from `now`: the callback for period p runs at card
  time p, whatever the wall clock says.
- **PTT.** The command reaches the radio `command_latency` after it is asserted, and the relay and
  PA take `tx_delay` more before audio reaches the air. PTT rises at a period's start: the last
  one that still lets the frames start at `not_before`, or at once when none does. It falls at
  the first period start that lets the radio, `command_latency - command_spread` later, release
  no earlier than `ptt_tail` after the last sample reached its input (output latency included). After a release
  PTT stays down for at least one period, so every reported release is an edge the radio sees.
- **VOX.** The modem never asserts PTT. A VOX key-down begins with a lead-in (`tx::voxLeadIn`: a
  1500 Hz tone at the frame's peak, 5 ms ramps, `vox_attack` + 10 ms long: `voxLeadInSamples`,
  the ramps outside the attack, so the VOX hears the tone up for its whole attack) that keys the
  radio and whose start the radio swallows; Playout places it so the frames themselves start at
  `not_before`. The radio stays keyed `vox_hang` after the last sample.
- **The report** gives the frames' first and last sample on the air, when the transmitter left the
  air, and when the receiver hears again (`rx_recovery` later). The session announces the
  difference as its deaf-after and times replies from the peer's; it has no VOX or PTT case.
- **The announced deaf-after** is `deafAfterBound(timing, period)`: the largest
  hears_again - frame_end any report can give (PTT: `max(ptt_tail + command_spread,
  command_latency - output_latency) + period - 1`; VOX: `vox_hang`; plus `rx_recovery` and
  `output_spread`, since the peer may have heard the end that much sooner). A station announces it before its first
  report; a test sweeps latencies, tails and frame lengths against it.
- **Deafness** runs from the radio keying until it hears again. With VOX it starts at the
  lead-in's first sample on the air, before the radio keys: conservative by up to `vox_attack`,
  which costs nothing, since a station hears nothing of its own while it is transmitting.
- **One key-down at a time, in submission order.** A station is half-duplex.

### Appending a key-down (M5 S4a)

Control reserves a fixed-length audio buffer before submission. The layout fixes the
total length, including lead-in and filter tail, before the frame samples exist.
Only the producer writes the unfilled suffix. It publishes a growing sample count with
release ordering after each contiguous append. The callback reads that count with
acquire ordering and copies only the published prefix. Neither side resizes the buffer.
A complete job starts fully published. A job identifier ties the writer, the key-down
and the report together. Keep the allocation alive until the writer and callback have
both finished. Return ownership through the report queue, including when it is full.
Reclaim storage on control only.

The frame's earliest card position is its air-time `not_before` less output latency.
Also wait for the render deadline rounded up to a callback start (engine.md, Turn
timing). The callback never waits for the producer.

- With PTT, raise the line at the usual key edge. The first frame's card position
  must also allow the command and relay delay less the output latency, floored at zero.
  Pre-frame zeros during key-up carry no frame samples.
- With VOX, start the lead at the key decision and keep the tone continuous to the
  first frame. Compute the duration before starting. If the render deadline dominates,
  lengthen only the 1500 Hz plateau. Preserve phase, both 5 ms ramps and at least
  `vox_attack` plus 10 ms. The tone depends only on peak and duration. Prepare it off
  the callback. With a 500 ms attack the normal lead is already 24,480 samples (510 ms).
  On the slowest station the 27,488-sample budget leaves at most 3,008 additional
  samples (62.67 ms) for the plateau. Test the full lead against the peer's ACK
  receiver, chirp search and carrier sense (engine.md, Turn timing).
- A hang-up before commitment revokes the pending job. After commitment, finish a
  healthy key-down in order. If the first or a later prefix is missing when due, end
  that key-down, observe the normal release and recovery times for audio actually sent
  and report a transmit fault with the first missing sample. Do not resume across a
  gap, announce a successful frame or arm an ACK window for a truncated transmission.
  Idle output stays zero. Keep the fault visible even if the frontend event queue fills.

Test both keying methods with the lead and a join inside a period, exact boundaries,
an append one callback late, a full report queue and a new call after a fault. Verify
the PTT falling edge and low period, VOX continuity and the reported deaf span.

**Built in S4a** (`audio::KeyDownAudio`, `KeyDown::frames_ready`, `audioStart`, `voxLeadFor`,
`KeyDownReport::first_missing`; tests in `test_playout_stream.cpp`): the fixed buffer and its
published count, the frames' readiness under both keying methods (PTT keys at its edge and zeros
fill the wait; the VOX tone lasts until the frames), the missing-prefix fault with the normal
release (a prefix missing at a period start drops PTT in that period, as a whole job ending
there would; a fault inside a VOX lead-in reports an empty frame span and hangs from the last
tone sample), and the full report queue.

**The latest start** (`KeyDown::start_by`, `aKeyDownPastItsLatestStartIsNeverKeyed`): a key-down
whose frames could only start later is never keyed, PTT or VOX. Its report says `skipped`, with an
empty frame span where they would have started, and `planned_end` as announced, so its owner waits
out the turn as after any fault.

**Built in S4a-2** (`KeyDownAudio::close`, `capacity`, `KeyDownReport::planned_end`): a streamed
burst's key-down is made for the announced burst and may be closed early (a stopped stream). It
then ends cleanly at what was published, even nothing (no sample missing: a closed end is not a
fault), and its report keeps the announced end, from which the ACK window opens.

**The late key** (`KeyDown::decided`, `KeyDownReport::scheduled_start`): Playout keys a key-down
handed over late at once and reports the real `frame_start`, so the ACK window follows and the
lateness is otherwise silent. The producer stamps the first period Playout could key it in (the
card's next period: one period ahead of the step's end Inline, two under Threads, where the
control step takes jobs up to two periods ahead), and the report gives `audioStart` there plus
the lead-in and output latency: where the frames were scheduled. `frame_start` less it is the late
key, zero for a key-down handed over on time (`aKeyDownHandedOverLateReportsItsLateKey`).

## The sound path's round trip

An answer reaches the caller after both stations' output, both receivers' input and the path twice.
An answer counts from the end of the caller's own transmission, however early: the short call's
from its frame's end, an ACK from where the caller hears again. With the output's spread in the
announced deaf-after, two stations on the application's unset values open short and take every ACK
down to a round trip of 20 ms, one card period each way, on VOX and both bands
(`aCallNeedsNoLatencySetOnTheQuickestCards`). Until then the short opening needed 72 ms and ACKs 62.
The longest, two simulated stations on the unset values (VOX, 40 ms of card latency assumed each),
no noise, true round trip (cards, radios and path together), measured before the spread added its
30 ms to each deaf-after:

| | wideband | 500 Hz |
|---|---|---|
| longest, opening and ACKs | 1.87 s | 1.88 s |
| longest with a PTT command of 450 ms, every ACK accepted | 1.70 s | 1.70 s |

The last row was stepped by 100 ms; at 1.76 and 1.79 s ACKs are refused and calls pass on repeats.

**What real paths take.** Published figures, none measured here:

- **Windows, shared mode:** 10 ms buffers by default, the engine 1.3 ms out and about 0 in, and the
  driver's own on top ([Microsoft](https://learn.microsoft.com/en-us/windows-hardware/drivers/audio/low-latency-audio)).
  That last part can rule: one USB interface measured
  [248 ms out and back](https://github.com/transit-audio/transit/issues/55) in shared mode, 23 ms
  through its maker's other driver.
- **macOS:** the device's latency, the stream's and a safety offset add to the buffers
  (`AudioHardwareBase.h`). A USB interface measured
  [two buffers and 1.7 ms](https://github.com/thestk/rtaudio/issues/491), 22 ms at our period.
- **Linux:** the USB driver queues up to
  [18 ms](https://github.com/torvalds/linux/blob/master/sound/usb/card.h). PipeWire adds its
  quantum, [1024 samples unset, 8192 at most](https://docs.pipewire.org/page_man_pipewire_conf_5.html):
  21 to 171 ms.
- **The radio:** receivers of 2.7 to 15 ms
  ([three models](https://groups.google.com/group/hamsci-grape/attach/12f9b2a0e967a/RadioDelayTesting.pdf?part=0.1)).
  A software-defined one took 184 ms from PTT release to audio and 138 ms from PTT to signal
  ([QST, April 2015](https://www.flexradio.com/wp-content/uploads/assets/QST-April2015-FLEX-6700-FLEX-6300-Review.pdf)).

The slowest cards and radios above at both ends, over the longest path, come to about 1.1 s: the
deadline holds. Two quick USB cards are near 45 ms by the macOS figure, before the card's third
period.

**Assumed values a radio can exceed**, none of which the deadline covers:

| assumed | real | if longer than assumed |
|---|---|---|
| output latency, 30 ms | Windows and SDR figures above | PTT falls while audio is still queued: past the 20 ms tail, the frame's end is cut |
| recovery after release, 20 ms | 184 ms, above | the station announces that it hears too soon; an answer's start can be lost |
| VOX attack, 30 ms | [5 to 500 ms, 50 unset](https://www.manualslib.com/manual/714932/Icom-Ve-Pg3.html?page=245) on one interface | past the lead-in's 40 ms, the chirp's start is cut |
| VOX hang, 500 ms | up to [3 s](https://www.manualslib.com/manual/381760/Yaesu-Ft-450.html?page=87) | the station is still transmitting when the answer starts |

Without noise the first and third are forgiving: a file of 1500 bytes (300 at 500 Hz) still arrived with
an output 220 ms longer than assumed, and with a VOX attack of 200 ms; at 400 ms (wideband) nothing did.
What the lost part costs near the noise floor is not measured, nor are the second and fourth.

### Measuring it in a call (design, not built)

The caller knows its frame's end on the air `e`, the deaf-after `d` it announced and the answer's start
as heard `s`, so it can compute `x = s - (e + d + G)`. A peer that is ready starts exactly on time, and
then `x` is the true round trip less what both stations assumed. A peer that is late only adds to `x`.

- **Kept:** the least `x` over a call's answers, from session's ConnectAck and signature and the
  engine's ACKs, forgotten when the cards reopen.
- **Said:** "sound path at most 85 ms", `x` plus both assumptions, taking the peer's as the
  program's own 40 ms. It is a bound: the peer's lateness, which a PTT peer nearly always has, and
  the path cannot be told apart from the cards.
- **Warned:** on the margin, which needs no assumption: `x + G` on the early side,
  `kMaxAnswerLateness + kRoundTrip + G - x` on the late one. Under 10 ms early: "answers arrive almost
  too early: set a shorter card latency". This station's own setting moves `x`, so either end can cure it.

## Invariants

- **`period()` never allocates, frees, blocks or logs.** A spent buffer returns in its report.
- **The idle output is exact digital silence.** VOX keys on the first non-zero sample.
