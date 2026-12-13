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
  - `SoundCard::open(config, callback)`: capture and playback by name (`pickCardDevice`: the exact
    name, else the one name holding it; several (two devices may share a name) or none refuse, naming the candidates, since on a
    VOX radio playing to the wrong device transmits; empty for the system default), `period_samples` and the buffering `periods`.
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
    nothing (`ptt()` is false once lost) and never calls the station again. Not recalled: audio
    the backend already queued or replays, the output latency, a VOX hang.
    The callback (`CardCallback::period`, the station's) runs on miniaudio's audio thread with
    exactly `period_samples` each way; a period of another size is zero-filled, counted
    (`badPeriods`) and never reaches the station.
  - `bufferedSamples()`: the card's buffering each way, a lower bound on the station's latency;
    the driver's and the radio's own (its IF filter, its USB codec) are unknown, as on any rig,
    and the protocol's guard absorbs them.
  - `listCardDevices()`: the names, the default first when it is known (`capture_default`,
    `playback_default`).

CAT and RTS/DTR PTT follow in M8; until then a real station keys by VOX.

## Playout

- **Air time.** A sample written at card position p reaches the radio at p + output latency.
  Every time Playout reports is an air time on the station's clock, and `not_before` is one too.
  `period(now, ...)` handles the card positions from `now`: the callback for period p runs at card
  time p, whatever the wall clock says.
- **PTT.** The command reaches the radio `command_latency` after it is asserted, and the relay and
  PA take `tx_delay` more before audio reaches the air. PTT rises at a period's start: the last
  one that still lets the frames start at `not_before`, or at once when none does. It falls at
  the first period start that lets the radio, `command_latency` later, release no earlier than
  `ptt_tail` after the last sample reached its input (output latency included). After a release
  PTT stays down for at least one period, so every reported release is an edge the radio sees.
- **VOX.** The modem never asserts PTT. A VOX key-down begins with a lead-in (`tx::voxLeadIn`: a
  1500 Hz tone at the frame's peak, 5 ms ramps, `vox_attack` + 10 ms long) that keys the radio
  and whose start the radio swallows; Playout places it so the frames themselves start at
  `not_before`. The radio stays keyed `vox_hang` after the last sample.
- **The report** gives the frames' first and last sample on the air, when the transmitter left the
  air, and when the receiver hears again (`rx_recovery` later). The session announces the
  difference as its deaf-after and times replies from the peer's; it has no VOX or PTT case.
- **The announced deaf-after** is `deafAfterBound(timing, period)`: the largest
  hears_again - frame_end any report can give (PTT: `max(ptt_tail, command_latency - output_latency)
  + period - 1`; VOX: `vox_hang`; plus `rx_recovery`). A station announces it before its first
  report; a test sweeps latencies, tails and frame lengths against it.
- **Deafness** runs from the radio keying until it hears again. With VOX it starts at the
  lead-in's first sample on the air, before the radio keys: conservative by up to `vox_attack`,
  which costs nothing, since a station hears nothing of its own while it is transmitting.
- **One key-down at a time, in submission order.** A station is half-duplex.

## Invariants

- **`period()` never allocates, frees, blocks or logs.** A spent buffer returns in its report.
- **The idle output is exact digital silence.** VOX keys on the first non-zero sample.
