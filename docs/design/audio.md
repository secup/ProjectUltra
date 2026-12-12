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
  - `KeyingTiming`: PTT or VOX, PTT lead and tail.
- **`audio/wav_file.hpp`:** WAV in and out, for recordings and the rig probe.

The device backend (one portable audio library, SPEC 17) and CAT/RTS/DTR PTT follow in M8; the
simulator stands in for both until then.

## Playout

- **A key-down starts at `not_before` or at the first period after it arrives, whichever is
  later.**
  - Under PTT, the line rises `ptt_lead` before its first sample. The lead covers the command's
    latency and the radio's T/R relay and PA delay; audio inside it would be lost.
  - PTT falls `ptt_tail` after the last sample.
- **Under VOX the modem never asserts PTT.** The audio keys the radio, and the radio's VOX attack
  eats the first part of it. How a VOX station spends that attack is decided with the session's
  timing (docs/design/session.md); it is the reason a station must know its VOX delay.
- **The report gives the first and last audio sample and the release, on the station's clock.**
  The session times the peer's reply from the release, not from when it asked.
- **One key-down at a time, in submission order.** A key-down can't overlap another or the
  receiver: the station is half-duplex.

## Invariants

- **`period()` never allocates, frees, blocks or logs.** A spent buffer returns in its report.
- **The idle output is exact digital silence.** VOX keys on the first non-zero sample.
