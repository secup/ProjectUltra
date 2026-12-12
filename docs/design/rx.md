# rx

## Purpose

The receiver pipeline: from received audio to `RxEvent`s, every frame through the same steps
(SPEC, The receiver pipeline): acquire, slice, demodulate, measure, decode, recover (bounded),
emit. It makes no protocol decision: what a frame means is `wire`'s and `link`'s. M2 builds the
robust receiver; OFDM members (M4) join the same steps.

## Interface (M2)

- `rx/rx_event.hpp`:
  - `FrameEvidence {start, cfo_hz, channel_snr_db, carrier_snr_db, chirp_strength}`, one per
    demodulated frame, decoded or not;
  - `RxEvent {kind, modulation, code, info, evidence, outcome}`, kind `FrameDecoded` or
    `FrameFailed`.
- `rx/robust_receiver.hpp`: `RobustShape {modulation, code}`, a frame the receiver may meet after
  a chirp; `RobustReceiver(geometry, shapes, check)`; `push(audio, events)`; `finish(events)` when
  a recording ends; `bufferedSamples()`.

## The robust receiver

One object per received stream. Each `push`:

1. **Acquire.** The audio goes to the `sync::ChirpDetector` and through one analytic filter (100
   Hz transition, 60 dB) into a history of analytic samples.
2. **Slice.** A detected chirp becomes a candidate frame. Its first symbol sits where the dual
   chirp ends: two sweep spacings after the up sweep's start, plus the analytic filter's delay and
   the detection's fraction of a sample.
3. **Demodulate**, as each expected shape, shortest on the air first, once that shape's last
   symbol has arrived: `phy::RobustDemodulator` at the chirp's CFO. DPSK removes its residual CFO
   itself (docs/design/phy.md).
4. **Measure.** The carrier SNR is the frame's own (signal per used bin over its noise bins): its
   quality, the transmitter's distortion included. The channel SNR is the chirp's power
   (`sync::chirpPower`) over the channel's noise in 3 kHz, read in the chirp's silent gaps
   (`sync::chirpGapNoise`): one scale whatever the modulation, and blind to the frame's own
   distortion. An FFT bin of N samples holds N times one sample's noise variance.
5. **Decode.** `fec::Codec::decode` with the caller's `InfoCheck`. The first shape it accepts
   ends the candidate with `FrameDecoded`.
6. **Recover.** Each hypothesis is bounded and stays only while its measured win rate pays its
   CPU (below). Today there is one: a DPSK frame refused after removing a residual CFO is decoded
   once more at the chirp's own CFO.
7. **Emit.** A candidate no shape decodes ends with `FrameFailed`, carrying the attempt whose
   used bins stood highest over its noise bins: the modulation the frame most resembles. A false
   chirp costs one decode per shape and never a false frame.

**Decisions on a fixed step.** The receiver advances its candidates only when the stream reaches a
multiple of 1024 samples, counted from its first sample. The detector and the history have then
seen exactly the same samples however the audio was cut into pushes, so the events are the same
for any push size (tested down to 1 sample).

**Bounded memory.** The history keeps what a new chirp may need: a dual chirp, the detector's
latency (within one dual chirp of the chirp's end), the longest shape's frame and a step. It is
trimmed in amortised blocks, so it holds at most twice that: about 12 s with 3.5 s frames.

**No absolute level.** Detection, demodulation and decoding are ratios; the test runs at -40 and
+10 dB receive gain.

## Recovery: the chirp's CFO

DPSK removes the residual CFO its own symbols show (z^M, docs/design/phy.md): on multipath the
chirp's CFO carries a phantom of up to 2.4 Hz (Moderate) or 4.8 Hz (Poor), which the residual
takes out. At a low SNR the reading is noise anywhere in the unambiguous range (+-5.9 Hz for
DQPSK) and turns every step by up to its decision margin; no gate on the reading alone serves
both cases (phy.md's table). The CRC does: a refused frame is read once more at the chirp's CFO,
and kept only if it decodes. One extra decode, on DPSK frames that failed and had a residual.

`frame_probe sim`, 20 frames per shape and point, seed 5, without and with the recovery:

| Channel | DQPSK | DBPSK fast connect | DBPSK control |
| --- | --- | --- | --- |
| AWGN -1 dB | 2 -> 5 | 1 -> 1 | 20 -> 20 |
| AWGN 0 dB | 9 -> 17 | 19 -> 19 | 20 -> 20 |
| AWGN 1 dB | 17 -> 20 | 20 -> 20 | 20 -> 20 |
| Good 0 dB | 10 -> 12 | 7 -> 8 | 13 -> 14 |
| Good 3, Moderate 3 and 6, Poor 6 dB | unchanged | unchanged | unchanged |

About 1 dB on DQPSK's floor on AWGN, nothing lost anywhere (only failures are retried).

## Measured (sim, Release, Apple M-series)

One frame of each robust modulation (160 information bits; 648 air bits, 656 for DQPSK) at a
37 Hz dial offset, through the simulated radio, path and receiver:

| Channel SNR | Decoded | Channel SNR read | CFO read |
| --- | --- | --- | --- |
| -10 dB | 16-FSK (DBPSK and DQPSK fail, as expected) | -9.9 dB | 37.02 Hz |
| 0 dB | all three | -0.1 to +0.1 dB | 36.9-37.0 Hz (DQPSK 33.7, its residual) |
| 10 dB | all three | 9.9 to 10.1 dB | 36.93-37.00 Hz |
| 20 dB | all three | 19.9 to 20.0 dB | 37.00 Hz |

With the noise taken from the frames' own bins the reading saturated above about 25 dB (29.3 dB at
30 dB: the PA's intermodulation); read in the chirp's gaps it holds within 0.5 dB at 40 dB, and
at 30 dB with the frames clipped to a fifth of their peak.
The receiver processes 13.7 s of audio in 0.06 s: about 230 times faster than real time.

## Tests

`tests/rx/test_robust_receiver.cpp`, over the simulated air (`tests/rx/air.hpp`):
every modulation decodes with its timing, CFO and SNR; the channel SNR at -10, 0, 20 and 40 dB
on every frame, decoded or not, and at 30 dB behind frames clipped hard; the same events for pushes of 1, 777 and all samples; -40 and +10 dB
receive gain; a recording that stops early; noise alone gives no event; memory bounded over 40 s;
ten DQPSK frames at 0 dB decode 8 or more only with the recovery (4 without).
