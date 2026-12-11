# Audio I/O System

**Purpose:** Current audio path and buffering behavior for debugging and maintenance.

---

## Overview

| Parameter | Value |
|-----------|-------|
| Sample Rate | 48,000 Hz |
| Channels | 1 (mono) |
| Format | 32-bit float (`AUDIO_F32SYS`) |
| SDL Buffer (period) | 8192 samples (~171 ms; `ULTRA_AUDIO_BUFFER` overrides, 64..16384, `audio_engine.hpp`) |
| Backend | SDL2 |

---

## Core Components

| Component | Location | Responsibility |
|-----------|----------|----------------|
| `AudioEngine` | `src/gui/audio_engine.hpp/cpp` | Device I/O, callbacks, TX/RX sample queues |
| `ModemEngine` | `src/gui/modem/modem_engine.*` | TX encode/modulate and RX routing |
| `StreamingDecoder` | `src/gui/modem/streaming_decoder.*` | Primary RX decode pipeline (sync + demod + FEC) |

---

## TX Path

```text
ProtocolEngine
  -> TxDataCallback / TransmitBurstCallback (installed by StationCore)
  -> ModemEngine renders the frame / burst
  -> StationFrontend::queue_tx (GUI: App::applyStationTx - carrier sense, software ALC)
  -> AudioEngine::queueTxSamples(...)
  -> AudioEngine::outputCallback() [SDL output thread]
  -> speaker / rig audio output
```

### TX queue behavior

- Backing type: `std::queue<float>`
- Access: mutex protected (`tx_mutex_`)
- Empty queue outputs silence
- No hard cap on TX queue length

---

## RX Path

```text
rig audio input
  -> SDL capture: queued (SDL_DequeueAudio, the Windows default and the GUI's force-queue
     option) or AudioEngine::inputCallback() [SDL input thread]
  -> AudioEngine::appendCapturedSamples()
     - DC blocker: y[n] = x[n] - x[n-1] + 0.995*y[n-1]
     - zeros while our transmitter is keyed and its receive recovery (setRxKeyed)
     - RMS meter update
     - append to AudioEngine rx_buffer_
  -> App::pollRadioRx() on the render loop (AudioEngine::getRxSamples; the GUI sets no RX callback)
  -> App::feedReceiver -> ModemEngine::feedAudio(...)  (Monitor mode: MonitorRunner)
  -> StreamingDecoder::feedAudio(...)
  -> ModemEngine's decode thread calls processBuffer()
  -> decoded frame callback into ProtocolEngine
```

---

## Buffering And Overflow

| Buffer | Limit | Overflow policy |
|--------|-------|-----------------|
| AudioEngine RX buffer (`rx_buffer_`) | 96,000 samples (~2 s) | Drop oldest samples |
| StreamingDecoder sync ring | 2,400,000 samples (50 s, `SyncRingBuffer::kDefaultBufferSamples`, `src/sync/sync_ring_buffer.hpp`) | Circular: the oldest samples are overwritten |

---

## Threading Model

| Thread | Work |
|--------|------|
| Main/UI thread | Device open/close, settings, protocol ticking, RX drain into the modem |
| SDL output callback thread | Drain TX queue to audio device |
| SDL input callback thread | Callback capture only (not queued capture): capture, DC filter |
| Modem RX decode thread | `StreamingDecoder::processBuffer()` in async mode |

With `-sim` the OTASim client (`src/otasim_client/ota_audio_backend.*`) replaces the SDL devices; the
modem runs its decode thread the same way.

Synchronization:
- TX/RX sample containers use mutexes.
- Runtime flags and meters use atomics.

---

## Latency Notes

| Stage | Typical latency |
|-------|-----------------|
| SDL input/output period | ~171 ms at the default 8192 samples (crossed four times per half-duplex turnaround, `audio_engine.hpp`) |
| DC filter + gain work | <1 ms per callback |
| Sync + frame accumulation | frame dependent (hundreds of ms to a few seconds) |
| FEC decode (turbo data frames, LDPC control frames) | tens to hundreds of ms |

Overall RX latency is dominated by waveform/frame duration and channel conditions. The SDL period is
not negligible on a half-duplex link: each turnaround crosses it four times (TX out, peer RX in, peer
ACK out, RX in), ~0.7 s at the default buffer (`audio_engine.hpp`).

---

## Key Files

| File | Purpose |
|------|---------|
| `src/gui/audio_engine.hpp` | AudioEngine API |
| `src/gui/audio_engine.cpp` | SDL callbacks and sample queue logic |
| `src/gui/modem/modem_rx.cpp` | RX thread and `feedAudio` routing |
| `src/gui/modem/streaming_decoder.hpp` | Streaming decode interfaces and limits |
| `src/gui/modem/streaming_decoder.cpp` | Sync search and decode state machine |
