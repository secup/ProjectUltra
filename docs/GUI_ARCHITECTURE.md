# GUI Architecture

**Purpose:** Current GUI structure and runtime flow.

---

## Overview

ProjectUltra GUI stack:

| Layer | Technology |
|-------|------------|
| UI framework | Dear ImGui |
| Window/input/audio platform | SDL2 |
| Renderer | OpenGL 2.1 backend (`imgui_impl_opengl2`), or the SDL software renderer (`imgui_impl_sdlrenderer2`: `--software`, and the Windows default until its OpenGL probe passes, `main_gui.cpp`) |

Entry point: `src/gui/main_gui.cpp`

---

## Main Components

| Component | Location | Role |
|-----------|----------|------|
| `App` | `src/gui/app.hpp/cpp` | Top-level coordinator: UI, audio (SDL or OTASim), the transmitter (carrier sense, software ALC), Monitor mode |
| `StationCore` | `src/gui/modem/station_core.*` | The station's protocol <-> modem behaviour, shared with `ultra_tnc`: every protocol -> modem callback, the modem -> protocol binding (`wireModemToProtocol`, `modem_protocol_binding.hpp`), the protocol tick |
| `ModemEngine` | `src/gui/modem/modem_engine.*` | TX generation + RX decode orchestration |
| `ProtocolEngine` | `src/protocol/protocol_engine.*` | Link/session/file-transfer state machine |
| `AudioEngine` | `src/gui/audio_engine.*` | SDL audio devices, capture queue, TX queue |
| Widgets | `src/gui/widgets/*` | Rendering controls/status/plots/settings |

---

## High-Level Data Flow

```text
User action (Send / Connect / File TX)
  -> App -> ProtocolEngine creates frame(s)
  -> StationCore protocol callback -> ModemEngine renders the audio
  -> StationFrontend::queue_tx = App::applyStationTx (carrier sense, software ALC)
  -> AudioEngine::queueTxSamples(...) (or the OTASim backend with -sim)
  -> SDL output callback -> radio audio
```

```text
Incoming audio (rig / sound card)
  -> SDL capture queue (or OTASim with -sim)
  -> App::pollRadioRx / App::pollOtaRx on the render loop
  -> App::feedReceiver -> ModemEngine::feedAudio(...)   (Monitor mode: MonitorRunner instead)
  -> StreamingDecoder decode (ModemEngine's decode thread)
  -> wireModemToProtocol -> ProtocolEngine::onRxData(...)
  -> App updates UI/log/state
```

---

## Callback Wiring

### Protocol <-> Modem (StationCore)
`StationCore::install` (`src/gui/modem/station_core.cpp`, called from `App` with a `StationFrontend`)
sets every protocol -> modem callback (`setTxDataCallback`, `setTransmitBurstCallback`,
`setModeNegotiatedCallback`, `setDataModeChangedCallback`, the tone ACK, waveform, handshake and
teardown) and binds the modem's decoded frames to the protocol (`wireModemToProtocol`). `ultra_tnc`
installs the same core, so the GUI and the TNC run one copy of this wiring.

### Protocol -> App
- `setMessageReceivedCallback`
- file transfer callbacks (`setFileProgressCallback`, `setFileReceivedCallback`, `setFileSentCallback`)
- the connection-state view through `StationFrontend` hooks

### Modem -> App
- `setStatusCallback` (codeword progress lines in the RX log)

### Audio -> App
- No callback: `App::startRadioRx` clears the RX callback and the render loop drains the capture queue
  (`App::pollRadioRx`, `AudioEngine::getRxSamples`).

---

## Threading Model

### Normal GUI mode

| Thread | Work |
|--------|------|
| Main/UI thread | SDL events, ImGui render, protocol tick (`StationCore::tick`), widget callbacks, RX audio drain (`pollRadioRx`) into the modem: self-paced at ~60 Hz, no vsync (BUG-GUI-DISPLAY-SLEEP-STALL) |
| SDL output callback thread | Play TX queue |
| SDL input (queued capture) | Captured audio waits in SDL's queue / `AudioEngine` until the render loop drains it |
| Modem RX decode thread | `StreamingDecoder::processBuffer()` loop (`ModemEngine::setSynchronousMode(false)`, `app.cpp`) |

### OTASim mode (`-sim`)

`-sim` replaces the sound card with an OTASim client (`OtaAudioBackend`, `--ota-host`, `--token`,
`--station-id`, `--session-id`): the render loop drains its received audio (`App::pollOtaRx`) and
the transmitter queues to it. The modem runs its own decode thread as with a sound card. The peer is
another `ultra_gui -sim` or `ultra_tnc --sim-audio` on the same `ota_simulator serve`
(`tools/gui_qso_scenario.sh`).

### Monitor mode (2026-12-07)

| Thread | Work |
|--------|------|
| Main/UI thread | Receive audio to the monitor (`App::feedReceiver` -> `MonitorRunner::pushAudio`: lock-free ring, never waits), waterfall as before, drains the monitor's events into the Monitor window each frame (`App::pollMonitor`) |
| Monitor thread | `MonitorRunner`: `MonitorStation` (its receivers, synchronous) + `MonitorTraffic` reassembly + `MonitorCopyTally` + carrier sense, 20 ms blocks; stamps each event's UTC |
| Save-log thread | `MonitorLogFile`: one per Save log click, writes the file the render thread built, then ends (joined once it has said it is done) |

While monitoring the station's own `ModemEngine` gets no receive audio and every TX chokepoint refuses
(`App::refuseTxWhileMonitoring`). Design and as-built notes: `docs/MONITOR_MODE_DESIGN_2026_12_07.md`.

---

## UI Structure

Primary UI elements:
- Constellation panel
- Channel status/controls
- Waterfall display
- Message/file controls + RX log
- Settings window (`Station`, `Radio`, `Audio`, `Expert`)
- Monitor window (`src/gui/widgets/monitor_window.*`, Monitor mode: `--monitor` or the Operate tab's
  Monitor button): the frequency's traffic - frames, sessions, messages, files - in UTC (HH:MM:SSZ), the
  sessions followed with their copy (frames copied / missed, length), the stations heard, and Save log
  (the log as shown, UTC lines, to the receive directory; written off the render loop by
  `monitor_log_file.hpp`)
- Bottom status line with mode, SNR, frame counters, PHY rate, and last goodput sample

Recent behavior relevant to operators:
- `STOP TX` immediate control is available from UI.
- Goodput in status reflects completed file transfer timing, not only PHY rate.

---

## Connection State Handling

Protocol states:

```text
DISCONNECTED -> CONNECTING -> CONNECTED -> DISCONNECTING -> DISCONNECTED
```

(The CONNECT opens the call; the PING phase, `PROBING`, was removed 2026-12-10.)

On state changes, `StationCore` puts the modem in its connected / disconnected mode (and resets it at
the session's end); `App` (`StationFrontend::on_connection_changed`) updates:
- operator log lines
- displayed link state

---

## Key Files

| File | Purpose |
|------|---------|
| `src/gui/main_gui.cpp` | SDL/OpenGL/ImGui bootstrap and main loop |
| `src/gui/app.cpp` | Core app orchestration and callback wiring |
| `src/gui/app.hpp` | App state model |
| `src/gui/audio_engine.cpp` | Audio device and callback implementation |
| `src/gui/modem/station_core.cpp` | Protocol <-> modem wiring shared with `ultra_tnc` |
| `src/gui/modem/modem_engine.cpp` | Modem setup, TX path, configuration |
| `src/gui/modem/modem_rx.cpp` | RX thread/synchronous decode control |
| `src/gui/widgets/settings.cpp` | Persisted settings UI |
