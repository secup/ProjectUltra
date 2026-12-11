# Configuration System

**Purpose:** Document current configuration objects and where each one is applied.

---

## Configuration Layers

| Layer | Scope | Persistence | Source |
|-------|-------|-------------|--------|
| `AppSettings` | Operator/UI preferences | INI file | `src/gui/widgets/settings.hpp/cpp` |
| `ModemConfig` | DSP/waveform parameters | Runtime object | `include/ultra/types.hpp` |
| Negotiated link mode | Waveform/mod/rate per connection | Runtime protocol state | `src/protocol/*` + `src/gui/modem/station_core.cpp` |
| `ultra_tnc` config | The TNC's options (audio, PTT, OTASim, callsign, port) | `ultra_tnc.conf` (key = value) + CLI flags | `tools/ultra_tnc_config.hpp/cpp`; a second schema, separate from `AppSettings` |

---

## AppSettings (Persisted User Settings)

File path:
- Linux/macOS: `~/.config/ultra/settings.ini`
- Windows: `%APPDATA%\ProjectUltra\settings.ini`

Main fields:
- Station: `callsign`, `grid_square`, `name`
- Audio: `input_device`, `output_device`, `tx_delay_ms`, `tx_tail_ms`, `tx_drive`, `papr_reduction_enabled`
- PTT: `ptt_mode`, `ptt_serial_*`, `ptt_cat_*`, `ptt_hamlib_*`, `vox_delay_ms` (the legacy `rig_port` / `rig_baud` / `use_cat_ptt` keys are migrated on load)
- Filter: `filter_enabled`, `filter_center`, `filter_bandwidth`, `filter_taps`
- File transfer: `receive_directory` (empty => platform Downloads path)
- Expert overrides: `forced_waveform`, `forced_modulation`, `forced_code_rate` (`0xFF` = AUTO)

`AppSettings::save()` and `AppSettings::load()` handle INI serialization directly.

---

## ModemConfig (DSP Parameters)

Defined in `include/ultra/types.hpp`.

Important defaults in the `ModemConfig` struct:
- `sample_rate = 48000`
- `center_freq = 1500`
- `fft_size = 1024`
- `num_carriers = 59`
- `cp_mode = MEDIUM`
- `modulation = QPSK`
- `code_rate = R1_2`
- `use_pilots = false`, `pilot_spacing = 2` (set per session by link adaptation, below)

Helper methods include:
- `getCyclicPrefix()`
- `getSymbolDuration()`
- `getSymbolRate()`
- `getDataCarriers()`
- `getTheoreticalThroughput(...)`

---

## Presets (`namespace ultra::presets`)

Preset helpers in `include/ultra/types.hpp`:
- `balanced()`: the production wideband OFDM configuration
- `narrowbandOFDM()`: the 500 Hz geometry (FFT 2048, 21 carriers)

Operational default used by the `ModemEngine` constructor and `App`:
- `config_ = presets::balanced()`
- balanced sets coherent `QPSK + R1/2` on the 1024 FFT / 59 carriers profile (the OFDM band carries
  no differential modulation).

---

## Runtime Effective Defaults

There are two important levels:

1. Type defaults (`ModemConfig` struct literal defaults).
2. Runtime defaults after component setup (`ModemEngine` / `App` constructors).

In practice, app startup uses:
- `App` loads `AppSettings`
- `ModemEngine` initializes from `presets::balanced()`
- `ProtocolEngine` receives expert overrides from settings (`AUTO` unless forced)
- Filter and output gain are applied from settings

---

## Negotiation And Mode Application

Mode/rate application path:

```text
Protocol negotiates waveform + modulation + code rate
  -> StationCore callback (setModeNegotiatedCallback / setDataModeChangedCallback)
  -> ModemEngine updates encoder/decoder config
```

Current OFDM pilot behavior in connected mode:
- `ModemEngine::setDataMode()` and `setConnected(true)` force `use_pilots = true` (`modem_mode.cpp`).
- Pilot spacing is `ofdm_link_adaptation::recommendedPilotSpacing(mod, rate)`
  (`include/ultra/ofdm_link_adaptation.hpp`), part of the air format, no runtime override:
  - `R1/2`, `R2/3`, `R3/4` -> spacing `8` (32QAM/64QAM `R3/4` -> `5`)
  - `R1/4`, `R1/3` -> spacing `5`

---

## Expert Overrides

Expert settings (`AppSettings`; `ultra_tnc`'s `--mod` / `--rate`) are applied to protocol negotiation:
- `setPreferredMode(...)`
- `setForcedModulation(...)`
- `setForcedCodeRate(...)`

Semantics:
- `0xFF` means AUTO (normal adaptive behavior)
- Any explicit value forces that choice at negotiation time

These overrides are persisted in INI and restored on startup.

---

## Enumerations (Reference)

Primary enums are defined in:
- `include/ultra/types.hpp` (`Modulation`, `CodeRate`, others)
- `src/protocol/frame_v2.hpp` (`WaveformMode`)

Notable currently-supported values include:
- Modulation: `DBPSK`, `BPSK`, `DQPSK`, `QPSK`, `D8PSK`, `QAM8`, `QAM16`, `QAM32`, `QAM64`, `QAM256`, `MFSK16`, `MFSK16_FAST`, `AUTO`
- Code rate: `R1_4`, `R1_3`, `R1_2`, `R2_3`, `R3_4`, `R5_6`, `R7_8`, `AUTO`

---

## Settings Flow Summary

```text
Load settings.ini
  -> apply callsign + expert options to ProtocolEngine
  -> apply filter/output gain to Modem/Audio
  -> run

User changes settings UI
  -> SettingsWindow callback
  -> apply immediately (protocol/audio/modem)
  -> settings_.save()
```

---

## Adding New Persistent Setting

1. Add field to `AppSettings` in `src/gui/widgets/settings.hpp`.
2. Add INI load/save handling in `src/gui/widgets/settings.cpp`.
3. Add UI control in `SettingsWindow::render...`.
4. Add callback wiring in `src/gui/app.cpp` if runtime reconfiguration is needed.
