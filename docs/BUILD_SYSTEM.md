# Build System

**Purpose:** Document build configuration, dependencies, and how to add new components.

**Last checked against `CMakeLists.txt` / `tests/CMakeLists.txt`:** 2026-12-05.

---

## Quick Start

```bash
# Linux/macOS
mkdir build && cd build
cmake ..
make -j4

# With GUI
sudo apt install libsdl2-dev libgl1-mesa-dev  # Linux
brew install sdl2                              # macOS
```

---

## CMake Configuration

**Minimum Version:** 3.16
**C++ Standard:** C++20 (required)

### Build Options

| Option | Default | Purpose |
|--------|---------|---------|
| `ULTRA_BUILD_TESTS` | ON | Enable unit tests |
| `ULTRA_BUILD_TOOLS` | ON | Enable CLI tools |
| `ULTRA_BUILD_GUI` | ON | Enable GUI (needs SDL2+OpenGL) |
| `ULTRA_USE_LIBHAMLIB` | ON | Link libhamlib for built-in rig control (pkg-config `hamlib` on Linux/macOS, REQUIRED when ON; the vendored zip on Windows) |
| `ULTRA_FETCH_GRPC` | ON | Fetch gRPC/protobuf (v1.62.2, FetchContent) when their CMake packages are not installed; OFF makes a missing package a configure error |

### Example Custom Build
```bash
cmake .. -DULTRA_BUILD_GUI=OFF -DULTRA_BUILD_TESTS=OFF
make -j4
# Builds only: ultra, ota_simulator, the measurement tools, and ultra_tnc when SDL2 is found
```

---

## Dependencies

### Required
| Dependency | Purpose | Detection |
|------------|---------|-----------|
| Threads | Multi-threading | `find_package(Threads REQUIRED)` |
| C++20 STL | Core library | Implicit |
| gRPC + protobuf | OTASim service (`proto/ota_simulator.proto` → `otasim_proto`) | `find_package(gRPC/Protobuf CONFIG)`, else fetched (`ULTRA_FETCH_GRPC`) |
| Hamlib | Rig control (`ultra_hamlib`, linked into `ultra_gui`, `ultra_tnc` and the PTT tests) | pkg-config (Linux/macOS) or `thirdparty/hamlib-windows/`; only with `ULTRA_USE_LIBHAMLIB` |

### Optional
| Dependency | Purpose | Detection | Fallback |
|------------|---------|-----------|----------|
| SDL2 | Audio/video | CMake or PkgConfig | GUI disabled; `ultra_tnc` not built; `TNCBridge` (`src/tnc/tnc_bridge.cpp`) left out of `ultra_core` |
| OpenGL | Rendering | CMake | GUI disabled |

### Vendored (in thirdparty/)
| Library | Purpose |
|---------|---------|
| Dear ImGui | GUI framework |
| Miniz | Deflate compression (file transfer) |
| PocketFFT | Header-only FFT, BSD-3 license |
| stb | Header-only image decode/resize/write |
| hamlib-windows | Prebuilt Hamlib 4.7.1 (zip) + a pthread shim, Windows only |

---

## Build Targets

### Core Library
**Target:** `ultra_core` (static library)

**Source directories:**
- `src/ofdm/` - OFDM modulation / demodulation (the equalizer is split into
  `channel_equalizer_baseband/_lts/_pilot/_equalize.cpp`)
- `src/fec/` - LDPC encoding/decoding, turbo codec, interleavers, `CodecFactory::create` (its
  registry / name-lookup API was deleted 2026-12-05; LDPC is the only `CodecType` since R4,
  2026-12-04)
- `src/dsp/` - FFT, filters, resampling
- `src/audio/` - channel busy detector
- `src/protocol/` - Protocol v2
- `src/diagnostics/` - diagnostics recorder, report bundles
- `src/tnc/` - TNC session / console / server (+ `tnc_bridge.cpp` with SDL2)
- `src/waveform/` - IWaveform implementations, tone-burst ACK
- `src/gui/image_util.cpp`
- `thirdparty/miniz/` - Compression

Header-only, used through `ultra_core`'s include paths: `src/psk/multi_carrier_dpsk.hpp` (MC-DPSK;
the single-carrier `src/psk/dpsk.hpp` was deleted 2026-12-04, R8). Not in `ultra_core`: `src/sync/`
(`sync_ring_buffer`, `cfo_tracker`, `sync_controller`) and the ModemEngine / StreamingDecoder /
StreamingEncoder sources (`src/gui/modem/`) are compiled into each executable that needs them from
the shared lists `ULTRA_STREAMING_DECODER_SOURCES` / `ULTRA_STREAMING_MODEM_SOURCES` /
`ULTRA_MODEM_ENGINE_SOURCES`, so the GUI, TNC, CLI and tools cannot drift apart. Deleted headers
that older notes may name: `src/gui/modem/waveform_state.hpp` (never included, 2026-12-05),
`src/protocol/traffic_profile.hpp` and `src/protocol/file_stream_header.hpp` (2026-12-04),
`src/protocol/arq.hpp` / `arq_interface.hpp` (StopAndWaitARQ, 2026-12-04).

### Other Libraries

| Target | Contents |
|--------|----------|
| `ota_channel_core` | OTASim channel models (`src/ota_channel_core/`), TX burst normalization, PAPR reduction |
| `otasim_proto` | Generated gRPC/protobuf code for `proto/ota_simulator.proto` |
| `ota_simulator_service` | The OTASim server (`src/ota_simulator_service/`) |
| `ultra_otasim_client` | The stations' OTASim audio backend (`src/otasim_client/`) |
| `ultra_tool_wav_io` | WAV I/O for tools (`tools/io/wav_io.cpp`) |
| `ultra_modem_engine` | `ULTRA_MODEM_ENGINE_SOURCES` (ModemEngine, the station, the monitor, the streaming encoder/decoder) compiled once; `ultra_gui`, `ultra_tnc`, `ultra`, the measurement tools and every engine test link it (2026-12-10) |
| `ultra_modem_engine_tools` | alias of `ultra_modem_engine` (the tools' name for it) |
| `ultra_replay_lib` | The replay runner behind `ultra_replay` (tools only) |
| `ultra_hamlib` | INTERFACE target carrying Hamlib (`ULTRA_HAVE_LIBHAMLIB=1`) |
| `ultra_build_info` | Custom target: refreshes `generated/include/ultra/build_info.hpp` (git commit / dirty / tag) at BUILD time |

### Executables

| Target | Source | Dependencies | Purpose |
|--------|--------|--------------|---------|
| `ultra` | src/main.cpp + modem engine sources | ultra_core, ota_channel_core, ultra_tool_wav_io | CLI tool (`ptx` / `prx` run ModemEngine) |
| `ultra_gui` | src/gui/*.cpp + widgets + imgui + modem engine + PTT sources | ultra_core, ota_channel_core, ultra_otasim_client, SDL2, OpenGL, Hamlib | GUI app |
| `ultra_tnc` | tools/ultra_tnc.cpp + audio, PTT and modem engine sources (SDL2 only) | ultra_core, ota_channel_core, ultra_otasim_client, Hamlib | TNC |
| `ota_simulator` | tools/ota_simulator.cpp + streaming modem sources | ultra_core, ota_channel_core, ultra_tool_wav_io, ota_simulator_service | OTASim (`serve`) |
| `otasim_ctl` | tools/otasim_ctl.cpp | ultra_otasim_client | OTASim admin CLI |
| `ultra_replay` | tools | ultra_replay_lib | replays a recorded session through ModemEngine (the replay corpus) |
| `ultra_report` | tools | ultra_core | diagnostics report |
| `measure_ack_fer`, `measure_ack_staircase`, `ack_noise_h0`, `sc_narrow_bench`, `papr_tx_measure`, `peak_control_measure`, `mfsk_proto`, `lowsnr_floor`, `channel_discriminator_probe`, `gen_bicm_mi`, `otasim_audio_demo`, `ultra_waterfall_viewer`, `null_decode_test` | tools/ | ultra_core and/or the libraries above | measurement and lab tools |

`cli_simulator`, `test_waveform_simple` and `decode_bench` were retired 2026-05-30 (see CLAUDE.md).

### Unit/Integration Test Targets (`tests/`)

`tests/CMakeLists.txt` defines the maintained CTest targets.

Run all registered tests:

```bash
cd build
ctest --verbose
```

For the maintained quality gate, prefer:

```bash
ctest --test-dir build --output-on-failure -j4
./scripts/coverage_report.sh
```

The hardware smoke test is gone: the `ULTRA_BUILD_HARDWARE_TESTS` option and the `HardwareSmoke`
CTest were removed 2026-05-30 with the Mac↔Pi5 cable rig (CHANGELOG). Labels in use: `slow`,
`cli`, `regression`. The OTASim / TNC end-to-end CTests (`OtasimServeSmoke`, `UltraGuiOtaClient`,
`UltraTncSimAudio`, `TncScenario*`) need the built executables; the day-to-day gate often excludes
them (`-E "TncScenario|OtasimServeSmoke|UltraGuiOtaClient|UltraTncSimAudio"`).

`ctest -N --test-dir build` lists every registered test. Recent changes to the list:
- `EvmRateSelectorClipped` added 2026-12-04 (`test_evm_rate_selector --clipped`, production peak
  control; `EvmRateSelector` runs the same binary with `ULTRA_PEAK_CONTROL=0`);
- `TrafficProfile` deleted 2026-12-04 with `src/protocol/traffic_profile.hpp`;
- `StopWaitARQ` deleted 2026-12-04 with `src/protocol/arq.{hpp,cpp}` / `arq_interface.{hpp,cpp}`;
- `DecodeBenchReplay` retired 2026-05-30 with `decode_bench`.

See `docs/QUALITY_STRATEGY.md` for critical-code coverage scope and required
extra gates for protocol, ARQ, CFO, sync, and hardware-facing changes.

---

## Header Organization

### Public API (include/ultra/)
```
include/ultra/
├── types.hpp                 - Core types (Modulation, CodeRate, etc.)
├── ofdm.hpp                  - OFDM API
├── ofdm_link_adaptation.hpp  - OFDM geometry / pilot / carried-modulation rules
├── dsp.hpp                   - DSP utilities
├── fec.hpp                   - FEC interface
├── logging.hpp               - Logging
├── peak_control.hpp, papr_reduction.hpp, tx_burst_normalization.hpp
├── phy_diagnostics.hpp, timing_profiler.hpp
└── version.hpp.in, build_info.hpp.in  - configured into build/generated/include/ultra/
    (ARQ lives in src/protocol/selective_repeat_arq.hpp, the modem in src/gui/modem/modem_engine.hpp)
```

### Internal Headers (src/)
```
src/
├── ofdm/demodulator_impl.hpp
├── psk/multi_carrier_dpsk.hpp      (src/psk/dpsk.hpp deleted 2026-12-04, R8)
├── sync/chirp_sync.hpp, sync/cfo_tracker.hpp
├── waveform/waveform_interface.hpp
├── protocol/frame_v2.hpp
└── ...
```

### Include Paths
```cmake
target_include_directories(ultra_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include                  # Public API
    ${CMAKE_CURRENT_BINARY_DIR}/generated/include        # version.hpp, build_info.hpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src                      # Internal
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ota_channel_core     # Shared simulator calibration constants
    ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty               # Vendored (miniz)
    ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/stb           # Header-only image code
)
```

---

## Platform-Specific Notes

### Linux
```bash
sudo apt install build-essential cmake
sudo apt install libsdl2-dev libgl1-mesa-dev  # For GUI
sudo apt install libhamlib-dev pkg-config     # ULTRA_USE_LIBHAMLIB (default ON)
```

### macOS
```bash
brew install cmake sdl2
brew install hamlib pkg-config   # ULTRA_USE_LIBHAMLIB (default ON)
# OpenGL is built-in
```

### Windows (MSVC)
- Compiler: MSVC 2019+ (C++20 required)
- Flags: `/MP` (parallel), `/utf-8`, warning suppressions
- SDL2/OpenGL: Use vcpkg or manual setup
- Hamlib: the vendored `thirdparty/hamlib-windows/hamlib-w64-4.7.1.zip` is extracted at configure
  time; its DLLs are copied next to each target that links it
- Tests and gates: `ctest --test-dir build -C Release`. The bash gates (`tools/gui_qso_scenario.sh`) and
  the `.sh` CTests run under Git for Windows' bash (Git Bash; CMake finds it next to `git.exe`); the
  scripts detect Windows (`uname` MINGW/MSYS) and take the binaries from `build/Release`, `python` when
  there is no `python3`, and give the gate's stations their own `%APPDATA%` / `%USERPROFILE%` (their
  settings and received files). The TncScenario CTests run on Windows too (`tools/tnc_scenario.py`).
- Line endings: `.gitattributes` stores every text file with LF (`* text=auto eol=lf`); a Windows
  checkout needs no `core.autocrlf`.

### Raspberry Pi
```bash
sudo apt install build-essential cmake
# For GUI:
sudo apt install libsdl2-dev libgl1-mesa-dev
make -j3  # Use -j3 to avoid memory pressure
```

**Note:** No x86-specific SIMD - fully portable code.

---

## Adding New Components

### New Source File to ultra_core

1. Create file: `src/mymodule/myfile.cpp`
2. Add to CMakeLists.txt:
   ```cmake
   add_library(ultra_core STATIC
       # ... existing files ...
       src/mymodule/myfile.cpp
   )
   ```
3. Create header in `src/mymodule/myfile.hpp` (internal)
   or `include/ultra/myfile.hpp` (public API)

A source that belongs to the receive/transmit modem path (StreamingDecoder, ModemEngine) goes in
the shared `ULTRA_*_SOURCES` lists instead, so every executable compiles the same code.

### New Test Tool

```cmake
if(ULTRA_BUILD_TOOLS)
    add_executable(test_myfeature tools/test_myfeature.cpp)
    target_include_directories(test_myfeature PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(test_myfeature PRIVATE ultra_core)
endif()
```

### New Unit Test

In `tests/CMakeLists.txt`:
```cmake
add_executable(test_myfeature test_myfeature.cpp)
target_link_libraries(test_myfeature PRIVATE ultra_core)
add_test(NAME MyFeature COMMAND test_myfeature)
```

### New External Dependency

```cmake
# Required dependency
find_package(NewLib REQUIRED)
target_link_libraries(ultra_core PUBLIC NewLib::NewLib)

# Optional dependency
find_package(OptLib)
if(OptLib_FOUND)
    add_compile_definitions(ULTRA_HAS_OPTLIB)
    target_link_libraries(ultra_core PUBLIC OptLib::OptLib)
endif()
```

### New Vendored Library

1. Place in `thirdparty/mylib/`
2. Add to CMakeLists.txt:
   ```cmake
   add_library(ultra_core STATIC
       # ... existing files ...
       thirdparty/mylib/mylib.c
   )
   ```

---

## Build Output

After `cmake .. && make`:

```
build/
├── libultra_core.a      # Core library (+ libota_channel_core.a and the other libraries)
├── ultra                 # CLI tool
├── ultra_gui             # GUI app (if SDL2+OpenGL)
├── ultra_tnc             # TNC (if SDL2)
├── ota_simulator, ultra_replay, measure_ack_fer, ...   # tools
├── generated/            # protobuf/gRPC sources, version.hpp, build_info.hpp
├── tests/*               # Test executables from tests/CMakeLists.txt
├── compile_commands.json # IDE integration
└── CMakeFiles/
```

---

## Dependency Graph

```
ultra_core
├── Threads::Threads
├── SDL2 (when found)
├── PocketFFT (vendored header-only)
└── miniz (vendored)

ota_simulator_service
├── ota_channel_core
├── otasim_proto (gRPC, protobuf)
└── ultra_tool_wav_io

ultra
├── ultra_core, ota_channel_core, ultra_tool_wav_io
└── modem engine sources (ULTRA_MODEM_ENGINE_SOURCES)

ultra_gui
├── ultra_core, ota_channel_core, ultra_otasim_client
├── modem engine + PTT sources
├── SDL2, OpenGL
├── ultra_hamlib (when ULTRA_USE_LIBHAMLIB)
└── ImGui (vendored)
```

(`test_waveform_simple`, formerly in this graph, was retired 2026-05-30.)

---

## Compile Commands Database

Generated: `build/compile_commands.json`

Used by IDEs (VSCode, CLion) for:
- Code completion
- Error highlighting
- Go to definition

Enabled by: `CMAKE_EXPORT_COMPILE_COMMANDS ON`

---

## Troubleshooting

### "SDL2 not found"
```bash
# Linux
sudo apt install libsdl2-dev

# macOS
brew install sdl2

# Or disable GUI
cmake .. -DULTRA_BUILD_GUI=OFF
```

### "hamlib not found" (pkg-config)
```bash
sudo apt install libhamlib-dev pkg-config   # Linux
brew install hamlib pkg-config              # macOS
# Or build without rig control
cmake .. -DULTRA_USE_LIBHAMLIB=OFF
```

### "C++20 required"
Update compiler:
```bash
# GCC
sudo apt install g++-10
export CXX=g++-10

# Or Clang
sudo apt install clang-12
export CXX=clang++-12
```

### Raspberry Pi out of memory
```bash
make -j2  # Use fewer parallel jobs
# Or add swap space
```
