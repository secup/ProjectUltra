# Build System

**Purpose:** Document build configuration, dependencies, and how to add new components.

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

### Example Custom Build
```bash
cmake .. -DULTRA_BUILD_GUI=OFF -DULTRA_BUILD_TESTS=OFF
make -j4
# Builds only: ultra, cli_simulator, test tools
```

---

## Dependencies

### Required
| Dependency | Purpose | Detection |
|------------|---------|-----------|
| Threads | Multi-threading | `find_package(Threads REQUIRED)` |
| C++20 STL | Core library | Implicit |

### Optional
| Dependency | Purpose | Detection | Fallback |
|------------|---------|-----------|----------|
| SDL2 | Audio/video | CMake or PkgConfig | GUI disabled |
| OpenGL | Rendering | CMake | GUI disabled |

### Vendored (in thirdparty/)
| Library | Purpose |
|---------|---------|
| Dear ImGui | GUI framework |
| Miniz | ZIP compression |
| PocketFFT | Header-only FFT, BSD-3 license |

---

## Build Targets

### Core Library
**Target:** `ultra_core` (static library)

**Source directories:**
- `src/ofdm/` - OFDM modulation
- `src/fec/` - LDPC encoding/decoding
- `src/dsp/` - FFT, filters, resampling
- `src/protocol/` - Protocol v2
- `src/waveform/` - IWaveform implementations
- `src/psk/` - DPSK implementations
- `src/sync/` - Chirp sync
- `thirdparty/miniz/` - Compression

### Executables

| Target | Source | Dependencies | Purpose |
|--------|--------|--------------|---------|
| `ultra` | main.cpp + modem_engine | ultra_core | CLI tool |
| `ultra_gui` | gui/*.cpp + imgui | ultra_core, SDL2, OpenGL | GUI app |
| `cli_simulator` | cli_simulator.cpp | ultra_core | Protocol simulator |
| `test_waveform_simple` | test_waveform_simple.cpp | ultra_core | Waveform smoke test |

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

Hardware smoke is discoverable but off by default. Register it only on a
machine wired for the hardware bench:

```bash
ULTRA_HARDWARE_TESTS=1 cmake -S . -B build-hw
# or: cmake -S . -B build-hw -DULTRA_BUILD_HARDWARE_TESTS=ON
ctest --test-dir build-hw -R HardwareSmoke --output-on-failure
```

See `docs/QUALITY_STRATEGY.md` for critical-code coverage scope and required
extra gates for protocol, ARQ, CFO, sync, and hardware-facing changes.

---

## Header Organization

### Public API (include/ultra/)
```
include/ultra/
├── types.hpp          - Core types (Modulation, CodeRate, etc.)
├── ofdm.hpp           - OFDM API
├── dsp.hpp            - DSP utilities
├── fec.hpp            - FEC interface
├── arq.hpp            - ARQ types
├── modem.hpp          - Top-level modem
└── logging.hpp        - Logging
```

### Internal Headers (src/)
```
src/
├── ofdm/demodulator_impl.hpp
├── psk/dpsk.hpp
├── psk/multi_carrier_dpsk.hpp
├── sync/chirp_sync.hpp
├── waveform/waveform_interface.hpp
├── protocol/frame_v2.hpp
└── ...
```

### Include Paths
```cmake
target_include_directories(ultra_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include    # Public API
    ${CMAKE_CURRENT_SOURCE_DIR}/src        # Internal
    ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty # Vendored
)
```

---

## Platform-Specific Notes

### Linux
```bash
sudo apt install build-essential cmake
sudo apt install libsdl2-dev libgl1-mesa-dev  # For GUI
```

### macOS
```bash
brew install cmake sdl2
# OpenGL is built-in
```

### Windows (MSVC)
- Compiler: MSVC 2019+ (C++20 required)
- Flags: `/MP` (parallel), `/utf-8`, warning suppressions
- SDL2/OpenGL: Use vcpkg or manual setup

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
├── libultra_core.a      # Core library
├── ultra                 # CLI tool
├── ultra_gui             # GUI app (if SDL2+OpenGL)
├── cli_simulator         # Protocol simulator
├── test_waveform_simple  # Waveform smoke test
├── tests/*               # Test executables from tests/CMakeLists.txt
├── compile_commands.json # IDE integration
└── CMakeFiles/
```

---

## Dependency Graph

```
ultra_core
├── Threads::Threads
├── PocketFFT (vendored header-only)
└── miniz (vendored)

ultra
├── ultra_core
└── modem_engine files

ultra_gui
├── ultra_core
├── SDL2::SDL2
├── OpenGL::GL
└── ImGui (vendored)

test_waveform_simple
└── ultra_core
```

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
