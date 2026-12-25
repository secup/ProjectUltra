# Packages

One command makes the package of the system it runs on, for a person and for CI alike:

```sh
python3 packaging/package.py          # the result: build-package/package/ProjectUltra-<version>-...
```

| System | Package | Inside, besides the programs |
| --- | --- | --- |
| Windows x86_64 | zip | Hamlib's four DLLs; the C++ runtime and SDL2 are linked in |
| macOS arm64 | zip with `ProjectUltra.app` | Hamlib and SDL2 as built here, in `Contents/Frameworks` |
| Linux x86_64 and arm64 (Raspberry Pi) | tar.gz | Hamlib in `lib/`; SDL2 is linked in |

Every package holds `ultra_gui`, `ultra_tnc`, `station_live`, `GUIDE.txt` for the operator, `LICENSE.txt`,
`PARTS.txt` and the licences of others' work. A new program joins with
`ultra_operator_program(name)` in its CMake file, as the host interface will. It must know
`--version`.

- **The version** is `git describe` of the tree, written at each build (`cmake/Version.cmake`). The
  package's name is taken from what `station_live --version` says.
- **`libraries.py`** builds pinned SDL2 and Hamlib for `package.py --libraries`. Without it a macOS
  package runs only on the macOS its Homebrew libraries were built for or a newer one, and Linux
  makes none, since a distribution's SDL2 brings half a desktop along. `PARTS.txt` names the oldest
  system, read from the files themselves.
- **`package.py`** ends with a check of the packed file: whatever a program or library in it loads is
  in it, or on the system's own list (`macos.py`, `linux.py`, `windows.py`).
- **`try_package.sh`, `try_package.ps1`** run an unpacked package on a machine without the build
  tools: each program starts and says the version, lists sound devices and radios, and passes its
  self-test. They open no sound card and no port. With `--window` (`-Window`), for a machine with a
  screen, the real window opens too and reads its picture back (`ultra_gui --check-window`). A
  Windows container has no screen: the workflow tries the window on the runner itself.
- **On Windows the packaged SDL2 must hold its Direct3D 11 renderer**, or `package.py` refuses the
  package: with Direct3D 9, SDL2's own first choice, the window stayed black.
- **CI:** `.github/workflows/packages.yml`, started by hand only: ci.yml with `packages` ticked. It
  releases nothing.
- **macOS x86_64** needs a run of the same commands on an Intel Mac or runner, and a row for it in
  packages.yml. One package for both kinds would need both libraries built for both.

The macOS application is signed ad hoc and Windows' not at all, so both systems warn at the first
start (GUIDE.txt says what to do). Only a paid signing identity ends that.
