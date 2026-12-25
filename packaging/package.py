#!/usr/bin/env python3
"""Builds the package an operator downloads, on and for the system it runs on.

  python3 packaging/package.py [--libraries DIR] [--jobs N] [--cmake=OPTION ...]

It builds the programs in build-package/, lays the package out with every library a plain system
lacks, packs it, and checks the packed file's own contents: every library its programs load is in
it or part of the system. packaging/try_package.sh (.ps1) then runs it on a clean machine.

Without --libraries, SDL2 and Hamlib are the ones CMake finds; on macOS and Linux such a package
runs only on systems as new as they were built for. packaging/libraries.py builds the pinned ones.
"""

import argparse
import os
import platform
import shutil
import sys
import tempfile
from pathlib import Path

import parts
from system import Fault, run

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BUILD = ROOT / "build-package"
REQUIRED = {"ultra_gui", "ultra_tnc", "station_live"}


def this_system():
    if sys.platform == "darwin":
        import macos as system
    elif sys.platform == "win32":
        import windows as system
    elif sys.platform.startswith("linux"):
        import linux as system
    else:
        raise Fault(f"no package is made for {sys.platform}")
    return system


def emptied(folder):
    if folder.exists():
        shutil.rmtree(folder)
    folder.mkdir(parents=True)
    return folder


def build(system, options, stage):
    """The programs, installed in `stage`; the build leaves its own in BUILD/programs."""
    environment = dict(os.environ)
    configure = ["cmake", "-S", ROOT, "-B", BUILD, "-DCMAKE_BUILD_TYPE=Release",
                 f"-DCMAKE_RUNTIME_OUTPUT_DIRECTORY={BUILD / 'programs'}", *system.CMAKE]
    if options.libraries:
        libraries = options.libraries.resolve()
        configure.append(f"-DCMAKE_PREFIX_PATH={libraries}")
        environment["PKG_CONFIG_PATH"] = str(libraries / "lib" / "pkgconfig")
    run(*configure, *options.cmake, env=environment, show=True)
    run("cmake", "--build", BUILD, "--config", "Release", "--target", "programs",
        "--parallel", options.jobs, show=True)
    run("cmake", "--install", BUILD, "--config", "Release", "--prefix", stage)
    programs = system.programs_in(stage)
    missing = REQUIRED - {program.stem for program in programs}
    if missing:
        raise Fault(f"not built: {', '.join(sorted(missing))} (are SDL2 and Hamlib installed?)")
    return programs


def version_of(program):
    """The program's own word: the one place it comes from is cmake/Version.cmake."""
    return run(program, "--version").split()[-1]


def check(system, archive, name):
    """The packed file, unpacked where nothing of the build is beside it."""
    with tempfile.TemporaryDirectory() as empty:
        system.unpack(archive, Path(empty))
        faults = system.missing_libraries(Path(empty) / name)
    if faults:
        raise Fault("the package is not complete:\n  " + "\n  ".join(faults))


def main():
    asked = argparse.ArgumentParser(description=__doc__,
                                    formatter_class=argparse.RawDescriptionHelpFormatter)
    asked.add_argument("--libraries", type=Path, help="where SDL2 and Hamlib are installed")
    asked.add_argument("--jobs", type=int, default=3)
    asked.add_argument("--cmake", action="append", default=[], help="an option for cmake")
    options = asked.parse_args()
    system = this_system()

    stage = emptied(BUILD / "stage")
    programs = build(system, options, stage)
    version = version_of(BUILD / "programs" / system.BUILT)
    machine = platform.machine().lower()
    machine = {"amd64": "x86_64", "aarch64": "arm64"}.get(machine, machine)
    name = f"ProjectUltra-{version}-{system.NAME}-{machine}"
    package = emptied(BUILD / "package") / name
    package.mkdir()
    bundled = system.lay_out(programs, package, version)
    shutil.copy(HERE / "GUIDE.txt", package)
    parts.write(package, version, system.NAME, bundled, system.needs(package))

    archive = system.pack(package)
    check(system, archive, name)
    print(f"{archive} ({archive.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    try:
        main()
    except Fault as fault:
        sys.exit(f"package.py: {fault}")
