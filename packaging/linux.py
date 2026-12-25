"""The Linux package: a folder with the programs, and the libraries they need in lib/."""

import re
import shutil
import tarfile
from pathlib import Path

from system import Fault, run

NAME = "linux"
BUILT = "station_live"
CMAKE = ["-DCMAKE_INSTALL_RPATH=$ORIGIN/lib"]
# What every desktop system has. SDL2 is linked in and loads the display's own libraries when it
# starts, as miniaudio does the sound system's: neither names one here.
PLAIN = re.compile(r"(linux-vdso|ld-linux[\w-]*|lib(c|m|dl|rt|pthread|stdc\+\+|gcc_s))\.so\b")
# What may come along. Anything else is the building system's own SDL2 or Hamlib with all it was
# built for, which is no package: libraries.py builds them for one.
OURS = re.compile(r"libhamlib\.so\.")


def programs_in(folder):
    return [path for path in sorted(folder.iterdir()) if path.is_file()]


def loads(binary):
    """{library: where it was found, or None}, those of its libraries included."""
    found = {}
    for line in run("ldd", binary).splitlines():
        words = line.split()
        if "=>" in words:
            found[words[0]] = None if "not found" in line else Path(words[2])
        elif words:
            found[Path(words[0]).name] = Path(words[0])
    return found


def lay_out(programs, package, _version):
    lib = package / "lib"
    lib.mkdir()
    bundled = []
    for program in programs:
        shutil.copy(program, package)
        # The installed program looks in lib/ alone; the one just built knows where they are now.
        built = package.parent.parent / "programs" / program.name
        for name, place in loads(built).items():
            if PLAIN.match(name) or name in bundled:
                continue
            if not OURS.match(name) or place is None:
                raise Fault(f"{program.name} needs {name}: build with --libraries "
                            "(packaging/libraries.py)")
            shutil.copy(place.resolve(), lib / name)
            bundled.append(name)
    return bundled


def binaries(package):
    return [path for path in [*sorted(package.iterdir()), *sorted((package / "lib").iterdir())]
            if path.is_file() and path.read_bytes()[:4] == b"\x7fELF"]


def needs(package):
    asked = [tuple(int(n) for n in found.split("."))
             for binary in binaries(package)
             for found in re.findall(r"\bGLIBC_([\d.]+)", run("readelf", "-V", binary))]
    return f"a Linux desktop with glibc {'.'.join(str(n) for n in max(asked))} or newer"


def pack(package):
    archive = package.with_name(package.name + ".tar.gz")
    with tarfile.open(archive, "w:gz") as file:
        file.add(package, package.name)
    return archive


def unpack(archive, into):
    with tarfile.open(archive) as file:
        file.extractall(into)


def missing_libraries(package):
    faults = []
    for binary in binaries(package):
        for name, place in loads(binary).items():
            if place is None:
                faults.append(f"{binary.name} does not find {name}")
            elif not PLAIN.match(name) and package.resolve() not in place.resolve().parents:
                faults.append(f"{binary.name} takes {name} from {place}")
    return faults
