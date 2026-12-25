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


def loaded(said):
    """{library: where it was found, or None} from what ldd says."""
    found = {}
    for line in said.splitlines():
        line = re.sub(r" \(0x[0-9a-f]+\)$", "", line.strip())  # where it was loaded
        name, arrow, place = line.partition(" => ")
        if arrow:
            found[name] = None if place == "not found" else Path(place)
        elif ".so" in line:
            found[Path(line).name] = Path(line)
    return found


def loads(binary):
    """The libraries `binary` loads, those of its libraries included."""
    return loaded(run("ldd", binary))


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
