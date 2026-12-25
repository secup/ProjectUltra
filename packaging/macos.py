"""The macOS package: an application holding every program and library, signed ad hoc."""

import plistlib
import re
import shutil
from pathlib import Path

from system import Fault, run

NAME = "macos"
BUILT = "station_live"
# The oldest macOS whose own C++ library has all that the programs use.
OLDEST = "13.3"
CMAKE = [f"-DCMAKE_OSX_DEPLOYMENT_TARGET={OLDEST}"]
APP = "ProjectUltra.app"
MAIN = "ultra_gui"
FRAMEWORKS = "@executable_path/../Frameworks"
PLAIN = ("/usr/lib/", "/System/Library/")


def programs_in(folder):
    return [path for path in sorted(folder.iterdir()) if path.is_file()]


def loads(binary):
    """The libraries `binary` names, its own name left out."""
    lines = run("otool", "-L", binary).splitlines()[1:]
    own = run("otool", "-D", binary).splitlines()[1:]
    names = [line.split(" (")[0].strip() for line in lines]
    return [name for name in names if name not in own]


def rpaths(binary):
    return re.findall(r"cmd LC_RPATH\n.*\n\s+path (.*) \(offset", run("otool", "-l", binary))


def binaries(package):
    return [path for path in sorted(package.rglob("*"))
            if path.is_file() and path.parent.name in ("MacOS", "Frameworks")]


def bring(binary, frameworks, bundled):
    """Copies what `binary` loads into `frameworks`, and points it there."""
    for name in loads(binary):
        if name.startswith(PLAIN):
            continue
        source = Path(name)
        if not source.is_absolute():
            raise Fault(f"{binary.name} loads {name}, which has no place of its own")
        inside = frameworks / source.name
        if not inside.exists():
            shutil.copy(source.resolve(), inside)
            inside.chmod(0o755)
            run("install_name_tool", "-id", f"@rpath/{source.name}", inside)
            bundled.append(source.name)
            bring(inside, frameworks, bundled)
        run("install_name_tool", "-change", name, f"@rpath/{source.name}", binary)


def oldest_system(package):
    """The newest macOS any part asks for."""
    asked = [tuple(int(n) for n in found.split("."))
             for binary in binaries(package)
             for found in re.findall(r"\bminos ([\d.]+)", run("otool", "-l", binary))]
    return ".".join(str(n) for n in max(asked))


def lay_out(programs, package, version):
    contents = package / APP / "Contents"
    frameworks = contents / "Frameworks"
    for folder in (contents / "MacOS", frameworks):
        folder.mkdir(parents=True)
    bundled = []
    for built in programs:
        program = Path(shutil.copy(built, contents / "MacOS"))
        for path in rpaths(program):
            run("install_name_tool", "-delete_rpath", path, program)
        bring(program, frameworks, bundled)
        run("install_name_tool", "-add_rpath", FRAMEWORKS, program)
    describe(contents, version)
    # The parts before the whole, which seals them. No identity: the guide says what macOS asks.
    for binary in binaries(package):
        if binary.name != MAIN:
            run("codesign", "--force", "--sign", "-", binary)
    run("codesign", "--force", "--sign", "-", package / APP)
    return bundled


def describe(contents, version):
    with open(contents / "Info.plist", "wb") as file:
        plistlib.dump({
            "CFBundleName": "ProjectUltra",
            "CFBundleIdentifier": "ProjectUltra.ultra-gui",
            "CFBundleExecutable": MAIN,
            "CFBundlePackageType": "APPL",
            "CFBundleInfoDictionaryVersion": "6.0",
            "CFBundleVersion": version,
            "CFBundleShortVersionString": version,
            "LSMinimumSystemVersion": oldest_system(contents),
            "LSApplicationCategoryType": "public.app-category.utilities",
            "NSHighResolutionCapable": True,
            "NSMicrophoneUsageDescription":
                "ProjectUltra listens to your radio through the audio input you choose.",
        }, file)


def needs(package):
    return f"macOS {oldest_system(package)} or newer"


def pack(package):
    archive = package.with_name(package.name + ".zip")
    run("ditto", "-c", "-k", "--keepParent", package, archive)
    return archive


def unpack(archive, into):
    run("ditto", "-x", "-k", archive, into)


def missing_libraries(package):
    contents = package / APP / "Contents"
    run("codesign", "--verify", "--deep", "--strict", package / APP)
    kinds = {binary: set(run("lipo", "-archs", binary).split()) for binary in binaries(package)}
    faults = []
    for binary, kind in kinds.items():
        if not kind >= kinds[contents / "MacOS" / MAIN]:
            faults.append(f"{binary.name} is built for {' '.join(kind)} alone")
        faults += [f"{binary.name} looks for libraries in {path}" for path in rpaths(binary)
                   if path != FRAMEWORKS]
        for name in loads(binary):
            inside = (name.startswith("@rpath/")
                      and (contents / "Frameworks" / Path(name).name).is_file())
            if not inside and not name.startswith(PLAIN):
                faults.append(f"{binary.name} loads {name}")
    return faults
