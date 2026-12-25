"""Whose work is in a package: PARTS.txt, LICENSE.txt and licences/."""

import shutil
import zipfile
from pathlib import Path
from typing import NamedTuple

from system import Fault

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
THIRDPARTY = ROOT / "thirdparty"
HAMLIB_ZIP = THIRDPARTY / "hamlib-windows" / "hamlib-w64-4.7.1.zip"
LGPL = "LGPL-2.1.txt"


class Part(NamedTuple):
    name: str
    licence: str
    source: str
    texts: tuple  # its licence's files, by their names in licences/


SDL2 = Part("SDL2", "zlib", "https://github.com/libsdl-org/SDL", ("SDL2.txt",))
# In every program, whatever the system.
BUILT_IN = [
    Part("PocketFFT", "BSD 3-Clause", "https://gitlab.mpcdf.mpg.de/mtr/pocketfft",
         ("PocketFFT.txt",)),
    Part("miniaudio", "public domain or MIT-0", "https://miniaud.io", ("miniaudio.txt",)),
    Part("miniz", "MIT", "https://github.com/richgel999/miniz", ("miniz.txt",)),
    Part("Dear ImGui", "MIT", "https://github.com/ocornut/imgui", ("ImGui.txt",)),
    SDL2,
]
# By the start of a library file's name.
LIBRARIES = {
    "libhamlib": Part("Hamlib", "LGPL 2.1 or later", "https://github.com/Hamlib/Hamlib/releases",
                      (LGPL,)),
    "libusb": Part("libusb", "LGPL 2.1 or later", "https://github.com/libusb/libusb/releases",
                   (LGPL,)),
    "libgcc": Part("GCC's runtime library", "GPL 3 with the GCC Runtime Library Exception",
                   "https://gcc.gnu.org", ("GPL-3.txt", "gcc-runtime-exception.txt")),
    "libwinpthread": Part("winpthreads", "MIT and BSD", "https://www.mingw-w64.org",
                          ("winpthreads.txt",)),
    "libSDL2": SDL2,
}
IN_THIRDPARTY = {
    "PocketFFT.txt": "pocketfft/LICENSE.md",
    "miniaudio.txt": "miniaudio/LICENSE",
    "miniz.txt": "miniz/LICENSE",
    "ImGui.txt": "imgui/LICENSE.txt",
}


def put(text, folder):
    if text == LGPL:
        with zipfile.ZipFile(HAMLIB_ZIP) as file:
            (folder / text).write_bytes(file.read(f"{HAMLIB_ZIP.stem}/COPYING.LIB.txt"))
    elif text in IN_THIRDPARTY:
        shutil.copy(THIRDPARTY / IN_THIRDPARTY[text], folder / text)
    else:
        shutil.copy(HERE / "licences" / text, folder)


def part_of(file):
    for start, part in LIBRARIES.items():
        if file.startswith(start):
            return part
    raise Fault(f"{file} has no entry in packaging/parts.py: whose is it?")


def write(package, version, system, bundled, needs):
    """`bundled`: the library files in the package."""
    used = list(dict.fromkeys([*BUILT_IN, *map(part_of, bundled)]))
    folder = package / "licences"
    folder.mkdir()
    lines = [f"ProjectUltra {version}, for {needs}.", "",
             "Its own licence is LICENSE.txt. It contains the work of others:", ""]
    for part in used:
        lines.append(f"- {part.name}: {part.licence} ({', '.join(part.texts)}). {part.source}")
        for text in part.texts:
            put(text, folder)
    lines += ["", "These are files of their own, which you may replace with your own build:",
              "  " + ", ".join(sorted(bundled))]
    if system == "macos":
        lines += ["They are in ProjectUltra.app/Contents/Frameworks. After replacing one, sign again:",
                  "  codesign --force --deep --sign - ProjectUltra.app"]
    shutil.copy(ROOT / "LICENSE", package / "LICENSE.txt")
    (package / "PARTS.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
