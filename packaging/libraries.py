#!/usr/bin/env python3
"""Builds SDL2 and Hamlib for a package that must run on systems older than this one.

  python3 packaging/libraries.py FOLDER [--jobs N]

macOS and Linux only: Windows has Hamlib in thirdparty and takes SDL2 from vcpkg. The sources are
the projects' own releases, checked against the sums below. SDL2 is linked into the window; Hamlib
stays a library of its own, as its licence asks, without the radios that need libusb.
"""

import argparse
import hashlib
import os
import re
import sys
import tarfile
import urllib.request
from pathlib import Path

from system import Fault, run

SDL2 = ("https://github.com/libsdl-org/SDL/releases/download/release-2.32.10/SDL2-2.32.10.tar.gz",
        "5f5993c530f084535c65a6879e9b26ad441169b3e25d789d83287040a9ca5165")
HAMLIB = ("https://github.com/Hamlib/Hamlib/releases/download/4.7.1/hamlib-4.7.1.tar.gz",
          "d197a08a3d5d936d7571ae573f745bbba619e88998742c8267e3fcb0fb3d5974")


def source(release, folder):
    """The release's sources, unpacked; the file is fetched unless it is there already."""
    address, wanted = release
    file = folder / address.rsplit("/", 1)[1]
    if not file.is_file():
        urllib.request.urlretrieve(address, file)
    if hashlib.sha256(file.read_bytes()).hexdigest() != wanted:
        raise Fault(f"{file} is not the release it should be")
    with tarfile.open(file) as packed:
        packed.extractall(folder)
    return folder / file.name.removesuffix(".tar.gz")


def build_sdl2(sources, prefix, jobs):
    build = sources.parent / "sdl2-build"
    run("cmake", "-S", sources, "-B", build, "-DCMAKE_BUILD_TYPE=Release",
        f"-DCMAKE_INSTALL_PREFIX={prefix}", "-DCMAKE_INSTALL_LIBDIR=lib", "-DSDL_SHARED=OFF",
        "-DSDL_STATIC=ON", "-DSDL_TEST=OFF", show=True)
    run("cmake", "--build", build, "--parallel", jobs, show=True)
    run("cmake", "--install", build)
    if sys.platform != "linux":
        return
    # Without their headers SDL2 builds all the same, and opens no window on a desktop.
    config = (prefix / "include" / "SDL2" / "SDL_config.h").read_text(encoding="utf-8")
    for display in ("X11", "WAYLAND"):
        if not re.search(rf"#define SDL_VIDEO_DRIVER_{display}_DYNAMIC\s+\"", config):
            raise Fault(f"SDL2 was built without {display}: its headers are not installed")


def build_hamlib(sources, prefix, jobs):
    run("./configure", f"--prefix={prefix}", f"--libdir={prefix / 'lib'}", "--disable-static",
        "--without-libusb", "--without-cxx-binding", "--without-readline", "--without-indi",
        cwd=sources, show=True)
    run("make", f"-j{jobs}", cwd=sources, show=True)
    run("make", "install", cwd=sources)


def main():
    asked = argparse.ArgumentParser(description=__doc__,
                                    formatter_class=argparse.RawDescriptionHelpFormatter)
    asked.add_argument("folder", type=Path)
    asked.add_argument("--jobs", type=int, default=3)
    options = asked.parse_args()
    if sys.platform == "darwin":
        import macos
        os.environ["MACOSX_DEPLOYMENT_TARGET"] = macos.OLDEST
    elif sys.platform != "linux":
        raise Fault("macOS and Linux only")
    prefix = options.folder.resolve()
    sources = prefix / "sources"
    sources.mkdir(parents=True, exist_ok=True)
    build_sdl2(source(SDL2, sources), prefix, options.jobs)
    build_hamlib(source(HAMLIB, sources), prefix, options.jobs)


if __name__ == "__main__":
    try:
        main()
    except Fault as fault:
        sys.exit(f"libraries.py: {fault}")
