"""The Windows package: a folder with the programs and Hamlib's DLLs beside them."""

import re
import shutil
import struct
import zipfile
from pathlib import Path

NAME = "windows"
BUILT = Path("Release") / "station_live.exe"
# The C++ runtime and SDL2 are linked in: a plain Windows lacks the first, and the second is one
# file less. SDL2 of the same kind: vcpkg install sdl2:x64-windows-static.
CMAKE = ["-A", "x64", "-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded"]
# Windows' own, by name: the building machine's System32 also holds what Visual Studio put there.
PLAIN = re.compile(
    r"(api-ms-win-|ext-ms-).*|(advapi32|bcrypt|bcryptprimitives|cfgmgr32|combase|comdlg32|crypt32"
    r"|dwmapi|dxgi|gdi32|hid|imm32|iphlpapi|kernel32|kernelbase|msvcrt|ntdll|ole32|oleaut32"
    r"|opengl32|rpcrt4|secur32|setupapi|shell32|shlwapi|ucrtbase|user32|uxtheme|version|winmm"
    r"|ws2_32|wsock32)\.dll", re.IGNORECASE)


def programs_in(folder):
    return sorted(folder.glob("*.exe"))


def lay_out(programs, package, _version):
    libraries = sorted(programs[0].parent.glob("*.dll"))
    for file in [*programs, *libraries]:
        shutil.copy(file, package)
    return [file.name for file in libraries]


def needs(_package):
    return "Windows 10 or newer (64 bits)"


def pack(package):
    archive = package.with_name(package.name + ".zip")
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as file:
        for path in sorted(package.rglob("*")):
            file.write(path, path.relative_to(package.parent))
    return archive


def unpack(archive, into):
    with zipfile.ZipFile(archive) as file:
        file.extractall(into)


def imports(binary):
    """The DLLs in the import table and in the delayed one: read from the file, on any system."""
    data = binary.read_bytes()
    header, = struct.unpack_from("<I", data, 0x3C)
    if data[:2] != b"MZ" or data[header:header + 4] != b"PE\0\0":
        raise ValueError(f"{binary.name} is no Windows program")
    count, = struct.unpack_from("<H", data, header + 6)
    optional_size, = struct.unpack_from("<H", data, header + 20)
    optional = header + 24
    magic, = struct.unpack_from("<H", data, optional)
    directories = optional + (112 if magic == 0x20B else 96)
    sections = [struct.unpack_from("<IIII", data, optional + optional_size + 40 * k + 8)
                for k in range(count)]

    def offset(address):
        for size, start, raw_size, raw in sections:
            if start <= address < start + max(size, raw_size):
                return address - start + raw
        raise ValueError(f"{binary.name}: an address in no section")

    names = []
    # Directory 1 has 20 bytes an entry with the name's address at 12; directory 13, 32 and at 4.
    for directory, size, name_at in ((1, 20, 12), (13, 32, 4)):
        address, = struct.unpack_from("<I", data, directories + 8 * directory)
        if address == 0:
            continue
        entry = offset(address)
        while name := struct.unpack_from("<I", data, entry + name_at)[0]:
            start = offset(name)
            names.append(data[start:data.index(b"\0", start)].decode("ascii"))
            entry += size
    return names


def can_draw(window):
    """Whether SDL2 in it has its Direct3D 11 renderer: nothing else in SDL2 loads this DLL, and it
    does so as it runs, so no import table names it. With Direct3D 9 the window may stay black."""
    return b"\0d3d11.dll\0" in window.read_bytes()


def missing_libraries(package):
    inside = {path.name.lower() for path in package.iterdir()}
    faults = [f"{binary.name} loads {name}"
              for binary in sorted(package.iterdir()) if binary.suffix.lower() in (".exe", ".dll")
              for name in imports(binary)
              if name.lower() not in inside and not PLAIN.fullmatch(name)]
    window = package / "ultra_gui.exe"
    if window.is_file() and not can_draw(window):
        faults.append(f"{window.name} holds an SDL2 without its Direct3D 11 renderer")
    return faults
