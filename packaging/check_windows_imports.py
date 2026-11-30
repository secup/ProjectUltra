#!/usr/bin/env python3
"""Fail if a bundled Windows binary imports a DLL that the bundle does not ship.

Usage: check_windows_imports.py BUNDLE_DIR [BUNDLE_DIR ...]

For every .exe/.dll in each directory, read the PE import table (normal and delay-load)
and require each imported DLL to be either in the same directory or part of Windows.
"Part of Windows" means an API set (api-ms-win-*, ext-ms-*) or a DLL in System32 that is
not a Visual C++ redistributable. The CI runner has Visual Studio installed, so its System32
holds vcruntime/msvcp, which a fresh Windows does not. Those must be bundled.

GitHub #39: zlib's DLL was renamed to libz.dll, the bundle list still said z.dll and skipped
the missing file silently, and ultra_gui/ultra_tnc could not start on a clean machine.
"""
import os
import re
import struct
import sys

REDIST = re.compile(r"^(vcruntime|msvcp|concrt|vccorlib|vcomp)\d", re.IGNORECASE)
APISET = re.compile(r"^(api-ms-win-|ext-ms-)", re.IGNORECASE)


def _rva_to_offset(sections, rva):
    for va, vsize, raw_ptr, raw_size in sections:
        if va <= rva < va + max(vsize, raw_size):
            return rva - va + raw_ptr
    return None


def _cstr(data, off):
    end = data.index(b"\0", off)
    return data[off:end].decode("ascii", "replace")


def pe_imports(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:2] != b"MZ":
        raise ValueError("not a PE file")
    pe = struct.unpack_from("<I", data, 0x3C)[0]
    if data[pe:pe + 4] != b"PE\0\0":
        raise ValueError("bad PE signature")
    nsec, = struct.unpack_from("<H", data, pe + 6)
    opt_size, = struct.unpack_from("<H", data, pe + 20)
    opt = pe + 24
    magic, = struct.unpack_from("<H", data, opt)
    dd = opt + (112 if magic == 0x20B else 96)  # data directories (PE32+ / PE32)
    sec = opt + opt_size
    sections = []
    for i in range(nsec):
        s = sec + 40 * i
        vsize, va, raw_size, raw_ptr = struct.unpack_from("<IIII", data, s + 8)
        sections.append((va, vsize, raw_ptr, raw_size))

    names = set()
    # Directory 1: import table (20-byte descriptors, name RVA at +12).
    # Directory 13: delay-load import table (32-byte descriptors, name RVA at +4).
    for index, size, name_at in ((1, 20, 12), (13, 32, 4)):
        rva, dsize = struct.unpack_from("<II", data, dd + 8 * index)
        if rva == 0 or dsize == 0:
            continue
        off = _rva_to_offset(sections, rva)
        if off is None:
            continue
        while off + size <= len(data):
            desc = data[off:off + size]
            if desc == b"\0" * size:
                break
            name_rva, = struct.unpack_from("<I", desc, name_at)
            noff = _rva_to_offset(sections, name_rva) if name_rva else None
            if noff is not None:
                names.add(_cstr(data, noff))
            off += size
    return names


def main(dirs):
    system32 = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"), "System32")
    system_dlls = {n.lower() for n in os.listdir(system32)} if os.path.isdir(system32) else None
    failures = 0
    for d in dirs:
        present = {n.lower() for n in os.listdir(d)}
        for name in sorted(os.listdir(d)):
            if not name.lower().endswith((".exe", ".dll")):
                continue
            path = os.path.join(d, name)
            try:
                imports = pe_imports(path)
            except (ValueError, struct.error) as e:
                print(f"ERROR {path}: cannot read imports ({e})")
                failures += 1
                continue
            for imp in sorted(imports):
                low = imp.lower()
                if low in present or APISET.match(low):
                    continue
                if system_dlls is not None and low in system_dlls and not REDIST.match(low):
                    continue
                if system_dlls is None and not REDIST.match(low):
                    # Not on Windows: cannot tell system DLLs apart; only report non-system-looking ones.
                    continue
                print(f"MISSING {imp} (imported by {path})")
                failures += 1
    if failures:
        print(f"{failures} unresolved DLL import(s): the bundle would not start on a clean Windows.")
        return 1
    print("All DLL imports of the bundled binaries are present or part of Windows.")
    return 0


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1:]))
