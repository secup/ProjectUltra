"""The packages' own checks, on Hamlib's Windows files from thirdparty: on any system."""

import tempfile
import unittest
import zipfile
from pathlib import Path

import linux
import parts
import windows
from system import Fault


class Packaging(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.package = Path(folder.name)
        with zipfile.ZipFile(parts.HAMLIB_ZIP) as file:
            for name in file.namelist():
                if name.endswith((".dll", "/rigctl.exe")):
                    (self.package / Path(name).name).write_bytes(file.read(name))

    def test_a_whole_package_misses_nothing(self):
        self.assertIn("libhamlib-4.dll", windows.imports(self.package / "rigctl.exe"))
        self.assertEqual(windows.missing_libraries(self.package), [])

    def test_a_library_left_out_is_named_with_who_loads_it(self):
        (self.package / "libusb-1.0.dll").unlink()
        self.assertIn("libhamlib-4.dll loads libusb-1.0.dll",
                      windows.missing_libraries(self.package))

    def test_visual_studios_runtime_is_not_windows_own(self):
        for name in ("VCRUNTIME140.dll", "MSVCP140.dll", "VCRUNTIME140_1.dll", "SDL2.dll"):
            self.assertIsNone(windows.PLAIN.fullmatch(name))

    def test_a_window_that_cannot_draw_with_direct3d_11_is_refused(self):
        window = self.package / "ultra_gui.exe"
        program = (self.package / "rigctl.exe").read_bytes()
        window.write_bytes(program)
        self.assertEqual(len(windows.missing_libraries(self.package)), 1)
        window.write_bytes(program + b"\0d3d11.dll\0")
        self.assertEqual(windows.missing_libraries(self.package), [])

    def test_a_librarys_path_may_hold_spaces(self):
        said = ("\tlinux-vdso.so.1 (0x00007ffd3a9f2000)\n"
                "\tlibhamlib.so.4 => /home/an operator/my => libs/lib/libhamlib.so.4 (0x7f1200)\n"
                "\tlibusb-1.0.so.0 => not found\n"
                "\t/lib64/ld-linux-x86-64.so.2 (0x00007f1c5e0d2000)\n")
        self.assertEqual(linux.loaded(said), {
            "linux-vdso.so.1": Path("linux-vdso.so.1"),
            "libhamlib.so.4": Path("/home/an operator/my => libs/lib/libhamlib.so.4"),
            "libusb-1.0.so.0": None,
            "ld-linux-x86-64.so.2": Path("/lib64/ld-linux-x86-64.so.2")})
        self.assertEqual(linux.loaded("\tstatically linked\n"), {})

    def test_every_library_has_its_licence_and_an_unknown_one_is_refused(self):
        bundled = [path.name for path in self.package.glob("*.dll")]
        parts.write(self.package, "1.0", "windows", bundled, "Windows")
        self.assertIn("MIT License", (self.package / "LICENSE.txt").read_text(encoding="utf-8"))
        for part in map(parts.part_of, bundled):
            for text in part.texts:
                self.assertGreater((self.package / "licences" / text).stat().st_size, 500)
        with self.assertRaises(Fault):
            parts.part_of("libunknown.dll")


if __name__ == "__main__":
    unittest.main()
