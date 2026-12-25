"""The program itself, with no sound card: test_program.py ULTRA_TNC STATION_LIVE."""

import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

PROGRAM = LIVE = ""
LONG = 20  # seconds: what fails here never ends


def free_port():
    """A command port whose next one is free too."""
    for port in range(48000, 49000, 2):
        try:
            for number in (port, port + 1):
                with socket.socket() as probe:
                    probe.bind(("127.0.0.1", number))
            return port
        except OSError:
            continue
    raise OSError("no free ports")


class Running:
    """Without a callsign no station starts, so no device is opened."""

    def __init__(self, folder, stdout=subprocess.PIPE):
        self.port = free_port()
        self.file = Path(folder) / "station.settings"
        self.file.write_text(
            f"capture = none\nplayback = none\nhost_port = {self.port}\n", encoding="utf-8")
        self.process = subprocess.Popen([PROGRAM, "--settings", self.file], stdout=stdout,
                                        stderr=subprocess.STDOUT)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        if self.process.poll() is None:
            self.process.kill()
        self.process.wait()
        if self.process.stdout:
            self.process.stdout.close()

    def host(self):
        until = time.monotonic() + LONG
        while True:
            try:
                host = socket.create_connection(("127.0.0.1", self.port))
                host.settimeout(LONG)
                return host
            except OSError:
                if time.monotonic() > until:
                    raise
                time.sleep(0.05)


def ask(host, line, answers=1):
    host.sendall(line * answers)
    got = b""
    while got.count(b"\r") < answers:
        got += host.recv(65536)
    return got


class Program(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.folder = scratch.name

    def test_a_reader_that_is_gone_ends_nothing(self):
        with Running(self.folder) as tnc, tnc.host() as host:
            self.assertIn(b"VERSION", ask(host, b"VERSION\r"))
            tnc.process.stdout.close()
            tnc.process.stdout = None
            for _ in range(3):
                ask(host, b"P2P\r")
                time.sleep(0.1)
            self.assertIn(b"VERSION", ask(host, b"VERSION\r"))
            self.assertIsNone(tnc.process.poll())

    @unittest.skipIf(os.name == "nt", "no signals there")
    def test_a_reader_that_reads_nothing_holds_nothing_up(self):
        with Running(self.folder) as tnc, tnc.host() as host:
            for _ in range(60):
                self.assertEqual(ask(host, b"P2P\r", 50), b"OK\r" * 50)
            tnc.process.send_signal(signal.SIGTERM)
            self.assertEqual(tnc.process.wait(LONG), 0)

    def test_a_folder_that_takes_no_files_is_refused_at_its_line(self):
        missing = Path(self.folder) / "none"
        file = Path(self.folder) / "wrong.settings"
        file.write_text(f"capture = none\nplayback = none\nhost_port = {free_port()}\n"
                        f"received_folder = {missing}\n", encoding="utf-8")
        with subprocess.Popen([PROGRAM, "--settings", file], stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT) as tnc:
            try:
                said, _ = tnc.communicate(timeout=LONG)
            except subprocess.TimeoutExpired:
                tnc.kill()
                self.fail("it runs")
        self.assertEqual(tnc.returncode, 1)
        self.assertIn(b"wrong.settings, line 4: received_folder: ", said)

    def test_a_station_that_does_not_start_ends_it_with_the_reason(self):
        file = Path(self.folder) / "station.settings"
        file.write_text(f"callsign = N0CALL\ncapture = none\nplayback = none\n"
                        f"host_port = {free_port()}\n", encoding="utf-8")
        done = subprocess.run([PROGRAM, "--settings", file], stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, check=False, timeout=LONG)
        self.assertEqual(done.returncode, 1)
        self.assertRegex(done.stdout, rb"\nultra_tnc: .*none")

    @unittest.skipIf(os.name == "nt", "another end of a pipe")
    def test_the_station_program_outlives_its_reader(self):
        reading, writing = os.pipe()
        os.close(reading)
        with os.fdopen(writing, "wb") as nobody:
            done = subprocess.run([LIVE, "--me", "ALPHA", "--capture", "none", "--playback", "none"],
                                  stdout=nobody, stderr=nobody, check=False, timeout=LONG)
        self.assertEqual(done.returncode, 1)


if __name__ == "__main__":
    PROGRAM, LIVE = sys.argv[1:3]
    unittest.main(argv=sys.argv[:1])
