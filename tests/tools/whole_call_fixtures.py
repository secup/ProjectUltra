"""Isolated output directories and report copies for the whole-call tests."""

import csv
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest


def sweep(program, folder, status=0, **overrides):
    options = {"arm": "hold", "rung": "4", "snr-db": "-12,3", "jobs": "2",
               "timeout-s": "0.02", "out": str(folder)}
    options.update(overrides)
    args = [str(program)]
    for name, value in options.items():
        if value is not None:
            args += ["--" + name, value]
    result = subprocess.run(args, capture_output=True, text=True)
    if result.returncode != status:
        raise AssertionError(f"{args} exited {result.returncode}, expected {status}"
                             f"\n{result.stderr}")
    return result.stdout.splitlines()


def update_rows(path, **fields):
    # The fixtures stretch five idle calls per cell to exact sample boundaries.
    if path.name == "calls.csv" and "elapsed_s" in fields:
        update_rows(path.with_name("summary.csv"),
                    audit_listen_samples=5 * round(48000 * fields["elapsed_s"]))
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames={**rows[0], **fields}.keys())
        writer.writeheader()
        for row in rows:
            writer.writerow({**row, **fields})


class SweepCase(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name) / "out"
