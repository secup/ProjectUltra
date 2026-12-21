"""Isolated output directories and report copies for the whole-call tests."""

import csv
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest


def sweep_result(program, folder, status=0, **overrides):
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
    return result


def sweep(program, folder, status=0, **overrides):
    return sweep_result(program, folder, status, **overrides).stdout.splitlines()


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


def write_events(folder, events):
    for log in folder.glob("[0-9]*-*.csv"):
        log.write_text("sample,station,event,rung,epoch,file_begin,file_end\n" + events,
                       encoding="utf-8")


def before_data(folder, direction, connected, reported):
    # At air sample 20000 the two cards read 19999 and 20001. The answerer
    # always connects, even when its reply never reaches the caller.
    sender, peer = direction.upper()
    events = f"10000,{peer},connected,,,,\n"
    if connected:
        sample = 19999 if sender == "A" else 20001
        events += f"{sample},{sender},connected,,,,\n"
    write_events(folder, events)
    seconds = reported / 48000 if reported else ""
    update_rows(folder / "summary.csv", direction=direction, clock_ppm=100, initial_rung="auto",
                raw_bps="", timeout_samples=48000, failed_s=5, connect_s=seconds)
    update_rows(folder / "calls.csv", direction=direction, elapsed_s=1, connect_s=seconds,
                picked_rung=4 if reported else "", stream_bytes=1032 if reported else 0)


def delivery(folder, direction, credit, events):
    # Put the sender's verdict or the timeout at exactly 20 s.
    update_rows(folder / "summary.csv", direction=direction, file_bytes=1024,
                timeout_samples=20 * 48000, pooled_bps=8 * credit / 20,
                transfer_bps=8 * credit / 19 if credit else "",
                failures=0 if credit else 5, failed_s=0 if credit else 5 * 20)
    # The sender connects at 1 s and its verdict is at 20 s: a 19 s transfer.
    update_rows(folder / "calls.csv", direction=direction, elapsed_s=20,
                connect_s=1 if credit else "", transfer_s=19 if credit else "",
                delivered_bytes=credit, stream_bytes=1032 if credit else 0,
                sent_rungs="4=1" if credit else "", first_sent_rung="4" if credit else "")
    if credit:
        sender = direction[0].upper()
        events = f"48000,{sender},connected,,,,\n96000,{sender},data_sent,4,,,\n" + events
    write_events(folder, events)


class SweepCase(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name) / "out"
