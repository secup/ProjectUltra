"""Calls between two stations on this computer's virtual sound cables, one after another
(docs/design/tools.md, cable_calls).

  python3 tools/cable_calls/cable_calls.py [--minutes 10] [--seed 1] [--snr-db DB] [--no-restarts]
      [--station build/tools/cable_station] [--log FILE]

Exits 0 when every call kept every promise."""

import argparse
import collections
import math
import os
import random
import statistics
import subprocess
import sys
import time

import verdict
from station import Station

CABLES = ("BlackHole 2ch", "BlackHole 16ch")
CALLS = ("N0AAA", "N0BBB")
# The largest item of a band's calls: a minute and a half on the air at the best speed.
LARGEST = {"wide": 60000, "narrow": 6000}
START_S = 10.0
CALL_S = 900.0
# A station hears nothing more of a stopped one: link lost after 180 s, and a key-down of its own.
LOST_S = 260.0
CLOSED_S = 180.0
# How far a card may fall behind the computer's clock: a crystal's 100 ppm and a few periods.
LATE_MS = 100.0
LATE_SHARE = 1e-4


class Run:
    def __init__(self, options):
        self.options = options
        self.random = random.Random(options.seed)
        self.stations = [None, None]
        self.memory = [verdict.Memory(), verdict.Memory()]  # of the process that runs now
        self.grown = []  # (call, Growth, last bytes, share of a processor), a process each
        self.born = [0.0, 0.0]
        self.connect_s = collections.defaultdict(list)  # (band, kind)
        self.faults = []
        self.gaps = [0.0, 0.0]
        self.calls = self.bytes = self.restarts = 0
        self.log = []

    def open(self, k):
        noise = [] if self.options.snr_db is None else [
            "--snr-db", str(self.options.snr_db), "--seed", str(self.random.getrandbits(32))]
        self.stations[k] = Station(self.options.station, CALLS[k], CABLES[k], CABLES[1 - k], noise)
        self.memory[k], self.gaps[k] = verdict.Memory(), 0.0
        self.born[k] = time.monotonic()

    def close(self, k):
        """Ends process k and settles its account."""
        station = self.stations[k]
        if station is None:
            return
        if station.process.poll() is None:
            share = station.cpu_s() / (time.monotonic() - self.born[k])
            growth = verdict.growth_of(self.memory[k].readings)
            self.grown.append((station.call, growth, self.memory[k].last, share))
            if growth and growth.too_much():
                self.fault(f"{station.call} grows by {growth.per_hour / 1e6:.1f} MB an hour")
        code = station.end()
        if code != 0:
            self.fault(f"{station.call}'s process ended with {code}")
        self.log += [(at, load, station.call, line) for at, load, line in station.told]
        self.stations[k] = None

    def fault(self, words):
        self.faults.append(words)
        print(f"  FAULT (load {os.getloadavg()[0]:.1f}): {words}", flush=True)

    def switch_on(self, k, band):
        station = self.stations[k]
        mark = station.mark()
        station.do(f"band {band}")
        station.do("start")
        if station.wait("power on", START_S, mark) is None:
            raise RuntimeError(f"{station.call} did not start: {station.since(mark)}")

    def change_band(self, band):
        for k, station in enumerate(self.stations):
            mark = station.mark()
            station.do("stop")
            if station.wait("power off", CLOSED_S, mark) is None:
                raise RuntimeError(f"{station.call} did not stop: {station.since(mark)}")
            self.switch_on(k, band)

    def settle(self, band):
        """Both stations idle, their closing off the air, and their memory read as they are."""
        time.sleep(20.0)
        for station in self.stations:
            if not station.quiet(10.0, CLOSED_S):
                self.fault(f"{station.call} goes on transmitting after its call")
        for k, station in enumerate(self.stations):
            self.memory[k].read(band, time.monotonic(), station.memory(START_S))
            self.read_clock(k)

    def read_clock(self, k):
        """The card's periods against the computer's clock. What came late, with the load."""
        station = self.stations[k]
        mark = station.mark()
        station.do("clock")
        station.wait("clock .*", START_S, mark)
        words = next(line for line in station.since(mark) if line.startswith("clock ")).split()
        told = {name: float(value) for name, value in zip(words[1::2], words[2::2])}
        lost_ms = told["behind_ms"]
        load = os.getloadavg()[0]
        if told["longest_gap_ms"] > max(self.gaps[k], verdict.LONG_GAP_MS):
            print(f"  {station.call}'s card called {told['longest_gap_ms']:.1f} ms after its last "
                  f"call (load {load:.1f})", flush=True)
        if lost_ms > LATE_MS + LATE_SHARE * 1000.0 * told["heard_s"]:
            self.fault(f"{station.call}'s card is {lost_ms:.0f} ms behind the clock")
        self.gaps[k] = max(self.gaps[k], told["longest_gap_ms"])

    def size_for(self, band, kind):
        largest = LARGEST[band]
        if kind == "stopped":
            return self.random.randint(largest // 2, largest)
        return round(math.exp(self.random.uniform(0.0, math.log(largest))))

    def call(self, band, kind, sender):
        """One call with one item. The caller judges it, once all it told is in."""
        a, b = self.stations[sender], self.stations[1 - sender]
        marks = a.mark(), b.mark()
        content = self.random.randbytes(self.size_for(band, kind))
        self.calls += 1
        for memory in self.memory:
            memory.used.add(band)
        name = f"{self.calls}.bin"
        begun = time.monotonic()
        a.send(b.call, name, content)
        a.do(f"call {b.call}")
        connected = b.wait("call connected", CALL_S, marks[1])
        stopped = ""
        if kind == "stopped" and connected:
            stopped = self.stop(sender)
        limit_s = LOST_S if stopped else CALL_S
        for station, mark, side in ((a, marks[0], "sender"), (b, marks[1], "receiver")):
            # A process stopped here has no call left, and its successor none yet.
            if side != stopped and station.wait("call idle", limit_s, mark) is None:
                self.fault(f"{station.call}'s call did not end in {limit_s:.0f} s")
        took = "no connection" if connected is None else f"{connected - begun:.1f} s to connect"
        what = kind if not stopped else f"{stopped} stopped"
        print(f"{band} {what}: {len(content)} bytes from {a.call}, {took}, "
              f"{time.monotonic() - begun:.1f} s in all", flush=True)
        if connected:
            self.connect_s[band, kind].append(connected - begun)
        self.bytes += len(content) if not stopped else 0
        return sender, (a, b), marks, verdict.Sent(
            line=f"received {a.call} {name} {content.hex()}", by_sender=[],
            by_receiver=[], stopped=stopped)

    def stop(self, sender):
        """One of the two stops in mid call, by an abort or, unless told not to, with its process."""
        time.sleep(self.random.uniform(0.0, 15.0))
        side = self.random.choice(("sender", "receiver"))
        k = sender if side == "sender" else 1 - sender
        if self.random.random() < 0.5 or self.options.no_restarts:
            self.stations[k].do("abort")
        else:
            self.restarts += 1
            self.close(k)
            self.open(k)
        self.switch_on(k, "wide")
        return side

    def judge(self, called):
        sender, stations, marks, sent = called
        sent.by_sender, sent.by_receiver = (
            self.told_by(k, station, mark)
            for k, station, mark in zip((sender, 1 - sender), stations, marks))
        for words in verdict.faults_of(sent):
            self.fault(words)

    def told_by(self, k, station, mark):
        """What `station` told since `mark`, and then its successor: a caller that tries again finds
        a process started in time, and the item goes to that one."""
        lines = station.since(mark)
        return lines if self.stations[k] is station else lines + self.stations[k].since(0)

    def deck(self):
        """The calls of some ten minutes: (band, kinds in order). A "new" one comes long after the
        last, a "reply" within 5 s of it and straight back, and a station leaves the "stopped" one
        half way."""
        wide = [("new", "reply"), ("new", "reply"), ("stopped",)]
        self.random.shuffle(wide)
        decks = [("wide", sum(wide, ())), ("narrow", ("new", "reply"))]
        self.random.shuffle(decks)
        return decks

    def calls_until(self, until):
        whole_deck = False
        while True:
            for band, kinds in self.deck():
                self.change_band(band)
                sender = 0
                for i, kind in enumerate(kinds):
                    # A reply is the called station's.
                    sender = 1 - sender if kind == "reply" else self.random.randrange(2)
                    called = self.call(band, kind, sender)
                    if i + 1 < len(kinds) and kinds[i + 1] == "reply":
                        time.sleep(self.random.uniform(0.0, 5.0))
                    else:
                        self.settle(band)
                    self.judge(called)
                    if time.monotonic() > until and whole_deck:
                        return
            if time.monotonic() > until:
                return
            whole_deck = True

    def tell(self, seconds):
        print(f"\n{self.calls} calls in {seconds / 60.0:.0f} min, {self.bytes} bytes in calls not "
              f"stopped, {self.restarts} restarts of a process")
        for (band, kind), times in sorted(self.connect_s.items()):
            print(f"  {band} {kind}: to connect, median {statistics.median(times):.1f} s, worst "
                  f"{max(times):.1f} s ({len(times)})")
        for call, growth, size, share in self.grown:
            grown = ("too few readings for its growth" if growth is None else
                     f"{growth.per_hour / 1e6:+.2f} MB an hour beyond its log's contents, "
                     f"standard error {growth.error / 1e6:.2f} ({growth.readings} readings)")
            print(f"  {call}: {size / 1e6:.0f} MB, {100.0 * share:.1f} % of a processor; {grown}")
        print("PASS" if not self.faults else f"FAIL: {len(self.faults)} faults")


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description="Calls over this computer's virtual cables.")
    parser.add_argument("--minutes", type=float, default=10.0)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--snr-db", type=float)
    parser.add_argument("--no-restarts", action="store_true",
                        help="only aborts in mid call: both processes last the whole run")
    parser.add_argument("--station", default=os.path.join(here, "../../build/tools/cable_station"))
    parser.add_argument("--log", help="where to write every line the stations told")
    run = Run(parser.parse_args())
    begun = time.monotonic()
    awake = None
    if sys.platform == "darwin":  # the computer, not its display, which may sleep as an operator's
        awake = subprocess.Popen(["caffeinate", "-i", "-w", str(os.getpid())])
    try:
        for k in range(2):
            run.open(k)
            run.switch_on(k, "wide")
        run.calls_until(begun + 60.0 * run.options.minutes)
    except (RuntimeError, OSError) as error:
        run.fault(str(error))
    finally:
        for k in range(2):
            run.close(k)
        if awake:
            awake.terminate()
    run.tell(time.monotonic() - begun)
    if run.options.log:
        with open(run.options.log, "w", encoding="utf-8") as file:
            for at, load, call, line in sorted(run.log):
                file.write(f"{at - begun:.3f} load {load:.1f} {call} {line}\n")
    return 1 if run.faults else 0


if __name__ == "__main__":
    sys.exit(main())
