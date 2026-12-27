"""One cable_station process (docs/design/tools.md): its commands, and what it told, with the time."""

import os
import re
import subprocess
import threading
import time


class Station:
    def __init__(self, program, call, capture, playback, options=()):
        self.call = call
        self.told = []  # (time, the computer's load, line)
        self.held = 0  # bytes of the contents it sent and received, which its log keeps
        self._come = threading.Condition()
        self.process = subprocess.Popen(
            [program, "--me", call, "--capture", capture, "--playback", playback, *options],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        for line in self.process.stdout:
            with self._come:
                self.told.append((time.monotonic(), os.getloadavg()[0], line.rstrip("\n")))
                if line.startswith("received "):
                    self.held += len(line.split()[-1]) // 2
                self._come.notify_all()
        with self._come:
            self._come.notify_all()

    def do(self, command):
        self.process.stdin.write(command + "\n")
        self.process.stdin.flush()

    def send(self, to, name, content):
        self.held += len(content)
        self.do(f"file {to} {name} {content.hex()}")

    def mark(self):
        return len(self.told)

    def since(self, mark):
        return [line for _, _, line in self.told[mark:]]

    def wait(self, pattern, limit_s, mark):
        """The time of the first line from `mark` on that is `pattern` whole; none in `limit_s`."""
        until = time.monotonic() + limit_s
        with self._come:
            while True:
                for at, _, line in self.told[mark:]:
                    if re.fullmatch(pattern, line):
                        return at
                left = until - time.monotonic()
                if left <= 0 or not self._reader.is_alive():
                    return None
                self._come.wait(min(left, 1.0))

    def quiet(self, for_s, limit_s):
        """Waits until the station has not been keyed for `for_s`."""
        until = time.monotonic() + limit_s
        while time.monotonic() < until:
            keying = [(at, line) for at, _, line in self.told if line in ("keyed", "released")]
            if not keying or (keying[-1][1] == "released"
                              and time.monotonic() - keying[-1][0] >= for_s):
                return True
            time.sleep(0.2)
        return False

    def memory(self, limit_s):
        """The bytes it holds from the allocator, less the contents its log keeps."""
        mark = self.mark()
        self.do("memory")
        if self.wait("memory [0-9]+", limit_s, mark) is None:
            raise RuntimeError(f"{self.call} did not tell its memory: {self.since(mark)}")
        told = next(line for line in self.since(mark) if line.startswith("memory "))
        return int(told.split()[1]) - self.held

    def cpu_s(self):
        """Its CPU time so far."""
        shown = subprocess.run(["ps", "-o", "time=", "-p", str(self.process.pid)],
                               capture_output=True, text=True, check=True).stdout
        seconds = 0.0
        for part in re.split("[-:]", shown.strip()):
            seconds = 60.0 * seconds + float(part)
        return seconds

    def end(self):
        """Its exit code: asked to quit, and stopped where it does not."""
        if self.process.poll() is None:
            self.do("quit")
        try:
            return self.process.wait(20)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            return self.process.wait(20)
