#!/usr/bin/env python3
"""tnc_scenario.py - drive two real `ultra_tnc --sim-audio` stations over `ota_simulator serve`
the way a messaging client does (command port + data port), and time what the host sees.

Each scenario runs on a fresh channel and fresh TNC processes. Every check is from the host's
side: the lines on the command port, the bytes on the data port, and when they arrived.

  tools/tnc_scenario.py --scenario short --channel awgn --snr-db 10 --out /tmp/tnc_short
  tools/tnc_scenario.py --scenario all --channel good --snr-db 5 --seed 43 --out /tmp/tnc_all

Writes <out>/<scenario>/{summary.txt,events.log,alpha.log,bravo.log,serve.log} and prints one
RESULT line per scenario. Exit code 0 only when every scenario passed.

The hardware rig (station <-> IONOS HF simulator <-> station): attach to two TNCs already running on
real audio, and set the IONOS over USB before each scenario (--channel / --snr-db / --cfo-hz become
its preset, S:N and frequency offset; tools/ionos_ctl.py, firmware Rev 2.06+). Run the driver on the
machine the IONOS is plugged into, so the host-side timings carry no remote-link delay:

  tools/tnc_scenario.py --rig-alpha 127.0.0.1:8300 --rig-bravo pi5.local:8300 --ionos-port COM5 \
      --scenario short,bulk_then_short --channel good --snr-db 15 --out rig_good15

Each TNC must listen on an address the driver reaches (--bind). Scenarios that read a TNC's own log
file or need a third station are skipped there, and the run says which.
"""
import argparse
import os
import random
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build")
# Windows (MSVC): the binaries are in build/Release.
if os.name == "nt" and os.path.isfile(os.path.join(ROOT, "build", "Release", "ultra_tnc.exe")):
    BUILD = os.path.join(ROOT, "build", "Release")



def station_vox_args(spec):
    """ultra_tnc flags for --vox ATTACK_MS:HANG_MS: the operator sets the radio's VOX delay."""
    if not spec:
        return []
    return ["--vox-delay-ms", spec.split(":")[1]]


def vox_args(spec):
    """ota_simulator flags for --vox ATTACK_MS:HANG_MS (none for PTT keying)."""
    if not spec:
        return []
    attack, hang = spec.split(":")
    return ["--lobby-vox-attack-ms", attack, "--lobby-vox-hang-ms", hang]

class Fail(Exception):
    pass


def free_port_pair():
    while True:
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        if port >= 65000:
            continue
        t = socket.socket()
        try:
            t.bind(("127.0.0.1", port + 1))
            t.close()
            return port
        except OSError:
            t.close()


class Host:
    """One client attached to a TNC: command lines and data bytes, each timestamped."""

    def __init__(self, name, port, log, t0, host="127.0.0.1"):
        self.name = name
        self.host = host
        self.log = log
        self.t0 = t0
        self.lines = []  # (t, line)
        self.data = bytearray()
        self.data_events = []  # (t, total_len)
        self.lock = threading.Condition()
        self.closed = False
        self.cmd = self._connect(port)
        self.dat = self._connect(port + 1)
        threading.Thread(target=self._read_cmd, daemon=True).start()
        threading.Thread(target=self._read_data, daemon=True).start()

    def now(self):
        return time.monotonic() - self.t0

    def _connect(self, port):
        deadline = time.monotonic() + 15
        while True:
            try:
                return socket.create_connection((self.host, port), timeout=5)
            except OSError:
                if time.monotonic() > deadline:
                    raise Fail(f"{self.name}: cannot connect to port {port}")
                time.sleep(0.2)

    def _read_cmd(self):
        buf = b""
        self.cmd.settimeout(None)
        while True:
            try:
                chunk = self.cmd.recv(4096)
            except OSError:
                chunk = b""
            if not chunk:
                with self.lock:
                    self.closed = True
                    self.lock.notify_all()
                return
            buf += chunk
            while b"\r" in buf:
                line, buf = buf.split(b"\r", 1)
                text = line.decode(errors="replace").strip()
                if not text:
                    continue
                t = self.now()
                with self.lock:
                    self.lines.append((t, text))
                    self.lock.notify_all()
                if text != "IAMALIVE":
                    self.log(f"{t:8.2f} {self.name} <- {text}")

    def _read_data(self):
        self.dat.settimeout(None)
        while True:
            try:
                chunk = self.dat.recv(65536)
            except OSError:
                chunk = b""
            if not chunk:
                return
            t = self.now()
            with self.lock:
                self.data += chunk
                self.data_events.append((t, len(self.data)))
                self.lock.notify_all()
            self.log(f"{t:8.2f} {self.name} <- DATA {len(chunk)} B (total {len(self.data)})")

    def send(self, line):
        self.log(f"{self.now():8.2f} {self.name} -> {line}")
        self.cmd.sendall(line.encode() + b"\r")

    def command(self, line, timeout=10):
        """Send a command and wait for its OK/WRONG reply."""
        start = len(self.lines)
        self.send(line)
        got = self.wait_line(lambda l: l in ("OK", "WRONG") or l.startswith("VERSION")
                             or l.startswith("BUFFER") and line == "BUFFER",
                             timeout, start=start, what=f"reply to {line}")
        return got

    def write(self, payload):
        self.log(f"{self.now():8.2f} {self.name} -> DATA {len(payload)} B")
        self.dat.sendall(payload)

    def wait_line(self, pred, timeout, start=0, what="line"):
        deadline = time.monotonic() + timeout
        with self.lock:
            idx = start
            while True:
                while idx < len(self.lines):
                    t, l = self.lines[idx]
                    idx += 1
                    if pred(l):
                        return t, l
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise Fail(f"{self.name}: timeout ({timeout:.0f} s) waiting for {what}")
                self.lock.wait(min(remaining, 1.0))

    def wait_data(self, total, timeout, what="data"):
        deadline = time.monotonic() + timeout
        with self.lock:
            while len(self.data) < total:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise Fail(f"{self.name}: timeout ({timeout:.0f} s) waiting for {what}: "
                               f"{len(self.data)}/{total} B")
                self.lock.wait(min(remaining, 1.0))
            t = next(t for t, n in self.data_events if n >= total)
            return t

    def mark(self):
        with self.lock:
            return len(self.lines)

    def close(self):
        for sock in (self.cmd, self.dat):
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    def seen(self, pred, start=0):
        with self.lock:
            return [(t, l) for t, l in self.lines[start:] if pred(l)]


class ConsoleStation:
    """A station run by an operator at `ultra_tnc --console`: reads what the console prints (its
    stdout file), types into its stdin. Same wait_line shape as Host."""

    def __init__(self, name, proc, stdout_path, log, t0):
        self.name, self.proc, self.path, self.log, self.t0 = name, proc, stdout_path, log, t0
        self.seen = 0  # lines already consumed by wait_line

    def now(self):
        return time.monotonic() - self.t0

    def lines(self):
        with open(self.path, errors="replace") as f:
            return [l.rstrip("\n") for l in f]

    def wait_line(self, pred, timeout, what="line"):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            ls = self.lines()
            for i in range(self.seen, len(ls)):
                if pred(ls[i]):
                    self.seen = i + 1
                    self.log(f"{self.now():8.2f} {self.name} console> {ls[i]}")
                    return self.now(), ls[i]
            if self.proc.poll() is not None:
                raise Fail(f"{self.name}: ultra_tnc exited while waiting for {what}")
            time.sleep(0.2)
        raise Fail(f"{self.name}: timeout waiting for {what} on the console")

    def type(self, text):
        self.log(f"{self.now():8.2f} {self.name} typed: {text}")
        self.proc.stdin.write((text + "\n").encode())
        self.proc.stdin.flush()


class Rig:
    def __init__(self, args, outdir, console=(), monitor=False):
        self.console = set(console)  # stations run as `ultra_tnc --console` (no host program)
        # A third station, CHARLIE, on the same channel (the monitor scenario's MONITOR ON TNC).
        self.monitor = monitor
        self.args = args
        # The hardware rig: attach to two running TNCs instead of starting OTASim and TNCs.
        self.attached = bool(args.rig_alpha)
        self.out = outdir
        os.makedirs(outdir, exist_ok=True)
        self.events = open(os.path.join(outdir, "events.log"), "w")
        self.t0 = time.monotonic()
        self.procs = []
        self.metrics = []

    def log(self, msg):
        self.events.write(msg + "\n")
        self.events.flush()
        if self.args.verbose:
            print(msg, flush=True)

    def metric(self, key, value):
        self.metrics.append((key, value))
        self.log(f"METRIC {key}={value}")

    def start(self):
        if self.attached:
            return self.start_attached()
        a = self.args
        tokens = os.path.join(self.out, "tokens.conf")
        with open(tokens, "w") as f:
            f.write("alpha_tok:ALPHA:alpha\nbravo_tok:BRAVO:bravo\n")
            if self.monitor:
                f.write("charlie_tok:CHARLIE:charlie\n")
        env = dict(os.environ)
        if a.tx_model == "hardware":
            env["ULTRA_SIM_PAPR_PENALTY"] = "1"
        serve_log = open(os.path.join(self.out, "serve.log"), "w")
        cfo = a.cfo_hz
        # OTASim shifts everything one station hears by that station's offset. ALPHA and BRAVO
        # hear each other at -cfo / +cfo; a third station tuned halfway between them would hear
        # each at +-cfo/2 - one offset per receiver can carry only one of the two: +cfo/2.
        rx_cfo = f"BRAVO:{cfo:g},ALPHA:{-cfo:g}" + (f",CHARLIE:{cfo / 2:g}" if self.monitor else "")
        serve = subprocess.Popen(
            [os.path.join(BUILD, "ota_simulator"), "serve",
             "--bind", "127.0.0.1:0", "--udp-bind", "127.0.0.1:0",
             "--tokens", tokens, "--captures-root", os.path.join(self.out, "caps"),
             "--lobby-channel", a.channel, "--lobby-snr-db", str(a.snr_db),
             "--lobby-seed", str(a.seed),
             "--lobby-rx-cfo-hz", rx_cfo,
             "--shutdown-deadline-sec", "10"] + vox_args(a.vox),
            stdout=serve_log, stderr=subprocess.STDOUT, env=env)
        self.procs.append(serve)
        grpc = None
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and grpc is None:
            time.sleep(0.25)
            with open(os.path.join(self.out, "serve.log")) as f:
                for line in f:
                    if "OTASIM_SERVE_READY" in line:
                        for tok in line.split():
                            if tok.startswith("grpc="):
                                grpc = tok.split("=", 1)[1]
        if grpc is None:
            raise Fail("ota_simulator did not start")
        self.ports = {}
        stations = [("alpha", "ALPHA"), ("bravo", "BRAVO")]
        if self.monitor:
            stations.append(("charlie", "CHARLIE"))
        for name, call in stations:
            # Parallel runs can draw the same free port between probe and bind: retry on a
            # bind failure (ultra_tnc exits 1) with a fresh port.
            for attempt in range(8):
                port = free_port_pair()
                while any(abs(port - p) <= 1 for p in self.ports.values()):
                    port = free_port_pair()
                path = os.path.join(self.out, f"{name}.stdout")
                stdout = open(path, "w")
                # Each station records diagnostics into this run's output, never the operator's
                # Library (BUG-DIAG-SESSION-DIRS-NEVER-PRUNED: TNC sweeps had left 27k sessions there).
                station_env = dict(env)
                station_env["ULTRA_DIAGNOSTICS_DIR"] = os.path.join(self.out, "diagnostics", name)
                p = subprocess.Popen(
                    [os.path.join(BUILD, "ultra_tnc"), "--sim-audio",
                     "--ota-host", grpc, "--token", f"{name}_tok", "--station-id", call,
                     "--session-id", "lobby", "--callsign", call,
                     "--bind", "127.0.0.1", "--port", str(port),
                     "--log-level", "debug", "--log-category", "all",
                     "--log-file", os.path.join(self.out, f"{name}.log"),
                     "--receive-dir", os.path.join(self.out, f"{name}_received"),
                     # Hermetic: this run's own callbook, never the operator's (INV-CALLBOOK-001).
                     "--callbook", os.path.join(self.out, f"{name}_callbook.txt")] + (
                        [] if self.args.vox_unannounced else station_vox_args(self.args.vox))
                    + (["--console"] if name in self.console else []),
                    stdin=subprocess.PIPE if name in self.console else subprocess.DEVNULL,
                    stdout=stdout, stderr=subprocess.STDOUT, env=station_env)
                deadline = time.monotonic() + 20
                up = False
                while time.monotonic() < deadline:
                    with open(path) as f:
                        text = f.read()
                    if "ultra_tnc listening" in text and "[otasim] Connected" in text:
                        up = True
                        break
                    if p.poll() is not None:
                        break
                    time.sleep(0.2)
                if up:
                    self.ports[name] = port
                    self.procs.append(p)
                    break
                if p.poll() is None:
                    p.kill()
                    p.wait()
                time.sleep(random.uniform(0.2, 1.0))
            else:
                raise Fail(f"{name} TNC did not come up")
        self.t0 = time.monotonic()

        def station(name, call):
            if name in self.console:
                proc = next(p for p in self.procs if "--console" in p.args and call in p.args)
                return ConsoleStation(call, proc, os.path.join(self.out, f"{name}.stdout"), self.log, self.t0)
            return Host(call, self.ports[name], self.log, self.t0)
        self.alpha = station("alpha", "ALPHA")
        self.bravo = station("bravo", "BRAVO")
        self.charlie = station("charlie", "CHARLIE") if self.monitor else None

    def start_attached(self):
        a = self.args
        if a.ionos_port:
            sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
            import ionos_ctl
            preset = ionos_ctl.PRESET_CMD.get(a.channel)
            if preset is None:
                raise Fail(f"the IONOS has no '{a.channel}' channel ({', '.join(ionos_ctl.PRESET_CMD)})")
            with ionos_ctl.open_port(a.ionos_port) as ser:
                for cmd in (f"{preset}:{round(a.snr_db)}", f"OFFSET:{round(a.cfo_hz)}"):
                    r = ionos_ctl.command(ser, cmd)
                    self.log(f"IONOS {cmd}: reply={r.reply} ack={r.ack}")
                    if not r.ok:
                        raise Fail(f"IONOS refused {cmd}: reply={r.reply} ack={r.ack}")
                st = ionos_ctl.command(ser, "STATUS")
                if not st.ok:
                    raise Fail("IONOS: no STATUS reply")
                self.log(f"IONOS {st.reply}")
                fields = ionos_ctl.parse_status(st.reply)
                self.metric("ionos_rev", fields.get("REV"))
                self.metric("ionos_input_mvpp", fields.get("INPUT_MVPP"))
        self.t0 = time.monotonic()
        stations = {}
        for name, call, spec in (("alpha", "ALPHA", a.rig_alpha), ("bravo", "BRAVO", a.rig_bravo)):
            host, _, port = spec.rpartition(":")
            h = Host(call, int(port), self.log, self.t0, host=host)
            # Whatever the previous scenario left: no session, no listening. Each host connection
            # starts without a callsign, and LISTEN needs one; ABORT with no session answers WRONG.
            h.command(f"MYCALL {call}")
            h.command("ABORT")
            h.command("LISTEN OFF")
            stations[name] = h
        time.sleep(3)  # an ABORTed session's DISCONNECT goes out first
        self.alpha, self.bravo = stations["alpha"], stations["bravo"]
        self.charlie = None

    def stop(self):
        if self.attached:
            for h in (getattr(self, "alpha", None), getattr(self, "bravo", None)):
                if h is None:
                    continue
                try:
                    h.command("ABORT", timeout=5)
                    h.command("LISTEN OFF", timeout=5)
                except Fail:
                    pass
                h.close()
            self.events.close()
            return
        for p in reversed(self.procs):
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
        for p in self.procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
        self.events.close()

    def alive(self):
        return all(p.poll() is None for p in self.procs)


# ---------------------------------------------------------------- building blocks

def setup(rig, bravo_listen=True):
    a, b = rig.alpha, rig.bravo
    for h, call in ((a, "ALPHA"), (b, "BRAVO")):
        _, r = h.command(f"MYCALL {call}")
        if r != "OK":
            raise Fail(f"{h.name}: MYCALL -> {r}")
    if bravo_listen:
        _, r = b.command("LISTEN ON")
        if r != "OK":
            raise Fail(f"BRAVO: LISTEN ON -> {r}")


def connect(rig, label="connect", timeout=120):
    a, b = rig.alpha, rig.bravo
    ma, mb = a.mark(), b.mark()
    t_start = a.now()
    _, r = a.command("CONNECT ALPHA BRAVO")
    if r != "OK":
        raise Fail(f"ALPHA: CONNECT -> {r}")
    ta, la = a.wait_line(lambda l: l.startswith("CONNECTED") or l == "DISCONNECTED",
                         timeout, start=ma, what="CONNECTED")
    if la == "DISCONNECTED":
        raise Fail("ALPHA: DISCONNECTED instead of CONNECTED")
    tb, lb = b.wait_line(lambda l: l.startswith("CONNECTED"), 30, start=mb,
                         what="CONNECTED")
    for h, line in ((a, la), (b, lb)):
        if "ALPHA BRAVO" not in line:
            raise Fail(f"{h.name}: CONNECTED line '{line}' does not name ALPHA BRAVO")
    pend = b.seen(lambda l: l == "PENDING", mb)
    if not pend:
        rig.log("NOTE BRAVO saw no PENDING before CONNECTED")
    rig.metric(f"{label}_s", f"{ta - t_start:.1f}")
    return ta


def msg_bytes(n, seed):
    rng = random.Random(seed)
    # Text-like content (what a messaging client sends) - compressible on purpose.
    words = [b"QSL", b"TNX", b"FER", b"QSO", b"73", b"DE", b"K", b"WX", b"HR", b"RST", b"599",
             b"NAME", b"QTH", b"RIG", b"ANT", b"PSE", b"AGN", b"BK", b"SK", b"CQ"]
    out = bytearray()
    while len(out) < n:
        out += rng.choice(words) + b" "
    return bytes(out[:n])


def bin_bytes(n, seed):
    rng = random.Random(seed)
    return bytes(rng.randrange(256) for _ in range(n))


def deliver(rig, src, dst, payload, label, timeout):
    """src writes payload; wait until dst's data port has it (exact) and src reports BUFFER 0."""
    base = len(dst.data)
    m = src.mark()
    t_sent = src.now()
    src.write(payload)
    t_rx = dst.wait_data(base + len(payload), timeout, what=label)
    got = bytes(dst.data[base:base + len(payload)])
    if got != payload:
        raise Fail(f"{label}: payload mismatch at {dst.name} "
                   f"(first diff at byte {next(i for i in range(len(payload)) if got[i] != payload[i])})")
    # The sender's queue must drain to BUFFER 0 (a host's Flush() waits on it).
    try:
        t_b0, _ = src.wait_line(lambda l: l == "BUFFER 0", 60, start=m, what="BUFFER 0")
    except Fail:
        raise Fail(f"{label}: {src.name} never reported BUFFER 0 after delivery")
    rig.metric(f"{label}_deliver_s", f"{t_rx - t_sent:.1f}")
    rig.metric(f"{label}_buffer0_s", f"{t_b0 - t_sent:.1f}")
    return t_rx - t_sent


def disconnect(rig, who, label="disconnect", timeout=60):
    a, b = rig.alpha, rig.bravo
    other = b if who is a else a
    mw, mo = who.mark(), other.mark()
    t = who.now()
    _, r = who.command("DISCONNECT")
    if r != "OK":
        raise Fail(f"{who.name}: DISCONNECT -> {r}")
    tw, _ = who.wait_line(lambda l: l == "DISCONNECTED", timeout, start=mw,
                          what="DISCONNECTED")
    to, _ = other.wait_line(lambda l: l == "DISCONNECTED", timeout, start=mo,
                            what="DISCONNECTED (peer)")
    rig.metric(f"{label}_local_s", f"{tw - t:.1f}")
    rig.metric(f"{label}_peer_s", f"{to - t:.1f}")


def check_quiet_after(rig, seconds=8):
    """After a session ends neither TNC should keep transmitting or flip state."""
    a, b = rig.alpha, rig.bravo
    ma, mb = a.mark(), b.mark()
    time.sleep(seconds)
    for h, m in ((a, ma), (b, mb)):
        noisy = h.seen(lambda l: l.startswith(("PTT ON", "CONNECTED", "PENDING")), m)
        if noisy:
            raise Fail(f"{h.name}: activity after the session ended: {noisy[:3]}")


# ---------------------------------------------------------------- scenarios

def sc_short(rig):
    """Short messages one way then the other, one at a time, then a clean disconnect."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig)
    for i, n in enumerate((1, 12, 60, 250, 900)):
        deliver(rig, a, b, msg_bytes(n, 100 + i), f"a2b_{n}B", rig.args.msg_timeout)
    for i, n in enumerate((5, 120)):
        deliver(rig, b, a, msg_bytes(n, 200 + i), f"b2a_{n}B", rig.args.msg_timeout)
    disconnect(rig, a)
    check_quiet_after(rig)


def sc_pingpong(rig):
    """Turn-taking like a mail-forwarding exchange: each side answers the other's message."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig)
    sizes = (40, 25, 180, 30, 90, 12, 300, 8)
    for i, n in enumerate(sizes):
        src, dst = (a, b) if i % 2 == 0 else (b, a)
        deliver(rig, src, dst, msg_bytes(n, 300 + i), f"turn{i}_{src.name[0]}_{n}B",
                rig.args.msg_timeout)
    disconnect(rig, b, label="disconnect_by_bravo")
    check_quiet_after(rig)


def sc_idle_turns(rig):
    """Replies after an operator's pause: each side answers the other after 20, 60 and 180 s of
    silence. A turn token then goes to a peer that has heard nothing for that long."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig)
    deliver(rig, a, b, msg_bytes(40, 500), "idle0_A_40B", rig.args.msg_timeout)
    for i, (pause, n) in enumerate(((20, 30), (60, 50), (180, 20))):
        src, dst = (b, a) if i % 2 == 0 else (a, b)
        time.sleep(pause)
        deliver(rig, src, dst, msg_bytes(n, 501 + i), f"idle{i + 1}_{pause}s_{src.name[0]}_{n}B",
                rig.args.msg_timeout)
    disconnect(rig, a)
    check_quiet_after(rig)


def sc_both(rig):
    """Both hosts write at the same moment; both messages must arrive intact."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig)
    pa, pb = msg_bytes(150, 401), msg_bytes(110, 402)
    ba, bb = len(b.data), len(a.data)
    t = a.now()
    a.write(pa)
    b.write(pb)
    tb = b.wait_data(ba + len(pa), rig.args.msg_timeout, what="ALPHA's message")
    ta = a.wait_data(bb + len(pb), rig.args.msg_timeout, what="BRAVO's message")
    if bytes(b.data[ba:]) != pa or bytes(a.data[bb:]) != pb:
        raise Fail("simultaneous messages corrupted")
    rig.metric("both_a2b_s", f"{tb - t:.1f}")
    rig.metric("both_b2a_s", f"{ta - t:.1f}")
    disconnect(rig, a)


def sc_bulk_then_short(rig):
    """A big body (burst path) then short messages both ways on the same connection."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig)
    deliver(rig, a, b, bin_bytes(6000, 501), "bulk_a2b_6000B", rig.args.bulk_timeout)
    deliver(rig, b, a, msg_bytes(40, 502), "after_bulk_b2a_40B", rig.args.msg_timeout)
    deliver(rig, a, b, msg_bytes(30, 503), "after_bulk_a2b_30B", rig.args.msg_timeout)
    disconnect(rig, a)


def sc_chunked(rig):
    """A host that writes one message in small pieces (like a line-by-line client)."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig)
    payload = msg_bytes(400, 601)
    base = len(b.data)
    m = a.mark()
    t = a.now()
    for i in range(0, len(payload), 50):
        a.write(payload[i:i + 50])
        time.sleep(0.1)
    tr = b.wait_data(base + len(payload), rig.args.msg_timeout, what="chunked message")
    if bytes(b.data[base:]) != payload:
        raise Fail("chunked message corrupted")
    a.wait_line(lambda l: l == "BUFFER 0", 60, start=m, what="BUFFER 0")
    rig.metric("chunked_400B_deliver_s", f"{tr - t:.1f}")
    disconnect(rig, a)


def sc_reconnect(rig):
    """Two sessions back to back; the second must behave like the first."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig, label="connect1")
    deliver(rig, a, b, msg_bytes(50, 701), "s1_a2b_50B", rig.args.msg_timeout)
    disconnect(rig, a, label="disconnect1")
    time.sleep(3)
    connect(rig, label="connect2")
    deliver(rig, a, b, msg_bytes(50, 702), "s2_a2b_50B", rig.args.msg_timeout)
    deliver(rig, b, a, msg_bytes(20, 703), "s2_b2a_20B", rig.args.msg_timeout)
    disconnect(rig, a, label="disconnect2")
    check_quiet_after(rig)


def session_waveforms(rig, station):
    """The waveform of every session a station initiated, in order, from its log."""
    path = os.path.join(rig.out, f"{station}.log")
    out = []
    with open(path, errors="replace") as f:
        for line in f:
            if "Connection: Connected to " in line and "waveform=" in line:
                out.append(line.split("waveform=", 1)[1].split(",", 1)[0])
    return out


def sc_bw_switch(rig):
    """A 500 Hz call, then a wideband call, to the same long-running BRAVO: the bandwidth a
    station answers on is the call's, not the station's (BUG-STICKY-NARROWBAND-DETECTION)."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    _, r = a.command("BW500")
    if r != "OK":
        raise Fail(f"ALPHA: BW500 -> {r}")
    connect(rig, label="connect_500", timeout=180)
    deliver(rig, a, b, msg_bytes(50, 1001), "s1_500hz_a2b_50B", rig.args.msg_timeout)
    disconnect(rig, a, label="disconnect_500")
    time.sleep(3)
    _, r = a.command("BW2300")
    if r != "OK":
        raise Fail(f"ALPHA: BW2300 -> {r}")
    connect(rig, label="connect_wide")
    deliver(rig, a, b, msg_bytes(50, 1002), "s2_wide_a2b_50B", rig.args.msg_timeout)
    disconnect(rig, a, label="disconnect_wide")
    # Both ends run the waveform the initiator logs at CONNECT_ACK (handleConnectAck).
    wf = session_waveforms(rig, "alpha")
    rig.metric("session_waveforms", "/".join(wf))
    if len(wf) < 2:
        raise Fail(f"ALPHA: expected two sessions in its log, found {wf}")
    if wf[0] != "OFDM-NARROW":
        raise Fail(f"the 500 Hz call ran {wf[0]}, not OFDM-NARROW (scenario invalid)")
    if wf[1] == "OFDM-NARROW":
        raise Fail("BRAVO answered the wideband caller on 500 Hz (narrowband detection stuck)")


def sc_abort(rig):
    """ABORT in the middle of a big send: both ends free, and a new session works."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig, label="connect1")
    a.write(bin_bytes(8000, 801))
    time.sleep(12)
    ma, mb = a.mark(), b.mark()
    t = a.now()
    _, r = a.command("ABORT")
    if r != "OK":
        raise Fail(f"ALPHA: ABORT -> {r}")
    ta, _ = a.wait_line(lambda l: l == "DISCONNECTED", 10, start=ma, what="DISCONNECTED after ABORT")
    rig.metric("abort_local_s", f"{ta - t:.1f}")
    # The peer was not told; it notices on its own once the sender's whole retry budget has
    # passed (Connection::peerSilentLinkLostMs: ~250 s on OFDM, up to ~12 min on MC-DPSK).
    tb, _ = b.wait_line(lambda l: l == "DISCONNECTED", 900, start=mb,
                        what="BRAVO DISCONNECTED after peer ABORT")
    rig.metric("abort_peer_notices_s", f"{tb - t:.1f}")
    time.sleep(3)
    connect(rig, label="connect2")
    deliver(rig, a, b, msg_bytes(40, 802), "after_abort_a2b_40B", rig.args.msg_timeout)
    disconnect(rig, a, label="disconnect2")


def sc_noanswer(rig):
    """Calling a station that is not there: the host must get a clear end, then be usable."""
    a, b = rig.alpha, rig.bravo
    setup(rig, bravo_listen=False)
    m = a.mark()
    t = a.now()
    _, r = a.command("CONNECT ALPHA NOBODY")
    if r != "OK":
        raise Fail(f"ALPHA: CONNECT -> {r}")
    td, _ = a.wait_line(lambda l: l == "DISCONNECTED" or l.startswith("CONNECTED"), 300,
                        start=m, what="end of the unanswered call")
    if a.seen(lambda l: l.startswith("CONNECTED"), m):
        raise Fail("connected to a station that does not exist")
    rig.metric("noanswer_gives_up_s", f"{td - t:.1f}")
    # BRAVO was not listening: it must not have answered or announced anything.
    if b.seen(lambda l: l.startswith(("PENDING", "CONNECTED"))):
        raise Fail("BRAVO (not listening) reacted to the call")
    check_quiet_after(rig, 5)
    # Same host can now reach BRAVO once it listens.
    _, r = b.command("LISTEN ON")
    connect(rig, label="connect_after_noanswer")
    deliver(rig, a, b, msg_bytes(30, 901), "after_noanswer_a2b_30B", rig.args.msg_timeout)
    disconnect(rig, a)


def count_tx(rig, station):
    """Transmissions a station keyed, from its log (frames, bursts, tone ACKs)."""
    path = os.path.join(rig.out, f"{station}.log")
    tag = f"[{station.upper()}] TX"
    with open(path, errors="replace") as f:
        return sum(1 for line in f if tag in line)


def sc_not_listening(rig):
    """A TNC whose host never said LISTEN ON takes no call and never keys its transmitter."""
    a, b = rig.alpha, rig.bravo
    setup(rig, bravo_listen=False)
    m = a.mark()
    t = a.now()
    _, r = a.command("CONNECT ALPHA BRAVO")
    if r != "OK":
        raise Fail(f"ALPHA: CONNECT -> {r}")
    td, line = a.wait_line(lambda l: l == "DISCONNECTED" or l.startswith("CONNECTED"), 300,
                           start=m, what="end of the call to a station not listening")
    if line.startswith("CONNECTED"):
        raise Fail("connected to a station whose host never said LISTEN ON")
    rig.metric("not_listening_gives_up_s", f"{td - t:.1f}")
    if b.seen(lambda l: l.startswith(("PENDING", "CONNECTED"))):
        raise Fail("BRAVO (not listening) reported the call to its host")
    tx = count_tx(rig, "bravo")
    rig.metric("bravo_tx_while_not_listening", tx)
    if tx:
        raise Fail(f"BRAVO (not listening) keyed its transmitter {tx} time(s)")


def sc_simultaneous(rig):
    """Both stations listen and call each other at the same moment: exactly one session results,
    both hosts agree on who called whom, and it carries data both ways."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    _, r = a.command("LISTEN ON")
    if r != "OK":
        raise Fail(f"ALPHA: LISTEN ON -> {r}")
    ma, mb = a.mark(), b.mark()
    t = a.now()
    a.send("CONNECT ALPHA BRAVO")
    b.send("CONNECT BRAVO ALPHA")
    ta, la = a.wait_line(lambda l: l.startswith("CONNECTED"), 300, start=ma, what="ALPHA CONNECTED")
    tb, lb = b.wait_line(lambda l: l.startswith("CONNECTED"), 60, start=mb, what="BRAVO CONNECTED")
    pair_a, pair_b = la.split()[1:3], lb.split()[1:3]
    if pair_a != pair_b:
        raise Fail(f"the hosts disagree on the session: ALPHA '{la}', BRAVO '{lb}'")
    rig.metric("simultaneous_connect_s", f"{max(ta, tb) - t:.1f}")
    rig.metric("simultaneous_winner", pair_a[0])
    deliver(rig, a, b, msg_bytes(40, 1101), "simul_a2b_40B", rig.args.msg_timeout)
    deliver(rig, b, a, msg_bytes(40, 1102), "simul_b2a_40B", rig.args.msg_timeout)
    for h, m in ((a, ma), (b, mb)):
        extra = h.seen(lambda l: l.startswith("CONNECTED"), m)
        if len(extra) != 1:
            raise Fail(f"{h.name}: {len(extra)} CONNECTED lines, want exactly one session")
    disconnect(rig, a)


def sc_marathon(rig):
    """Many sessions on the same two TNC processes, never restarted: each side calls in turn, each
    session carries several short messages and several bulk (file-path) blocks both ways, and every
    byte is checked."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    _, r = a.command("LISTEN ON")
    if r != "OK":
        raise Fail(f"ALPHA: LISTEN ON -> {r}")

    def connect_from(caller, callee, label):
        mc, me = caller.mark(), callee.mark()
        t = caller.now()
        _, r = caller.command(f"CONNECT {caller.name} {callee.name}")
        if r != "OK":
            raise Fail(f"{caller.name}: CONNECT -> {r}")
        tc, lc = caller.wait_line(lambda l: l.startswith("CONNECTED") or l == "DISCONNECTED",
                                  180, start=mc, what=f"{label} CONNECTED")
        if lc == "DISCONNECTED":
            raise Fail(f"{label}: {caller.name} got DISCONNECTED instead of CONNECTED")
        callee.wait_line(lambda l: l.startswith("CONNECTED"), 60, start=me,
                         what=f"{label} CONNECTED (callee)")
        expected = f"CONNECTED {caller.name} {callee.name}"
        if not lc.startswith(expected):
            raise Fail(f"{label}: '{lc}', want '{expected} ...'")
        rig.metric(f"{label}_connect_s", f"{tc - t:.1f}")

    seed = 2000
    sessions = [(a, b, a), (b, a, b), (a, b, b), (b, a, a), (a, b, a)]
    for i, (caller, callee, closer) in enumerate(sessions, start=1):
        label = f"s{i}"
        connect_from(caller, callee, label)
        for n in (30, 120):
            seed += 1
            deliver(rig, caller, callee, msg_bytes(n, seed), f"{label}_msg_{caller.name[0]}_{n}B",
                    rig.args.msg_timeout)
            seed += 1
            deliver(rig, callee, caller, msg_bytes(n // 2, seed),
                    f"{label}_msg_{callee.name[0]}_{n // 2}B", rig.args.msg_timeout)
        # Two bulk blocks (> 4 KB: the TNC sends them as file transfers), then one the other way.
        for k in range(2):
            seed += 1
            deliver(rig, caller, callee, bin_bytes(5000, seed),
                    f"{label}_bulk{k}_{caller.name[0]}_5000B", rig.args.bulk_timeout)
        seed += 1
        deliver(rig, callee, caller, bin_bytes(4500, seed),
                f"{label}_bulk_{callee.name[0]}_4500B", rig.args.bulk_timeout)
        seed += 1
        deliver(rig, caller, callee, msg_bytes(20, seed), f"{label}_after_bulk_{caller.name[0]}_20B",
                rig.args.msg_timeout)
        disconnect(rig, closer, label=f"{label}_disconnect")
        time.sleep(3)
    rig.metric("sessions_completed", len(sessions))
    for p in rig.procs:
        if p.poll() is not None:
            raise Fail("a process exited during the marathon")


def sc_cancel(rig):
    """DISCONNECT while the call is still being set up cancels it on both ends."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    m = a.mark()
    mb = b.mark()
    a.command("CONNECT ALPHA BRAVO")
    time.sleep(4)
    t = a.now()
    a.command("DISCONNECT")
    td, _ = a.wait_line(lambda l: l == "DISCONNECTED", 15, start=m, what="DISCONNECTED (cancel)")
    rig.metric("cancel_s", f"{td - t:.1f}")
    time.sleep(20)
    lines_b = b.seen(lambda l: l.startswith(("CONNECTED", "PENDING", "CANCELPENDING",
                                            "DISCONNECTED")), mb)
    rig.log(f"BRAVO after the cancelled call: {lines_b}")
    if any(l.startswith("CONNECTED") for _, l in lines_b) and not any(
            l == "DISCONNECTED" for _, l in lines_b):
        # BRAVO answered: the cancel's DISCONNECT keys after the call's answer window, and a target
        # whose session opened on an MC-DPSK rung reads it only once a session frame's span at that
        # rung has failed (16-FSK-F: ~24 s after the cancel at AWGN 3 dB). Wait for the line, not a
        # fixed time; the target's own release would take 240 s.
        try:
            tb, _ = b.wait_line(lambda l: l == "DISCONNECTED", 30, start=mb,
                                what="DISCONNECTED (the cancelled call's DISCONNECT)")
        except Fail:
            raise Fail("BRAVO left CONNECTED after ALPHA cancelled the call")
        rig.metric("cancel_target_released_s", f"{tb - t:.1f}")
    connect(rig, label="connect_after_cancel")
    deliver(rig, a, b, msg_bytes(30, 1001), "after_cancel_a2b_30B", rig.args.msg_timeout)
    disconnect(rig, a)


def sc_commands(rig):
    """Command-port hygiene: every command answers, unknown ones answer WRONG."""
    a = rig.alpha
    for cmd, want in (("VERSION", "VERSION"), ("MYCALL ALPHA", "OK"), ("BW2300", "OK"),
                      ("CHAT ON", "OK"), ("COMPRESSION TEXT", "OK"), ("LISTEN OFF", "OK"),
                      ("PUBLIC ON", "OK"), ("CWID OFF", "OK"), ("NOSUCHCMD", "WRONG"),
                      ("LISTEN MAYBE", "WRONG")):
        _, r = a.command(cmd)
        if not r.startswith(want):
            raise Fail(f"{cmd} -> {r} (want {want})")
    m = a.mark()
    a.send("BUFFER")
    a.wait_line(lambda l: l.startswith("BUFFER"), 5, start=m, what="BUFFER reply")
    m = a.mark()
    a.send("STATS")
    a.wait_line(lambda l: l.startswith("STATS"), 5, start=m, what="STATS reply")
    # IAMALIVE keepalive must arrive on an idle port.
    m = a.mark()
    a.wait_line(lambda l: l == "IAMALIVE", 70, start=m, what="IAMALIVE")


def sc_extensions(rig):
    """TNC extensions: SENDMSG both ways with delivery receipts (and no stray data-port copy), a
    SENDFILE that arrives byte for byte under its own name, then ordinary data-port traffic."""
    a, b = rig.alpha, rig.bravo
    setup(rig)
    connect(rig)

    def send_msg(src, dst, text, label):
        ms, md = src.mark(), dst.mark()
        t0 = src.now()
        src.send(f"SENDMSG {text}")
        _, q = src.wait_line(lambda l: l.startswith("MSG QUEUED") or l == "WRONG", 10, start=ms,
                             what="MSG QUEUED")
        if q == "WRONG":
            raise Fail(f"{label}: SENDMSG refused")
        msg_id = q.split()[2]
        tr, line = dst.wait_line(lambda l: l.startswith("MSG RECEIVED"), rig.args.msg_timeout,
                                 start=md, what=f"{label} MSG RECEIVED")
        want = f"MSG RECEIVED {src.name} {text}"
        if line != want:
            raise Fail(f"{label}: got '{line}', want '{want}'")
        td, _ = src.wait_line(lambda l: l == f"MSG DELIVERED {msg_id}", rig.args.msg_timeout,
                              start=ms, what=f"{label} MSG DELIVERED {msg_id}")
        rig.metric(f"{label}_received_s", f"{tr - t0:.1f}")
        rig.metric(f"{label}_delivered_s", f"{td - t0:.1f}")

    send_msg(a, b, "hello BRAVO, this is a chat line", "msg_a2b")
    send_msg(b, a, "copy ALPHA 73", "msg_b2a")
    for h in (a, b):
        if len(h.data):
            raise Fail(f"{h.name}: a text message also came out of the data port ({len(h.data)} B)")

    # SENDFILE: an 8 KB binary file with a space in its name.
    payload = bin_bytes(8000, 4242)
    src_path = os.path.join(rig.out, "photo test.bin")
    with open(src_path, "wb") as f:
        f.write(payload)
    ma, mb = a.mark(), b.mark()
    t0 = a.now()
    a.send(f"SENDFILE {src_path}")
    _, q = a.wait_line(lambda l: l.startswith("FILE QUEUED") or l == "WRONG", 10, start=ma,
                       what="FILE QUEUED")
    if q != "FILE QUEUED 8000 photo test.bin":
        raise Fail(f"SENDFILE -> '{q}'")
    tr, line = b.wait_line(lambda l: l.startswith("FILE RECEIVED"), rig.args.bulk_timeout,
                           start=mb, what="FILE RECEIVED")
    parts = line.split(" ", 3)
    if len(parts) < 4 or parts[2] != "8000" or not parts[3].endswith("photo test.bin"):
        raise Fail(f"FILE RECEIVED line '{line}'")
    with open(parts[3], "rb") as f:
        if f.read() != payload:
            raise Fail("received file differs from the sent one")
    ts, _ = a.wait_line(lambda l: l == "FILE SENT photo test.bin", 60, start=ma, what="FILE SENT")
    rig.metric("file_8000B_received_s", f"{tr - t0:.1f}")
    rig.metric("file_8000B_sent_s", f"{ts - t0:.1f}")
    if len(b.data):
        raise Fail(f"BRAVO: the named file also came out of the data port ({len(b.data)} B)")

    # The ordinary data port still works, both ways.
    deliver(rig, a, b, msg_bytes(300, 77), "data_a2b_300B", rig.args.msg_timeout)
    deliver(rig, b, a, msg_bytes(200, 78), "data_b2a_200B", rig.args.msg_timeout)
    disconnect(rig, a)


def sc_monitor(rig):
    """A third TNC, CHARLIE, with MONITOR ON on the same channel while ALPHA and BRAVO connect,
    exchange a message each way and disconnect: CHARLIE reports the session's start, both messages'
    text and its end on the command port, refuses LISTEN ON and CONNECT, and never keys."""
    a, b, m = rig.alpha, rig.bravo, rig.charlie
    _, r = m.command("MYCALL CHARLIE")
    if r != "OK":
        raise Fail(f"CHARLIE: MYCALL -> {r}")
    _, r = m.command("MONITOR ON")
    if r != "OK":
        raise Fail(f"CHARLIE: MONITOR ON -> {r}")
    for line in ("LISTEN ON", "CONNECT CHARLIE ALPHA"):
        _, r = m.command(line)
        if r != "WRONG":
            raise Fail(f"CHARLIE: '{line}' while monitoring -> {r} (want WRONG)")
    mm = m.mark()
    t0 = m.now()
    setup(rig)
    connect(rig)
    texts = (("ALPHA", "BRAVO", a, b, "hello BRAVO, the monitor should read this"),
             ("BRAVO", "ALPHA", b, a, "roger ALPHA 73, and this one too"))
    for src_call, dst_call, src, dst, text in texts:
        ms, md = src.mark(), dst.mark()
        src.send(f"SENDMSG {text}")
        _, q = src.wait_line(lambda l: l.startswith("MSG QUEUED") or l == "WRONG", 10, start=ms,
                             what="MSG QUEUED")
        if q == "WRONG":
            raise Fail(f"{src_call}: SENDMSG refused")
        msg_id = q.split()[2]
        dst.wait_line(lambda l: l == f"MSG RECEIVED {src_call} {text}", rig.args.msg_timeout,
                      start=md, what=f"{dst_call} MSG RECEIVED")
        src.wait_line(lambda l: l == f"MSG DELIVERED {msg_id}", rig.args.msg_timeout, start=ms,
                      what=f"{src_call} MSG DELIVERED")
    disconnect(rig, a)

    # What the monitor reported (its lines may trail the stations' own by a frame or two). A station
    # is named once the monitor decoded a CONNECT / CONNECT_ACK of its own; until then (or if it
    # missed that frame) it is 0x and its hash, as INCOMING writes it.
    def names(fields, a_call, b_call):
        return all(f == c or f.startswith("0x") for f, c in zip(fields, (a_call, b_call)))

    ts, _ = m.wait_line(lambda l: l.startswith("MONITOR START ") and names(l.split()[3:5], "ALPHA", "BRAVO"),
                        30, start=mm, what="MONITOR START ALPHA BRAVO")
    rig.metric("monitor_start_s", f"{ts - t0:.1f}")
    for src_call, dst_call, _, _, text in texts:
        tm, lm = m.wait_line(lambda l, s=src_call, d=dst_call, x=text: l.startswith("MONITOR MSG ")
                             and names(l.split(" ", 5)[3:5], s, d) and l.split(" ", 5)[5] == x,
                             60, start=mm, what=f"MONITOR MSG {src_call} -> {dst_call}")
        rig.metric(f"monitor_msg_{src_call.lower()}_s", f"{tm - t0:.1f}")
        if lm.split(" ", 5)[3:5] != [src_call, dst_call]:
            rig.log(f"NOTE monitor named the message's stations {lm.split(' ', 5)[3:5]}")
    te, le = m.wait_line(lambda l: l.startswith("MONITOR END ") and names(l.split()[3:5], "ALPHA", "BRAVO"),
                         120, start=mm, what="MONITOR END ALPHA BRAVO")
    rig.metric("monitor_end_s", f"{te - t0:.1f}")
    rig.metric("monitor_end_named", int(le.split()[3:5] == ["ALPHA", "BRAVO"]))
    # END carries the session's copy: frames decoded, DATA seqs proven sent and missed, seconds.
    copy = dict(tok.split("=", 1) for tok in le.split()[5:8] if "=" in tok)
    if set(copy) != {"copied", "missed", "dur"} or not copy["copied"].isdigit():
        raise Fail(f"CHARLIE: MONITOR END without the session's copy: '{le}'")
    for key in ("copied", "missed", "dur"):
        rig.metric(f"monitor_{key}", copy[key])
    frames = m.seen(lambda l: l.startswith("MONITOR FRAME "), mm)
    rig.metric("monitor_frames", len(frames))
    for bad in ("MONITOR LOST", "PTT ON", "CONNECTED", "PENDING", "INCOMING"):
        seen = m.seen(lambda l, p=bad: l.startswith(p))
        if seen:
            raise Fail(f"CHARLIE: '{seen[0][1]}' from a monitor")
    if len(m.data):
        raise Fail(f"CHARLIE: {len(m.data)} B on the data port (never another station's bytes)")
    keyed = count_tx(rig, "charlie")
    rig.metric("monitor_tx", keyed)
    if keyed:
        raise Fail(f"CHARLIE keyed its transmitter {keyed} time(s) while monitoring")
    _, r = m.command("MONITOR OFF")
    if r != "OK":
        raise Fail(f"CHARLIE: MONITOR OFF -> {r}")
    _, r = m.command("LISTEN ON")
    if r != "OK":
        raise Fail(f"CHARLIE: LISTEN ON after MONITOR OFF -> {r}")


def sc_monitor_late(rig):
    """CHARLIE turns MONITOR ON in the middle of ALPHA and BRAVO's session (INV-MONITOR-SEED-001):
    after their CONNECT and a first message. It must join the session mid-QSO (MONITOR START ...
    JOINED), report the messages sent after it tuned in and the session's end, and never key."""
    a, b, m = rig.alpha, rig.bravo, rig.charlie
    _, r = m.command("MYCALL CHARLIE")
    if r != "OK":
        raise Fail(f"CHARLIE: MYCALL -> {r}")
    setup(rig)
    connect(rig)

    def exchange(src_call, dst_call, src, dst, text):
        ms, md = src.mark(), dst.mark()
        src.send(f"SENDMSG {text}")
        _, q = src.wait_line(lambda l: l.startswith("MSG QUEUED") or l == "WRONG", 10, start=ms,
                             what="MSG QUEUED")
        if q == "WRONG":
            raise Fail(f"{src_call}: SENDMSG refused")
        msg_id = q.split()[2]
        dst.wait_line(lambda l: l == f"MSG RECEIVED {src_call} {text}", rig.args.msg_timeout,
                      start=md, what=f"{dst_call} MSG RECEIVED")
        src.wait_line(lambda l: l == f"MSG DELIVERED {msg_id}", rig.args.msg_timeout, start=ms,
                      what=f"{src_call} MSG DELIVERED")

    exchange("ALPHA", "BRAVO", a, b, "before the monitor tuned in")
    mm = m.mark()
    t0 = m.now()
    _, r = m.command("MONITOR ON")
    if r != "OK":
        raise Fail(f"CHARLIE: MONITOR ON -> {r}")
    texts = (("BRAVO", "ALPHA", b, a, "first reply heard by the late monitor"),
             ("ALPHA", "BRAVO", a, b, "second message heard by the late monitor"),
             ("BRAVO", "ALPHA", b, a, "and the last one, 73"))
    for src_call, dst_call, src, dst, text in texts:
        exchange(src_call, dst_call, src, dst, text)
    disconnect(rig, a)

    # A station is its callsign once a CONNECT named it (never, here), else 0x and its hash; a
    # direction known only by its CRC seed is a placeholder (?N) until a control frame names it.
    def station_field(f, call):
        return f == call or f.startswith("0x") or f.startswith("?")

    def names(fields, a_call, b_call):
        return all(station_field(f, c) for f, c in zip(fields, (a_call, b_call)))

    ts, ls = m.wait_line(lambda l: l.startswith("MONITOR START ") and l.endswith(" JOINED"), 60,
                         start=mm, what="MONITOR START ... JOINED")
    rig.metric("monitor_join_s", f"{ts - t0:.1f}")
    shown = 0
    for src_call, dst_call, _, _, text in texts:
        hit = m.seen(lambda l, x=text: l.startswith("MONITOR MSG ") and l.split(" ", 5)[5] == x, mm)
        if hit:
            shown += 1
            fields = hit[0][1].split(" ", 5)[3:5]
            if not names(fields, src_call, dst_call):
                raise Fail(f"CHARLIE: message '{text}' attributed to {fields}")
            rig.metric(f"monitor_msg_{shown}_s", f"{hit[0][0] - t0:.1f}")
            rig.metric(f"monitor_msg_{shown}_from", fields[0])
    rig.metric("monitor_msgs_after_join", shown)
    if m.seen(lambda l: l.startswith("MONITOR MSG ") and l.endswith("before the monitor tuned in"), mm):
        raise Fail("CHARLIE: reported a message sent before MONITOR ON")
    # The last message rides after the join: it must be shown.
    if not m.seen(lambda l: l.startswith("MONITOR MSG ") and l.endswith(texts[-1][4]), mm):
        raise Fail("CHARLIE: the message sent after it joined was not reported")
    te, le = m.wait_line(lambda l: l.startswith("MONITOR END "), 120, start=mm, what="MONITOR END")
    rig.metric("monitor_end_s", f"{te - t0:.1f}")
    rig.metric("monitor_idents", len(m.seen(lambda l: l.startswith("MONITOR IDENT "), mm)))
    rig.metric("monitor_frames", len(m.seen(lambda l: l.startswith("MONITOR FRAME "), mm)))
    for bad in ("MONITOR LOST", "PTT ON", "CONNECTED", "PENDING", "INCOMING"):
        seen = m.seen(lambda l, p=bad: l.startswith(p))
        if seen:
            raise Fail(f"CHARLIE: '{seen[0][1]}' from a monitor")
    if len(m.data):
        raise Fail(f"CHARLIE: {len(m.data)} B on the data port (never another station's bytes)")
    keyed = count_tx(rig, "charlie")
    rig.metric("monitor_tx", keyed)
    if keyed:
        raise Fail(f"CHARLIE keyed its transmitter {keyed} time(s) while monitoring")


def sc_console(rig):
    """BRAVO is an operator at `ultra_tnc --console` (no host program): ALPHA's host calls it, a
    message each way, the operator types /disconnect, then /quit ends ultra_tnc cleanly. Nothing a
    host program needs but a person does not (OK, IAMALIVE, BUFFER, PTT) reaches the console."""
    a, b = rig.alpha, rig.bravo
    b.wait_line(lambda l: l.startswith("ultra_tnc console - callsign BRAVO"), 10, "the console banner")
    _, r = a.command("MYCALL ALPHA")
    if r != "OK":
        raise Fail(f"ALPHA: MYCALL -> {r}")
    m = a.mark()
    t_start = a.now()
    _, r = a.command("CONNECT ALPHA BRAVO")
    if r != "OK":
        raise Fail(f"ALPHA: CONNECT -> {r}")
    a.wait_line(lambda l: l.startswith("CONNECTED"), 120, start=m, what="CONNECTED at ALPHA")
    rig.metric("connect_s", f"{a.now() - t_start:.1f}")
    b.wait_line(lambda l: l.startswith("*** Connected to ALPHA"), 30, "the connected line")

    t_start = a.now()
    a.send("SENDMSG Hello console")
    b.wait_line(lambda l: l == "<ALPHA> Hello console", 120, "the message")
    rig.metric("to_console_s", f"{a.now() - t_start:.1f}")

    m = a.mark()
    t_start = a.now()
    b.type("Hello from the console")
    a.wait_line(lambda l: l == "MSG RECEIVED BRAVO Hello from the console", 120, start=m,
                what="the console's message at ALPHA")
    rig.metric("from_console_s", f"{a.now() - t_start:.1f}")
    b.wait_line(lambda l: l == "  [delivered]", 60, "[delivered]")

    m = a.mark()
    b.type("/disconnect")
    a.wait_line(lambda l: l.startswith("DISCONNECTED"), 60, start=m, what="DISCONNECTED at ALPHA")
    b.wait_line(lambda l: l == "*** Disconnected", 30, "the disconnected line")

    b.type("/quit")
    try:
        code = b.proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        raise Fail("BRAVO: /quit did not end ultra_tnc")
    if code != 0:
        raise Fail(f"BRAVO: ultra_tnc exited {code} after /quit")
    rig.procs.remove(b.proc)
    chatter = [l for l in b.lines() if l.strip() in ("OK", "IAMALIVE", "PTT ON", "PTT OFF")
               or l.startswith(("BUFFER", "SN "))]
    if chatter:
        raise Fail(f"BRAVO: protocol chatter on the console: {chatter[:3]}")


def sc_listen_ask(rig):
    """LISTEN ASK: the host is offered each call (INCOMING), ACCEPT connects it through the
    automatic answer path (a session that carries data), REJECT refuses the next one by NAK, and
    the refused caller's host gets a clear end while BRAVO never reports a session."""
    a, b = rig.alpha, rig.bravo
    setup(rig, bravo_listen=False)
    _, r = b.command("LISTEN ASK")
    if r != "OK":
        raise Fail(f"BRAVO: LISTEN ASK -> {r}")
    _, r = b.command("ACCEPT")
    if r != "WRONG":
        raise Fail(f"BRAVO: ACCEPT with no call offered -> {r} (want WRONG)")

    # Accept: a host answering about a second after the offer, as an operator or a program would.
    ma, mb = a.mark(), b.mark()
    t0 = a.now()
    _, r = a.command("CONNECT ALPHA BRAVO")
    if r != "OK":
        raise Fail(f"ALPHA: CONNECT -> {r}")
    ti, li = b.wait_line(lambda l: l.startswith("INCOMING"), 120, start=mb, what="INCOMING")
    if li != "INCOMING ALPHA":
        raise Fail(f"BRAVO: offer line '{li}' (want 'INCOMING ALPHA')")
    if b.seen(lambda l: l.startswith("CONNECTED"), mb):
        raise Fail("BRAVO connected before its host answered the offer")
    rig.metric("listen_ask_offer_s", f"{ti - t0:.1f}")
    _, r = b.command("ACCEPT")
    if r != "OK":
        raise Fail(f"BRAVO: ACCEPT -> {r}")
    ta, la = a.wait_line(lambda l: l.startswith("CONNECTED") or l == "DISCONNECTED", 120,
                         start=ma, what="CONNECTED after ACCEPT")
    if la == "DISCONNECTED":
        raise Fail("ALPHA: DISCONNECTED instead of CONNECTED after BRAVO's ACCEPT")
    b.wait_line(lambda l: l.startswith("CONNECTED"), 30, start=mb, what="BRAVO CONNECTED")
    rig.metric("listen_ask_accept_connect_s", f"{ta - t0:.1f}")
    deliver(rig, a, b, msg_bytes(60, 951), "listen_ask_a2b_60B", rig.args.msg_timeout)
    deliver(rig, b, a, msg_bytes(40, 952), "listen_ask_b2a_40B", rig.args.msg_timeout)
    disconnect(rig, a)

    # Reject: the next call is offered again (the TNC is back in LISTEN ASK) and refused.
    check_quiet_after(rig, 5)
    ma, mb = a.mark(), b.mark()
    t1 = a.now()
    _, r = a.command("CONNECT ALPHA BRAVO")
    if r != "OK":
        raise Fail(f"ALPHA: second CONNECT -> {r}")
    b.wait_line(lambda l: l == "INCOMING ALPHA", 120, start=mb, what="second INCOMING")
    _, r = b.command("REJECT")
    if r != "OK":
        raise Fail(f"BRAVO: REJECT -> {r}")
    td, ld = a.wait_line(lambda l: l == "DISCONNECTED" or l.startswith("CONNECTED"), 120,
                         start=ma, what="end of the refused call")
    if ld.startswith("CONNECTED"):
        raise Fail("ALPHA connected to a station whose host rejected the call")
    rig.metric("listen_ask_reject_end_s", f"{td - t1:.1f}")
    check_quiet_after(rig, 5)
    if b.seen(lambda l: l.startswith(("PENDING", "CONNECTED")), mb):
        raise Fail("BRAVO reported a session for the call its host rejected")


def sc_monitor_file(rig):
    """A third TNC, CHARLIE, with MONITOR ON and MONITOR SAVE <dir> while ALPHA sends BRAVO a text
    file (SENDFILE: deflated on the air): BRAVO receives it byte for byte, CHARLIE reports the
    transfer `complete crc=ok` and writes the same bytes under a name of its own making (MONITOR
    SAVED <path>: the stamp, the two stations, the name made safe) - never on its data port, never
    keyed (INV-MONITOR-INTERCEPT-001)."""
    a, b, m = rig.alpha, rig.bravo, rig.charlie
    save_dir = os.path.abspath(os.path.join(rig.out, "intercepted files"))
    for line in ("MYCALL CHARLIE", "MONITOR ON", f"MONITOR SAVE {save_dir}"):
        _, r = m.command(line)
        if r != "OK":
            raise Fail(f"CHARLIE: '{line}' -> {r}")
    mm = m.mark()
    t0 = m.now()
    setup(rig)
    connect(rig)
    paragraphs = [
        "The band opened late in the afternoon and the signals from the south came up out of the "
        "noise one by one.",
        "A station that had been calling for an hour finally got an answer, and the two operators "
        "traded reports, names and the weather before the fade took them again.",
        "Later the path shortened and both moved to a narrower filter to keep the adjacent traffic "
        "out of the passband.",
    ]
    rng = random.Random(4242)
    text = ""
    while len(text) < 6000:
        text += f"{len(text):05d} " + rng.choice(paragraphs) + "\n"
    payload = text.encode("ascii")
    name = "field notes.txt"
    src_path = os.path.join(rig.out, name)
    with open(src_path, "wb") as f:
        f.write(payload)
    ma, mb = a.mark(), b.mark()
    a.send(f"SENDFILE {src_path}")
    _, q = a.wait_line(lambda l: l.startswith("FILE QUEUED") or l == "WRONG", 10, start=ma,
                       what="FILE QUEUED")
    if q != f"FILE QUEUED {len(payload)} {name}":
        raise Fail(f"SENDFILE -> '{q}'")
    tr, line = b.wait_line(lambda l: l.startswith("FILE RECEIVED"), rig.args.bulk_timeout,
                           start=mb, what="FILE RECEIVED")
    parts = line.split(" ", 3)
    with open(parts[3], "rb") as f:
        if f.read() != payload:
            raise Fail("BRAVO: received file differs from the sent one")
    rig.metric("file_received_s", f"{tr - t0:.1f}")
    a.wait_line(lambda l: l == f"FILE SENT {name}", 60, start=ma, what="FILE SENT")
    disconnect(rig, a)

    tf, lf = m.wait_line(lambda l: l.startswith("MONITOR FILE ") and l.endswith(" " + name)
                         and " complete " in l, 60, start=mm, what="MONITOR FILE complete")
    rig.metric("monitor_file_s", f"{tf - t0:.1f}")
    rig.log(f"monitor: {lf}")
    if " complete crc=ok size=" + str(len(payload)) + " " not in lf:
        raise Fail(f"CHARLIE: '{lf}' (want complete crc=ok size={len(payload)})")
    progress = m.seen(lambda l: l.startswith("MONITOR FILE ") and " receiving " in l, mm)
    rig.metric("monitor_file_progress_lines", len(progress))
    _, ls = m.wait_line(lambda l: l.startswith("MONITOR SAVED ") or l.startswith("MONITOR SAVEFAIL "),
                        30, start=mm, what="MONITOR SAVED")
    if not ls.startswith("MONITOR SAVED "):
        raise Fail(f"CHARLIE: '{ls}'")
    saved = ls.split(" ", 5)[5]
    # The sender's name made safe: its inner space kept (INV-OFFAIR-001).
    if os.path.dirname(saved) != save_dir or not os.path.basename(saved).endswith("_field notes.txt"):
        raise Fail(f"CHARLIE saved it as '{saved}' (want {save_dir}/<stamp>_<from>-<to>_field notes.txt)")
    with open(saved, "rb") as f:
        got = f.read()
    rig.metric("monitor_file_exact", int(got == payload))
    if got != payload:
        raise Fail(f"CHARLIE's intercepted file differs from the sent one ({len(got)} of {len(payload)} B)")
    for bad in ("MONITOR LOST", "PTT ON", "CONNECTED", "PENDING", "INCOMING"):
        seen = m.seen(lambda l, p=bad: l.startswith(p))
        if seen:
            raise Fail(f"CHARLIE: '{seen[0][1]}' from a monitor")
    if m.seen(lambda l: " crc=fail " in l or l.startswith("MONITOR SAVEFAIL"), mm):
        raise Fail("CHARLIE reported a CRC failure or a failed save")
    if len(m.data):
        raise Fail(f"CHARLIE: {len(m.data)} B on the data port (never another station's bytes)")
    keyed = count_tx(rig, "charlie")
    if keyed:
        raise Fail(f"CHARLIE keyed its transmitter {keyed} time(s) while monitoring")
    _, r = m.command("MONITOR SAVE OFF")
    if r != "OK":
        raise Fail(f"CHARLIE: MONITOR SAVE OFF -> {r}")


# Scenarios the hardware rig cannot run: they read a TNC's own log file or start a station.
ATTACH_UNSUPPORTED = {"bw_switch", "not_listening", "console", "monitor", "monitor_late",
                      "monitor_file"}

SCENARIOS = {
    "commands": sc_commands,
    "short": sc_short,
    "pingpong": sc_pingpong,
    "idle_turns": sc_idle_turns,
    "both": sc_both,
    "chunked": sc_chunked,
    "bulk_then_short": sc_bulk_then_short,
    "reconnect": sc_reconnect,
    "bw_switch": sc_bw_switch,
    "abort": sc_abort,
    "noanswer": sc_noanswer,
    "not_listening": sc_not_listening,
    "listen_ask": sc_listen_ask,
    "simultaneous": sc_simultaneous,
    "marathon": sc_marathon,
    "cancel": sc_cancel,
    "extensions": sc_extensions,
    "console": sc_console,
    "monitor": sc_monitor,
    "monitor_late": sc_monitor_late,
    "monitor_file": sc_monitor_file,
}


# The whole-scenario watchdog interrupts the main thread: SIGALRM where it exists; Windows has no
# SIGALRM (os.kill with it would end the process), so there it raises KeyboardInterrupt in the
# main thread, which run_one reports as the same timeout.
WATCHDOG_FIRED = threading.Event()


def fire_watchdog():
    WATCHDOG_FIRED.set()
    if hasattr(signal, "SIGALRM"):
        os.kill(os.getpid(), signal.SIGALRM)
    else:
        import _thread
        _thread.interrupt_main()


def run_one(args, name):
    outdir = os.path.join(args.out, name)
    if os.path.isdir(outdir):
        shutil.rmtree(outdir)
    rig = Rig(args, outdir, console=("bravo",) if name == "console" else (),
              monitor=name in ("monitor", "monitor_late", "monitor_file"))
    result, reason = "PASS", ""
    t0 = time.monotonic()
    timeout = args.timeout if args.timeout is not None else (4000 if name == "marathon" else 1500)
    WATCHDOG_FIRED.clear()
    watchdog = threading.Timer(timeout, fire_watchdog)
    try:
        rig.start()
        watchdog.start()
        SCENARIOS[name](rig)
    except Fail as e:
        result, reason = "FAIL", str(e)
    except TimeoutError as e:
        result, reason = "FAIL", f"scenario timeout: {e}"
    except KeyboardInterrupt:
        if not WATCHDOG_FIRED.is_set():
            raise
        result, reason = "FAIL", "scenario timeout: whole-scenario watchdog"
    except Exception as e:  # noqa: BLE001 - report anything as a failure with its text
        result, reason = "FAIL", f"{type(e).__name__}: {e}"
    finally:
        watchdog.cancel()
        dead = [p.args[0] for p in rig.procs if p.poll() is not None]
        if dead and result == "PASS":
            result, reason = "FAIL", f"process exited: {dead}"
        rig.stop()
    elapsed = time.monotonic() - t0
    metrics = " ".join(f"{k}={v}" for k, v in rig.metrics)
    line = (f"RESULT={result} scenario={name} channel={args.channel} snr={args.snr_db} "
            f"seed={args.seed} elapsed={elapsed:.0f}s {metrics}"
            + (f" reason=\"{reason}\"" if reason else ""))
    with open(os.path.join(outdir, "summary.txt"), "w") as f:
        f.write(line + "\n")
    print(line, flush=True)
    return result == "PASS"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scenario", default="all", help=f"one of {', '.join(SCENARIOS)} or all")
    p.add_argument("--channel", default="awgn")
    p.add_argument("--snr-db", type=float, default=10)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--cfo-hz", type=float, default=7.3)
    p.add_argument("--tx-model", choices=("hardware", "sim"), default="hardware")
    p.add_argument("--msg-timeout", type=float, default=240, help="per short message (s)")
    p.add_argument("--bulk-timeout", type=float, default=600, help="per bulk body (s)")
    p.add_argument("--timeout", type=float, default=None,
                   help="whole scenario (s); default 1500, 4000 for marathon (five sessions at "
                        "ITU Good 10 dB take ~2400 s; the per-step timeouts catch a stall)")
    p.add_argument("--vox", default=None, metavar="ATTACK_MS:HANG_MS",
                   help="VOX-keyed radios: the first ATTACK_MS of a transmission never reaches the "
                        "air, the transmitter holds HANG_MS after the last audio (default: PTT)")
    p.add_argument("--vox-unannounced", action="store_true",
                   help="with --vox: the stations are not told their VOX delay (the pre-fix A/B arm)")
    p.add_argument("--out", required=True)
    p.add_argument("--verbose", action="store_true")
    p.add_argument("--rig-alpha", default=None, metavar="HOST:PORT",
                   help="hardware rig: attach to a running ALPHA TNC (command port) instead of "
                        "starting OTASim and two TNCs; needs --rig-bravo")
    p.add_argument("--rig-bravo", default=None, metavar="HOST:PORT")
    p.add_argument("--ionos-port", default=None,
                   help="hardware rig: the IONOS's serial port; each scenario sets its preset "
                        "(--channel), S:N (--snr-db) and frequency offset (--cfo-hz)")
    p.add_argument("--bin-dir", default=None,
                   help="directory holding ultra_tnc and ota_simulator (default: <repo>/build; "
                        "build/Release on Windows)")
    args = p.parse_args()
    if args.bin_dir:
        globals()["BUILD"] = os.path.abspath(args.bin_dir)

    def on_alarm(signum, frame):
        raise TimeoutError("whole-scenario watchdog")
    if hasattr(signal, "SIGALRM"):
        signal.signal(signal.SIGALRM, on_alarm)

    if bool(args.rig_alpha) != bool(args.rig_bravo):
        sys.exit("--rig-alpha and --rig-bravo go together")
    names = list(SCENARIOS) if args.scenario == "all" else args.scenario.split(",")
    for n in names:
        if n not in SCENARIOS:
            sys.exit(f"unknown scenario {n}")
    if args.rig_alpha:
        skipped = [n for n in names if n in ATTACH_UNSUPPORTED]
        if skipped:
            print(f"# hardware rig: skipping {', '.join(skipped)} (they need the TNCs' own logs "
                  "or a third station)", flush=True)
        names = [n for n in names if n not in ATTACH_UNSUPPORTED]
    os.makedirs(args.out, exist_ok=True)
    ok = True
    for n in names:
        ok = run_one(args, n) and ok
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
