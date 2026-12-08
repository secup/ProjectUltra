#!/usr/bin/env python3
"""gui_tnc_scenario.py - a GUI station messaging a TNC station, over `ota_simulator serve`.

The mixed pair an operator meets on the air: ALPHA runs `ultra_gui -sim` (scripted: it calls BRAVO
and sends chat messages), BRAVO runs `ultra_tnc --sim-audio` with a host on its command port that
only says MYCALL and LISTEN ON - a friend leaving a TNC listening. Checks, from each side:
  1. BRAVO's host gets every message once, exactly, as `MSG RECEIVED ALPHA <text>`, and none of
     them on the data port;
  2. BRAVO's host answers with `SENDMSG`, sees `MSG DELIVERED`, and ALPHA's GUI shows the reply.
With --console, BRAVO is an operator at `ultra_tnc --console` instead (no host program): the
messages must print as `<ALPHA> <text>`, and the reply is typed at the console.

  tools/gui_tnc_scenario.py --channel awgn --snr-db 10 --out /tmp/gui_tnc
  tools/gui_tnc_scenario.py --console --channel awgn --snr-db 10 --out /tmp/gui_tnc_console
  tools/gui_tnc_scenario.py --channel good --snr-db -8 --messages 2 --timeout 1500 --out /tmp/x

Writes <out>/{summary.txt,events.log,alpha.log,bravo.log,serve.log}; RESULT=PASS|FAIL.
"""
import argparse
import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_spec = importlib.util.spec_from_file_location("tnc_scenario", os.path.join(ROOT, "tools", "tnc_scenario.py"))
tnc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tnc)  # Host, ConsoleStation, Fail, free_port_pair


class _Pass(Exception):
    pass


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--channel", default="awgn")
    p.add_argument("--snr-db", type=float, default=10.0)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--cfo-hz", type=float, default=7.3)
    p.add_argument("--messages", type=int, default=3)
    p.add_argument("--text", default="Hello from the GUI")
    p.add_argument("--reply", default="Hello back from the TNC")
    p.add_argument("--timeout", type=float, default=600.0, help="seconds for the whole exchange")
    p.add_argument("--record", action="store_true", help="record the GUI's TX/RX audio (<out>/alpha_*.f32)")
    p.add_argument("--console", action="store_true",
                   help="BRAVO is an operator at ultra_tnc --console (no host program)")
    p.add_argument("--build-dir", default=os.path.join(ROOT, "build"))
    p.add_argument("--out", required=True)
    a = p.parse_args()

    build = a.build_dir
    os.makedirs(a.out, exist_ok=True)
    events = open(os.path.join(a.out, "events.log"), "w")
    t0 = time.monotonic()

    def log(msg):
        events.write(msg + "\n")
        events.flush()
        print(msg, flush=True)

    procs = []
    gui_home = tempfile.mkdtemp(prefix="gui_tnc_home_")  # hermetic GUI settings (no operator ini)
    result, reason = "FAIL", ""
    try:
        tokens = os.path.join(a.out, "tokens.txt")
        with open(tokens, "w") as f:
            f.write("alpha_tok:ALPHA:alpha\nbravo_tok:BRAVO:bravo\n")
        env = dict(os.environ)
        env["ULTRA_SIM_PAPR_PENALTY"] = "1"  # peak-limited transmitters, the gates' default
        serve_log_path = os.path.join(a.out, "serve.log")
        procs.append(subprocess.Popen(
            [os.path.join(build, "ota_simulator"), "serve", "--bind", "127.0.0.1:0",
             "--udp-bind", "127.0.0.1:0", "--tokens", tokens,
             "--captures-root", os.path.join(a.out, "caps"),
             "--lobby-channel", a.channel, "--lobby-snr-db", str(a.snr_db),
             "--lobby-seed", str(a.seed),
             "--lobby-rx-cfo-hz", f"BRAVO:{a.cfo_hz:g},ALPHA:{-a.cfo_hz:g}",
             "--shutdown-deadline-sec", str(int(a.timeout) + 120)],
            stdout=open(serve_log_path, "w"), stderr=subprocess.STDOUT, env=env))
        grpc = None
        deadline = time.monotonic() + 20
        while grpc is None and time.monotonic() < deadline:
            time.sleep(0.25)
            for line in open(serve_log_path):
                if "OTASIM_SERVE_READY" in line:
                    grpc = next((t.split("=", 1)[1] for t in line.split() if t.startswith("grpc=")), None)
        if grpc is None:
            raise tnc.Fail("ota_simulator did not start")

        # BRAVO: the TNC, listening.
        port = tnc.free_port_pair()
        bravo_out = os.path.join(a.out, "bravo.stdout")
        procs.append(subprocess.Popen(
            [os.path.join(build, "ultra_tnc"), "--sim-audio", "--ota-host", grpc,
             "--token", "bravo_tok", "--station-id", "BRAVO", "--session-id", "lobby",
             "--callsign", "BRAVO", "--bind", "127.0.0.1", "--port", str(port),
             "--log-level", "debug", "--log-category", "all",
             "--log-file", os.path.join(a.out, "bravo.log"),
             "--receive-dir", os.path.join(a.out, "bravo_received"),
             "--callbook", os.path.join(a.out, "bravo_callbook.txt")]  # hermetic (INV-CALLBOOK-001)
            + (["--console"] if a.console else []),
            stdin=subprocess.PIPE if a.console else subprocess.DEVNULL,
            stdout=open(bravo_out, "w"), stderr=subprocess.STDOUT, env=env))
        deadline = time.monotonic() + 20
        ready = "ultra_tnc console" if a.console else "ultra_tnc listening"
        while True:
            text = open(bravo_out).read()
            if ready in text and "[otasim] Connected" in text:
                break
            if procs[-1].poll() is not None or time.monotonic() > deadline:
                raise tnc.Fail("BRAVO TNC did not come up")
            time.sleep(0.2)
        if a.console:
            host = None
            operator = tnc.ConsoleStation("BRAVO", procs[-1], bravo_out, log, t0)
        else:
            operator = None
            host = tnc.Host("BRAVO", port, log, t0)
            for cmd in ("MYCALL BRAVO", "LISTEN ON"):
                _, r = host.command(cmd)
                if r != "OK":
                    raise tnc.Fail(f"BRAVO: {cmd} -> {r}")

        # ALPHA: the GUI, calling BRAVO and sending the messages.
        alpha_log = os.path.join(a.out, "alpha.log")
        gui = subprocess.Popen(
            [os.path.join(build, "ultra_gui"), "-sim", "--ota-host", grpc, "--token", "alpha_tok",
             "--station-id", "ALPHA", "--session-id", "lobby", "--auto-connect", "BRAVO",
             "--connect-delay", "2", "--auto-send-message", a.text,
             "--auto-message-count", str(a.messages), "--auto-message-interval", "0",
             "--exit-after", str(int(a.timeout) + 60),
             "--log-level", "debug", "--log-category", "all", "--log-file", alpha_log]
            + (["-rec", os.path.join(a.out, "alpha")] if a.record else []),
            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, env=dict(env, HOME=gui_home))
        procs.append(gui)
        if shutil.which("caffeinate"):  # the GUI drains RX audio from its render loop
            procs.append(subprocess.Popen(["caffeinate", "-dimsu", "-w", str(gui.pid)]))

        # 1. Every message reaches BRAVO's host once, exactly, on the command port only.
        start = 0
        got = []
        end = time.monotonic() + a.timeout
        if operator:
            # The console operator: each message printed once, exactly; the reply typed.
            for k in range(1, a.messages + 1):
                want = f"<ALPHA> {a.text} #{k}"
                t, line = operator.wait_line(lambda l: l.startswith("<"), max(1.0, end - time.monotonic()),
                                             what=f"message {k}")
                got.append((t, line))
                if line != want:
                    raise tnc.Fail(f"message {k} printed as {line!r}, want {want!r}")
            operator.type(a.reply)
            operator.wait_line(lambda l: "[delivered]" in l, max(1.0, end - time.monotonic()),
                               what="[delivered] for the reply")
            deadline = min(end, time.monotonic() + 120)
            while time.monotonic() < deadline:
                if os.path.exists(alpha_log) and f"[RX BRAVO] {a.reply}" in open(alpha_log, errors="replace").read():
                    break
                time.sleep(1.0)
            else:
                raise tnc.Fail("the GUI never showed the console's reply")
            if any(l.startswith(("OK", "IAMALIVE", "BUFFER", "PTT")) for l in operator.lines()):
                raise tnc.Fail("protocol chatter printed on the console")
            raise _Pass()
        for k in range(1, a.messages + 1):
            want = f"MSG RECEIVED ALPHA {a.text} #{k}"
            t, line = host.wait_line(lambda l: l.startswith("MSG RECEIVED"), max(1.0, end - time.monotonic()),
                                     start=start, what=f"message {k}")
            start = next(i for i, (tt, ll) in enumerate(host.lines) if tt == t and ll == line) + 1
            got.append((t, line))
            if line != want:
                raise tnc.Fail(f"message {k} arrived as {line!r}, want {want!r}")
        if host.data:
            raise tnc.Fail(f"{len(host.data)} B also came out of BRAVO's data port")

        # 2. BRAVO's host answers; the GUI shows it.
        host.send(f"SENDMSG {a.reply}")
        host.wait_line(lambda l: l.startswith("MSG DELIVERED"), max(1.0, end - time.monotonic()),
                       start=start, what="MSG DELIVERED for the reply")
        deadline = min(end, time.monotonic() + 120)
        while time.monotonic() < deadline:
            if os.path.exists(alpha_log) and f"[RX BRAVO] {a.reply}" in open(alpha_log, errors="replace").read():
                break
            time.sleep(1.0)
        else:
            raise tnc.Fail("the GUI never showed the TNC's reply")
        raise _Pass()
    except _Pass:
        result = "PASS"
        reason = "; ".join(f"msg{k} at {t:.0f} s" for k, (t, _) in enumerate(got, 1))
    except tnc.Fail as e:
        reason = str(e)
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                proc.terminate()
        for proc in procs:
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
        shutil.rmtree(gui_home, ignore_errors=True)
    summary = (f"RESULT={result}\nREASON={reason}\nCHANNEL={a.channel}\nSNR_DB={a.snr_db}\n"
               f"SEED={a.seed}\nMESSAGES={a.messages}\nELAPSED_SEC={time.monotonic() - t0:.0f}\n")
    open(os.path.join(a.out, "summary.txt"), "w").write(summary)
    print(summary, end="")
    return 0 if result == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
