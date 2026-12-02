#!/usr/bin/env python3
"""tnc_chat.py - chat with another station through a running ultra_tnc.

Connects to the TNC's command port, sets your callsign, turns LISTEN ON (so the TNC answers
calls), prints what the TNC reports - calls, received messages, delivery receipts - one per
line, and sends each line you type as a message to the connected station.

  python3 tools/tnc_chat.py --call N0CALL                  # wait for someone to call you
  python3 tools/tnc_chat.py --call N0CALL --connect W1AW   # call a station

While connected, type a message and press Enter. Commands start with '/':
  /connect CALL   call a station          /disconnect   end the session
  /raw LINE       send LINE to the TNC as-is (any TNC command)       /quit

The TNC's command lines end with a carriage return and it ignores line feeds, so a plain
terminal (nc, telnet) shows its replies on top of each other and its commands never run; this
client handles both. Python 3 standard library only.
"""
import argparse
import socket
import sys
import threading

QUIET = ("IAMALIVE", "BUFFER 0")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--call", required=True, help="your callsign (MYCALL)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8300, help="the TNC's command port (default 8300)")
    p.add_argument("--connect", metavar="CALL", help="call this station once connected to the TNC")
    p.add_argument("--no-listen", action="store_true", help="do not answer incoming calls")
    p.add_argument("--verbose", action="store_true", help="also show keepalives and buffer reports")
    a = p.parse_args()

    try:
        sock = socket.create_connection((a.host, a.port), timeout=10)
    except OSError as e:
        sys.exit(f"cannot reach the TNC at {a.host}:{a.port}: {e} (is ultra_tnc running?)")
    sock.settimeout(None)
    me = a.call.upper()

    def send(line):
        sock.sendall(line.encode() + b"\r")

    def reader():
        buf = b""
        while True:
            try:
                chunk = sock.recv(4096)
            except OSError:
                chunk = b""
            if not chunk:
                print("\n[the TNC closed the connection]", flush=True)
                return
            buf += chunk
            while b"\r" in buf:
                raw, buf = buf.split(b"\r", 1)
                line = raw.decode(errors="replace").strip()
                if not line or (line in QUIET and not a.verbose):
                    continue
                if line.startswith("MSG RECEIVED "):
                    parts = line.split(" ", 3)
                    who = parts[2] if len(parts) > 2 else "?"
                    text = parts[3] if len(parts) > 3 else ""
                    print(f"\n<{who}> {text}", flush=True)
                elif line.startswith(("CONNECTED", "DISCONNECTED", "MSG ", "FILE ", "PENDING", "CANCELPENDING")):
                    print(f"\n[{line}]", flush=True)
                elif a.verbose or line not in ("OK",):
                    print(f"  {line}", flush=True)

    threading.Thread(target=reader, daemon=True).start()
    send(f"MYCALL {me}")
    if not a.no_listen:
        send("LISTEN ON")
    print(f"Connected to the TNC as {me}" + ("" if a.no_listen else ", listening for calls") +
          ". Type a message and press Enter; /quit to leave.", flush=True)
    if a.connect:
        send(f"CONNECT {me} {a.connect.upper()}")

    try:
        for line in sys.stdin:
            line = line.rstrip("\r\n")
            if not line:
                continue
            if line == "/quit":
                break
            if line.startswith("/connect "):
                send(f"CONNECT {me} {line.split(None, 1)[1].upper()}")
            elif line == "/disconnect":
                send("DISCONNECT")
            elif line.startswith("/raw "):
                send(line[5:])
            else:
                send(f"SENDMSG {line}")
    except KeyboardInterrupt:
        pass
    sock.close()


if __name__ == "__main__":
    main()
