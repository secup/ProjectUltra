"""Host compatibility checks for isolated TNC fixtures on the loopback interface."""

import argparse
import re
import socket
import time
from contextlib import contextmanager
from dataclasses import dataclass, field

# Host I/O deadlines bound the test. They never enter the station's sample clock.
HOST_SECONDS = 5
AIR_SECONDS = 900  # of real time, for a slow computer's debug build
COMMAND_LIMIT = 4096
VERSION = re.compile(rb"VERSION [!-~][ -~]*")
TELEMETRY = re.compile(rb"IAMALIVE|(?:PTT|BUSY) (?:ON|OFF)|SN -?[0-9]+\.[0-9]|BITRATE \(0\) [0-9]+ BPS")
BACKLOG = re.compile(rb"BUFFER ([0-9]+)")
# Every possible octet, crossing the host's 4096-byte batching boundary.
BODY = bytes(range(256)) * 16 + b"\r"


def remaining(deadline):
    left = deadline - time.monotonic()
    if left <= 0:
        raise TimeoutError("TNC transcript stalled")
    return left


def receive(channel, size, deadline):
    channel.settimeout(remaining(deadline))
    block = channel.recv(size)
    if not block:
        raise EOFError("TNC closed a port before the expected reply")
    return block


@dataclass
class Host:
    control: socket.socket
    data: socket.socket = field(init=False)
    pending: bytearray = field(default_factory=bytearray)

    def send(self, *parts):
        self.control.settimeout(HOST_SECONDS)
        for part in parts:
            self.control.sendall(part)

    def line(self, deadline):
        while b"\r" not in self.pending:
            if len(self.pending) > COMMAND_LIMIT:
                raise AssertionError("No CR in the expected short reply")
            self.pending.extend(receive(self.control, COMMAND_LIMIT, deadline))
        line, _, tail = self.pending.partition(b"\r")
        self.pending = tail
        if not line or len(line) > COMMAND_LIMIT or b"\n" in line:
            raise AssertionError(f"Invalid command reply {line[:80]!r}")
        return bytes(line)

    def expect(self, expected, seconds=HOST_SECONDS):
        deadline = time.monotonic() + seconds
        while True:
            line = self.line(deadline)
            if isinstance(expected, bytes):
                matched = line == expected
            else:
                matched = expected.fullmatch(line)
            if matched:
                return line
            if not TELEMETRY.fullmatch(line):
                raise AssertionError(f"Expected {expected!r}, got {line!r}")

    def command(self, request, expected=b"OK"):
        self.send(request + b"\r")
        return self.expect(expected)

    def payload(self, expected):
        deadline = time.monotonic() + AIR_SECONDS
        got = bytearray()
        while len(got) < len(expected):
            got.extend(receive(self.data, len(expected) - len(got), deadline))
        if got != expected:
            raise AssertionError("Data port changed or reordered the host bytes")

    def check_command_tail(self):
        # The last VERSION can share a read with a duplicate terminal event.
        # Finish any line already started, but never wait for a new one.
        deadline = time.monotonic() + HOST_SECONDS
        while True:
            if not self.pending:
                self.control.settimeout(0.0)
                try:
                    block = self.control.recv(COMMAND_LIMIT)
                except BlockingIOError:
                    return
                if not block:
                    raise EOFError("TNC closed the host's command port")
                self.pending.extend(block)
            remaining(deadline)
            line = self.line(deadline)
            if not TELEMETRY.fullmatch(line):
                raise AssertionError(f"Unexpected trailing command reply {line!r}")

    def check_tail(self):
        self.check_command_tail()
        # On the data port even one queued octet is extra.
        self.data.settimeout(0.0)
        try:
            extra = self.data.recv(1)
        except BlockingIOError:
            return
        if extra:
            raise AssertionError("Unexpected trailing data")
        raise EOFError("A disconnect closed the host's data port")

    def drained(self, size):
        # The first byte on a fresh connection must be counted as one host byte.
        # Later nonzero reports may be coalesced. Wait through nonzero keepalives.
        deadline = time.monotonic() + AIR_SECONDS
        counted = False
        while True:
            line = self.expect(BACKLOG, remaining(deadline))
            level = int(line.split()[1])
            if level > size:
                raise AssertionError("BUFFER exceeds bytes written by this host")
            if level == 0:
                if size == 1 and not counted:
                    raise AssertionError("Missing BUFFER 1 for a single host byte")
                return
            counted = True


@contextmanager
def station(port):
    if not 1 <= port < 65535:
        raise ValueError("Expected a command port and its adjacent data port")
    with socket.create_connection(("127.0.0.1", port), HOST_SECONDS) as control:
        # Accepting a command owner clears the previous owner's data socket.
        # Let that finish before presenting this owner's data socket.
        host = Host(control)
        host.command(b"VERSION", VERSION)
        with socket.create_connection(("127.0.0.1", port + 1), HOST_SECONDS) as data:
            host.data = data
            yield host


def framing(host):
    # Split a verb, ignore LF, coalesce requests and check both sides of the limit.
    host.send(b"  ve", b"r\nsion  \r\nBUFFER\r")
    host.expect(VERSION)
    host.expect(b"BUFFER 0")
    host.send(b"VERSION".rjust(COMMAND_LIMIT) + b"\r")
    host.expect(VERSION)
    host.send(b" " * (COMMAND_LIMIT + 1), b"VERSION\rBUFFER\r")
    host.expect(b"WRONG")
    host.expect(b"BUFFER 0")


def idle(host):
    framing(host)
    for request in (b"UNKNOWN", b"VERSION extra", b"MYCALL", b"MYCALL BAD!",
                    b"BW1000", b"LISTEN maybe", b"ACCEPT", b"REJECT", b"ABORT",
                    b"DISCONNECT", b"SENDMSG hello", b"SENDFILE", b"COMPRESSION other",
                    b"RETRIES -1", b"CALLINT off"):
        host.command(request, b"WRONG")
    for request in (b"MYCALL ALPHA-10", b"BW500", b"BW2750", b"BW2300", b"LISTEN OFF",
                    b"CHAT OFF", b"CWID ON", b"PUBLIC OFF", b"P2P SESSION", b"WINLINK",
                    b"IGNOREKISSDCD", b"RETRIES 3", b"CALLINT 10", b"COMPRESSION",
                    b"COMPRESSION ON", b"COMPRESSION TEXT", b"COMPRESSION FILES",
                    b"COMPRESSION OFF"):
        host.command(request)
    # Leave a different final reply to expose an extra OK from a preceding command.
    host.command(b"VERSION", VERSION)
    host.check_tail()


def connect(caller, callee, bandwidth, ask):
    width = str(bandwidth).encode("ascii")
    for host, name in ((caller, b"ALPHA"), (callee, b"BRAVO")):
        host.command(b"MYCALL " + name)
        host.command(b"BW" + width)
    callee.command(b"LISTEN ASK" if ask else b"LISTEN ON")
    dial(caller, callee, bandwidth, ask)


def dial(caller, callee, bandwidth, ask):
    caller.command(b"CONNECT ALPHA BRAVO")
    if ask:
        callee.expect(b"INCOMING ALPHA", AIR_SECONDS)
        callee.command(b"ACCEPT")
    callee.expect(b"PENDING", AIR_SECONDS)
    connected = f"CONNECTED ALPHA BRAVO {bandwidth}".encode("ascii")
    callee.expect(connected, AIR_SECONDS)
    caller.expect(connected, AIR_SECONDS)


def cancel(host):
    # No simulated peer answers. Both commands end setup, each exactly once.
    host.command(b"MYCALL ALPHA")
    for ending in (b"DISCONNECT", b"ABORT"):
        host.command(b"CONNECT ALPHA BRAVO")
        host.command(ending)
        host.expect(b"DISCONNECTED")
        host.command(b"VERSION", VERSION)
    host.check_tail()


def abort_queued(caller, callee, bandwidth, ask):
    # The fixture withholds data acknowledgements after setup. ABORT ends only
    # the local side. Its BUFFER 0 must not be mistaken for a delivery receipt.
    connect(caller, callee, bandwidth, ask)
    caller.data.settimeout(HOST_SECONDS)
    caller.data.sendall(b"\x00")
    caller.expect(b"BUFFER 1")
    caller.command(b"ABORT")
    caller.expect(b"BUFFER 0")
    caller.expect(b"DISCONNECTED")
    caller.command(b"BUFFER", b"BUFFER 0")
    caller.command(b"VERSION", VERSION)
    caller.check_tail()


def transfer(sender, receiver, payload):
    sender.data.settimeout(HOST_SECONDS)
    # TCP writes are not messages. Even a CR and a NUL are data on this port.
    sender.data.sendall(payload[:1])
    if len(payload) > 1:
        sender.data.sendall(payload[1:])
    receiver.payload(payload)
    sender.drained(len(payload))


def exchange(caller, callee, bandwidth, ask):
    connect(caller, callee, bandwidth, ask)
    transfer(caller, callee, b"\x00")
    transfer(callee, caller, BODY)
    transfer(caller, callee, b"\r\n\xff")
    transfer(callee, caller, b"OK\r")
    disconnect(caller, callee)


def listen_after_abort(caller, callee, bandwidth, ask):
    connect(caller, callee, bandwidth, ask)
    callee.command(b"ABORT")
    callee.expect(b"DISCONNECTED")
    # ABORT is local. The caller can take a link-loss timeout to become idle.
    caller.expect(b"DISCONNECTED", AIR_SECONDS)
    # Both hosts must still own their ports. Fence off replies from the old
    # call before redialling, without reconfiguring either host or listening again.
    for host in (caller, callee):
        host.command(b"VERSION", VERSION)
    dial(caller, callee, bandwidth, ask)
    disconnect(caller, callee)


def disconnect(caller, callee):
    caller.command(b"DISCONNECT")
    caller.expect(b"DISCONNECTED", AIR_SECONDS)
    callee.expect(b"DISCONNECTED", AIR_SECONDS)
    for host in (caller, callee):
        host.command(b"BUFFER", b"BUFFER 0")
        host.command(b"VERSION", VERSION)
        host.check_tail()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", type=int, help="fresh simulated station's command port")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--peer", type=int, help="second simulated station's command port")
    mode.add_argument("--cancel", action="store_true", help="cancel two unanswered calls")
    parser.add_argument("--bandwidth", type=int, choices=(500, 2300, 2750), default=2300)
    parser.add_argument("--ask", action="store_true", help="exercise manual answering")
    scenario = parser.add_mutually_exclusive_group()
    scenario.add_argument("--abort-queued", action="store_true",
                          help="abort a call with a simulated peer withholding data ACKs")
    scenario.add_argument("--listen-after-abort", action="store_true",
                          help="abort at the listener, then call it again without another LISTEN")
    args = parser.parse_args()
    if args.peer is None and (args.ask or args.abort_queued or args.listen_after_abort):
        parser.error("--ask, --abort-queued and --listen-after-abort require --peer")
    if any(not 1 <= p < 65535 for p in (args.port, args.peer) if p is not None):
        parser.error("each command port must leave room for the adjacent data port")
    if args.peer is not None and abs(args.port - args.peer) < 2:
        parser.error("the stations' command and data ports must be distinct")
    with station(args.port) as caller:
        if args.cancel:
            cancel(caller)
        elif args.peer is None:
            idle(caller)
        else:
            with station(args.peer) as callee:
                if args.abort_queued:
                    abort_queued(caller, callee, args.bandwidth, args.ask)
                elif args.listen_after_abort:
                    listen_after_abort(caller, callee, args.bandwidth, args.ask)
                else:
                    exchange(caller, callee, args.bandwidth, args.ask)


if __name__ == "__main__":
    main()
