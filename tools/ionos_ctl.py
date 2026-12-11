#!/usr/bin/env python3
"""ionos_ctl - host-side control for the Teensy IONOS HF Channel Simulator (firmware Rev 2.06+).

The USB-serial command interface (firmware HFSim_BFD_2_06, ARSFI HFSimulator, MIT license):

  * USB CDC serial (the baud setting does not matter over USB; 9600 by default), ASCII, case
    insensitive, one command per line. Rev 2.06 ends a command on LF only: a command sent with a
    bare CR never completes. This tool sends CR LF (the firmware trims the CR).
  * Every command is answered by "OK" or "?" (syntax / range error). A command that sets the DSP
    state is then confirmed by a second line once the DSP applied it:
        ACK <MODE>:<value> GEN=<n> OK|ERROR
    GEN counts applied changes. Wait for the ACK before the next command.
  * Channel presets set the channel model AND the S:N in one command:
        WGN:<snr>   white Gaussian noise          (spread 0 Hz   / delay 0 ms)
        MPG:<snr>   CCIR multipath Good           (spread 0.1 Hz / delay 0.5 ms)
        MPM:<snr>   CCIR multipath Moderate       (spread 0.5 Hz / delay 1 ms)
        MPP:<snr>   CCIR multipath Poor           (spread 1 Hz   / delay 2 ms)
        MPD:<snr>   multipath Disturbed           (spread 2.5 Hz / delay 5 ms)
    <snr> is the in-band S:N in dB, an integer -40..+40, measured over the 3 kHz bandwidth.
  * Other settings: MULTIPATHS:<2|4>, FADE DEPTH, FADE FREQ, OFFSET:<-200..200 Hz> (a frequency
    offset: the link's CFO), FM DEVIATION, FM RATE, CH1 IN|CH2 IN:<0|1|2|5|10|20|50|100|200>,
    CH1 OUT|CH2 OUT:<0|0.01|0.02|0.05|0.1|0.2|0.5|1|2>, BANDWIDTH:<3000|6000>, TEST3K / TEST6K
    (a test tone), BUSY (busy-detector mode; SIM returns).
  * Queries: STATUS (one line: MODE, S:N_DB, REV, MULTIPATHS, FADE_*, OFFSET_HZ, gains,
    BANDWIDTH_HZ, GEN, input/output levels in mVpp, BUILD), LEVEL, HELP.
    Maintenance: CODECINIT, RESET.

One IONOS is a symmetric half-duplex channel: one preset sets both directions, which is the
station <-> IONOS <-> station rig. The MPG / MPM / MPP presets are the CCIR profiles OTASim models
(src/ota_channel_core/models.cpp), so a result on OTASim and one on the IONOS compare 1:1.

Requires pyserial (`pip install pyserial`). The Teensy enumerates as a USB CDC port (PJRC USB
vendor 0x16C0): macOS /dev/cu.usbmodem*, Linux /dev/ttyACM*, Windows COMn.

Examples:
  tools/ionos_ctl.py --list                          # candidate ports
  tools/ionos_ctl.py --status                        # the simulator's state, one line
  tools/ionos_ctl.py --preset good --snr 20          # MPG:20
  tools/ionos_ctl.py --preset awgn --snr 10 --offset-hz 7 --expect-rev 2.06
  tools/ionos_ctl.py --port COM5 --raw "MPP:15" --raw "BANDWIDTH:3000"

Import it to drive a sweep: open_port(), command(ser, "MPG:20"), status(ser).
"""

import argparse
import sys
import time

PRESET_CMD = {"awgn": "WGN", "good": "MPG", "moderate": "MPM", "poor": "MPP", "disturbed": "MPD"}
PJRC_VID = 0x16C0

# Queries answer with their own line(s); these commands get no ACK line.
_QUERIES = {"STATUS", "LEVEL", "HELP"}
_NO_ACK = {"STATUS", "LEVEL", "HELP", "RESET", "CODECINIT", "DEBUG ON", "DEBUG OFF"}


def find_ports():
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    cands = []
    for p in list_ports.comports():
        dev = p.device
        desc = ((p.description or "") + " " + (p.manufacturer or "")).strip()
        pjrc = p.vid == PJRC_VID or "teensy" in desc.lower()
        if pjrc or any(k in dev for k in ("usbmodem", "ttyACM")):
            cands.append((dev, desc, pjrc))
    # A PJRC device first: on Windows every USB serial adapter is a COMn.
    cands.sort(key=lambda c: 0 if c[2] else 1)
    return [(d, s) for d, s, _ in cands]


def open_port(port, baud=9600, timeout=0.2):
    import serial  # pyserial
    ser = serial.Serial(port, baudrate=baud, bytesize=8, parity="N", stopbits=1, timeout=timeout)
    time.sleep(0.2)  # let the CDC link settle
    ser.reset_input_buffer()
    return ser


def _read_line(ser, deadline):
    buf = b""
    while time.monotonic() < deadline:
        buf += ser.read_until(b"\n")
        if buf.endswith(b"\n"):
            return buf.decode("ascii", "replace").strip()
    return None


class Reply:
    def __init__(self, cmd):
        self.cmd = cmd
        self.ok = False
        self.reply = None   # "OK", "?", "OK RESET", the STATUS line, ...
        self.ack = None     # "ACK MPG:20 GEN=7 OK"
        self.other = []     # anything else the firmware printed meanwhile (calibration debug, HELP)

    def __repr__(self):
        return f"Reply({self.cmd!r}, ok={self.ok}, reply={self.reply!r}, ack={self.ack!r})"


def command(ser, cmd, timeout=3.0):
    """Send one command and return a Reply. ok is True only when the firmware answered OK and,
    for a command that changes the DSP, confirmed it with "ACK ... OK"."""
    line = cmd.strip()
    key = line.split(":", 1)[0].strip().upper()
    r = Reply(line)
    ser.reset_input_buffer()
    ser.write((line + "\r\n").encode("ascii"))
    ser.flush()
    deadline = time.monotonic() + timeout
    while True:
        text = _read_line(ser, deadline)
        if text is None:
            return r
        if not text:
            continue
        if key in _QUERIES:
            if key == "HELP":
                r.other.append(text)
                if text == "END HELP":
                    r.ok = True
                    return r
            elif text.startswith(key):
                r.reply, r.ok = text, True
                return r
            else:
                r.other.append(text)
            continue
        if r.reply is None:
            if text == "?" or text == "OK" or text.startswith("OK "):
                r.reply = text
                if text == "?" or key in _NO_ACK:
                    r.ok = text != "?"
                    return r
            else:
                r.other.append(text)
            continue
        if text.startswith("ACK "):
            r.ack = text
            r.ok = text.endswith(" OK")
            return r
        r.other.append(text)


def parse_status(line):
    """'STATUS MODE=MPG S:N_DB=20 REV=2.06 ... BUILD=7af739e@...' -> dict of strings."""
    out = {}
    for tok in line.split()[1:]:
        k, sep, v = tok.partition("=")
        if sep:
            out[k] = v
    return out


def status(ser):
    r = command(ser, "STATUS")
    return parse_status(r.reply) if r.ok else None


def main():
    ap = argparse.ArgumentParser(description="Control the Teensy IONOS HF channel simulator over USB serial.")
    ap.add_argument("--list", action="store_true", help="list candidate serial ports and exit")
    ap.add_argument("--port", help="serial device (default: the first candidate)")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--preset", choices=sorted(PRESET_CMD), help="channel preset (WGN/MPG/MPM/MPP/MPD)")
    ap.add_argument("--snr", type=float, help="in-band S:N in dB for the preset (-40..+40)")
    ap.add_argument("--offset-hz", type=int, help="frequency offset, -200..200 Hz")
    ap.add_argument("--bandwidth", type=int, choices=(3000, 6000))
    ap.add_argument("--raw", action="append", default=[], help="raw command (repeatable), e.g. 'CH1 OUT:0.5'")
    ap.add_argument("--status", action="store_true", help="print STATUS (after any commands)")
    ap.add_argument("--expect-rev", help="fail unless STATUS reports this firmware revision")
    args = ap.parse_args()

    if args.list:
        ports = find_ports()
        if not ports:
            print("no candidate IONOS serial ports found (USB cable connected? pip install pyserial)")
        for dev, desc in ports:
            print(f"{dev}\t{desc}")
        return 0

    cmds = []
    if args.preset:
        if args.snr is None:
            ap.error("--preset requires --snr (the preset command sets the channel AND the S:N)")
        snr = int(round(args.snr))
        if not -40 <= snr <= 40:
            ap.error("--snr out of range (-40..+40 dB)")
        cmds.append(f"{PRESET_CMD[args.preset]}:{snr}")
    if args.offset_hz is not None:
        if not -200 <= args.offset_hz <= 200:
            ap.error("--offset-hz out of range (-200..200)")
        cmds.append(f"OFFSET:{args.offset_hz}")
    if args.bandwidth:
        cmds.append(f"BANDWIDTH:{args.bandwidth}")
    cmds.extend(args.raw)
    if not cmds and not args.status and not args.expect_rev:
        ap.error("nothing to do: pass --preset/--snr, --offset-hz, --raw, --status or --list")

    port = args.port
    if not port:
        ports = find_ports()
        if not ports:
            print("ERROR: no IONOS serial port found. Connect the USB cable, or pass --port.", file=sys.stderr)
            return 2
        port = ports[0][0]
        print(f"# port: {port}  ({ports[0][1]})")

    try:
        ser = open_port(port, args.baud)
    except ImportError:
        print("ERROR: pyserial not installed.  pip install pyserial", file=sys.stderr)
        return 2
    except Exception as e:  # noqa: BLE001 - surface the OS error verbatim
        print(f"ERROR: cannot open {port}: {e}", file=sys.stderr)
        return 2

    all_ok = True
    with ser:
        if args.expect_rev:
            st = status(ser)
            rev = st.get("REV") if st else None
            if rev != args.expect_rev:
                print(f"ERROR: firmware REV={rev}, expected {args.expect_rev} "
                      "(firmware before 2.06 has no STATUS)", file=sys.stderr)
                return 3
        for c in cmds:
            r = command(ser, c)
            print(f"  -> {c!r:24s} {'OK' if r.ok else 'FAIL'}  reply={r.reply!r} ack={r.ack!r}")
            all_ok &= r.ok
        if args.status:
            r = command(ser, "STATUS")
            print(r.reply if r.ok else "ERROR: no STATUS reply")
            all_ok &= r.ok
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
