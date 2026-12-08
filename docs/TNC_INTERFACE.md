# Ultra TNC Interface

`ultra_tnc` exposes a legacy-compatible TCP TNC shell backed by ProjectUltra's
ProtocolEngine, StreamingEncoder/StreamingDecoder, and SDL audio I/O.

## Run

```bash
./build/ultra_tnc \
  --audio-output "USB Audio Device" \
  --audio-input "USB Audio Device" \
  --callsign N0CALL \
  --port 8300
```

The command port is `--port` and the binary data port is `--port + 1`.
By default, `ultra_tnc` binds to `127.0.0.1:8300` and `127.0.0.1:8301`.
Use `--bind 0.0.0.0` only when you intentionally want LAN access.

For TCP-only smoke tests, use `--audio-output none --audio-input none`.

## Client Configuration

Point the client at the command port:

```toml
[[ax25]]
  port = "ultra"

[[transport.legacy_tnc]]
  address = "127.0.0.1:8300"
```

If your client separates command and data ports, use:

- Command: `127.0.0.1:8300`
- Data: `127.0.0.1:8301`

## Supported TNC Commands

The TNC shell accepts the Phase 1/2 command set:

- `VERSION`
- `MYCALL <call> [secondary...]`
- `LISTEN ON|OFF|CQ|ASK` (`ASK`: ProjectUltra extension, see "Asking before accepting a call")
- `ACCEPT`, `REJECT` (ProjectUltra extensions, with `LISTEN ASK`)
- `CONNECT <src> <dst>`
- `DISCONNECT`
- `ABORT`
- `BW500`, `BW2300`, `BW2750`
- `BUFFER`
- `SN`
- `BITRATE`
- `STATS` (ProjectUltra extension; see below.)
- `SENDMSG`, `SENDFILE` (ProjectUltra extensions; see below.)
- `MONITOR ON|OFF` (ProjectUltra extension; see "Monitoring the frequency".)
- `COMPRESSION`, `CHAT`, `CWID`
- `PUBLIC`, `P2P`, client-mode probes, `IGNOREKISSDCD`, `RETRIES`, `CALLINT`

### STATS

`STATS\r` returns a single-line snapshot of ARQ counters and the current
PHY configuration:

```text
STATS frames_sent=42 frames_recv=38 retx=5 timeouts=2 failed=0 \
  out_of_order=1 rate=R1_2 mod=DQPSK mode=OFDM_CHIRP snr=15 bps=2300 \
  backlog=128
```

Fields are space-separated `key=value` pairs. Counters are session-
scoped (cleared on disconnect/reset). `rate`, `mod`, `mode` track the
current adaptive selection; `snr`/`bps` mirror the existing `SN`/`BITRATE`
events; `backlog` mirrors `BUFFER`. Existing clients ignore unknown
commands, so this is safe to leave on.

Bandwidth mapping:

- `BW500` selects `OFDM_NARROW`
- `BW2300` (the TNC's startup setting) selects a wideband session with the waveform left
  automatic, as in the GUI: the responder picks MC-DPSK or `OFDM_CHIRP` from the measured SNR
  and the waveform follow moves the session between them as the channel changes
- `BW2750` is accepted for legacy compatibility and behaves as `BW2300`

Until 2026-11-14 `BW2300`/`BW2750` forced `OFDM_CHIRP`, so a TNC session below the OFDM floor
started in OFDM (BUG-TNC-BW-FORCES-OFDM). `BITRATE` reports the session rung's information rate
(one data frame's payload over its airtime: 1962 bps at OFDM QPSK R1/2, 77 bps on 16-FSK-F) at
`CONNECTED` and again whenever the rung changes; `STATS bps` is the same number. Until
2026-11-23 it was the bandwidth's nominal OFDM rate whatever the session ran.

Binary payload bytes are sent on the data port while connected. Received
ProtocolEngine binary payloads are emitted on the data port.

### Messages and files (ProjectUltra extensions)

The data port is a byte stream: no message boundaries, no file names. These commands use the GUI's
own message and file paths instead, so a client gets whole messages, named files and delivery
receipts. They interoperate with the GUI (its chat and Send File) and with another `ultra_tnc`.
Other clients never send them and never see their notices unless they use them.

| Command (connected only) | Immediate reply | Later notices |
|---|---|---|
| `SENDMSG <text>` | `MSG QUEUED <id>` (or `WRONG`) | `MSG DELIVERED <id>` / `MSG FAILED <id>` |
| `SENDFILE <path>` (quotes allowed, up to 16 MiB) | `FILE QUEUED <bytes> <name>` (or `WRONG`) | `FILE SENT <name>` / `FILE FAILED <name>` |

On the receiving side:

- `MSG RECEIVED <from> <text>`: one whole message (CR/LF inside it become spaces). It does not also
  come out of the data port.
- `FILE RECEIVED <bytes> <path>`: the file, saved under its own name (`name_1.ext` if taken) in
  `--receive-dir` (default: `~/Downloads`, else the current directory).

A session that ends with messages or files unconfirmed reports `MSG FAILED` / `FILE FAILED` for each
before `DISCONNECTED`. `BUFFER` also counts these bytes while they are in flight. `--vox-delay-ms`:
see `docs/CHANGELOG.md` (VOX-keyed radios).

```text
-> SENDMSG hello BRAVO
<- MSG QUEUED 1
<- MSG DELIVERED 1
-> SENDFILE "/home/op/photo test.jpg"
<- FILE QUEUED 8000 photo test.jpg
<- FILE SENT photo test.jpg
```

## Chatting from a terminal

Run the TNC with `--console` and use the terminal it runs in:

```bash
./build/ultra_tnc --callsign N0CALL --audio-output "USB Audio Device" --audio-input "USB Audio Device" --console
```

```text
ultra_tnc console - callsign N0CALL, listening for calls.
Type a message and press Enter; /help for commands, /quit to leave.
Log: /tmp/ultra_tnc_N0CALL.log

*** Incoming call...
*** Connected to W1AW - type to chat, /disconnect to end
<W1AW> Hello from the GUI
Hello back
  [delivered]
```

It listens for calls from the start. Type a line to send it to the connected station; commands are
`/connect CALL`, `/disconnect`, `/listen on|off|ask`, `/accept`, `/reject`, `/send PATH` (a file), `/mycall CALL`, `/status`,
`/monitor on|off` (see "Monitoring the frequency"; the console shows the traffic as readable lines),
`/abort`, `/raw LINE` (any TNC command below) and `/quit` (disconnects first). Logs go to the file
printed at start (or `--log-file`). The command port stays open: a host program that connects runs
the TNC until it disconnects, then the console takes over again with its own callsign and listen
setting. `console = true` in `ultra_tnc.conf` does the same as the flag.

To chat with a TNC that is already running (started by Winlink Express, or as a service), connect to
its command port. The TNC runs a command when it receives a carriage return (`\r`) and ignores line
feeds, and its own lines end with a bare carriage return. A plain `nc` or `telnet` session therefore
never runs a command (Enter sends a line feed) and prints replies on top of each other. Use the
bundled client instead:

```bash
python3 tools/tnc_chat.py --call N0CALL                 # wait for calls, show messages
python3 tools/tnc_chat.py --call N0CALL --connect W1AW  # call a station
```

It sends `MYCALL` and `LISTEN ON`, prints calls, `MSG RECEIVED` lines and delivery receipts one per
line, and sends each typed line as `SENDMSG`. Commands: `/connect CALL`, `/disconnect`, `/raw LINE`
(any TNC command), `/quit`.

## Quick Check

```bash
./build/ultra_tnc --audio-output none --audio-input none --port 18300
printf 'VERSION\r' | nc 127.0.0.1 18300
```

Expected reply (the build's version):

```text
VERSION 0.6.4.1
```

## Session behavior

- **LISTEN** is off when `ultra_tnc` starts. Until the host sends `LISTEN ON` the TNC neither accepts
  calls nor answers a PING probe, so it never keys the transmitter on its own. `LISTEN ON` stays in
  force until `LISTEN OFF`: after a session (inbound or outbound) the TNC listens again. (Before
  2026-11-23 a TNC answered every PING whatever LISTEN said, and dropped back to not listening after
  its first session while the modem kept accepting calls.)
- **ABORT** ends the session at once: `OK`, then `BUFFER 0` if data was queued, then `DISCONNECTED`.
  The peer is not told. A peer that was sending or receiving and hears nothing at all from this
  station declares the link lost after 3 minutes of total silence (never sooner: a session rides out
  shorter outages), and its host gets `DISCONNECTED`. An idle peer (nothing owed either way) stays
  connected until its host ends the session.
- **The peer hangs up** (its host sent `DISCONNECT`): `DISCONNECTED` reaches the host as soon as the
  peer's DISCONNECT is received. The TNC keeps answering a repeated DISCONNECT for about 24 s in
  the background (in case its acknowledgement faded); a `CONNECT` in that time ends it and dials at
  once. (Before 2026-11-23 the host was told only at the end of those 24 s.)
- **BUFFER** counts the host's own bytes not yet acknowledged by the peer: a 1-byte write reports
  `BUFFER 1`. `BUFFER 0` means everything written has been delivered.
- **A block that fails its integrity check** at the receiver (never expected; a guard against a
  protocol fault) ends the session: both hosts get `DISCONNECTED` instead of a silent gap in the
  data, and retry.
- **PENDING** arrives with `CONNECTED` on an inbound call: the CONNECT is the first frame that names
  this station (a PING probe carries no callsign), and a listening TNC accepts it at once.
- **LISTEN ASK**: see below; `LISTEN ON`, `OFF` and `CQ` behave as described above.
- **DISCONNECT** during call setup cancels the attempt: `OK`, then `DISCONNECTED`.
- **STATS** outside a session reports `rate=none mod=none mode=none snr=none bps=0`.

## Asking before accepting a call (LISTEN ASK)

`LISTEN ASK` (ProjectUltra extension) listens like `LISTEN ON` - it answers PING probes, so callers
find the station - but the host decides on each call:

| Line | Direction | Meaning |
|---|---|---|
| `LISTEN ASK` | host -> TNC | `OK`; every call now waits for the host. `WRONG` while connected or calling |
| `INCOMING <call>` | TNC -> host | a station is calling: its callsign, or `0x` and its 6-hex-digit hash when its CONNECT carried no callsign |
| `ACCEPT` | host -> TNC | `OK`, `PENDING`, then `CONNECTED ...` when the session starts (`CANCELPENDING` if the caller gives up first) |
| `REJECT` | host -> TNC | `OK`; the caller is refused (CONNECT_NAK) |
| `CANCELINCOMING <call>` | TNC -> host | the offered call is gone without an answer: the caller stopped calling, or the host's `LISTEN ON/OFF/CQ` or `CONNECT` voided it |

`ACCEPT` and `REJECT` reply `WRONG` when no call is offered. One call is offered at a time; another
station calling meanwhile is not answered (it keeps retrying). The caller is answered at once when
the host decides within about 5 s of its last CONNECT (wideband; ~9 s at 500 Hz): after that the
caller may already be keying its next CONNECT, so the answer goes when that one is received - up to
about 30 s later. A call whose caller is silent for about 55 s (no CONNECT retry) is withdrawn with
`CANCELINCOMING`. `LISTEN ON` answers the next CONNECT of a call still offered by itself; `LISTEN OFF`
drops it. After a session the TNC returns to `LISTEN ASK`.

## Monitoring the frequency (MONITOR)

`MONITOR ON` (ProjectUltra extension, 2026-12-07) turns the TNC into a listener: it decodes every
station it hears on the frequency - PING probes, the CONNECT handshake, every frame of every session,
in MC-DPSK, wideband OFDM and 500 Hz OFDM alike - and reports it on the command port. A monitoring
TNC never transmits: it answers no PING and no call, takes no command that would key the radio, and
drops any audio that reached its transmit queue before PTT could follow.

| Command | Reply |
|---|---|
| `MONITOR ON` | `OK` (then `CANCELINCOMING <call>` if a `LISTEN ASK` call was offered: it is dropped). `WRONG` while connected, calling or disconnecting, or on a TNC without a monitor |
| `MONITOR OFF` | `OK`; the TNC listens again as `LISTEN` last said (`ON`, `ASK` or not at all) |

While monitoring, `CONNECT` and `LISTEN ON|ASK|CQ` reply `WRONG` (`LISTEN OFF` is `OK`). A new host
connection (or the host leaving) turns the monitor off: a host that never sends `MONITOR ON` sees
no change. The TNC console (`/monitor on|off`) turns it back on when it takes over again.

Each event is one line on the command port, ending in `\r` like every TNC line:

```text
MONITOR PING  <utc> snr=<dB|-> cfo=<Hz|-> bw=<2300|500>
MONITOR START <utc> <initiator> <responder> [JOINED]
MONITOR IDENT <utc> <alias-from> <alias-to> <from> <to>
MONITOR END   <utc> <initiator> <responder> copied=<n|-> missed=<n|-> dur=<s|-> <reason>
MONITOR FRAME <utc> <from> <to> <type> seq=<n> bytes=<n> mode=<waveform> mod=<m> rate=<r> snr=<dB|-> cfo=<Hz|->
MONITOR MSG   <utc> <from> <to> <text>
MONITOR DATA  <utc> <from> <to> <bytes>
MONITOR FILE  <utc> <from> <to> heard=<n> of=<n|?> size=<n> <PARTIAL|COMPLETE> <name>
MONITOR LOST  <utc> events=<n> samples=<n>
```

(One space between fields; the alignment above is for reading.)

- `<utc>`: the UTC time the event's audio was heard, `HH:MM:SSZ` (e.g. `19:33:51Z`), to match against
  another station's log. Mapped from the audio's position to the computer's clock each 20 ms block, so it
  is as good as that clock (keep it NTP-synchronised) plus the sound card's buffering.
- A station: its callsign, or `0x` and its 6-hex-digit hash while no CONNECT / CONNECT_ACK has named
  it (as `INCOMING` writes it). A session's responder is often a hash in `START` (a CONNECT carries
  only its sender's callsign) and named from its CONNECT_ACK on.
- `START ... JOINED`: a session joined mid-QSO - the monitor heard none of its handshake and opened
  it from a frame that names both stations (a control frame, or a DATA frame whose CRC seed is the
  pair's). `<initiator>` is then the sender of that frame, not necessarily the station that called.
- `IDENT`: frames heard before any frame named their stations are shown under placeholder addresses,
  `?1`, `?2`, ... (a direction the monitor knows only by its DATA frames' CRC seed; two of its frames,
  with different sequence numbers, proved it). `IDENT` says that `<alias-from> -> <alias-to>` was
  `<from> -> <to>` all along; the placeholders are not used again.
- `FRAME`: every decoded frame (`<type>`: `CONNECT`, `DATA`, `ACK`, `DISCONNECT`, ...; `bytes` its
  decoded size). `seq` is the frame's sequence number where it carries one: a DATA frame's ARQ number,
  the frame an `ACK` / `NACK` acknowledges, a `MODE_CHANGE`'s or `BURST_HEADER`'s counter; `-` for every
  other type (`TURNOVER`, `TURN_REQUEST`, `FILE_CANCEL`, the handshake, `DISCONNECT` and its `ACK`),
  whose sender writes a constant there. `mode` is the waveform (`MC-DPSK`, `OFDM-CHIRP`,
  `OFDM-NARROW`), `mod` and `rate` the modulation and code rate it was decoded at; `-` when not known.
  A decoded block that is not a protocol frame is `MONITOR FRAME <t> - - RAW seq=- ...`.
- `MSG`: a text message, once it is complete (`SENDMSG`, or a message the GUI sent). Its fragments are
  put back together per direction by sequence number, resends counted once; a message with a fragment
  the monitor never heard is never shown.
- `DATA`: a block of data-port bytes, complete: its size only. Another station's bytes never reach
  this TNC's data port.
- `FILE`: a named file's progress (`SENDFILE`, GUI file transfer): `heard` distinct bytes of the `of`
  bytes on the air (`?` until known; compressed transfers are smaller than `size`, the file's size).
  One line when its `FILE_START` is heard, then one each time a decoded frame changes it (the last
  says `COMPLETE`). Nothing is written to disk.
- `END`'s reason: `DISCONNECT acknowledged`, `CONNECT_NAK`, `a new CONNECT`, `close: no ACK heard
  within the close timeout`, `neither station heard past the link-loss bound`.
- `END`'s copy - whether "no message" means nothing was sent or the monitor did not copy it:
  `copied` the session's frames the monitor decoded (both directions, control frames and resends
  included), `missed` the DATA frames it can prove were sent and did not decode (a gap in a sender's
  sequence numbers between frames it did decode, per move era; what was sent before the first or after
  the last frame it decoded is not known and not counted, nor are control frames or burst members it
  missed), `dur` the session's length in seconds. A session joined mid-QSO counts from its `START
  ... JOINED` (`dur` too); `-` for a session the monitor never followed.
- `LOST`: the monitor fell behind (events not drained in time, audio it could not keep up with):
  cumulative counts, a line each time they grow. Lines lost before it are gone for good.
- The last field of `END`, `MSG` and `FILE` is the rest of the line; control characters in it become
  spaces. A host that does not know a `MONITOR` line ignores it.

A monitor joining a session already under way (it tuned in mid-QSO, or missed the CONNECT) follows it
from the first frame that names its stations, or from the second DATA frame of one direction
(`START ... JOINED`, placeholders until `IDENT`). Its messages are shown from the first one that begins
after the end of one it heard: in a session whose start it did not hear, a frame cannot tell that it
begins a message, so the first message heard in each direction is not shown (even one sent after the
monitor tuned in); its files only if it heard their `FILE_START`.
A direction heard only through lone frames at a rate the monitor was never told is found by trying the
session ladder's rates on each such frame.

## Testing

`tools/tnc_scenario.py` runs two real `ultra_tnc --sim-audio` stations over `ota_simulator serve`
and drives them through the command and data ports the way a messaging client does: short messages,
turn-taking, simultaneous sends, chunked writes, a bulk body then short replies, back-to-back
sessions, ABORT, a call nobody answers, a call to a station not listening, cancelling a call, two
stations calling each other at the same moment, the `SENDMSG` / `SENDFILE` extensions, and (`monitor`)
a third TNC with `MONITOR ON` on the same channel that must report the session's start, both
messages' text and its end while keying nothing. CTest runs a set of them on every build
(`TncScenarioShort`, `TncScenarioTurns`, `TncScenarioSessions`, `TncScenarioListen`,
`TncScenarioExtensions`, `TncScenarioConsole`, `TncScenarioMonitor`).

```bash
tools/tnc_scenario.py --scenario all --channel awgn --snr-db 10 --out /tmp/tnc_all
tools/tnc_scenario.py --scenario short,pingpong --channel good --snr-db 8 --seed 43 --out /tmp/tnc_good
```

Each scenario writes `<out>/<scenario>/{summary.txt,events.log,alpha.log,bravo.log}`; `events.log`
has every host-visible line with its time.
