# Ultra TNC Interface

`ultra_tnc` exposes a legacy-compatible TCP TNC shell backed by the GUI's station: one
ProtocolEngine and one ModemEngine wired by the shared `StationCore` (`src/gui/modem/station_core.hpp`),
with SDL audio I/O (or OTASim with `--sim-audio`).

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
- `MONITOR ON|OFF`, `MONITOR SAVE <dir>|OFF` (ProjectUltra extensions; see "Monitoring the frequency".)
- `COMPRESSION`
- `CHAT`, `CWID`, `PUBLIC`, `P2P`, `WINLINK`, `IGNOREKISSDCD`, `RETRIES`, `CALLINT`: accepted for
  client compatibility (`OK`), with no effect here. Each one the host sends logs a warning
  (`<CMD> accepted, no effect: <why>`); the reply is unchanged. `CWID ON` sends no CW identification
  (BUG-TNC-CWID-NOT-SENT).

Options set in `ultra_tnc.conf` or on the command line that the run ignores are logged as warnings at
startup (`config: <option> has no effect: <why>`): `--ofdm-config` always (every session runs the OFDM
geometry the protocol negotiates), the OTASim options without `--sim-audio`, the sound-card options
with it, and a PTT backend's settings while that backend is not the one keying the radio.

### STATS

`STATS\r` returns a single-line snapshot of ARQ counters and the current
PHY configuration:

```text
STATS frames_sent=42 frames_recv=38 retx=5 timeouts=2 failed=0 \
  out_of_order=1 rate=R1/2 mod=QPSK mode=OFDM-CHIRP snr=15 \
  snr_source=channel_session bps=1962 backlog=128
```

Fields are space-separated `key=value` pairs. Counters are session-
scoped (cleared on disconnect/reset). `rate`, `mod`, `mode` track the
current adaptive selection; `snr`/`bps` mirror the existing `SN`/`BITRATE`
events (`snr_source`: `channel_session` from this session's frames, `channel_heard` outside a session, from
the last frame heard, `none` without a measurement); `backlog` mirrors `BUFFER`. Existing clients ignore unknown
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

`SN x.x` reports the operator in-band SNR (3 kHz reference, the value the GUI shows) of each
decoded frame while CONNECTED, one line per 0.1 dB change, whatever `CHAT` says; the `SN` query answers the
same value. Until 2026-12-08 the host heard no SN line at all (BUG-TNC-SN-NEVER-POSTED).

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
- `FILE RECEIVED <bytes> <path>`: the file, saved in `--receive-dir` (default: `~/Downloads`, else the
  current directory) under its sender's name made safe (the rules of `MONITOR SAVE` below: ASCII
  letters, digits, `.`, `-`, `_` and single inner spaces; `name_1.ext` if taken - never an overwrite), mode 0644, marked as
  downloaded from an untrusted source (macOS quarantine, Windows Mark-of-the-Web). The TNC never opens
  it. Its CRC32 matched: the bytes are the ones sent, but the sender is not authenticated - a callsign
  can be faked.

Text that came off the air - a callsign, a message, a file name - reaches the command port escaped,
so it can never end a line early or drive the host's terminal: a control character, DEL or a byte
that is not UTF-8 is written `\xNN`, a C1 control or an invisible / bidi formatting character
(U+202E and the like) `\uXXXX`, every other UTF-8 character as it is. A callsign off the air
(`CONNECTED`, `INCOMING`, `CANCELINCOMING`, `MSG RECEIVED`, the `MONITOR` stations) is written in the
callsign alphabet only (`A`-`Z`, `0`-`9`, `/`, `-`; anything else `\xNN`). The data port's bytes are
never changed.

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
`/monitor save DIR|off` (write the files it intercepts and verifies to DIR),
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

- **LISTEN** is off when `ultra_tnc` starts. Until the host sends `LISTEN ON` the TNC answers no
  call, so it never keys the transmitter on its own. `LISTEN ON` stays in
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
- **PENDING** arrives with `CONNECTED` on an inbound call: the CONNECT is the call's first frame, and a
  listening TNC accepts it at once. A CONNECT addressed to another station is never answered (until
  2026-12-10 a call opened with a PING probe, which carried no callsign: every listening station on
  the frequency answered it).
- **LISTEN ASK**: see below; `LISTEN ON`, `OFF` and `CQ` behave as described above.
- **DISCONNECT** during call setup cancels the attempt: `OK`, then `DISCONNECTED`.
- **STATS** outside a session reports `rate=none mod=none mode=none snr=none bps=0`.

## Asking before accepting a call (LISTEN ASK)

`LISTEN ASK` (ProjectUltra extension) listens like `LISTEN ON`, but the host decides on each call:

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
station it hears on the frequency - the CONNECT handshake, every frame of every session,
in MC-DPSK, wideband OFDM and 500 Hz OFDM alike - and reports it on the command port. A monitoring
TNC never transmits: it answers no call, takes no command that would key the radio, and
drops any audio that reached its transmit queue before PTT could follow.

| Command | Reply |
|---|---|
| `MONITOR ON` | `OK` (then `CANCELINCOMING <call>` if a `LISTEN ASK` call was offered: it is dropped). `WRONG` while connected, calling or disconnecting, or on a TNC without a monitor |
| `MONITOR OFF` | `OK`; the TNC listens again as `LISTEN` last said (`ON`, `ASK` or not at all) |
| `MONITOR SAVE <dir>` | `OK`: from now on each file the monitor intercepts whose CRC32 matches its sender's is written to `<dir>` (created if missing; the rest of the line, spaces allowed, surrounding quotes removed), at most 64 MiB an hour (past it `MONITOR SAVEFAIL ... auto-save paused`). Any time, monitoring or not. `WRONG` on a TNC without a monitor |
| `MONITOR SAVE OFF` | `OK`: no more files written (the default) |

While monitoring, `CONNECT` and `LISTEN ON|ASK|CQ` reply `WRONG` (`LISTEN OFF` is `OK`). A new host
connection (or the host leaving) turns the monitor off and `MONITOR SAVE` with it: a host that never
sends `MONITOR ON` sees no change. The TNC console (`/monitor on|off`, `/monitor save DIR|off`) turns
them back on when it takes over again.

Each event is one line on the command port, ending in `\r` like every TNC line:

```text
MONITOR START <utc> <initiator> <responder> [JOINED]
MONITOR IDENT <utc> <alias-from> <alias-to> <from> <to>
MONITOR END   <utc> <initiator> <responder> copied=<n|-> missed=<n|-> dur=<s|-> <reason>
MONITOR FRAME <utc> <from> <to> <type> seq=<n> bytes=<n> mode=<waveform> mod=<m> rate=<r> snr=<dB|-> cfo=<Hz|->
MONITOR MSG   <utc> <from> <to> <text>
MONITOR DATA  <utc> <from> <to> <bytes>
MONITOR FILE  <utc> <from> <to> receiving heard=<n>/<m|?> holes=<n> size=<n> <name>
MONITOR FILE  <utc> <from> <to> complete crc=<ok|fail> size=<n> <name>
MONITOR FILE  <utc> <from> <to> incomplete heard=<n>/<m|?> holes=<n> size=<n> <name>
MONITOR SAVED <utc> <from> <to> <path>
MONITOR SAVEFAIL <utc> <from> <to> <reason>
MONITOR LOST  <utc> events=<n> samples=<n>
```

(One space between fields; the alignment above is for reading.)

- `<utc>`: the UTC time the event's audio was heard, `HH:MM:SSZ` (e.g. `19:33:51Z`), to match against
  another station's log. Mapped from the audio's position to the computer's clock each 20 ms block, so it
  is as good as that clock (keep it NTP-synchronised) plus the sound card's buffering.
- A station: its callsign, or `0x` and its 6-hex-digit hash while no CONNECT / CONNECT_ACK has named
  it (as `INCOMING` writes it). A session's responder is often a hash in `START` (a CONNECT carries
  only its sender's callsign) and named from its CONNECT_ACK on.
- A station named from the callbook (below): `0x<hash>~<callsign>`, e.g. `0xAEA7D1~VK2XYZ` - the hash
  heard, then the callsign this TNC remembers for it. Remembered, not heard: no handshake named the
  station since the monitor started, and another callsign with the same 24-bit hash would be shown the
  same. A host that splits on spaces gets one token; one that wants only what was heard takes the part
  before `~`. A placeholder (`?1`) is never remembered.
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
- `FILE`: a named file (`SENDFILE`, GUI file transfer), intercepted: the monitor keeps the bytes it
  hears at their offsets and rebuilds the file by the receiving station's own rules.
  - `receiving`: `heard` distinct bytes of the `<m>` bytes on the air (`?` until a compressed
    transfer's last chunk is heard: compressed transfers are smaller than `size`, the file's size),
    `holes` the gaps between them. One line when its `FILE_START` is heard, then one each time
    decoded frames change it.
  - Then its final state, once:
    - `complete crc=ok`: every byte heard, inflated when it was sent compressed (never past the
      size its `FILE_START` declared), that size, and its CRC32 is the one the sender put in
      `FILE_START` - the bytes are the ones transmitted (integrity, not authentication: anyone can
      transmit a file under any callsign);
    - `complete crc=fail`: every byte heard, and the CRC32, the size or the inflation says it is not
      the sender's file;
    - `incomplete`: the transfer ended - the session ended, its sender started its next file, or
      the monitor dropped it to stay within 64 MiB of files in progress - without every byte heard:
      `heard`, `holes` and `size` say how much was missing (a compressed transfer whose last chunk
      was never heard stays `heard=<n>/?`, its missing tail one of the holes). Nothing is filled in
      or guessed.
  - Only a transfer whose `FILE_START` the monitor heard is shown (its name and size are there).
- `SAVED` / `SAVEFAIL` (with `MONITOR SAVE <dir>`): a `complete crc=ok` file was written to `<path>`,
  or could not be (`<reason>`, with the path tried). The name is the monitor's, never the one off the
  air: `<UTC date>_<UTC time>Z_<from>-<to>_<name>` with `<name>` the sender's basename made safe -
  ASCII letters, digits, `.`, `-`, `_` and spaces only (every other character, path separators, tabs,
  control, bidi and invisible characters included, becomes one `_`; a run of spaces one space), no
  leading dot, dash or space, no `..`, no trailing dot or space, a Windows device name (`CON`, `NUL`, `COM1`, ...) prefixed with `_`, at most 100
  bytes. An existing file is never overwritten (`_1`, `_2`, ... before the extension); mode 0644,
  marked as downloaded (macOS quarantine, Windows Mark-of-the-Web); never opened. Written on a thread
  of its own: the TNC never waits on the disk. The file's bytes never reach the data port.
- The name and the message text in `FILE` and `MSG` lines are escaped as every off-air text is
  (above, "On the receiving side").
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
- The last field of `END`, `MSG`, `FILE`, `SAVED` and `SAVEFAIL` is the rest of the line, escaped as
  every off-air text is (a control character `\xNN`; a message's own line breaks are spaces). A host that does not know a `MONITOR` line ignores it.

A monitor joining a session already under way (it tuned in mid-QSO, or missed the CONNECT) follows it
from the first frame that names its stations, or from the second DATA frame of one direction
(`START ... JOINED`, placeholders until `IDENT`). Its messages are shown from the first one that begins
after the end of one it heard, and the first one too when the first frame heard of it is its start and the
whole message is text a line can hold (INV-MONITOR-TEXT-001: in a session whose start it did not hear, a
frame cannot prove that it begins a message, so that message is taken provisionally - reassembled, and
shown only if it is valid UTF-8 without control characters other than TAB / CR / LF, and not a message
already shown; one it began hearing in the middle is never shown). Files only if it heard their
`FILE_START`.
A direction heard only through lone frames at a rate the monitor was never told is found by trying the
session ladder's rates on each such frame.

### Remembered callsigns (the callbook)

Most frames carry only 24-bit callsign hashes; a callsign is on the air only in the handshake. So that
a station heard before is shown by name when the monitor tunes in after the handshake, the TNC keeps a
callbook: each callsign it heard name itself in a handshake frame (the monitor's CONNECT /
CONNECT_ACK / CONNECT_NAK, its own sessions: its callsign and its peer's) whose hash is the address the
frame came from, with when it was last heard. A hash two remembered callsigns share names nobody.

- File: `--callbook <path>` or `callbook = <path>` in the config file; default `callbook.txt` in the
  per-user `ultra_tnc` config directory (`$XDG_CONFIG_HOME/ultra_tnc`, `~/.config/ultra_tnc`,
  `%APPDATA%\ultra_tnc`); `none` turns it off (nothing remembered, nothing written). The GUI keeps its
  own beside its `settings.ini`.
- Format: plain text, one line per callsign, `CALLSIGN YYYY-MM-DDTHH:MM:SSZ` (last heard, UTC), the
  most recent first; `#` lines are comments. Lines in any other form are ignored; at most 4096
  callsigns are kept (the least recently heard go first). It is written whole (a temporary file renamed
  over it) on a thread of its own, after merging what the file holds (a GUI and a TNC on one computer
  keep each other's).
- It stays on this computer: nothing sends it, and diagnostics bundles (`ultra_report`) do not include it.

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
