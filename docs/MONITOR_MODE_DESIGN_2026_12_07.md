# Monitor mode: a listen-only station that decodes other stations' QSOs (design, 2026-12-07)

## The request

An operator asked for a "monitor" window: what is on the air, decoded. Requirements (operator, 2026-12-07):
- it decodes **every** waveform a session runs - the MC-DPSK handshake and data, wideband OFDM and 500 Hz OFDM;
- a station in monitor mode is a **listener only**: it never keys the transmitter (no PONG, no CONNECT_ACK, no
  tone ACK). So it needs no PTT: a spare receiver or an SDR's audio output works;
- the TNC offers it too (`MONITOR ON|OFF`), not only the GUI.

## What a listener can know

A third station hears both ends of a QSO. What the protocol puts on the air is enough to follow a session:

| Heard | Gives the monitor |
|-------|-------------------|
| PING / PONG | activity, the probing station's SNR and CFO |
| CONNECT (full callsigns, capabilities) | both callsigns, hence both callsign hashes and the per-direction CRC seeds (`sessionCrcSeed(src, dst)`: the two directions get unrelated seeds, so every compact DATA frame says by its own CRC which way it went); PHY_MASK_V1 capability |
| CONNECT_ACK (`ConnectFrame::makeConnectAck`) | negotiated waveform, entry modulation / rate / codewords per frame, rung id; PHY_MASK_V1 when both advertise it |
| burst descriptor (BURST_HEADER) | each OFDM group's size, codewords per frame, modulation and rate - what the session's own receiver decodes the group from |
| any control frame (TURNOVER, TURN_REQUEST, KEEPALIVE, DISCONNECT, ...) | both callsign hashes: a monitor that missed the CONNECT can join mid-QSO (callsigns shown as hashes until a CONNECT names them) |
| DISCONNECT and its ACK | the session's end |
| tone ACKs | the receiver's rung commands and waveform crossings (not needed so far, see Evidence) |

## Evidence (2026-12-07)

1. **Brute force does not follow a session.** `ultra prx` ran one ModemEngine per possible station state, each
   joined to a connected session from the first sample. On four corpus sessions it decoded **7** of 46 OFDM DATA
   frames, all through the OFDM decoder its MC-DPSK session receivers run beside theirs (the only receivers given
   the session's callsign hashes, which compact frames seed their CRC from); its OFDM receivers decoded none.
   Giving them the hashes and PHY_MASK_V1 (2026-12-07; a descriptor also sets the interleaver per group) changed
   nothing: still 7. The cause: a receiver in a connected-OFDM state from t = 0 locks on the PING and handshake
   chirps as OFDM anchors and its state never lines up with the session's.
2. **A receiver driven by air-derivable events follows it.** The replay corpus (12 sessions: wideband AWGN / Good /
   Moderate / Poor / a 0 dB dip with a waveform crossing, 500 Hz AWGN / Good / Moderate, MC-DPSK Good -3 dB) was
   replayed with each station's event journal cut to what a listener can know - the connect pick, the PHY mask,
   connected / disconnected - and without the GUI log (no RX rung priors, no mid-session rate changes, no tone-ACK
   arms, no crossings): **159 of 160** DATA frames decoded (the full journal: 160). The descriptors carry the
   rate changes; dual-listen carries the crossings.

So the monitor is a **follower**: the station's normal receiver (ModemEngine, the gates' code path), driven by the
station actions the follower derives from what it heard - the replay's model with the journal replaced by the air.

## Design

### Components (shared: GUI, TNC and `ultra prx` run the same code)

- `StationAction` + `applyStationAction(ModemEngine&, const StationAction&, const StationAddresses&)` - moved
  out of `src/replay/replay_runner.cpp` into `src/gui/modem/station_action.{hpp,cpp}` (built, 2026-12-07); replay
  and the monitor apply actions the same way (StationCore's and wireModemToProtocol's effect on the receiver).
  The connection-state step is one function, `applyConnectionStateToModem`, which `StationCore::onConnectionChanged`
  calls too (same modem calls in the same order; replay corpus IDENTICAL).
- `SessionFollower` (one per heard session; `src/gui/modem/monitor_station.{hpp,cpp}`): turns heard frames into
  station actions for two **direction receivers** - one modelling each station's receiver (local = the hearing end,
  peer = the sender: the session addresses that seed the CRC). As built (see "Steps 1-2 as built" for the
  measurements behind each rule):
  - CONNECT (first one heard): the responder's receiver - the idle receiver that decoded it, so the CONNECT's chirp
    CFO seeds the session (else a fresh one) - gets waveform (the CONNECT's forced waveform, else OFDM_NARROW on a
    500 Hz call, else OFDM_CHIRP), PHY mask (the CONNECT's capability and ours), CONNECTED with its addresses, and
    **handshake confirmed at once**; the initiator's receiver is created CONNECTING. A retry changes nothing.
  - CONNECT_ACK: the initiator's receiver gets waveform, PHY mask, CONNECTED, handshake confirmed, data mode (the
    station's order, `Connection::handleConnectAck`); the responder's gets the exact pick (connected and confirmed
    first if the CONNECT was missed: a CONNECT_ACK alone opens the follow).
  - DISCONNECT: both receivers DISCONNECTING (control-only receive); the session ends on the other station's ACK,
    after the close's hard timeout (`ConnectionConfig::disconnect_timeout_ms`), on a CONNECT_NAK, on a new CONNECT
    between the two once data flowed, or when neither end was heard past the protocol's own link-loss bound
    (`Connection::peerSilentLinkLostMs` mirrored: min(retry budget, max(4 RTO, 180 s)) at the pick and at every
    reachable robust rung).
  - No mid-session actions: every OFDM group's descriptor sets its rung, and dual-listen decodes the other wideband
    waveform (crossings), as on the station.
- `MonitorStation`: one idle receiver (disconnected state, no callsign: hears every station's PING / PONG / CONNECT
  / control frame) plus the followers' direction receivers; every receiver gets the same audio blocks (feedAudio +
  processRxBuffer, synchronous, on the monitor's own thread). It never transmits: it has no StationCore TX side.
  CPU: one receiver idle, three per followed session (a session's two directions - each a dual-listen pair).
- `MonitorEvent` stream - a bounded single-producer queue drained by the front end (the RX path never waits on a
  display, INV per the real-time isolation rule): time, kind (frame / PING / session start / session end / message /
  file progress / undecoded activity), from, to, frame type, waveform, modulation, rate, SNR, CFO, payload summary.
  Undecoded activity comes from the spectral carrier sense the station already runs (busy, not decoded).
- Passive reassembly per direction: DATA payloads by sequence, resends de-duplicated; a text message is shown when
  complete, a file as its progress (bytes, total when known). Never another station's bytes on a TNC data port.

### The hard part: hearing both stations

A station's receiver hears only its peer (half-duplex: it is deaf while it transmits). The monitor hears both,
each at its own dial offset relative to the monitor, its own clock drift and its own fade. A direction receiver
must not let the other station move its CFO / SCO state. The plan assumed a CRC-failing frame moves nothing; the
mixed-audio gate showed three ways it does (step 3 below): the other station's chirps vote in the chirp-median
session reference (two agreeing ones step it, INV-CFO-007), its control frames are v2 (not address-seeded) and
decode - certifying their CFO through the step hypothesis - in both direction receivers, and its burst descriptors
carry no identity. As built (INV-MONITOR-CFO-001): a frame decoded from station S checkpoints the session CFO state
of the receiver that hears S and restores every other followed receiver to its checkpoint. Descriptors are not yet
isolated (BUG-MONITOR-FOREIGN-DESCRIPTOR); SCO is not (the gate ran at 0 ppm).

### Front ends

- **GUI**: a Monitor mode toggle (TX disabled while on: the PTT is never keyed) and a Monitor window - a scrolling
  frame log and a heard-stations table (callsign, last heard, best SNR, waveform / rate).
- **TNC**: `MONITOR ON|OFF` (refused while connected; while on, `LISTEN ON` and `CONNECT` are refused and probes are
  not answered). Events as lines on the command port; clients that never send `MONITOR ON` see no change.
- **`ultra prx`**: the monitor over a file - `ultra prx --monitor FILE` (built 2026-12-07, `runMonitorRx` in
  src/main.cpp: the monitor's events in prx's line style, each frame with its FNV-1a id). The brute-force receiver
  set stays prx's default until the GUI/TNC monitor lands (CTest `CliLoopback` runs it).
- The GUI's developer `--monitor-ofdm` / `--monitor-ofdm-narrow` / `--monitor-mcdpsk` flags (join a fixed mode
  without a handshake) are superseded; remove them once the monitor runs (check REMOVAL_BACKLOG KEEP lists first).
  REMOVED 2026-12-07 with step 4 (no KEEP list, tool or test used them; `ultra prx` keeps its own chirp
  acquisition, REMOVAL_BACKLOG R15).

#### Step 4 as built (2026-12-07)

**Threads.** `MonitorRunner` (`src/gui/modem/monitor_runner.{hpp,cpp}`) owns the `MonitorStation` on a worker
thread of its own. The front end's receive path hands it audio through a lock-free single-producer ring of 20 s
(`kAudioQueueSamples` = `MAX_PENDING_SAMPLES`): the producer never locks, allocates or waits, and a full ring drops
the newest samples and counts them. The worker takes 20 ms blocks (prx's and the replay's block), waking each
block period; a monitor that falls behind real time loses audio, never the front end's frame time. Events leave
through a bounded queue (4096) the front end drains each frame / tick; a full queue drops and counts. Stopping
never joins on the front end's thread: the runner is retired and released once `finished()`.

**Reassembly** (`MonitorTraffic`, `src/gui/modem/monitor_traffic.{hpp,cpp}`, on the monitor's thread, pure).
Per direction (from -> to), the protocol's own rules: SelectiveRepeatARQ delivery by sequence number from the
session's first frame (seq 0, EPOCH_REBASE) or a later window base; a frame `kMaxWindow` (16) past a missing
one proves it retired - its object is dropped, never shown with a hole. The move epoch (flags bits 6-7) and
OBJECT_RESUME follow `Connection::handleDataPayload`; an object id already delivered is the sender's idempotent
resend. Text messages (TEXT_MESSAGE_OBJECT, legacy TEXT_MESSAGE) are shown whole; binary blocks as their size;
files (FILE_START / FILE_DATA) by name and distinct bytes heard, offset-addressed (kept and CRC-checked since
step 6, below). Joined
mid-session, a direction is out of step until an object boundary. Bounded: 64 directions, 16 MB per object.

**Monitor never transmits.** On: the protocol answers no probe and no call (`setAnswerProbes(false)`,
auto-accept off, a parked call dropped), the station's own modem gets no receive audio (it goes to the monitor),
and every TX chokepoint refuses while on - GUI `queueRealTxSamples` / `doQueueRealTxSamples` / `setPtt(true)` /
`testPtt`, TNC `queueTx`, and `TNCBridge::tick` drops any audio in the TX queue before PTT could follow (each
refusal logged). Refused unless the protocol is DISCONNECTED. Off restores the call-acceptance and probe
settings, and the station's receiver starts from an empty buffer.

**GUI.** `ultra_gui --monitor` (or the Operate tab's Monitor button, next to STOP TX; disabled while a session
runs) and the Monitor window (`src/gui/widgets/monitor_window.{hpp,cpp}`): a scrolling log (UTC time HH:MM:SSZ,
from -> to, frame type / PING / session / message / data / file, waveform + modulation + rate, SNR, CFO, details;
a file is one row updated in place; a callsign learned later replaces the hash in earlier rows; DATA frames show
seq and size, the reassembled object its own row), the sessions followed (stations, start UTC, length, the
waveform/rate last heard, frames copied, frames missed, on the air / ended and why), the stations heard
(callsign, last heard UTC, best SNR, frames, last waveform/rate), channel activity from the monitor's own carrier
sense against its last decode ("busy, not decoded yet" is a signal it cannot read), Clear, Follow tail, Show
frames and Save log (the log as shown, one line per row with the UTC date and time, to a new
`ultra_monitor_<YYYYMMDD_HHMMSS>Z.txt` in the receive directory; the text is built on the render thread,
bounded by the 5000 rows kept, and written by `MonitorLogFile` on a thread of its own - the render loop never
waits on the disk). The waterfall is fed as before.

**UTC and copy quality** (2026-12-07). Every event carries the UTC its audio was heard (`MonitorEvent::utc_ms`):
`MonitorRunner` maps audio time to the wall clock each block - the block's last sample arrived the ring's
backlog before the newest one pushed, which arrived about now (`utcOfAudioMs`, `src/gui/modem/monitor_utc.hpp`)
- so a sound card's ppm offset never accumulates; one formatter (`utcClock`, pure arithmetic) serves the GUI,
the saved log, the TNC lines and the console. `MonitorCopyTally` (`monitor_traffic.hpp`, on the monitor's
thread) stamps each frame of a followed session, and its end, with the session's copy: frames decoded (both
directions), and DATA sequence numbers proven sent and not decoded. A sender numbers DATA frames consecutively
within a move era (a move-epoch bump rewinds and re-uses seqs, or skips abandoned ones: a new era), so a seq
between two heard in one era was on the air; what came before the first or after the last frame heard is not
known and not counted (the move epoch is not reset with the sequence numbers, so even "the first era starts at
0" cannot be proven). A resend that fills a gap removes it; a gap `kMaxWindow` behind the newest seq or below an
EPOCH_REBASE frame is final. Not counted: missed control frames (nothing numbers them) and burst members a
descriptor announced but the monitor did not decode (MonitorStation reports decoded members only). The station
reports a session's end before the frame that ended it, so the end is stamped after the block's events
(`closeEnded`) and carries that frame too. Status line:
"MONITORING (never transmits)"; Connect is disabled.

**TNC.** `MONITOR ON|OFF` (docs/TNC_INTERFACE.md, "Monitoring the frequency"): `WRONG` while connected, calling
or disconnecting; while on `CONNECT` and `LISTEN ON|ASK|CQ` are `WRONG`; events as `MONITOR ...` lines on the
command port (`src/tnc/tnc_monitor.{hpp,cpp}`), `MONITOR LOST` when the monitor fell behind; never another
station's bytes on the data port. A new host connection turns it off; the console's `/monitor on|off` restores it.

#### Step 6 as built: intercepted files (2026-12-07, INV-MONITOR-INTERCEPT-001)

Amateur traffic is sent in the clear by rule and listening is ordinary practice, so the monitor now keeps a file
it hears, rebuilds it byte-exact and checks it with the sender's own CRC32 - integrity against the channel, not
authentication: anyone can transmit, forge a callsign and compute a CRC32. Everything that saves, names, bounds or
shows the file is the station's own hardened code (INV-OFFAIR-001, `src/protocol/off_air_file.hpp`,
`include/ultra/display_safe.hpp`), the same for the monitor, the GUI's and the TNC's receive.

**Kept bytes** (`MonitorTraffic`, on the monitor's thread). A transfer whose FILE_START was heard keeps its
chunks offset-addressed as disjoint blocks (`keepBytes`: an in-order chunk grows its block in place, so a file
costs its own size; bytes already held win). Chunks ahead of their FILE_START are staged within the station's
own bound (`FileTransferController::MAX_PRESTART_STAGE_BYTES`, 256 KiB), for one transfer a direction (the
newest, as at the station: `stageOnly`). Bounds: 16 MiB - 1 per transfer (`kFileTransferMaxBytes`; a chunk past it
fails the transfer, bytes past the declared size are dropped, a compressed stream whose last chunk ends past the
declared size fails: `compressedOverrun`) and 64 MiB held across all transfers in progress (`kMaxHeldFileBytes`):
past it the least recently heard other transfer ends incomplete, its bytes released.

**Finalize** mirrors `FileTransferController::checkAndFinalizeReceive`: complete when every byte of the size is
held (sent as it is) or every byte up to the last chunk's end (compressed: its length on the air is known only
from the chunk without MORE_FRAG). Then inflate (COMPRESSED) with the output capped at the declared size - a
decompression bomb never gets more than the file it claims to be (the station's own cap since the same day:
BUG-STATION-RX-DECOMPRESS-CAP; a conforming sender's deflate output inflates to exactly its size) - the size
checked, and the CRC32 (`protocol::fileCrc32`, the one function the sender, the station and the monitor share)
against FILE_START's. One final report per transfer, four states (`MonitorEvent::FileState`): Receiving (bytes
heard / size, holes), CRC OK (`Verified` in the code: the bytes leave with the event, `file_data`), CRC FAIL
(`Failed`: the CRC, the size or the inflate said no: why), Incomplete (the session ended, a new session between the two began, the sender
started its next file, or the memory bound dropped it: how much was heard and how many holes - a compressed
transfer whose last chunk was never heard has an unknown length on the air, `heard=N/?`, and its missing tail
counts as one more hole once the transfer is over). Data slots held
behind a missed frame are offset-addressed bytes all the same: a direction's close flushes them into the file
before it counts what is missing. A late resend of a finished transfer reports nothing more.

**Names are untrusted** (`protocol::sanitizeOffAirFileName`, `src/protocol/off_air_file.cpp`, shared with the
station's receive). The basename after the last `/` or `\`; every character outside `[A-Za-z0-9._ -]` becomes one
`_` (controls, NUL, tabs, `:`, `<>"|?*`, every non-ASCII character - bidi overrides, zero-width and look-alike
characters included -, each byte that is not UTF-8); dot runs and space runs collapse (padding cannot push a real
extension out of sight); leading dots, dashes and spaces and trailing dots and spaces go (the sender's
`photo test.jpg` keeps its space); a Windows device name (CON, PRN, AUX, NUL, COM0-9, LPT0-9, any case, with or without an extension) gets a `_`
prefix; at most 100 bytes, an extension of up to 16 kept; an empty result is `file`. The saved name is
`<UTC>_<FROM>-<TO>_<name>` (`interceptedFileName`; a hash `#ABCDEF` becomes `0xABCDEF`). `writeInterceptedFile` is
`protocol::writeOffAirFile`: it refuses any name with a separator, a leading dot or a NUL, creates the file
exclusively (`O_CREAT|O_EXCL`; Windows `_O_EXCL`), adding `_1` .. `_1000` before the extension until a name is free
(never an overwrite, no check-then-open race), mode 0644, and marks it downloaded from an untrusted source (macOS
`com.apple.quarantine`, Windows `Zone.Identifier` ZoneId=3). Unit-tested on hostile names (CTest `OffAirSafety`,
`MonitorTraffic`). Executable and script types are flagged in the Files table (`[executable]`, a warning tooltip);
nothing is ever opened.

**Never the render loop's or the TNC tick's disk.** `MonitorFileSaver` writes on a thread of its own (started
on the first save; its destructor finishes the queue). The GUI Monitor window has a Files table (UTC,
from -> to, name, size, heard %, state, Save / View): Save writes to `<receive dir>/monitor/`; View shows the
first 64 KiB of a text file (strict UTF-8, controls only tab/LF/CR/FF, `looksLikeText`) as plain text, escaped
(`displaySafeText`: a bidi or zero-width character shows as `\uXXXX`), lines past 1024 bytes cut, read-only in a
child window opened over the log (never over the Files table); a file that is not text has no View. "CRC OK" is
explained where it is shown (tooltips, the View subtitle): integrity only, the sender is not authenticated,
callsigns can be faked. "Auto-save intercepted files" (off by default, `AppSettings::monitor_auto_save_files`,
`[FileTransfer] monitor_auto_save`) saves each CRC OK file as it completes, at most 64 MiB an hour
(`kOffAirAutoSaveBytesPerHour`; past it a row says auto-save is paused, Save still works). The window keeps at most
256 files and 64 MiB of CRC OK bytes (the oldest released first). Dev flag `--monitor-auto-view` opens View on the
first CRC OK text file (screenshot proofs).

**TNC.** `MONITOR FILE` lines carry the state: `receiving heard=N/M holes=H size=S <name>`,
`complete crc=ok|fail size=S <name>`, `incomplete heard=N/M holes=H size=S <name>`. `MONITOR SAVE <dir>|OFF`
(opt-in; the rest of the line is the directory) writes CRC OK files there with the same writer and the saver
thread, within the same hourly budget, and reports `MONITOR SAVED <utc> <from> <to> <path>` or `MONITOR SAVEFAIL ...`; a new host
connection clears it. Never another station's bytes on the data port. Console: `/monitor save DIR|off`.

**prx.** `ultra prx --monitor [--save-files DIR]` prints one machine line per final file state
(`intercept <crc-ok|crc-fail|incomplete> from= to= heard= holes= size= saved= <name>`, the name escaped), closes
every transfer at the recording's end, and writes CRC OK files to DIR. `tools/monitor_qso_gate.sh` runs it with
`--save-files` and compares the intercepted file's sha256 with the sent file's; `gui_qso_scenario.sh
--file-path PATH` sends a real file (the default payload unchanged).

**Measured (2026-12-07, the final build).** The interception gate (two GUI stations, `ultra prx --monitor
--save-files` on a third path, CFO 7.3 Hz, seeds 42 and 44): a 5345-byte text file on wideband AWGN 20, Good 10,
Moderate 15 and 500 Hz AWGN 20 (`--rx-filter 1250-1750`), 886 bytes on MC-DPSK at AWGN -3 dB, 4 KB of random binary
on wideband AWGN 20 - all 11 runs `crc-ok`, every byte on the air heard, 0 holes, the saved file's sha256 the sent
file's, each written 0644 and quarantined. TNC `monitor_file`: `complete crc=ok`, the saved bytes exact. GUI
three-station smoke: the Files table and View on the monitor, auto-saved bytes exact, nothing transmitted; a shell
script named `notes<U+202E>txt.sh` shows as `notes\u202Etxt.sh [executable]`, its zero-width space and RLO as
`\u200B` / `\u202E` in View, saved as `notes_txt.sh`. At ITU Good 5 dB the monitor copied under half of a
file the station received whole (both seeds `incomplete`, BUG-MONITOR-INTERCEPT-GOOD5-COPY): its own path, not its
decoder - the same run's audio at BRAVO, through the monitor, copies the file whole (`crc-ok`); ALPHA's OFDM groups
reached the monitor 1.5-5 dB weaker over the noise than BRAVO (independent ITU Good fades). A listener has no ARQ of
its own; the report stays honest.

## Simulator fidelity for the gate

`ota_simulator` takes up to 16 stations, so a third, listen-only GUI station can join a `gui_qso_scenario.sh` QSO.
Two gaps made that test unfaithful; both closed 2026-12-07 (step 3 below, INV-SIM-PATH-001):
1. **CFO is per receiving station** (`--lobby-rx-cfo-hz BRAVO:+D,ALPHA:-D`): a third station would hear both ends
   at one offset. Real radios each have a dial error e_i; station j hears station i at e_i - e_j. The model needed:
   a per-station dial offset applied at TX (+e_i) and RX (-e_j); `--cfo-hz D` maps to e_ALPHA = +D/2,
   e_BRAVO = -D/2 (ALPHA still hears -D, BRAVO +D).
2. **Fading is per receiving station**: the monitor would hear both ends through one fading process. Real paths
   A->M and B->M fade independently; a per-path channel is the faithful model.

## Gates

- **Corpus (file, no live run)**: the monitor over each corpus recording vs the station's own decodes - DATA frames
  per case (target: the 159/160 the air-only replay reaches) and no false frames.
- **Mixed-audio live gate** (built 2026-12-07, `tools/monitor_qso_gate.sh`): `gui_qso_scenario.sh` with a third
  listen-only station (per-station dial offsets, both ends at different CFOs, its own fading path from each): the
  share of the two stations' frames the monitor decoded, per direction, waveform and channel, multi-seed; the QSO
  itself unchanged (the monitor never transmits).
- CTest: the follower's action derivation (CONNECT / CONNECT_ACK / DISCONNECT -> actions), the per-direction CRC
  filter, and the TNC command's refusals.

## Steps 1-2 as built and measured (2026-12-07)

**What a one-direction listener needs (measured).** Each corpus recording is ONE station's input: bravo's holds
only ALPHA's transmissions (PING, CONNECT, DATA, DISCONNECT), so a monitor on it hears the CONNECT but never the
CONNECT_ACK. The replay corpus (16 sessions) was replayed with bravo's journal cut to the air of that one direction -
`session.state` only, plus what the CONNECT can tell, added at the connect time - and the DATA frames counted
against the full-journal replay (281):

| bravo journal kept | DATA frames |
|--------------------|-------------|
| connected / disconnected only | 177 |
| + PHY mask (the CONNECT's capability) | 177 |
| + handshake confirmed at connect | 238 |
| + PHY mask + handshake confirmed | 238 |
| + waveform OFDM (wideband) / OFDM 500 Hz (500 Hz call) | **266** |
| + waveform MC-DPSK (wideband) / OFDM 500 Hz | 265 |

- The 500 Hz sessions need the waveform (0 of 30 frames without it; a 500 Hz call is told by its chirp, and the
  corpus's forced sessions also name it in the CONNECT).
- A receiver whose handshake is still pending lost the session's first group (wideband AWGN 3 dB 9 of 33, Good 5 dB
  10 of 20): the station confirms on the first CRC-valid frame from the initiator, which it decoded knowing the connect
  pick; without the pick that first group does not decode. So the follower confirms at the CONNECT (a monitor answers
  no CONNECT retry, the reason the station keeps it pending).
- OFDM vs MC-DPSK as the wideband guess: equal within a frame (266 / 265; the MC-DPSK sessions decode on the dual-listen
  listener either way): OFDM, the wideband default of a session.
- A first follower that also replayed the receiver's waveform crossings (crossing on each dual-listen observation)
  decoded 9 of 33 on wideband AWGN 3 dB (a session that started on MC-DPSK and crossed up to OFDM): removed. The
  dual-listen pair carries the crossings, as the air-only replay had shown.

**Corpus gate (`ultra prx --monitor` over both recordings of each case; frames matched by the FNV-1a 64 of their
bytes as multisets; burst pad members - seq 0xFFFE, addressed to the pad callsign - are not traffic and are not
reported, so they are left out of the station's count too):**

| case | station | one-way replay bound | monitor | matched | monitor-only |
|------|---------|----------------------|---------|---------|--------------|
| mc_awgn-5 | 23 | 23 | 23 | 23 | 0 |
| mc_good-3_cfo7 | 23 | 23 | 23 | 23 | 0 |
| nb_awgn0 | 9 | 9 | 9 | 9 | 0 |
| nb_awgn20_cfo7 | 6 | 6 | 6 | 6 | 0 |
| nb_good10 | 8 | 8 | 8 | 8 | 0 |
| nb_moderate20 | 6 | 4 | 4 | 4 | 0 |
| wb_awgn20_cfo7 | 8 | 8 | 8 | 8 | 0 |
| wb_awgn3 | 33 | 33 | 33 | 33 | 0 |
| wb_dip0 | 14 | 14 | 14 | 14 | 0 |
| wb_good10_cfo7 | 14 | 14 | 14 | 14 | 0 |
| wb_good20_cfo7 | 12 | 12 | 12 | 12 | 0 |
| wb_good20_s42_desc_lost_switch | 29 | 18 | 18 | 18 | 0 |
| wb_good5 | 19 | 18 | 18 | 18 | 0 |
| wb_good5_s44_misses | 59 | 59 | 59 | 59 | 0 |
| wb_moderate15 | 8 | 8 | 8 | 8 | 0 |
| wb_poor15 | 8 | 7 | 7 | 7 | 0 |
| **total** | **279** | **264** | **264** | **264** | **0** |

The monitor decodes exactly the frames the one-direction replay bound does (the same frames, not only the same
count), with no false frame. The 15 below the station: 11 in the descriptor-lost case (groups whose descriptor was
lost decode at the rung the station's own tone ACK commanded - the RX rung prior, INV-DESC-RUNG-PRIOR-001; a monitor
would need to hear and decode the receiver's tone ACKs, which only the station's own transmission arms today), and
4 first-group frames (500 Hz Moderate 2, wideband Good 5 dB 1, Poor 1) that decode only with the connect pick, which
is in the CONNECT_ACK - the other direction. With both directions heard (the two-direction air-only replay with the
pick: 159 of 160) these are expected back; that is the mixed-audio gate of step 3.

**Found, not changed.**
- BUG-CONNECTED-DATAMODE-OVERTAKEN (fixed 2026-12-09, `docs/KNOWN_BUGS_FIXED.md`): a data mode applied to a connected OFDM receiver AFTER `setConnected` is overtaken by the one `setConnected`
  queued: `ModemEngine::setDataMode` (connected OFDM) goes through `StreamingDecoder::setConnectedOFDMMode`, while
  `setConnected` queued the engine's idle modulation (DBPSK) on the descriptor channel
  (`StreamingDecoder::setDataMode` -> `pending_descriptor_*`), and `processBuffer` applies the descriptor channel
  after the connected mode (`streaming_decoder.cpp:565-567`, `applyPendingDescriptorDataMode` at `:1399`): the receiver runs
  DBPSK -> QPSK R1/4 until the first group's descriptor. The station (Waveform -> CONNECTED -> DataMode) has the same
  order; every session group carries a descriptor, so the corpus does not see it - a lone frame without one does
  (the MonitorStation CTest sets the data mode first).
- `Connection::peerSilentLinkLostMs`'s constants (4 rounds, 180 s) are function-local and the retry limits (15 for
  OFDM) are set inline in `configureArqForCurrentDataMode`; the monitor mirrors them
  (`SessionFollower::linkLossHorizonMs`) until they move to `connection_policy`.
- The responder's journal records `handshake.confirmed` only from its GUI log (`source: gui_log`).

**Hearing both stations (step 3, done below).** The corpus has one direction per recording. On mixed audio each direction
receiver also hears the other station: its frames fail that receiver's direction CRC (CTest `MonitorStation`: a
compact frame decodes only in its own direction's receiver, OFDM and MC-DPSK), but every delivered frame moves the
receiver's peer CFO (`peer_cfo_hz_`, set in the decoder frame callback of `ModemEngine::wireDecoderCoreCallbacks`,
`modem_dual_listen.cpp:78`, before any address test) and control frames (v2, not address-seeded) decode in both - so per-direction CFO isolation is to
be proven on the mixed-audio gate. OTASim's CFO and fading are per receiving station (above).

## Step 3 as built and measured (2026-12-07)

**Simulator (INV-SIM-PATH-001).** OTASim renders every sender->receiver pair as its own path
(`SessionConfig::pathConfig(i, j)`): its own Watterson realisation (stream `channel:path:<i>><j>`, no noise), dial
offset dial(i) - dial(j), clock offset clock(i) - clock(j), the sender's PA and the SNR profile; a receiver sums its
paths, adds its noise floor ONCE (on the path of the first sender whose offsets match the configured peer's, stream
`channel:rx:<j>` as before), then its IF filter and level. Dials and clocks are per station (`--lobby-dial-hz`,
`--lobby-dial-profile-scale`, `--lobby-clock-ppm`); `gui_qso_scenario.sh --cfo-hz D` maps to ALPHA +D/2, BRAVO -D/2
(ALPHA still hears -D, BRAVO +D), `--clock-ppm P` to ALPHA -P/2, BRAVO +P/2, `--cfo-profile` to dial-profile scales
+-0.5. A listener (`--lobby-listener ID=FILE`, `SessionContext::registerListener`) hears like a station, cannot
transmit, and OTASim writes its audio as raw float32 each tick; `gui_qso_scenario.sh --monitor-listener[=DIAL_HZ]`
adds one (MONITOR, dial 4.1 Hz by default: it hears ALPHA at -0.45 Hz and BRAVO at -7.75 Hz at `--cfo-hz 7.3`) to
OUT/monitor_rx.f32 at the gate's SNR definition. Two-station equivalence: the old per-receiver chain vs the new
per-path `SessionContext` on the same inputs (AWGN + PA + level + clock, Good + dial, Moderate + dial profile, Poor +
IF + VOX + SNR profile): 24 of 24 receive streams bit-identical; CTest `SessionPaths` keeps that, plus: a listener
changes nothing the stations hear and cannot transmit, each sender reaches it at its own offset (1010 / 990 / 985 /
975 Hz tones), through independent fades (envelope correlation 0.17 vs 1.00 on one path), over one noise floor.

**Gate.** `tools/monitor_qso_gate.sh --out DIR [gate args]` runs `gui_qso_scenario.sh --record --monitor-listener`,
replays each station's recording with `ultra_replay` (the replay corpus's reference for what that station decoded),
runs `ultra prx --monitor OUT/monitor_rx.f32`, and scores per direction: DATA and control frames matched by FNV-1a 64
of the frame bytes as multisets; a frame only the monitor decoded is a resend twin (the station decoded that type and
seq in another transmission), sent (the sender's log sent that DATA seq or control type), else UNEXPLAINED; a station
frame reported under the wrong sender is MISATTRIBUTED. `--score-only DIR --tag T` re-decodes the same audio with
another binary (`MONITOR_GATE_ULTRA`): monitor A/Bs need no live run. Matrix (seeds 42 and 44; files 4 KB, 8 KB at
AWGN 20; 500 Hz forced with a 1250-1750 Hz IF filter; MC-DPSK by auto selection at -3 dB):

| case | seed | rung | bps | A>B DATA matched/station | control matched/station A>B, B>A | monitor-only (resend/sent) | false |
|---|---|---|---|---|---|---|---|
| mc_awgn-3 | 42 | MC-DPSK | 50 | 89/89 | 1/1, 1/1 | 0 | 0 |
| mc_awgn-3 | 44 | MC-DPSK | 50 | 89/89 | 1/1, 1/1 | 0 | 0 |
| nb_awgn20_cfo7 | 42 | 64QAM R3/4 | 500 | 9/9 | 1/1, 1/1 | 0 | 0 |
| nb_awgn20_cfo7 | 44 | 64QAM R3/4 | 510 | 9/9 | 2/2, 1/1 | 0 | 0 |
| nb_awgn20 | 42 | 64QAM R3/4 | 510 | 9/9 | 1/1, 1/1 | 0 | 0 |
| nb_awgn20 | 44 | 64QAM R3/4 | 510 | 9/9 | 1/1, 1/1 | 0 | 0 |
| nb_good10 | 42 | QPSK R3/4 | 250 | 9/11 | 1/1, 0/1 | 1 | 0 |
| nb_good10 | 44 | 8QAM R2/3 | 340 | 10/13 | 0/1, 1/1 | 0 | 0 |
| wb_awgn20 | 42 | 16QAM R2/3 | 2550 | 14/14 | 2/2, 1/1 | 0 | 0 |
| wb_awgn20 | 44 | 16QAM R2/3 | 2550 | 14/14 | 2/2, 1/1 | 0 | 0 |
| wb_good10_cfo7 | 42 | QPSK R1/2 | 840 | 20/20 | 2/2, 1/1 | 2 | 0 |
| wb_good10_cfo7 | 44 | QPSK R1/2 | 930 | 15/15 | 1/1, 1/1 | 3 | 0 |
| wb_good10 | 42 | QPSK R1/2 | 850 | 20/20 | 1/1, 1/1 | 2 | 0 |
| wb_good10 | 44 | QPSK R1/2 | 950 | 15/15 | 2/2, 1/1 | 2 | 0 |
| wb_good5 | 42 | QPSK R1/2 | 610 | 17/25 | 1/2, 0/1 | 9 | 0 |
| wb_good5 | 44 | QPSK R1/2 | 330 | 23/34 | 1/1, 1/1 | 18 | 0 |
| wb_moderate15 | 42 | QPSK R2/3 | 1120 | 12/12 | 1/1, 1/1 | 1 | 0 |
| wb_moderate15 | 44 | QPSK R2/3 | 1390 | 12/12 | 2/2, 1/1 | 0 | 0 |

The QSO is untouched by the listener (every run PASS; goodput as without it). Misses are the monitor's own path:
wideband Good 5 dB (17 of 25, 23 of 34) - the groups it lost read 1.4-1.8 dB broadband SNR at the right CFO with
their descriptor decoded; 500 Hz Good 10 dB - flat fades (a 500 Hz channel has no frequency diversity). The
monitor-only frames there are the same frames' other copies (resends the station needed, the monitor did not).

Two-way message sessions (`--cfo-hz 7.3 --message-only --message-count 4 --message-vary-len --reply-message ...`:
ALPHA's messages, a TURN_REQUEST / TURNOVER, BRAVO's reply, DISCONNECT), seeds 42 and 44 plus 45-48 on wideband
Good 10 and 45-46 on Moderate 15:

| case | seed | rung | A>B DATA | B>A DATA | control A>B, B>A | monitor-only | false | before the CFO isolation |
|---|---|---|---|---|---|---|---|---|
| mc_awgn-3_bidi_cfo7 | 42 | MC-DPSK | 2/2 | 1/1 | 2/2, 2/2 | 0 | 0 |  |
| mc_awgn-3_bidi_cfo7 | 44 | MC-DPSK | 2/2 | 1/1 | 2/2, 2/2 | 0 | 0 |  |
| nb_awgn20_bidi_cfo7 | 42 | 8QAM R2/3 | 4/4 | 1/1 | 2/2, 3/3 | 0 | 0 |  |
| nb_awgn20_bidi_cfo7 | 44 | 8QAM R2/3 | 4/4 | 1/1 | 2/2, 2/2 | 1 | 0 |  |
| nb_good10_bidi_cfo7 | 42 | QPSK R2/3 | 0/4 | 0/1 | 1/2, 1/2 | 0 | 0 |  |
| nb_good10_bidi_cfo7 | 44 | QPSK R3/4 | 0/4 | 0/1 | 2/2, 1/2 | 0 | 0 |  |
| wb_awgn20_bidi_cfo7 | 42 | QPSK R1/2 | 4/4 | 1/1 | 2/2, 3/3 | 0 | 0 |  |
| wb_awgn20_bidi_cfo7 | 44 | QPSK R1/2 | 5/5 | 1/1 | 2/2, 2/2 | 0 | 0 |  |
| wb_good10_bidi_cfo7 | 42 | QPSK R1/4 | 7/7 | 1/1 | 2/2, 2/2 | 1 | 0 |  |
| wb_good10_bidi_cfo7 | 44 | QPSK R1/2 | 4/4 | 1/1 | 2/2, 2/3 | 2 | 0 |  |
| wb_good10_bidi_cfo7 | 45 | QPSK R1/2 | 6/6 | 1/1 | 2/2, 2/2 | 3 | 0 |  |
| wb_good10_bidi_cfo7 | 46 | QPSK R1/4 | 10/11 | 1/1 | 2/2, 2/2 | 0 | 0 | base: B>A DATA 1/1, B>A ctrl 1 |
| wb_good10_bidi_cfo7 | 47 | QPSK R1/4 | 12/12 | 1/1 | 2/2, 2/2 | 1 | 0 |  |
| wb_good10_bidi_cfo7 | 48 | QPSK R1/4 | 12/16 | 0/1 | 2/2, 2/2 | 1 | 0 | base: B>A DATA 1/1, B>A ctrl 2 |
| wb_moderate15_bidi_cfo7 | 42 | QPSK R1/2 | 5/5 | 1/1 | 2/2, 2/2 | 1 | 0 |  |
| wb_moderate15_bidi_cfo7 | 44 | QPSK R1/2 | 6/6 | 1/1 | 2/2, 2/2 | 0 | 0 |  |
| wb_moderate15_bidi_cfo7 | 45 | QPSK R1/2 | 5/5 | 1/1 | 2/2, 3/3 | 0 | 0 |  |
| wb_moderate15_bidi_cfo7 | 46 | QPSK R1/2 | 4/4 | 1/1 | 2/2, 2/2 | 1 | 0 |  |

**Found and fixed.**
- **Cross-direction CFO** (BUG-MONITOR-CROSS-DIRECTION-CFO, INV-MONITOR-CFO-001). Each direction receiver took the
  other station's offset: its chirps voted in the session reference (two agreeing ones step it, INV-CFO-007), its
  v2 control frames decoded and certified their CFO through the step hypothesis, every delivered frame moved the
  peer CFO. ALPHA's TURNOVER read +1.0 / -1.2 / -7.7 Hz, BRAVO's reply -9.4 / -4.7 Hz. Now a frame decoded from
  station S checkpoints the session CFO state of the receiver that hears S and restores every other followed
  receiver to its checkpoint. Same audio before / after: frames more than 1 Hz from their sender's offset 17 of 136
  -> 7 (mean 0.55 -> 0.32 Hz; the 7: MC-DPSK reports carry the decode CFO, Moderate handshake chirp phantoms, one
  faded LTS reading); one-way runs identical. The checkpoint is taken when ANY receiver decodes the sender's frame,
  not only when its own receiver does: on a half-duplex channel the air just heard was that sender's, and its
  receiver keeps what the sender's frames it did not decode taught it (checkpointing on its own decodes only made
  no measured difference on this matrix).
- **CONNECT_ACK lost to the monitor's fade** (BUG-MONITOR-CONNECT-ACK-MISSED-NO-RECEIVER): the initiator's receiver
  stayed CONNECTING all session. The first frame past the handshake now connects it (waveform, PHY mask, connected,
  confirmed; the pick unknown). 500 Hz Good 10 dB seed 42: BRAVO's DISCONNECT decoded in its own direction.

**Found, open.**
- BUG-MONITOR-FOREIGN-DESCRIPTOR: descriptors carry no identity; a direction receiver adopts the other station's
  group, can no longer sync its members at its own sender's CFO, and the group never finalizes - its sender's next
  lone frame is dropped as an unarmed member (seed 48: BRAVO's reply, EVM 6.7 dB at the right CFO, "[HEADNULL] ...
  group not armed"). Before the isolation the contaminated CFO synced and finalized the foreign group: +1 / -1
  frames over the two-way runs.
- BUG-MONITOR-LONE-FRAME-NO-PICK: without the CONNECT_ACK the rung of a lone (descriptor-less) DATA frame is unknown -
  500 Hz Good 10 dB two-way, both seeds: 0 DATA frames either way.
- BUG-STALE-GROUP-EATS-LONE-FRAME: the HEADNULL routing ignores the declared group's air span (the station may share
  it; measure first).
- Not isolated yet: the burst descriptor state (above), SCO (the matrix ran at 0 ppm). The monitor decodes no tone
  ACK, so it has no RX rung prior (the 11 corpus frames of the descriptor-lost case).

## Step 5 as built and measured: joining mid-QSO (2026-12-07)

**The problem.** Steps 1-4 follow a session from its CONNECT (or its CONNECT_ACK). A monitor that tunes in mid-QSO,
or loses the handshake to its own fade, knows neither station's address: compact OFDM DATA frames carry none (their
turbo CRC-32C is XORed with the direction's seed, INV-OFDM-FRAME-001), and nothing created receivers for a pair heard
only in control frames.

**What the air gives.** (1) Control frames (TURNOVER, TURN_REQUEST, DISCONNECT, ...) and v2-layout frames carry both
hashes in a plain-CRC header. (2) A compact DATA frame that converges in the turbo decoder carries its own seed:
s = crc32c(info) XOR the transmitted CRC - and its 8-byte header carries a CRC-16 XOR s's low 16 bits, a length, and
a PRBS pad after the payload: three checks on s from the frame itself. (3) Burst descriptors carry the group's rung;
a lone frame carries none.

**Design.**
- Scouts (`MonitorStation::makeScout`): a wideband OFDM receiver (dual-listen: its MC-DPSK decoder beside it) and a
  500 Hz one, connected with no session. They decode every session's control frames and descriptors, and compact
  DATA frames against a seed book (`MonitorSeedBook`: both directions of every followed session plus the directions
  known by seed alone), solving the seed of the frames none verifies (`ofdm_frame::decodeSeedSearch`;
  `turbo::DecodeOptions::extra_crc_seeds`, `solve_crc_seed`). A solved seed is a CANDIDATE, a failed decode for the
  receiver. They hear every transmitter on purpose: no CFO is certified across frames (`MonitorCfoPrior::Always`).
- Confirmation (INV-MONITOR-SEED-001, `noteSeedCandidate`): a known direction's seed; the seed of a pair heard
  together; or a second candidate of the seed with another sequence number. The last is a direction known by its
  seed alone, shown under placeholder addresses `?N` until a frame names the pair (`Identified`: the GUI window, the
  TNC `MONITOR IDENT` line and `MonitorTraffic` move what was shown to the stations).
- Joining by hashes: any frame naming two stations that are not followed opens their session (`joinSession`,
  `SessionStart` with `joined`): both direction receivers connected on the frame's waveform (500 Hz when the 500 Hz
  scout heard it), the PHY mask the default capabilities negotiate, no pick. A pair whose session ended within the
  close timeout is not reopened by its repeated close.
- Without a reference CFO (a receiver created fresh: joined, or connected on a missed CONNECT_ACK), the LTS pair's
  prior is uniform over its unambiguous range, +-1/(2T) (`MonitorCfoPrior::WithoutReference`,
  `OFDMChirpWaveform::setCfoPriorUninformed`) - the dual-chirp phantom prior a station uses assumes a chirp it never
  heard.
- Rung ladder (BUG-MONITOR-LONE-FRAME-NO-PICK, `recoverLoneFrameAtMonitorRungs`): a receiver that has not heard the
  pick (a DataMode action), and the scouts, re-demodulate a failed lone frame with LTS evidence at the session
  ladder's rungs (`coherentRungLocallyEnabled`, each at `receiverRateCommandCandidateCWCount`); rungs sharing a
  constellation, pilot grid and frame length share one demodulation; a CRC decides; a rung that decodes stays in use.
  Bound per lone frame: <= 7 demodulations (+1: a ladder that finds nothing demodulates the frame at the rung in use
  again, so the recoveries after it and the frame's report read that frame's measurements, as a station's rung trial
  falls back) and <= 7 turbo decodes wideband (plus the lone-rate retry's same-grid lower rates), <= 10 at 500 Hz.
  The frame must be acquired first: while the ladder is on, the frame-structure search tests every pilot grid of the
  ladder too (`setStructureLadderPilotSpacings`; today the 5- and 8-symbol grids, one more template in the
  detector's union bound). Without it a 500 Hz QPSK R2/3 frame (8-symbol grid) was never found by a receiver at the
  control grid - the ladder alone left `nb_good10_bidi_cfo7` at 0 DATA frames.
- Foreign burst groups (BUG-MONITOR-FOREIGN-DESCRIPTOR): when any receiver decodes a frame from station S, the
  followed receivers that do not hear S drop a burst group they hold (`abandonBurstGroupForMonitor`, the overflow
  path's reset) - the descriptor they took was S's.
- `seq` shown only where the builder sets it from ARQ state (`monitorFrameSeqMeaningful`): DATA, ACK / NACK (not the
  close's sentinel), MODE_CHANGE, BURST_HEADER.

**Measured** (2026-12-07). The monitor tuned in at T (`ultra prx --monitor --start T`): just after the first DATA
frame (t1), at 25 % and at 50 % of the recording. Coverage = the full-follow monitor's frames from T on (same
binary, same audio) that the late monitor also shows; every late frame is checked against the stations' own decodes
and the full-follow monitor (by id, by its re-keyed id once identified, or a placeholder frame by its address-free
id).

| class | corpus (one station's recording; DATA frames) t1 / 25 % / 50 % | mixed audio (both stations; all frames) t1 / 25 % / 50 % |
|---|---|---|
| wideband AWGN | 32/35 · 38/41 · 37/38 | 34/34 · 48/52 · 38/42 |
| wideband Good | 111/116 · 124/129 · 84/105 | 169/172 · 226/240 · 142/162 |
| wideband Moderate / Poor | 6/6 · 15/15 · 14/15 | 47/47 · 64/70 · 48/54 |
| 500 Hz | 16/20 · 27/27 · 19/23 | 70/70 · 85/92 · 60/69 |
| MC-DPSK | 0/44 · 0/43 · 0/28 | 4/184 · 14/158 · 4/106 |
| all | 523 of 685 (76.4 %; 91.8 % without MC-DPSK) | 1053 of 1552 (67.8 %; 93.4 % without MC-DPSK) |

False frames: 0 - every late frame explained (mixed audio: 0 unexplained, 0 misattributed over 106 late runs; the
corpus's one "unexplained" frame, in two cuts of `wb_awgn3`, is a DISCONNECT ALPHA's log shows it sent that BRAVO's
own decoder missed). Candidate seeds, with the monitor's debug log on all 68 recordings tuned in at 25 %: 68 of 68
carry the true direction seed (`sessionCrcSeed(ALPHA, BRAVO)` = 11B15060); 10 minutes of noise: no decode
attempt, no candidate; CTest `MonitorJoin`: 600 noise blocks 0 converged, 960 frames on the waterfall 536 true
candidates / 0 false, another session's frames never verified with this session's seeds. Full follow (the monitor
from the start): corpus gate 264 -> 275 of 281 station DATA frames, 0 false; mixed audio A>B 487 -> 494 / 524,
B>A 15 -> 18 / 18. CPU (user time / audio time, one prx run, Apple Silicon): step 4 0.159 / 0.131 / 0.133, join
off 0.141 / 0.138 / 0.133, join on 0.241 / 0.230 / 0.256 (MC-DPSK Good -3 dB 258 s, wideband Good 5 dB 183 s,
wideband Good 10 dB two-way 56 s): the two scouts cost ~+0.1 of real time.
What is missed: MC-DPSK (BUG-MONITOR-MCDPSK-NO-JOIN: no seed solve for MC-DPSK compact frames - a session is joined
only by a frame naming the pair; FIXED 2026-12-10, the same solve on the MC-DPSK scout, INV-MONITOR-SEED-001); a group in flight at T (its descriptor and first members before T: the late
monitor shows from the next group, the 50 % cut's main loss); a direction whose frames never converge twice before
the session ends (one candidate, held, never confirmed). Messages: `MonitorTraffic`'s out-of-step rule is kept - in
a session whose start was not heard, no frame proves it begins a message, so the first message heard in each
direction is not shown, even one sent after the monitor tuned in (the GUI late-start smoke: BRAVO's reply, a single
DATA frame at seq 0, shown as a frame, not as a message). A frame at seq 0 does begin an object unless its
direction's 16-bit seq wrapped (a session's ARQ resets only at its start, `connection_session.cpp:1060`; a rewind
re-sends from the window base) - adopting that is a decision on a prior (no session sends 65536 frames one way?),
not on proof, so it is left open.

## Step 7 as built: a joined direction's first message, and remembered callsigns (2026-12-08)

**The first message of a joined direction (INV-MONITOR-TEXT-001).** Out of step, a fragment's first byte may be
content, so until 2026-12-08 the monitor showed nothing of a joined direction until one of its objects ended - the
first message each direction carried after the monitor tuned in was lost (`monitor_late`: the BRAVO reply, sent
after the join, never shown). A delivered frame whose payload reads `{0x04, id != 0}` now starts a text object
provisionally (`MonitorTraffic::deliver`); it is reassembled like any other and shown only if the whole object is
text a chat or TNC line can hold (strict UTF-8, no control but TAB / LF / CR, no DEL / C1) and its id was not
delivered; cut short (skipped seq, another move era, a binary frame, 16 MiB) or failing, it is dropped unseen and
the direction stays out of step until the next object end. Why it is sound, and the residual it leaves (a sender's
own EOT control at a fragment boundary followed by clean text): INV-MONITOR-TEXT-001.

**Remembered callsigns (INV-CALLBOOK-001).** Every frame but the handshake carries 24-bit callsign hashes only; a
monitor that tuned in after the handshake showed a station it had heard many times as `0x` and its hash. The
callbook (`src/gui/modem/callbook.{hpp,cpp}`) keeps each callsign heard naming itself in a handshake frame whose
hash is the address it came from - the monitor's CONNECT / CONNECT_ACK / CONNECT_NAK, and this station's own
sessions (its callsign and its peer's, `Connection::on_session_callsigns_` -> `StationCore`, GUI and TNC alike) -
with when it was last heard. `MonitorStation::nameOf` uses it for a hash no handshake named since the monitor
started, as `~CALL`: the GUI shows it dimmed with a tooltip ("remembered from an earlier session (matched by its
24-bit address hash)"), the TNC writes `0x<hash>~<callsign>`, `ultra prx --monitor --callbook FILE` reads one
(never writes it). A hash two remembered callsigns share names nobody. File: `callbook.txt` beside the GUI's
`settings.ini`; the TNC's `--callbook` / `callbook =` (default its per-user config directory, `none` = off). Plain
text, `CALLSIGN YYYY-MM-DDTHH:MM:SSZ` per line, read back strictly, at most 4096 kept, written by temp + rename on a
thread of its own after merging what the file holds; never in a report bundle or a log line (a count only).

## Order of work

1. Shared `applyStationAction` (replay unchanged: corpus IDENTICAL). DONE 2026-12-07.
2. `MonitorStation` + `SessionFollower` over files: `ultra prx --monitor`; the corpus gate. DONE 2026-12-07
   (264 of 279, the one-direction bound, 0 false frames).
3. OTASim per-station dial offsets; the third-station gate; per-direction CFO isolation as the gate demands. DONE
   2026-12-07 (open: BUG-MONITOR-FOREIGN-DESCRIPTOR, BUG-MONITOR-LONE-FRAME-NO-PICK).
4. GUI Monitor mode + window; TNC `MONITOR ON|OFF`; message / file reassembly display. BUILT 2026-12-07 (above,
   "Step 4 as built"; CTest `MonitorTraffic`, `TncSession`, `TncBridge`, `TncScenarioMonitor`).
5. Joining mid-QSO (seed solve + confirmation, scouts, join by hashes); BUG-MONITOR-FOREIGN-DESCRIPTOR and
   BUG-MONITOR-LONE-FRAME-NO-PICK. DONE 2026-12-07 (above, "Step 5 as built"; INV-MONITOR-SEED-001; CTest
   `MonitorJoin`, `MonitorStation`, `MonitorTraffic`, `TNCSession`).
6. Intercepted files: kept, checked by the sender's CRC32, viewed and saved (GUI, TNC `MONITOR SAVE`, prx
   `--save-files`); untrusted names sanitized, exclusive create, quarantined, never opened; the station's receive
   hardened with the same code. BUILT 2026-12-07 (above, "Step 6 as built"; INV-MONITOR-INTERCEPT-001,
   INV-OFFAIR-001).
7. A joined direction's first message (provisional text objects) and remembered callsigns (the callbook). BUILT
   2026-12-08 (above, "Step 7 as built"; INV-MONITOR-TEXT-001, INV-CALLBOOK-001; CTest `MonitorTraffic`,
   `Callbook`, `MonitorStation`, `TNCSession`).
8. The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001 rule 7, BUG-MONITOR-TONE-CONNECT-ACK). BUILT 2026-12-09: the
   follower waits for it as the initiator does (the call's CRC domain, band and longest window) and follows a
   tone it reads as the frame it replaces; shown "(tone, N ms symbols)" with the pick. CTest `MonitorStation`
   (`follower`, `tone`); 10/10 recorded calls, every other event the same (CHANGELOG 2026-12-09).
