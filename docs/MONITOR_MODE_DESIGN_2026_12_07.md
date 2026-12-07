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
must not let the other station move its CFO / SCO state:
- its session CFO reference is the CFO of the frames it decoded **from its own sender** (CONNECT or CONNECT_ACK,
  then CRC-passing DATA), set by the follower;
- a chirp it measures on a frame that then fails its direction's CRC moves nothing (INV-CFO-006 / INV-CFO-007 already
  require a CRC pass for a certified CFO to move; the follower makes the reference per direction).
Proven only by a mixed-audio gate (below); the corpus has one direction per recording.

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
files (FILE_START / FILE_DATA) by name and distinct bytes heard, offset-addressed, never written to disk. Joined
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

## Simulator fidelity for the gate

`ota_simulator` takes up to 16 stations, so a third, listen-only GUI station can join a `gui_qso_scenario.sh` QSO.
Two gaps make that test unfaithful today:
1. **CFO is per receiving station** (`--lobby-rx-cfo-hz BRAVO:+D,ALPHA:-D`): a third station would hear both ends
   at one offset. Real radios each have a dial error e_i; station j hears station i at e_i - e_j. The model needed:
   a per-station dial offset applied at TX (+e_i) and RX (-e_j); `--cfo-hz D` maps to e_ALPHA = +D/2,
   e_BRAVO = -D/2 (ALPHA still hears -D, BRAVO +D).
2. **Fading is per receiving station**: the monitor would hear both ends through one fading process. Real paths
   A->M and B->M fade independently; a per-path channel is the faithful model (later; note the gap until then).

## Gates

- **Corpus (file, no live run)**: the monitor over each corpus recording vs the station's own decodes - DATA frames
  per case (target: the 159/160 the air-only replay reaches) and no false frames.
- **Mixed-audio live gate**: `gui_qso_scenario.sh` with a third listen-only station (per-station dial offsets, both
  ends at different CFOs): the share of the two stations' frames the monitor decoded, per waveform and channel,
  multi-seed; the QSO itself unchanged (the monitor never transmits).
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
- BUG-CONNECTED-DATAMODE-OVERTAKEN: a data mode applied to a connected OFDM receiver AFTER `setConnected` is overtaken by the one `setConnected`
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

**Hearing both stations (step 3).** The corpus has one direction per recording. On mixed audio each direction
receiver also hears the other station: its frames fail that receiver's direction CRC (CTest `MonitorStation`: a
compact frame decodes only in its own direction's receiver, OFDM and MC-DPSK), but every delivered frame moves the
receiver's peer CFO (`peer_cfo_hz_`, set in the decoder frame callback of `ModemEngine::wireDecoderCoreCallbacks`,
`modem_dual_listen.cpp:78`, before any address test) and control frames (v2, not address-seeded) decode in both - so per-direction CFO isolation is to
be proven on the mixed-audio gate. OTASim's CFO and fading are per receiving station (above).

## Order of work

1. Shared `applyStationAction` (replay unchanged: corpus IDENTICAL). DONE 2026-12-07.
2. `MonitorStation` + `SessionFollower` over files: `ultra prx --monitor`; the corpus gate. DONE 2026-12-07
   (264 of 279, the one-direction bound, 0 false frames).
3. OTASim per-station dial offsets; the third-station gate; per-direction CFO isolation as the gate demands.
4. GUI Monitor mode + window; TNC `MONITOR ON|OFF`; message / file reassembly display. BUILT 2026-12-07 (above,
   "Step 4 as built"; CTest `MonitorTraffic`, `TncSession`, `TncBridge`, `TncScenarioMonitor`).
