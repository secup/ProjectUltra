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

- `StationAction` + `applyStationAction(ModemEngine&, const StationAction&)` - moved out of
  `src/replay/replay_runner.cpp` into a shared unit; replay and the monitor apply actions the same way
  (StationCore's and wireModemToProtocol's effect on the receiver).
- `SessionFollower` (one per heard session): turns heard frames into station actions for two **direction
  receivers** - one modelling each station's receiver (local = the hearing end, peer = the sender: the session
  addresses that seed the CRC, the delivery filter by callsign). Actions: on CONNECT_ACK -> connected + addresses +
  PHY mask + data mode + waveform + handshake confirmed; on DISCONNECT (or a silence timeout) -> disconnected, and the
  follower is dropped.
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
- **`ultra prx`**: the monitor over a file - replaces the brute-force receiver set (src/main.cpp).
- The GUI's developer `--monitor-ofdm` / `--monitor-ofdm-narrow` / `--monitor-mcdpsk` flags (join a fixed mode
  without a handshake) are superseded; remove them once the monitor runs (check REMOVAL_BACKLOG KEEP lists first).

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

## Order of work

1. Shared `applyStationAction` (replay unchanged: corpus IDENTICAL).
2. `MonitorStation` + `SessionFollower` over files: `ultra prx` rebuilt on it; the corpus gate.
3. OTASim per-station dial offsets; the third-station gate; per-direction CFO isolation as the gate demands.
4. GUI Monitor mode + window; TNC `MONITOR ON|OFF`; message / file reassembly display.
