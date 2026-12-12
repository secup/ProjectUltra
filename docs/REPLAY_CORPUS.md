# Replay corpus: proving a refactor decodes identically

A GUI gate run (`tools/gui_qso_scenario.sh`) is real time and not reproducible on fading channels:
the same binary and seed gave 940 and 1000 bps, because thread scheduling moves where each decode
starts. It cannot show that a refactor left the receiver's behaviour unchanged. A replay can: the
same recorded audio, fed in the same fixed blocks to the same receiver on one thread, decodes to the
same frames every time. Two builds that decode a corpus of recordings to the same frame sequences
are behaviour-neutral on that corpus.

| Piece | What it does |
|---|---|
| `tools/gui_qso_scenario.sh --record` | Records each station's RX audio at the point its modem is fed (`App::pollOtaRx`) to `OUT/<station>_rx.f32`; each station keeps its diagnostics journal in `OUT/diagnostics/<station>` |
| `tools/make_replay_bundle.sh OUT` | Turns that run into one `ultra_replay` bundle per station |
| `build/ultra_replay --bundle B --json J` | Replays a bundle through the station's receiver; `J` lists every decoded frame in order (`replay_frames`) |
| `tools/replay_corpus.sh` | Records the corpus (`--record`), fingerprints a build on it, compares two fingerprint sets (`--compare`) |

## The corpus

Kept outside git, one corpus per air format, at the directory the tree's own `replay_corpus.sh`
defaults to: `~/Projects/ultra-replay-corpus-2026-12-12/<case>/` since the low-crest OFDM LTS
(INV-OFDM-LTS-CREST-001, a wire break); `~/Projects/ultra-replay-corpus/` holds the recording for the
builds before it (`ULTRA_REPLAY_CORPUS` or `--corpus` moves it). Each case holds `alpha.zip`, `bravo.zip`, the gate's `summary.env`, `case.cmd` (the command and the
commit that recorded it) and `gate.log`. `tools/replay_corpus.sh --list` prints the cases:

| Case | Gate arguments (seed 42, hardware TX model, half-duplex radios) |
|---|---|
| `wb_awgn20_cfo7` | `--channel awgn --snr-db 20 --cfo-hz 7.3 --file-kb 2` |
| `wb_awgn3` | `--channel awgn --snr-db 3 --file-kb 2` |
| `wb_good20_cfo7` | `--channel good --snr-db 20 --cfo-hz 7.3 --file-kb 4` |
| `wb_good10_cfo7` | `--channel good --snr-db 10 --cfo-hz 7.3 --file-kb 2` |
| `wb_good5` | `--channel good --snr-db 5 --file-kb 2` |
| `wb_moderate15` | `--channel moderate --snr-db 15 --file-kb 2` |
| `wb_poor15` | `--channel poor --snr-db 15 --file-kb 2` |
| `wb_dip0` | `--channel awgn --snr-profile 0:20,20:20,21:0,51:0,52:20 --file-kb 4` (30 s at 0 dB mid-transfer) |
| `mc_awgn-5` | `--channel awgn --snr-db -5 --file-kb 1` (MC-DPSK session) |
| `mc_good-3_cfo7` | `--channel good --snr-db -3 --cfo-hz 7.3 --file-kb 1` (MC-DPSK session) |
| `nb_awgn20_cfo7` | `ULTRA_FORCE_WAVEFORM=OFDM_NARROW`, `--channel awgn --snr-db 20 --cfo-hz 7.3 --rx-filter 1250-1750 --file-kb 2` |
| `nb_awgn0` | `ULTRA_FORCE_WAVEFORM=OFDM_NARROW`, `--channel awgn --snr-db 0 --rx-filter 1250-1750 --file-kb 2` |
| `nb_good10` | `ULTRA_FORCE_WAVEFORM=OFDM_NARROW`, `--channel good --snr-db 10 --rx-filter 1250-1750 --file-kb 2` |
| `nb_moderate20` | `ULTRA_FORCE_WAVEFORM=OFDM_NARROW`, `--channel moderate --snr-db 20 --rx-filter 1250-1750 --file-kb 2` |

**Re-record after any wire-format change** (`tools/replay_corpus.sh --record`, about 45 minutes,
one gate at a time; `--case NAME` for one case): audio recorded by an older build no longer decodes
on a newer one, and every fingerprint changes. A corpus is valid for the builds that share its
air format; `case.cmd` names the commit that recorded it.

## A bundle

```
manifest.json          local_call / peer_call, initial_mode (idle MC-DPSK), audio{sample_rate,
                       rx_samples, start_t_ms, format: float32}, the gate's verdict, the build
events/session.jsonl   the station's journal, every line with "t_ms", plus "replay" events
audio/rx_48k_s16.wav   the RX samples exactly as the modem was fed (IEEE float32 despite the
                       name, which the loader requires; tools/io/wav_io.cpp reads float WAVs)
system/system.json     the recording build
logs/gui_debug.log     the station's own debug log: its live decodes, for reading divergences
```

Why the gate's `--record` and not the diagnostics recorder's own bundle: in `-sim` the GUI feeds its
modem from OTASim (`App::pollOtaRx`), which never reaches `DiagnosticsRecorder::recordRx`, so a
gate session holds no audio; and `ultra_report --create` starts a fresh recorder in its own process,
so it bundles nothing of the GUI's session.

**Timeline.** Journal lines carry a 1-second `ts_utc` only. The bundler puts every line on the GUI
log's clock (ms since `ultra_gui` started): `app.start`, `waveform.negotiated`, `session.state` and
the PONG (`ping.tx` kind pong) pair in order with the log lines written at the same call sites
(`TX drive`, `MODE_CHANGE` / `WAVEFORM_CHANGE`, `Connection state changed`, `RX PING: ... sending
PONG`); the other lines are placed through the offset those pairs bound (a 200-900 ms window, its
midpoint used - too coarse for anything the receiver reacts to: an unpaired PONG placed 470 ms early
switched bare-chirp PING reception off before the replay had classified the PING). The audio starts
at the first `[<CALL>] AudioActivity #1: ARRIVED ... total_fed=` line minus `total_fed`. What the
station's protocol did to its modem that the journal does not record is added from the log as
`replay` events: `phy_mask` (PHY_MASK_V1, the carrier-LDPC interleaver), `handshake.confirmed`,
`connect_waveform` (16-FSK CONNECT retries), `waveform.crossing` and `tone_ack.arm` (the sender
arming its tone-ACK monitor after each burst). `ultra_replay` itself reads one more action from the
bundle's `logs/gui_debug.log` (so bundles recorded before it exists replay it too): the RX rung prior
each of the station's tone ACKs handed its decoders (INV-DESC-RUNG-PRIOR-001) - the `RX rung prior:`
lines, or in an older log each ACK's command rebuilt from the verdict logged with it (`LATENT-RATE idx
A -> B`, `RX-AUTHORITY FINAL hold idx H`) and the ACK's low three bits (`ToneBurstAck encoded ...
rate_hint=R`); an old-format prior gets the rung's frame layout (`recommendCWCount`) as its codeword
count (`event_timeline.cpp` `appendRxRungPriorActionsFromGuiLog`).

## The replay

`ultra_replay` runs the station's receiver as `ultra_gui` does - a `ModemEngine` (both dual-listen
decoders, the engine's MC-DPSK profile, the OFDM geometry per waveform, the callsign filter, and the
decoders' data-frame combiners, INV-MCDPSK-DATA-COMBINE-001 / INV-OFDM-HARQ-001) - in synchronous mode: each 960-sample block is fed and processed on the calling thread. It
applies the station's protocol actions to the engine at their journal times, as `StationCore` /
`wireModemToProtocol` do live: the connection state (control-only receive, connected, bare-chirp PING
reception, the session addresses that seed compact-frame CRCs), the negotiated waveform and data mode,
the PONG, PHY_MASK_V1, handshake confirmation, connect waveform, crossings and the tone-ACK monitor
arms that follow each of a sender's bursts. Actions apply 100 ms
after their live time (`ReplayOptions::action_delay_ms`): most are reactions to the frame just decoded,
and the station's own transmission that follows blanks its receiver for longer than that.

It reports what the engine delivers: every frame (raw-data callback), every burst group (a `GROUP`
line: size, members decoded, mask) and each of its members (OK or failed), every PING, every tone ACK
the monitor decodes. On the corpus recorded 2026-12-04 the replay's counts of decoded and failed
burst members, frames, PINGs and tone ACKs equal the live stations' (read from the GUI log each
bundle carries), except one frame: the replay feeds 3 s of silence after the audio, so it also decodes
a frame that arrived just before the gate stopped the station (a closing DISCONNECT); the CHANGELOG
entry has the table.

Until 2026-12-04 the runner drove a bare `StreamingDecoder` configured by hand: it decoded nothing
of a current session (no bare-chirp PING reception, the decoder's own MC-DPSK default at 512
samples per symbol where the engine runs 1024, no carrier-LDPC interleaver so every OFDM codeword
failed, burst groups never observed).

## Fingerprints and comparison

```bash
tools/replay_corpus.sh --build build --out /tmp/fp_main            # the reference build
tools/replay_corpus.sh --build ../PU-refactor/build --out /tmp/fp_new
tools/replay_corpus.sh --compare /tmp/fp_main /tmp/fp_new          # exit 1 on any difference
```

`OUT/<case>/<station>.fp` has two parts. First the decoded frame sequence in decode order, one line
per frame: waveform/modulation/rate, frame type, sequence, CRC-ok, burst group/member, codeword counts,
sizes and an FNV-1a 64 hash of the frame bytes (a tone ACK the monitor decoded is a `TONE_ACK` /
`TONE_NACK` line there, its hash over the payload fields (all but the rung command), the symbol length
and the corrected-block count). Then, since 2026-12-07, the tone-ACK monitor's detections in
detection order - every integer field of `ToneBurstAckDetection`, the JSON's `tone_ack_detections`
array - one `tone_ack` line each:

```
# tone_ack_detections=8
# tone_ack  idx  stream_offset  type  group_seq  frame_mask  rate_hint  rung_cmd  drive_advisory  move_epoch  symbol_ms  hamming_corrected
tone_ack    3    6748585        NACK  0          0xF140      6          1         1               1           100        3
```

(tab-separated). `stream_offset` is the burst's first Costas sample, counted in samples fed to the
detecting decoder's monitor (each dual-listen decoder counts its own feed): a detector change that
finds the same ACK at another position, at another rung or with other corrected blocks shows there,
field by field. A detection carries no diversity flag (the band plan sets it: wideband diversity,
500 Hz none; the frame line's mode names the waveform).

Times, SNR, CFO, EVM, the tone ACK's peak, noise ratio and symbol confidence and every other float
stay out (they are in `<station>.json` and `<station>.replay.log` next to it; the JSON's
`tone_ack_detections` also carry the replay time the monitor reported each one at). `-j N` runs N
replays at once (default 2, niced); a 900-second bundle replays in about a minute.

`--compare` reports SAME (with the bundle's frame and tone-ACK counts) / DIFF / MISSING per bundle,
with the first differing lines. A DIFF names the part that moved - frames, tone ACKs or both - and a
side fingerprinted before the tone-ACK section existed. A difference means the two builds decode some
recorded audio differently: read both `replay.log`s at that frame. To hold a new set against an older
one on the frames alone, drop the section: `grep -v -e '^tone_ack' -e '^# tone_ack' X.fp`.

What the tone-ACK section can prove: only the station that SENT the file arms its monitor, so every
detection is in an `alpha.fp`. The corpus as of 2026-12-07 (32 bundles) holds 66 (8 in each MC-DPSK case, 3-5
in each 500 Hz case, 2-5 in each wideband case; 64 ACKs and 2 NACKs; at 12 / 25 / 50 / 100 / 200 ms
symbols 21 / 12 / 12 / 8 / 13; 2 with Hamming-corrected blocks) and 5 armed windows that expired
undetected. The replay installs no acceptance predicate and no in-flight span (both are protocol
state), so the detector's candidate floor stays at its widest-span value and no candidate is ever
rejected by the predicate; no candidate was dropped as preceding its arm or as a stream regression.
Those paths of the monitor are not covered by the corpus: prove a change to them with the unit
tests.

## Scores: judging a receiver that decodes differently

A fingerprint proves a refactor decodes *identically*. A rebuilt receiver (the L5 rebuild,
docs/ARCHITECTURE_PLAN.md) decodes differently by design, so it is judged on a score:
`tools/replay_score.py` replays each station's bundle and matches what it decoded against what its
PEER transmitted.

**The TX ledger.** Every frame ModemEngine renders for the air writes one `phy/frame.tx` journal line
with the FNV-1a 64 of the frame's bytes (`"hash"`, `include/ultra/fnv1a.hpp`, the same hash as the
fingerprints' `payload_hash`); a burst member also carries `group`, `member` and `members`. Every
tone burst (data ACK / NACK and the tone CONNECT_ACK) writes a `phy/tone_ack.tx` line: group, type,
mask, rate hint, rung, drive, epoch, symbol length, CRC domain. The lines are written when the audio
is rendered, so a burst the front end then refuses to key still has its lines. Both stations'
bundles carry their own ledger, so an on-air recording scores the same way once both ends sent
their bundles. CTest `TxLedgerHash` holds the premise: a decoded frame's bytes are exactly the bytes
its sender rendered, for a v2 control frame and for both compact DATA layouts (MC-DPSK 16-FSK-F and
DQPSK bursts, an OFDM burst), which the receiver rebuilds.

**The scores**, per bundle (one station of one case):

| score | meaning |
|---|---|
| `frames_sent` | distinct frames the peer rendered (by hash: a resend of the same bytes counts once) |
| `frames_heard` | of those, how many the replay decoded |
| `frames_false` | frames decoded that neither station rendered: a false CRC pass, or a rebuilt frame whose bytes differ from the sender's |
| `tones_sent` / `tones_heard` | tone bursts the peer rendered, and how many the replay's tone-ACK monitor reported with the same type, group and mask |
| `tones_false` | tone detections matching no rendered tone |
| `cpu_s` | the replay process's user + system CPU |

```
tools/replay_score.py --build build --out /tmp/a.json        # score one build
tools/replay_score.py --build ../other/build --out /tmp/b.json
tools/replay_score.py --compare /tmp/a.json /tmp/b.json      # per bundle and totals; exit 1 if B is worse
```

`--compare` calls B worse when any total moves the wrong way (fewer frames or tones heard, more
false ones); CPU is reported, not judged. The peer's transmissions are what the recording build's
answers made them (resends of what it missed; a resend has the same bytes, so it counts once), so a
better receiver is scored on the recorded conversation, not on the shorter one it would have had:
the GUI gate measures that.

A corpus recorded before the ledger existed (before 2026-12-10) has nothing to score against; the
scorer says so. Not yet built (ARCHITECTURE_PLAN §7.2): per-stage counts, the oracle metrics, a
corpus manifest pinned to a wire version (each case's `case.cmd` records its commit; the scorer
prints them and `--compare` warns when two scores used different recordings), several seeds per case.

## Determinism and its limits

The same build replaying the corpus twice gives identical fingerprints (2026-12-04: all 28 bundles,
runs at `-j 2` and `-j 1`, see the CHANGELOG). Replay runs as fast as the CPU allows, so the decoder's
wall-clock gates do not see audio time:

- `streaming_burst_interleave.cpp`: the burst-group timeout (`elapsed > burst_timeout_ms`), the
  late-join member-silence end (`member_idle_ms`) and the 30 ms drain budget
  (`kBurstDrainWallBudgetMs`) measure `steady_clock`. At replay speed the first two practically never
  fire (live they end a group whose members stopped arriving) and the third yields depending on CPU
  speed.
- `streaming_ofdm_decode.cpp`: turbo chase combining skipped a copy within 3000 ms of the previous one
  (`kTurboHarqSameReceptionMs`), on wall time until 2026-12-06, then on the audio clock; deleted
  2026-12-12 with the chase it guarded: the OFDM combiner identifies a reception by its stream place,
  not by when it is decoded (INV-OFDM-HARQ-001). (That chase buffer was never enabled in `ultra_replay`
  either: a `SoftCombineBuffer` starts disabled.)
- `checkIfReadyToDecode` and `mcBurstAudioStalled` measure wall time since the feed last advanced;
  replay feeds every block, so they never trip.

The two runs agreed on every frame; a faster or loaded machine could still move the drain budget or
the chase window (BUG-DECODER-WALL-CLOCK-GATES). The fix is a decoder clock in samples fed
(`total_fed_`), not wall time. Build the two arms in separate worktrees; never rebuild a tree while
its replay runs (the binary is relinked under it).

What the replay does not reproduce: the station's own transmissions (blanked from its receive audio,
as on the air; the engine never transmits); protocol decisions taken from the replay's own decodes
(actions follow the live journal and log, so a build that decodes differently is still driven as the
recording build was - the tone-ACK acceptance predicate, the connection's plausibility check, is not
applied); the live decode thread's scheduling (the replay processes after every block, the GUI when
its thread wakes). `--realtime` paces the feed at audio speed for timing questions, at the cost of
determinism.
