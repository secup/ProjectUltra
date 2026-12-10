#!/usr/bin/env bash
#
# make_replay_bundle.sh - turn a `tools/gui_qso_scenario.sh --record` run into one ultra_replay
# bundle per station (the layout `build/ultra_replay --bundle` loads, src/replay/bundle_loader.cpp):
#
#   manifest.json          initial_mode, audio{sample_rate, rx_samples, start_t_ms}, provenance
#   events/session.jsonl   the station's diagnostics journal, every line given a "t_ms", plus
#                          "replay" events from its GUI log the journal lacks (PHY_MASK_V1,
#                          handshake confirmed, connect waveform, waveform crossings, tone-ACK
#                          monitor arms)
#   audio/rx_48k_s16.wav   the station's RX audio - exactly the samples its modem was fed
#   system/system.json     the build that recorded it (git commit, dirty flag)
#   logs/gui_debug.log     the station's ultra_gui debug log (its live decodes, ms timestamps)
#
# Why not the recorder's own bundle: in -sim the GUI feeds its modem from OTASim (App::pollOtaRx),
# which never reaches DiagnosticsRecorder::recordRx, so a gate session has no audio, and
# `ultra_report --create` starts a fresh recorder in its own process (it does not bundle the GUI's
# session). The gate's --record (-rec) captures the RX stream at the same point the modem is fed
# (pollOtaRx), so the recording IS the decoder's input.
#
# Audio is stored as IEEE float32 (the -rec samples verbatim, no PCM16 rounding) under the name the
# loader expects; tools/io/wav_io.cpp reads float WAVs.
#
# Timeline: journal lines carry only a 1-second ts_utc. Every line gets "t_ms" on the GUI log's
# clock (ms since ultra_gui started): app.start, waveform.negotiated (MODE_CHANGE /
# WAVEFORM_CHANGE), session.state (Connection state changed) and, in logs before 2026-12-10, the PONG
# (RX PING: ... sending PONG) are paired in order with the log lines written at the same call sites
# (ms resolution); the
# rest are placed from ts_utc through the offset those pairs bound. The audio start is the first "[<CALL>] AudioActivity #1: ARRIVED ...
# total_fed=" line minus total_fed.
#
# Usage: tools/make_replay_bundle.sh OUT_DIR [--dest DIR] [--station alpha|bravo|both]
#   OUT_DIR  a gui_qso_scenario.sh --out directory from a --record run (at or after the gate change
#            that gives each station OUT/diagnostics/<station>)
#   --dest   where to write <station>.zip (+ summary.env); default OUT_DIR/replay_bundles
set -euo pipefail

usage() {
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
}

OUT=""
DEST=""
STATIONS="both"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dest) DEST="$2"; shift 2 ;;
    --station) STATIONS="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
    *) if [[ -z "$OUT" ]]; then OUT="$1"; shift; else echo "extra argument: $1" >&2; exit 2; fi ;;
  esac
done
[[ -n "$OUT" ]] || { usage >&2; exit 2; }
[[ -d "$OUT" ]] || { echo "not a directory: $OUT" >&2; exit 2; }
[[ -n "$DEST" ]] || DEST="$OUT/replay_bundles"
case "$STATIONS" in
  both) STATIONS="alpha bravo" ;;
  alpha|bravo) ;;
  *) echo "--station must be alpha, bravo or both" >&2; exit 2 ;;
esac
mkdir -p "$DEST"

# Windows (Git Bash): Python is often only `python`.
PYTHON=python3
command -v python3 >/dev/null 2>&1 || PYTHON=python
# shellcheck disable=SC2086
"$PYTHON" -I - "$OUT" "$DEST" $STATIONS <<'PY'
import calendar
import glob
import json
import os
import re
import struct
import sys
import time
import zipfile

out_dir, dest_dir, stations = sys.argv[1], sys.argv[2], sys.argv[3:]
SAMPLE_RATE = 48000


def die(msg):
    sys.stderr.write("make_replay_bundle: " + msg + "\n")
    sys.exit(1)


def read_summary(path):
    values = {}
    if not os.path.exists(path):
        return values
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.rstrip("\n")
            if "=" not in line or line.startswith("#"):
                continue
            key, value = line.split("=", 1)
            if len(value) >= 2 and value[0] == value[-1] == '"':
                value = value[1:-1]
            values[key] = value
    return values


LOG_LINE = re.compile(r"^\[\s*([0-9]+\.[0-9]+)\]\[[^\]]*\]\[[^\]]*\] ?(.*)$")
OTASIM_CALL = re.compile(r"\[OTASIM\] Connecting to \S+ as (\S+) in session")
CONNECTED_TO = re.compile(r"^Connection: Now CONNECTED to (\S+)")
PHY_MASK = re.compile(r"^Connection: PHY_MASK_V1 (negotiated|disabled)")
CONNECT_WF = re.compile(r"^CONNECT_WAVEFORM: Switching to (MFSK|DPSK)")
TONE_ARM = re.compile(r"^ToneBurstAckMonitor armed: window_samples=(\d+)")
CROSSING = re.compile(r"^\[[^\]]*\] Waveform crossing: \S+ -> (\S+) (\S+) (\S+) cw=(-?\d+)")
ARRIVED = re.compile(r"^\[([^\]/]+)\] AudioActivity #1: ARRIVED .*total_fed=([0-9.]+)s")
STATE_CHANGED = re.compile(r"^Connection state changed: (\d+)")
# protocol::ConnectionState (connection.hpp) <-> the journal's session.state names.
# "probing" (1) is the PING phase, in journals before 2026-12-10.
STATE_VALUE = {"disconnected": 0, "probing": 1, "connecting": 2, "connected": 3, "disconnecting": 4}


def parse_gui_log(path):
    """The log lines the timeline needs, on the log clock (ms since ultra_gui started).

    marks: anchors paired with journal events. station: what the station's protocol did to its
    modem that the journal does not record (StationCore / wireModemToProtocol call sites), as
    (t_ms, event, fields) - the replay applies them as it applies the journal's."""
    audio_start_ms = None
    marks = {"appstart": [], "wf": [], "mode": [], "state": [], "pong": []}
    station = []
    calls = {"local": None, "peer": None}
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            m = LOG_LINE.match(raw.rstrip("\n"))
            if not m:
                continue
            t_ms = float(m.group(1)) * 1000.0
            msg = m.group(2)
            if audio_start_ms is None:
                a = ARRIVED.match(msg)
                if a:
                    audio_start_ms = t_ms - float(a.group(2)) * 1000.0
                    continue
            c = OTASIM_CALL.search(msg)
            if c and calls["local"] is None:
                calls["local"] = c.group(1)
            c = CONNECTED_TO.match(msg)
            if c and calls["peer"] is None:
                calls["peer"] = c.group(1)
            e = PHY_MASK.match(msg)
            if e:
                station.append((t_ms, "phy_mask", {"enabled": e.group(1) == "negotiated"}))
                continue
            if msg.startswith("HANDSHAKE: Confirmed"):
                station.append((t_ms, "handshake.confirmed", {}))
                continue
            e = CONNECT_WF.match(msg)
            if e:
                station.append((t_ms, "connect_waveform",
                                {"waveform": "MFSK" if e.group(1) == "MFSK" else "MC-DPSK"}))
                continue
            e = TONE_ARM.match(msg)
            if e:
                station.append((t_ms, "tone_ack.arm",
                                {"window_ms": int(round(int(e.group(1)) / 48.0))}))
                continue
            e = CROSSING.match(msg)
            if e:
                station.append((t_ms, "waveform.crossing",
                                {"waveform": e.group(1), "mod": e.group(2), "rate": e.group(3),
                                 "cw": int(e.group(4))}))
                continue
            if msg.startswith("TX drive (tx_drive="):
                # App::App logs this line, then DiagnosticsRecorder::start() emits app.start.
                marks["appstart"].append((t_ms, None))
            elif msg.startswith("WAVEFORM_CHANGE: "):
                marks["wf"].append((t_ms, None))
            elif msg.startswith("MODE_CHANGE: "):
                marks["mode"].append((t_ms, None))
            elif msg.startswith("RX PING: Incoming probe, sending PONG"):
                # StationCore logged this, then journaled ping.tx {kind: pong} (logs before 2026-12-10).
                marks["pong"].append((t_ms, None))
            else:
                s = STATE_CHANGED.match(msg)
                if s:
                    marks["state"].append((t_ms, int(s.group(1))))
    return audio_start_ms, marks, station, calls


def journal_kind(ev):
    name = ev.get("event")
    fields = ev.get("fields") or {}
    if name == "app.start":
        return "appstart", None
    if name == "waveform.negotiated":
        return ("mode" if "mod" in fields else "wf"), None
    if name == "session.state" and fields.get("state") in STATE_VALUE:
        return "state", STATE_VALUE[fields["state"]]
    if name == "ping.tx" and fields.get("kind") == "pong":
        return "pong", None
    return None, None


def ts_epoch_ms(ev):
    ts = ev.get("ts_utc", "")
    try:
        return calendar.timegm(time.strptime(ts, "%Y-%m-%dT%H:%M:%SZ")) * 1000
    except ValueError:
        return None


def build_timeline(events, marks, warnings):
    """Assign every journal event a t_ms on the GUI log clock."""
    by_kind = {}
    for i, ev in enumerate(events):
        kind, value = journal_kind(ev)
        if kind is not None:
            by_kind.setdefault(kind, []).append((i, value))
    if "appstart" in by_kind:
        by_kind["appstart"] = by_kind["appstart"][:1]
    marks = dict(marks)
    marks["appstart"] = marks["appstart"][:1]

    paired = {}  # event index -> t_ms
    pair_counts = {}
    for kind, evs in sorted(by_kind.items()):
        lines = marks.get(kind, [])
        if len(evs) != len(lines):
            warnings.append(f"{kind}: {len(evs)} journal events vs {len(lines)} log lines; placed from ts_utc")
            continue
        if kind == "state" and [v for _, v in evs] != [v for _, v in lines]:
            warnings.append("state: journal and log state sequences differ; placed from ts_utc")
            continue
        for (i, _), (t_ms, _) in zip(evs, lines):
            paired[i] = t_ms
        pair_counts[kind] = len(evs)

    # Offset C = log_ms - epoch_ms. A paired event's true epoch lies in [ts, ts + 1000).
    lo, hi = -float("inf"), float("inf")
    for i, t_ms in paired.items():
        ts = ts_epoch_ms(events[i])
        if ts is None:
            continue
        lo = max(lo, t_ms - ts - 1000.0)
        hi = min(hi, t_ms - ts)
    if not paired or lo > hi:
        if paired:
            warnings.append("paired events disagree on the ts_utc offset (lo > hi); pairs dropped")
        paired, pair_counts = {}, {}
        first_ts = next((ts_epoch_ms(e) for e in events if ts_epoch_ms(e) is not None), 0)
        lo = hi = -float(first_ts)  # t = 0 at the first event, 1 s resolution
        warnings.append("no usable log pairs: event times are ts_utc - first ts_utc (1 s resolution)")
    offset = (lo + hi) / 2.0

    t = []
    for i, ev in enumerate(events):
        if i in paired:
            t.append(paired[i])
        else:
            ts = ts_epoch_ms(ev)
            t.append(None if ts is None else ts + offset + 500.0)
    # Keep journal order (seq order is emission order): clamp unpaired events between the
    # nearest paired neighbours, and fill gaps from the previous event.
    prev_pair = -float("inf")
    for i in range(len(t)):
        if i in paired:
            prev_pair = t[i]
            continue
        nxt = next((t[j] for j in range(i + 1, len(t)) if j in paired), float("inf"))
        if t[i] is None:
            t[i] = t[i - 1] if i > 0 and t[i - 1] is not None else max(prev_pair, 0.0)
        t[i] = min(max(t[i], prev_pair), nxt)
    for i in range(1, len(t)):
        if t[i] < t[i - 1]:
            t[i] = t[i - 1]
    return [int(round(x)) for x in t], pair_counts, (lo, hi)


def wav_float32_header(n_samples):
    data_bytes = n_samples * 4
    fmt = struct.pack("<HHIIHH", 3, 1, SAMPLE_RATE, SAMPLE_RATE * 4, 4, 32)
    return (b"RIFF" + struct.pack("<I", 4 + 8 + len(fmt) + 8 + data_bytes) + b"WAVE" +
            b"fmt " + struct.pack("<I", len(fmt)) + fmt +
            b"data" + struct.pack("<I", data_bytes))


summary = read_summary(os.path.join(out_dir, "summary.env"))
gate_keys = ["RESULT", "REASON", "CHANNEL", "SNR_DB", "SNR_PROFILE", "CFO_HZ", "CFO_PROFILE",
             "CLOCK_PPM", "SEED", "FILE_BYTES", "TX_MODEL", "RX_FILTER", "RX_GAIN_DB", "VOX",
             "RADIOS", "ACTUAL_DATA_MODE", "GOODPUT_BPS", "ELAPSED_SEC", "FILE_CRC_OK_COUNT",
             "PAYLOAD_SHA256"]
gate = {k: summary[k] for k in gate_keys if k in summary}

for station in stations:
    call = station.upper()
    f32 = os.path.join(out_dir, f"{station}_rx.f32")
    log = os.path.join(out_dir, f"{station}.log")
    diag = os.path.join(out_dir, "diagnostics", station)
    if not os.path.isfile(f32) or os.path.getsize(f32) == 0:
        die(f"{f32} missing or empty: run the gate with --record and let ultra_gui exit")
    if os.path.getsize(f32) % 4:
        die(f"{f32} is not whole float32 samples (still being written?)")
    if not os.path.isfile(log):
        die(f"{log} missing")
    with open(log, encoding="utf-8", errors="replace") as f:
        if f"{station}_rx.f32" not in f.read():
            die(f"{log} has no 'Recording saved' line for {station}_rx.f32: the recording is incomplete")
    journals = sorted(glob.glob(os.path.join(diag, "sessions", "session-*.jsonl")))
    if not journals:
        die(f"no diagnostics journal under {diag}/sessions (gate run before per-station ULTRA_DIAGNOSTICS_DIR?)")

    events = {}
    for path in journals:
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    ev = json.loads(line)
                except json.JSONDecodeError:
                    continue
                events.setdefault(ev.get("seq", len(events) + 1), ev)
    events = [events[k] for k in sorted(events)]
    if not events:
        die(f"empty journal(s) under {diag}/sessions")

    audio_start_ms, marks, station_events, calls = parse_gui_log(log)
    warnings = []
    local_call = calls["local"] or call
    peer_call = calls["peer"] or ("BRAVO" if call == "ALPHA" else "ALPHA")
    if audio_start_ms is None:
        audio_start_ms = 0.0
        warnings.append("no AudioActivity #1 line: audio assumed to start at log t=0")
    t_ms, pair_counts, (lo, hi) = build_timeline(events, marks, warnings)

    timed = []  # (t_ms, origin order, line); journal lines first at equal times
    for i, (ev, t) in enumerate(zip(events, t_ms)):
        out = {}
        for key in ("schema", "seq", "ts_utc"):
            if key in ev:
                out[key] = ev[key]
        out["t_ms"] = t
        for key, value in ev.items():
            if key not in out:
                out[key] = value
        timed.append((t, 0, i, json.dumps(out, separators=(",", ":"))))
    for i, (t, name, fields) in enumerate(station_events):
        line = {"schema": 1, "seq": 0, "t_ms": int(round(t)), "component": "replay",
                "event": name, "privacy": "redacted", "fields": dict(fields, source="gui_log")}
        timed.append((int(round(t)), 1, i, json.dumps(line, separators=(",", ":"))))
    timed.sort(key=lambda x: (x[0], x[1], x[2]))
    events_jsonl = "\n".join(x[3] for x in timed) + "\n"

    n_samples = os.path.getsize(f32) // 4
    system_json = None
    for sysfile in sorted(glob.glob(os.path.join(diag, "sessions", "*", "system", "system.json"))):
        with open(sysfile, encoding="utf-8", errors="replace") as f:
            system_json = f.read()
        break
    build = {}
    if system_json:
        try:
            build = json.loads(system_json)
        except json.JSONDecodeError:
            pass

    manifest = {
        "schema": 1,
        "session_id": os.path.splitext(os.path.basename(journals[0]))[0],
        "reason": "gate_record",
        "app_name": "ultra_gui",
        "station_role": station,
        "local_call": local_call,
        "peer_call": peer_call,
        "source": "tools/make_replay_bundle.sh from tools/gui_qso_scenario.sh --record",
        # The GUI's idle decoder: MC-DPSK listening for a CONNECT, not connected.
        "initial_mode": {"waveform": "MC-DPSK", "mod": "DBPSK", "rate": "R1/4", "cw": 1,
                         "connected": False},
        "audio": {"sample_rate": SAMPLE_RATE, "rx_samples": n_samples, "rx_dropped_samples": 0,
                  "start_t_ms": int(round(audio_start_ms)), "format": "float32",
                  "seconds": round(n_samples / SAMPLE_RATE, 3)},
        "timeline": {"time_base": "ms since ultra_gui start (the GUI log clock)",
                     "paired_events": pair_counts,
                     "ts_utc_offset_window_ms": [round(lo, 1), round(hi, 1)],
                     "warnings": warnings},
        "gate": gate,
        "build": build,
    }

    zip_path = os.path.join(dest_dir, f"{station}.zip")
    tmp_path = zip_path + ".tmp"
    with zipfile.ZipFile(tmp_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        zf.writestr("manifest.json", json.dumps(manifest, indent=2) + "\n")
        zf.writestr("events/session.jsonl", events_jsonl)
        if system_json:
            zf.writestr("system/system.json", system_json)
        # The live station's own debug log: every decode it made, with ms timestamps - the
        # reference a replay divergence is read against.
        zf.write(log, "logs/gui_debug.log")
        with zf.open("audio/rx_48k_s16.wav", "w", force_zip64=True) as wav, open(f32, "rb") as src:
            wav.write(wav_float32_header(n_samples))
            while True:
                chunk = src.read(1 << 20)
                if not chunk:
                    break
                wav.write(chunk)
    os.replace(tmp_path, zip_path)
    pairs = ",".join(f"{k}={v}" for k, v in sorted(pair_counts.items())) or "none"
    print(f"{zip_path}: {n_samples / SAMPLE_RATE:.1f} s audio, {len(events)} events "
          f"+ {len(station_events)} from the log, "
          f"audio_start={audio_start_ms:.0f} ms, pairs[{pairs}], "
          f"offset window {hi - lo:.0f} ms" + (f", WARN {'; '.join(warnings)}" if warnings else ""))

summary_path = os.path.join(out_dir, "summary.env")
if os.path.exists(summary_path) and os.path.abspath(dest_dir) != os.path.abspath(out_dir):
    with open(summary_path, "rb") as src, open(os.path.join(dest_dir, "summary.env"), "wb") as dst:
        dst.write(src.read())
PY
