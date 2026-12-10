#!/usr/bin/env bash
#
# monitor_qso_gate.sh - the monitor's mixed-audio gate (docs/MONITOR_MODE_DESIGN_2026_12_07.md).
#
# A gui_qso_scenario.sh QSO (ALPHA -> BRAVO, two real ultra_gui -sim stations over OTASim) with a
# third, listen-only station (--monitor-listener: OTASim's MONITOR, its own dial, its own path from
# each station, its own noise floor at --snr-db, never keyed), then `ultra prx --monitor` over what
# it heard, scored against what each station decoded (its recording replayed by ultra_replay, the
# replay corpus's reference; the JSON's live-vs-replay summary says whether the replay reproduced
# the station's live decodes).
#
# Scored per direction (ALPHA->BRAVO frames are what BRAVO decodes, BRAVO->ALPHA what ALPHA does):
# DATA and control frames, matched by the FNV-1a 64 of the frame bytes as multisets (a frame sent
# twice and decoded twice counts twice). Not scored as frames: tone ACKs and burst descriptors (the
# monitor reports neither), burst pad members (seq 0xFFFE, not traffic) and PINGs (no addresses:
# counted apart, the stations' against the monitor's). A tone CONNECT_ACK the monitor read
# (INV-HANDSHAKE-TONE-ACK-001: a 32-bit word, no frame bytes; its line says "(tone, N ms symbols)")
# is counted apart too, against the tones the responder keyed ("Sent CONNECT_ACK as a tone burst"). A frame the monitor decoded and the receiving station did
# not is checked against what the sender sent: the same (type, seq) decoded by the station in
# another transmission (a resend: its burst position, hence its bytes, differ), a DATA seq the
# sender's log says it sent, or a control frame type the sender's log says it sent (a DISCONNECT the
# peer never decoded). Anything else is UNEXPLAINED (a false frame) and listed. A matched frame
# the monitor attributed to the wrong sender is MISATTRIBUTED.
#
# Joining mid-QSO (INV-MONITOR-SEED-001): --start SEC tunes the monitor in that far into its audio
# (`ultra prx --monitor --start`). Frames it showed under placeholder addresses (?1 -> ?2: a direction
# known by its CRC seed alone) are scored under the pair an `identified` line later named, by their
# re-keyed ids (prx's `rekey` lines); a placeholder frame never identified is scored by its
# address-free id (aid=) against a full-follow run of the same audio (--reference TAG: monitor_TAG.txt,
# itself scored against the stations) - the same frame, its addresses excepted - else it is
# UNATTRIBUTED. With --reference, the reference's frames decoded at or after --start that the late
# monitor also has are counted (MONITOR_REF_AFTER_START / _HELD).
#
# The file (interception, INV-MONITOR-INTERCEPT-001): prx --monitor --save-files writes each file it
# whose CRC32 matches the sender's to DIR/intercepted[_T]; the one named as ALPHA's file is compared
# with the file ALPHA sent by SHA-256 (summary.env PAYLOAD_SHA256). Reported: its final state
# (crc-ok / crc-fail / incomplete / never seen), bytes heard of the bytes on the air, holes, and
# EXACT (the saved file is the sent file, byte for byte). gui_qso_scenario.sh --file-path PATH sends
# a real file (a text file exercises the compressed path).
#
# Usage:
#   tools/monitor_qso_gate.sh --out DIR [--monitor-dial HZ] [gui_qso_scenario.sh args...]
#   tools/monitor_qso_gate.sh --score-only DIR [--tag T] [--start SEC] [--reference TAG]
#       re-decode the monitor's audio of a finished run and re-score it (the stations' replays are
#       kept: a monitor change A/Bs on the same audio)
# Writes DIR/monitor[_T].txt (the monitor's events), DIR/monitor_score[_T].txt (the table),
# DIR/monitor_score[_T].env (one line per number) and DIR/intercepted[_T]/ (the files whose CRC matched).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Windows (Git Bash / MSYS2): MSVC puts the binaries in build/Release (as gui_qso_scenario.sh
# finds them), Python is often only `python`, and there is no pgrep that sees Windows processes
# (the gate itself waits for the stations to exit, stop_bin_processes).
BIN="$ROOT/build"
PYTHON=python3
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*)
    [[ -x "$ROOT/build/Release/ultra.exe" ]] && BIN="$ROOT/build/Release"
    command -v python3 >/dev/null 2>&1 || PYTHON=python ;;
esac
# The monitor's decoder: MONITOR_GATE_ULTRA=/path/to/ultra A/Bs a monitor change on the same audio.
ULTRA="${MONITOR_GATE_ULTRA:-$BIN/ultra}"
OUT=""
DIAL="4.1"
SCORE_ONLY=0
TAG=""
START=""
REFERENCE=""
PASS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --out) OUT="${2:?}"; shift 2 ;;
    --monitor-dial) DIAL="${2:?}"; shift 2 ;;
    --score-only) SCORE_ONLY=1; OUT="${2:?}"; shift 2 ;;
    --tag) TAG="_${2:?}"; shift 2 ;;
    --start) START="${2:?}"; shift 2 ;;
    --reference) REFERENCE="_${2:?}"; shift 2 ;;
    -h|--help) awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; exit 0 ;;
    *) PASS+=("$1"); shift ;;
  esac
done
[[ -n "$OUT" ]] || { echo "--out DIR is required" >&2; exit 2; }
mkdir -p "$OUT"

if [[ "$SCORE_ONLY" -eq 0 ]]; then
  "$ROOT/tools/gui_qso_scenario.sh" ${PASS[@]+"${PASS[@]}"} --record --monitor-listener="$DIAL" \
    --out "$OUT" >"$OUT/gate.log" 2>&1 || true
  # The gate's exit trap stops the stations; each writes its -rec audio as it exits.
  for _ in $(seq 1 120); do
    command -v pgrep >/dev/null 2>&1 || break
    pgrep -f "$ROOT/build/ultra_[g]ui" >/dev/null || break
    sleep 1
  done
fi
[[ -s "$OUT/monitor_rx.f32" ]] || { echo "no $OUT/monitor_rx.f32" >&2; exit 1; }

if [[ "$SCORE_ONLY" -eq 0 || ! -s "$OUT/alpha.replay.json" || ! -s "$OUT/bravo.replay.json" ]]; then
  "$ROOT/tools/make_replay_bundle.sh" "$OUT" --dest "$OUT/replay_bundles" >"$OUT/bundle.log" 2>&1
  for st in alpha bravo; do
    nice -n 5 "$BIN/ultra_replay" --bundle "$OUT/replay_bundles/$st.zip" \
      --json "$OUT/$st.replay.json" >"$OUT/$st.replay.log" 2>&1 || echo "replay of $st failed" >&2
  done
fi
START_ARGS=()
[[ -n "$START" ]] && START_ARGS=(--start "$START")
# A folder of its own per decode (a re-score never mixes its files with an earlier one's).
SAVE_DIR="$OUT/intercepted$TAG"
n=1
while [[ -e "$SAVE_DIR" ]]; do n=$((n + 1)); SAVE_DIR="$OUT/intercepted${TAG}_$n"; done
nice -n 5 "$ULTRA" prx --monitor ${START_ARGS[@]+"${START_ARGS[@]}"} --save-files "$SAVE_DIR" \
  "$OUT/monitor_rx.f32" >"$OUT/monitor$TAG.txt" 2>"$OUT/monitor$TAG.err"

"$PYTHON" -I - "$OUT" "$TAG" "$START" "$REFERENCE" "$SAVE_DIR" >"$OUT/monitor_score$TAG.txt" <<'PY'
import collections, hashlib, json, os, re, sys

out, tag, start, reference, save_dir = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5]
start_s = float(start) if start else None
PAD_SEQ = 0xFFFE
NOT_FRAMES = {"TONE_ACK", "TONE_NACK", "GROUP", "PING"}

def station_frames(station):
    """What `station` decoded: (type, seq, fnv) of every CRC-passing frame of its replay."""
    path = f"{out}/{station}.replay.json"
    frames, summary = [], {}
    if not os.path.exists(path):
        return frames, summary, 0
    report = json.load(open(path, encoding="utf-8"))
    summary = report.get("summary", {})
    pings = sum(1 for fr in report.get("replay_frames", [])
                if fr.get("outcome") == "frame.rx" and fr.get("frame_type") == "PING")
    for fr in report.get("replay_frames", []):
        if fr.get("outcome") != "frame.rx":
            continue
        typ = fr.get("frame_type") or "?"
        seq = fr.get("seq")
        if typ in NOT_FRAMES or seq == PAD_SEQ:
            continue
        frames.append((typ, seq, fr.get("payload_hash")))
    return frames, summary, pings

line_re = re.compile(r"^\s*(-?[\d.]+) s  (.{18})  (\S+) (\S+) -> (\S+)(.*)$")
seq_re = re.compile(r" seq (\d+)")
id_re = re.compile(r" id=([0-9a-f]{16})")
aid_re = re.compile(r" aid=([0-9a-f]{16})")
ident_re = re.compile(r"(\?\d+) -> (\?\d+) identified: (\S+) -> (\S+)")
rekey_re = re.compile(r"rekey id=([0-9a-f]{16}) -> id=([0-9a-f]{16})")

def call_hash(call):
    # v2::hashCallsign (DJB2 over the upper-case callsign, 24 bits) as a monitor prints it.
    h = 5381
    for ch in call.upper():
        h = (((h << 5) + h) ^ ord(ch)) & 0xFFFFFFFF
    return "#%06X" % (h & 0xFFFFFF)

names = {"ALPHA": "A", "BRAVO": "B", call_hash("ALPHA"): "A", call_hash("BRAVO"): "B"}

def no_seq(typ):
    # The seq a monitor prints only where it carries one (gui::monitorFrameSeqMeaningful): DISCONNECT
    # and the ACK of the close carry the sentinel (not matched by seq); every other type a constant 0.
    return None if typ in ("DISCONNECT", "ACK") else 0

def parse(path):
    """(frames, sessions, pings, headerless, placeholder pairs identified, re-keyed ids)."""
    frames, nsessions, pings, headerless, idents, rekeys = [], 0, 0, [], {}, {}
    if not os.path.exists(path):
        return frames, nsessions, pings, headerless, idents, rekeys
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.rstrip("\n")
        rk = rekey_re.search(line)
        if rk:
            rekeys[rk.group(1)] = rk.group(2)
            continue
        idm = ident_re.search(line)
        if idm:
            idents[(idm.group(1), idm.group(2))] = (idm.group(3), idm.group(4))
            continue
        if re.match(r"^\s*-?[\d.]+ s  .{18}  PING", line):
            pings += 1
            continue
        m = line_re.match(line)
        i = id_re.search(line)
        if not m:
            if i:
                headerless.append(line)
            continue
        typ, frm, to, rest = m.group(3), m.group(4), m.group(5).rstrip(":"), m.group(6)
        if typ == "session":
            if "ended:" in rest:
                continue
            nsessions += 1
            # ALPHA calls BRAVO: the first session heard connecting names the two stations (a
            # session joined mid-QSO starts with whichever station's frame revealed it).
            if nsessions == 1 and "(joined" not in rest:
                names.setdefault(frm, "A")
                names.setdefault(to.split()[0], "B")
            continue
        if not i:
            continue
        s = seq_re.search(rest)
        seq = int(s.group(1)) if s else no_seq(typ)
        a = aid_re.search(line)
        frames.append({"t": float(m.group(1)), "type": typ, "from": frm, "to": to, "seq": seq,
                       "id": i.group(1), "aid": a.group(1) if a else None, "line": line,
                       "tone": typ == "CONNECT_ACK" and rest.startswith(" (tone,")})
    return frames, nsessions, pings, headerless, idents, rekeys

def direction_of(frm, to):
    return names.get(frm, "?") + names.get(to, "?")

parsed, sessions, monitor_pings, headerless, idents, rekeys = parse(f"{out}/monitor{tag}.txt")
intercepts = []      # the files the monitor heard end: (state, fields, name)
intercept_re = re.compile(r"^intercept (\S+) ((?:\S+=\S+ )+)(.*)$")
for line in open(f"{out}/monitor{tag}.txt", encoding="utf-8", errors="replace"):
    im = intercept_re.match(line.rstrip("\n"))
    if im:
        fields = dict(kv.split("=", 1) for kv in im.group(2).split())
        intercepts.append((im.group(1), fields, im.group(3)))
ref_by_aid, ref_frames = {}, []
if reference:
    ref_frames = parse(f"{out}/monitor{reference}.txt")[0]
    for f in ref_frames:
        if f["aid"] and not f["from"].startswith("?"):
            ref_by_aid.setdefault(f["aid"], (direction_of(f["from"], f["to"]), f["id"]))
monitor = []          # (direction, type, seq, fnv, line)
placeholder_ident = placeholder_ref = 0
tone_acks_heard = []  # the tone CONNECT_ACKs the monitor read: (direction, line)
for f in parsed:
    direction, fnv = direction_of(f["from"], f["to"]), f["id"]
    if f["tone"]:
        tone_acks_heard.append((direction, f["line"]))
        continue
    if f["from"].startswith("?") or f["to"].startswith("?"):
        pair = idents.get((f["from"], f["to"]))
        if pair and fnv in rekeys:
            direction, fnv = direction_of(*pair), rekeys[fnv]
            placeholder_ident += 1
        elif f["aid"] in ref_by_aid:
            direction, fnv = ref_by_aid[f["aid"]]
            placeholder_ref += 1
        else:
            direction = "??"
    monitor.append((direction, f["type"], f["seq"], fnv, f["line"]))

def sent_data_seqs(station):
    seqs = set()
    path = f"{out}/{station}.log"
    if os.path.exists(path):
        for line in open(path, encoding="utf-8", errors="replace"):
            mm = re.search(r"(Sent|[Rr]etransmit|[Rr]esend)\w*.* DATA seq=(\d+)", line)
            if mm:
                seqs.add(int(mm.group(2)))
    return seqs

def sent_control_types(station):
    # Connection's own TX lines: "Connection: Sending DISCONNECT (20 bytes)", "Connection: TX TURNOVER".
    types = set()
    path = f"{out}/{station}.log"
    if os.path.exists(path):
        for line in open(path, encoding="utf-8", errors="replace"):
            mm = re.search(r"Connection: (?:Sending|TX) ([A-Z][A-Z_]+)\b", line)
            if mm and mm.group(1) != "DATA":
                types.add(mm.group(1))
    return types

def tone_connect_acks_keyed(station):
    # Connection's line for a CONNECT_ACK keyed as a tone (INV-HANDSHAKE-TONE-ACK-001).
    path = f"{out}/{station}.log"
    if not os.path.exists(path):
        return 0
    return sum(1 for line in open(path, encoding="utf-8", errors="replace")
               if "Connection: Sent CONNECT_ACK as a tone burst" in line)

rows, env, unexplained, misattributed_lines, coverage = [], {}, [], [], []
totals = collections.Counter()
for direction, receiver, sender in (("AB", "bravo", "alpha"), ("BA", "alpha", "bravo")):
    st, summary, pings = station_frames(receiver)
    env[f"{direction}_STATION_PINGS"] = pings
    sent = sent_data_seqs(sender)
    sent_ctrl = sent_control_types(sender)
    mon = [f for f in monitor if f[0] == direction]
    for kind in ("DATA", "control"):
        def is_kind(t):
            return (t == "DATA") == (kind == "DATA")
        s_c = collections.Counter(f[2] for f in st if is_kind(f[0]))
        m_c = collections.Counter(f[3] for f in mon if is_kind(f[1]))
        matched = sum((s_c & m_c).values())
        missed = sum((s_c - m_c).values())
        extra = m_c - s_c
        st_keys = {(f[0], f[1]) for f in st}
        resend_twin = sent_ok = unexpl = 0
        for f in mon:
            if not is_kind(f[1]) or extra[f[3]] <= 0:
                continue
            extra[f[3]] -= 1
            if (f[1], f[2]) in st_keys:
                resend_twin += 1
            elif f[1] == "DATA" and f[2] in sent:
                sent_ok += 1
            elif f[1] != "DATA" and f[1] in sent_ctrl:
                sent_ok += 1
            else:
                unexpl += 1
                unexplained.append(f"{direction} {f[4]}")
        # A station frame the monitor reported under the other direction.
        wrong = collections.Counter(f[3] for f in monitor if f[0] not in (direction,) and is_kind(f[1]))
        mis = sum((s_c & wrong).values())
        if mis:
            for f in monitor:
                if f[0] != direction and f[3] in s_c and is_kind(f[1]):
                    misattributed_lines.append(f"{direction} {f[4]}")
        n_st, n_mon = sum(s_c.values()), sum(m_c.values())
        rows.append((direction, kind, n_st, n_mon, matched, missed, resend_twin, sent_ok, unexpl, mis))
        key = f"{direction}_{kind.upper()}"
        env.update({f"{key}_STATION": n_st, f"{key}_MONITOR": n_mon, f"{key}_MATCHED": matched,
                    f"{key}_MISSED": missed, f"{key}_MONITOR_ONLY_RESEND_TWIN": resend_twin,
                    f"{key}_MONITOR_ONLY_SENT": sent_ok, f"{key}_UNEXPLAINED": unexpl,
                    f"{key}_MISATTRIBUTED": mis})
        totals["unexplained"] += unexpl
        totals["misattributed"] += mis
    # The sender's DATA as distinct sequence numbers: what a listener reassembling the transfer has.
    st_seqs = {f[1] for f in st if f[0] == "DATA"}
    mon_seqs = {f[2] for f in mon if f[1] == "DATA"}
    env[f"{direction}_DATA_SEQS_STATION"] = len(st_seqs)
    env[f"{direction}_DATA_SEQS_MONITOR"] = len(mon_seqs)
    env[f"{direction}_DATA_SEQS_BOTH"] = len(st_seqs & mon_seqs)
    if st_seqs or mon_seqs:
        coverage.append(f"{direction} DATA seqs: station {len(st_seqs)}, monitor {len(mon_seqs)}, "
                        f"both {len(st_seqs & mon_seqs)}; monitor lacks {sorted(st_seqs - mon_seqs)}")
    env[f"{direction}_REPLAY_LIVE_ONLY"] = summary.get("live_only", "?")
    env[f"{direction}_REPLAY_ONLY"] = summary.get("replay_only", "?")
env["UNATTRIBUTED_FRAMES"] = sum(1 for f in monitor if f[0] not in ("AB", "BA")) + len(headerless)
env["UNEXPLAINED"] = totals["unexplained"] + env["UNATTRIBUTED_FRAMES"]
env["MISATTRIBUTED"] = totals["misattributed"]
env["TONE_CONNECT_ACK_KEYED"] = tone_connect_acks_keyed("bravo") + tone_connect_acks_keyed("alpha")
env["TONE_CONNECT_ACK_HEARD"] = len(tone_acks_heard)
env["TONE_CONNECT_ACK_HEARD_BA"] = sum(1 for d, _ in tone_acks_heard if d == "BA")
env["MONITOR_SESSIONS"] = sessions
env["PINGS"] = monitor_pings
env["PLACEHOLDER_IDENTIFIED"] = placeholder_ident
env["PLACEHOLDER_BY_REFERENCE"] = placeholder_ref
if reference and start_s is not None:
    # The reference's frames decoded at or after the start that the late monitor also has (by id,
    # re-keyed id or address-free id).
    have = collections.Counter(f[3] for f in monitor)
    after = [f for f in ref_frames if f["t"] >= start_s and not f["from"].startswith("?")]
    held = 0
    for f in after:
        if have[f["id"]] > 0:
            have[f["id"]] -= 1
            held += 1
    env["REF_AFTER_START"] = len(after)
    env["REF_AFTER_START_HELD"] = held

# The file ALPHA sent, as the monitor intercepted it.
summary_env = {}
if os.path.exists(f"{out}/summary.env"):
    for line in open(f"{out}/summary.env", encoding="utf-8", errors="replace"):
        if "=" in line:
            k, v = line.rstrip("\n").split("=", 1)
            summary_env[k] = v
sent_sha = summary_env.get("PAYLOAD_SHA256", "none")
sent_path = summary_env.get("PAYLOAD_PATH", "")
sent_name = os.path.basename(sent_path) if sent_path not in ("", "none") else ""
mine = [x for x in intercepts if not sent_name or x[2] == sent_name]
intercept_line = "intercepted file: none (no file transfer heard to its end)"
env["INTERCEPT_FILES"] = len(intercepts)
env["INTERCEPT_STATE"] = "none"
env["INTERCEPT_EXACT"] = 0
if sent_sha == "none":
    intercept_line = "intercepted file: - (no file sent)"
elif mine:
    # The last transfer of that name decides (a resend of the whole file comes after a failed one).
    state, fields, name = mine[-1]
    exact = False
    got_sha = "-"
    saved = fields.get("saved", "-")
    if saved != "-" and os.path.exists(saved):
        got_sha = hashlib.sha256(open(saved, "rb").read()).hexdigest()
        exact = got_sha == sent_sha
    env["INTERCEPT_STATE"] = state
    env["INTERCEPT_HEARD"] = fields.get("heard", "?")
    env["INTERCEPT_HOLES"] = fields.get("holes", "?")
    env["INTERCEPT_SIZE"] = fields.get("size", "?")
    env["INTERCEPT_EXACT"] = int(exact)
    env["INTERCEPT_SAVED"] = saved
    holes = fields.get("holes", "?")
    intercept_line = (f"intercepted file {name}: {state}, heard {fields.get('heard', '?')} bytes on "
                      f"the air, {holes} {'hole' if holes == '1' else 'holes'}, "
                      f"size {fields.get('size', '?')}; "
                      + ("EXACT (sha256 = the sent file's)" if exact
                         else f"NOT the sent file (sha256 {got_sha[:16]}, sent {sent_sha[:16]})"
                         if got_sha != "-" else "not saved"))

print(f"{'dir':3s} {'kind':7s} {'station':>7s} {'monitor':>7s} {'matched':>7s} {'missed':>6s} "
      f"{'resend':>6s} {'sent':>5s} {'unexpl':>6s} {'misattr':>7s}")
for r in rows:
    print(f"{r[0]:3s} {r[1]:7s} {r[2]:7d} {r[3]:7d} {r[4]:7d} {r[5]:6d} {r[6]:6d} {r[7]:5d} {r[8]:6d} {r[9]:7d}")
for c in coverage:
    print(c)
print(f"replay vs live (live_only / replay_only): BRAVO {env['AB_REPLAY_LIVE_ONLY']}/{env['AB_REPLAY_ONLY']}"
      f"  ALPHA {env['BA_REPLAY_LIVE_ONLY']}/{env['BA_REPLAY_ONLY']}")
print(f"monitor sessions {sessions}, unattributed frames {env['UNATTRIBUTED_FRAMES']}, PINGs: "
      f"monitor {monitor_pings}, BRAVO decoded {env['AB_STATION_PINGS']}, ALPHA {env['BA_STATION_PINGS']}")
print(f"tone CONNECT_ACK: the responder keyed {env['TONE_CONNECT_ACK_KEYED']}, the monitor read "
      f"{env['TONE_CONNECT_ACK_HEARD']} ({env['TONE_CONNECT_ACK_HEARD_BA']} BRAVO -> ALPHA)")
if placeholder_ident or placeholder_ref:
    print(f"placeholder frames: {placeholder_ident} identified (re-keyed), {placeholder_ref} by the "
          f"reference's address-free id")
if "REF_AFTER_START" in env:
    print(f"reference frames at or after {start_s:.2f} s: {env['REF_AFTER_START']}, the late monitor "
          f"has {env['REF_AFTER_START_HELD']}")
print(intercept_line)
for state, fields, name in intercepts:
    if mine and (state, fields, name) == mine[-1]:
        continue
    print(f"  other file heard: {name}: {state} heard={fields.get('heard', '?')} holes={fields.get('holes', '?')}")
for u in unexplained:
    print("UNEXPLAINED", u)
for f in monitor:
    if f[0] not in ("AB", "BA"):
        print("UNATTRIBUTED", f[4])
for u in headerless:
    print("UNATTRIBUTED", u)
for u in misattributed_lines:
    print("MISATTRIBUTED", u)
with open(f"{out}/monitor_score{tag}.env", "w") as f:
    for k, v in env.items():
        f.write(f"MONITOR_{k}={v}\n")
PY
cat "$OUT/monitor_score$TAG.txt"
grep -E '^(RESULT|REASON|ACTUAL_DATA_MODE|GOODPUT_BPS|ELAPSED_SEC)=' "$OUT/summary.env" 2>/dev/null | tr '\n' ' '
echo
