#!/usr/bin/env bash
#
# gui_qso_scenario.sh — the FAITHFUL real-time GUI test harness.
# (Renamed 2026-05-29 from the misleading "qam16_ladder_scenario.sh"; it is not
#  QAM16- or ladder-specific.)
#
# Drives two real `ultra_gui -sim` instances (ALPHA, BRAVO) through a live
# `ota_simulator serve` channel. The default remains the full connected one-way
# file-transfer scenario:
# CONNECT -> MODE_CHANGE -> ALPHA->BRAVO file transfer -> DISCONNECT (the CONNECT opens the call; a
# PING / PONG probe preceded it until 2026-12-10).
# `--message-only` selects the interactive-message scenario instead: ALPHA sends
# one or more numbered messages, BRAVO optionally replies once, and PASS requires
# exact application-text delivery plus terminal DELIVERED status on each sender.
# This is the real-time path (audio-clock paced), so it is the trustworthy
# reliability/throughput gate — unlike the retired cli_simulator (2026-05-30), which was
# CPU-paced and not faithful for fade reliability.
#
# Goodput reported (summary.env GOODPUT_BPS) is ALPHA's (sender) on-air goodput
# only — the honest full-transfer number. BRAVO's "Received OK kbps" is NOT used
# (it spans only first->last decode and over-reports; see the goodput block).
# Message-only runs leave GOODPUT_BPS=0 and report exact application delivery,
# terminal status and TX-airtime counters instead; they are latency/reliability
# scenarios, not file-goodput measurements.
#
# The warm-handoff burst-transport config is BAKED IN below (overridable
# defaults) — a bare run is the warm test, no env exports needed:
#   tools/gui_qso_scenario.sh --channel good --snr-db 20 --seed N \
#       --expect-rate R3/4 --expect-mod QPSK --file-kb 21 --out /tmp/X
# Override any knob inline, e.g.:
#   ULTRA_LOCK_RATE=1 tools/gui_qso_scenario.sh ...          (pin the rate; adaptive
#                       fade-riding ladder is the default since 2026-07-02)
# Multi-seed: loop this script over seeds (it is the single test harness).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Windows (Git Bash / MSYS2): MSVC puts the binaries in build/Release, the stations read their
# settings from %APPDATA% and save files under %USERPROFILE%, and Python is often only `python`.
# Everywhere else BIN is build/ and nothing below changes.
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*) ON_WINDOWS=1 ;;
  *) ON_WINDOWS=0 ;;
esac
BIN="$ROOT/build"
PYTHON=python3
if [[ "$ON_WINDOWS" -eq 1 ]]; then
  [[ -x "$ROOT/build/Release/ultra_gui.exe" ]] && BIN="$ROOT/build/Release"
  command -v python3 >/dev/null 2>&1 || PYTHON=python
fi
# Stop every process started from BIN with this name. pkill -f matches the command line; Git Bash
# has no pkill that sees Windows processes, so there the match is on the executable's path AND on
# this run's OUT in the command line (every station and the server get a path under OUT): matching
# the path alone stopped the stations of every other gate run from the same build, so of two runs in
# parallel the first to finish killed the other mid-transfer (RESULT=FAIL, process_exit_before_pass).
stop_bin_processes() {
  local name="$1"
  if [[ "$ON_WINDOWS" -eq 1 ]]; then
    local exe out_match mine
    exe="$(cygpath -w "$BIN/$name.exe")"
    # The form Git Bash hands a Windows program (/c/x -> C:/x; a relative OUT stays relative), with
    # the slash every path under OUT has after it: run s1 must not match run s10.
    out_match="$(cygpath -m "$OUT")"
    out_match="${out_match%/}"
    mine="\$_.ExecutablePath -eq '$exe' -and \$_.CommandLine -like '*$out_match/*'"
    if [[ "$name" == "ultra_gui" ]]; then
      # A station quits cleanly first, as SIGTERM makes it on macOS/Linux (SDL's SIGTERM -> SDL_QUIT):
      # its clean exit writes -rec (OUT/<station>_{rx,tx}.f32) and flushes its logs. ultra_gui polls a
      # quit event named for its process id (main_gui.cpp); a station still running 20 s later is
      # forced, below.
      powershell.exe -NoProfile -Command "\$ps = @(Get-CimInstance Win32_Process -Filter \"Name='$name.exe'\" | Where-Object { $mine }); foreach (\$p in \$ps) { try { \$e = [System.Threading.EventWaitHandle]::OpenExisting('Local\\ultra_gui_quit_' + \$p.ProcessId); [void]\$e.Set(); \$e.Dispose() } catch {} }; foreach (\$p in \$ps) { Wait-Process -Id \$p.ProcessId -Timeout 20 -ErrorAction SilentlyContinue }" >/dev/null 2>&1 || true
    fi
    powershell.exe -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"Name='$name.exe'\" | Where-Object { $mine } | ForEach-Object { Stop-Process -Id \$_.ProcessId -Force }" >/dev/null 2>&1 || true
  else
    pkill -f "$BIN/$name${2:+ $2}" 2>/dev/null || true
  fi
}
CHANNEL="awgn"
SNR_DB="20"
CFO_HZ="0"
CFO_STEP=""
CFO_PROFILE=""
NOISE_BED_WAV=""
CLOCK_PPM="0"
TX_PA=""
RX_FILTER=""
NARROW_FILTER_WIDEBAND=0
BANDWIDTH=""
RX_GAIN_DB=""
SNR_PROFILE=""
FULL_DUPLEX=0
VOX=""
RADIO_PATH=0
# --monitor-listener[=DIAL_HZ]: a third, listen-only station (OTASim id MONITOR) at its own dial
# (default 4.1 Hz, off both ends' +-CFO/2) records what it hears to OUT/monitor_rx.f32.
MONITOR_LISTENER=0
MONITOR_DIAL_HZ="4.1"
# --third-caller LEVEL_DB:DELAY_S: a third station (OTASim id CHARLIE, dial 0, mid clock) that calls
# BRAVO DELAY_S after start, heard LEVEL_DB from the lobby SNR on every path (a competing caller; BRAVO
# busy with ALPHA answers it busy). Its log is OUT/charlie.log.
THIRD_CALLER=""
VOX_UNANNOUNCED=0
# --manual-accept[=DELAY_MS]: BRAVO asks before accepting calls and its scripted Accept clicks the
# prompt DELAY_MS after it appears (-1 = off: BRAVO's protocol answers every call itself).
ACCEPT_DELAY_MS=-1
# Default hardware since 2026-11-21: every burst at the same PEAK, as a real transmitter (PEP/ALC)
# does. "sim" (same AVERAGE level) hides crest factor and scores peak control as a loss.
TX_MODEL="hardware"
RECORD=0
ENGINE_TRACE=0
SCREENSHOTS=""
SEED="42"
EXPECT_RATE="R1/4"
EXPECT_MOD="16QAM"
CONNECT_DELAY=5
DISCONNECT_AFTER=20
EXIT_AFTER=""
FILE_KB=10
FILE_PATH=""
OUT=""
PAYLOAD_SEED=""
SCENARIO_KIND="file"
MESSAGE_TEXT="ProjectUltra"
MESSAGE_COUNT=1
MESSAGE_INTERVAL=8
MESSAGE_VARY_LEN=0
REPLY_MESSAGE=""
DISCONNECT_AFTER_SET=0
MESSAGE_ARGS_USED=0
FILE_KB_SET=0
REPLY_MESSAGE_SET=0

usage() {
  printf 'Usage: %s [channel/options] [file scenario options]\n' "$0"
  printf '       %s [channel/options] --message-only [message scenario options]\n' "$0"
  printf '\n'
  printf 'Channel/options:\n'
  printf '  --channel NAME                 OTASim channel (default: awgn)\n'
  printf '  --snr-db DB                    OTASim SNR (default: 20)\n'
  printf '  --cfo-hz HZ                    Dial offset between the two radios: ALPHA hears BRAVO\n'
  printf '                                 at -HZ, BRAVO hears ALPHA at +HZ (dials +HZ/2, -HZ/2; default: 0)\n'
  printf '  --noise-bed-wav FILE.wav       Recorded band noise (16-bit mono 48 kHz) for --channel\n'
  printf '                                 real_hf_loop: replaces the Gaussian noise, scaled to --snr-db\n'
  printf '  --cfo-profile T:HZ,...         The dial offset over time (channel time, piecewise linear,\n'
  printf '                                 phase-continuous; replaces --cfo-hz): a rig warming up\n'
  printf '  --cfo-step T:HZ                Shortcut: --cfo-hz until T s, then HZ (a retune, a clarifier,\n'
  printf '                                 a receiver correcting its clock mid-session)\n'
  printf '  --clock-ppm PPM                Soundcard clock offset between the two stations: BRAVO\n'
  printf '                                 runs PPM fast, so ALPHA hears BRAVO time-compressed by\n'
  printf '                                 PPM and BRAVO hears ALPHA stretched (default: 0)\n'
  printf '  --tx-model hardware|sim        hardware (default): every burst at the same PEAK level, as a\n'
  printf '                                 real transmitter does (sets ULTRA_SIM_PAPR_PENALTY=1);\n'
  printf '                                 sim: every burst at the same average level (pre-2026-11-21 default)\n'
  printf '  --tx-pa SPEC                   Senders'"'"' radio ALC/PA: on, or pep=0.5,drive_db=3,p=2,sat_db=3,\n'
  printf '                                 attack_ms=2,release_ms=300 (default: none)\n'
  printf '  --rx-filter LOW-HIGH           Both receivers'"'"' IF filter passband in Hz, e.g. 1250-1750 for a\n'
  printf '                                 500 Hz filter (default: none = the whole audio band). Narrower\n'
  printf '                                 than 2000 Hz needs --bandwidth 500 (a wideband caller cannot pass it)\n'
  printf '  --narrow-filter-wideband       Run a wideband caller behind a filter under that edge anyway\n'
  printf '                                 (measuring the edge itself)\n'
  printf '  --bandwidth 500|2300           The stations'"'"' bandwidth, as the operator selects it: 500 = OFDM_NARROW\n'
  printf '                                 (exports ULTRA_FORCE_WAVEFORM=OFDM_NARROW to both), 2300 = wideband\n'
  printf '                                 (default). An exported ULTRA_FORCE_WAVEFORM=OFDM_NARROW counts as 500\n'
  printf '  --rx-gain-db G                 Both receivers'"'"' audio level in dB (AF / line-out / sound-card\n'
  printf '                                 gain): -30 = a quiet input, +6 = a hot one that clips at full\n'
  printf '                                 scale; SNR unchanged (default: 0 = the sender'"'"'s TX level)\n'
  printf '  --snr-profile T:DB,...         The path'"'"'s SNR over time (seconds since the first transmitted\n'
  printf '                                 sample, piecewise linear, both directions), e.g. 0:-3,120:-3,150:20.\n'
  printf '                                 The noise floor stays put and the signal rises and falls; sets\n'
  printf '                                 --snr-db to the profile'"'"'s maximum (default: none = fixed SNR)\n'
  printf '  --radio-path                   Each station keys its receiver at every TX as the radio path\n'
  printf '                                 does: zeros until its own estimate of the release (default:\n'
  printf '                                 the server'"'"'s half-duplex blanking alone)\n'
  printf '  --vox ATTACK_MS:HANG_MS        VOX-keyed radios: the first ATTACK_MS of a transmission never\n'
  printf '                                 reaches the air; the transmitter holds HANG_MS after the audio\n'
  printf '  --manual-accept[=DELAY_MS]     BRAVO asks before accepting calls; its scripted Accept clicks\n'
  printf '                                 the prompt DELAY_MS after it appears (default 0). Past the\n'
  printf '                                 caller'"'"'s listening window (~5 s) the call is answered on the\n'
  printf '                                 caller'"'"'s next CONNECT (default: no prompt, BRAVO auto-accepts)\n'
  printf '  --third-caller LEVEL_DB:DELAY_S  A third station CHARLIE that calls BRAVO DELAY_S after start,\n'
  printf '                                 LEVEL_DB from the lobby SNR on its paths (competing caller)\n'
  printf '  --monitor-listener[=DIAL_HZ]  A third, listen-only station (never keys) at dial DIAL_HZ\n'
  printf '                                 (default 4.1; the two ends sit at +-CFO/2): its own path from\n'
  printf '                                 each station (own fading, own offsets), its own noise at\n'
  printf '                                 --snr-db; what it hears -> OUT/monitor_rx.f32 (raw float32,\n'
  printf '                                 48 kHz) for ultra prx --monitor (tools/monitor_qso_gate.sh)\n'
  printf '  --full-duplex                  Stations hear while they transmit (default: half-duplex radios,\n'
  printf '                                 receive blanked while keyed + 20 ms T/R recovery, like a rig)\n'
  printf '  --seed N                       Deterministic channel seed (default: 42)\n'
  printf '  --record                       Record each station''s RX/TX audio (-rec) to OUT/{alpha,bravo}_{rx,tx}.f32;\n'
  printf '                                 tools/make_replay_bundle.sh OUT then makes ultra_replay bundles\n'
  printf '  --engine-trace                 Each station records its protocol engine to OUT/{alpha,bravo}.uetr\n'
  printf '                                 (inputs and outputs, no content); build/engine_trace_replay replays it\n'
  printf '  --screenshots T1,T2,...        Save each station window at these seconds to OUT/{alpha,bravo}_<T>s.bmp\n'
  printf '  --expect-rate RATE             Expected/locked rate diagnostic (default: R1/4)\n'
  printf '  --expect-mod MOD               Expected/locked modulation (default: 16QAM)\n'
  printf '  --out DIR                      Result directory\n'
  printf '  --exit-after SEC               Hard wall-clock deadline\n'
  printf '  --auto-disconnect-after SEC    Grace after payload drain (file default: 20; message default: 2)\n'
  printf '\n'
  printf 'Default file scenario:\n'
  printf '  --file-kb KB                   Deterministic file size (default: 10)\n'
  printf '  --file-path PATH               Send this exact file instead (its name and bytes; not with --file-kb)\n'
  printf '\n'
  printf 'Message scenario (never mixed with a file):\n'
  printf '  --message-only                 Select interactive-message testing\n'
  printf '  --message TEXT                 Initiator text before the automatic " #N" suffix\n'
  printf '  --message-count N              Number of sequential messages (default: 1)\n'
  printf '  --message-interval SEC         Minimum gap between messages (default: 8)\n'
  printf '  --message-vary-len             Let ultra_gui vary message lengths; TX and RX are compared exactly\n'
  printf '  --reply-message TEXT           BRAVO sends this exact reply once after all N messages arrive\n'
  printf '\n'
  printf 'Examples:\n'
  printf '  %s --channel good --snr-db 20 --seed 7 --file-kb 21 --out /tmp/file_qso\n' "$0"
  printf '  %s --channel awgn --snr-db 20 --message-only --message "hello" --out /tmp/msg_qso\n' "$0"
  printf '  %s --channel good --snr-db 20 --message-only --message ProjectUltra --message-count 3 --message-vary-len --reply-message "roger" --out /tmp/bidi_msg_qso\n' "$0"
}

modulation_bits() {
  awk -v mod="$1" '
    BEGIN {
      table = "32QAM 5\nQAM32 5\n16QAM 4\nQAM16 4\n8PSK 3\nQAM8 3\nQPSK 2\nDQPSK 2\nD8PSK 3\nDBPSK 1\nBPSK 1\nany 2\ncoherent 2"
      n = split(table, rows, "\n")
      for (i = 1; i <= n; ++i) {
        split(rows[i], f, " ")
        if (f[1] == mod) {
          print f[2]
          exit
        }
      }
      print 1
    }'
}

rate_descriptor() {
  awk -v rate="$1" -v field="$2" '
    BEGIN {
      table = "R1/4 0.25 5\nR1/2 0.50 5\nR2/3 0.6666667 5\nR3/4 0.75 8"
      n = split(table, rows, "\n")
      for (i = 1; i <= n; ++i) {
        split(rows[i], f, " ")
        if (f[1] == rate) {
          if (field == "code_rate") print f[2]
          else if (field == "pilot_spacing") print f[3]
          exit
        }
      }
      if (field == "code_rate") print "0.25"
      else if (field == "pilot_spacing") print "5"
    }'
}

estimate_exit_after() {
  local code_rate pilot_spacing bits_per_carrier
  code_rate="$(rate_descriptor "$EXPECT_RATE" code_rate)"
  pilot_spacing="$(rate_descriptor "$EXPECT_RATE" pilot_spacing)"
  bits_per_carrier="$(modulation_bits "$EXPECT_MOD")"
  awk -v file_bytes="$FILE_BYTES" \
      -v scenario_kind="$SCENARIO_KIND" \
      -v message_bytes="$MESSAGE_BYTES_ESTIMATE" \
      -v message_count="$MESSAGE_COUNT" \
      -v disconnect_after="$DISCONNECT_AFTER" \
      -v code_rate="$code_rate" \
      -v pilot_spacing="$pilot_spacing" \
      -v bits_per_carrier="$bits_per_carrier" \
      -v snr_db="$SNR_DB" \
      -v accept_delay_ms="$ACCEPT_DELAY_MS" \
      -v channel="$CHANNEL" '
    BEGIN {
      carriers = 59
      pilots = int((carriers + pilot_spacing - 1) / pilot_spacing)
      data_carriers = carriers - pilots
      symbol_rate = 48000.0 / 1152.0
      raw_info_bps = data_carriers * bits_per_carrier * symbol_rate * code_rate
      # The GUI path includes half-duplex turns, ACK diversity, retransmission
      # slack AND substantial dead-air on the slower rungs — a forced QPSK R1/2
      # 20 KB run measured ~22% TX duty (effective wall-clock rate well under
      # raw*0.25), which a 0.25 efficiency under-budgeted into a false timeout.
      # Budget conservatively: the deadline only has to NOT false-FAIL a run that
      # does deliver; a too-long ceiling costs nothing because a PASS ends early
      # on the success poll. (Dead-air on R1/2 itself is a separate pacing issue.)
      handshake = 25.0
      # --manual-accept: the prompt delay, and an Accept past the listening window of the caller
      # waits for its next CONNECT (a retry gap is up to ~35 s wideband, ~65 s at 500 Hz).
      if (accept_delay_ms + 0 >= 0) handshake += accept_delay_ms / 1000.0 + 70.0
      if (scenario_kind == "message") {
        # Interactive payloads pay per-message framing/ACK/turn latency. Keep a
        # deliberately loose ceiling (PASS polling still exits immediately) so
        # low-MPG MC-DPSK and fragmented messages do not false-timeout.
        expected_payload_bps = raw_info_bps * 0.08
        if (expected_payload_bps < 80.0) expected_payload_bps = 80.0
        payload = (message_bytes * message_count * 8.0) / expected_payload_bps
        payload += message_count * 8.0
      } else {
        expected_payload_bps = raw_info_bps * 0.15
        if (expected_payload_bps < 250.0) expected_payload_bps = 250.0
        # An auto session near or below the class OFDM entry floor (AWGN 2.5, Good/Poor 5,
        # Moderate 14 dB) runs MC-DPSK or crosses between the two: GUI-measured ~25-90 bps (ITU
        # Good 0-3 dB, 2 KB in 245-664 s). The 250 bps floor false-FAILed every such run at the
        # 218 s ceiling (2026-11-26, Good 3 dB, 2 KB: 8 of 10). Three dB of headroom covers the
        # crossing zone; the PASS poll still ends a fast run at once.
        ofdm_floor = (channel == "awgn" ? 2.5 : (channel == "moderate" ? 14.0 : 5.0))
        if (snr_db != "" && snr_db + 0 < ofdm_floor + 3.0 && expected_payload_bps > 25.0)
          expected_payload_bps = 25.0
        payload = (file_bytes * 8.0) / expected_payload_bps
      }
      margin = 20.0
      expected = handshake + payload + disconnect_after + margin
      ceiling = int(expected * 1.8 + 0.999)
      minimum = (scenario_kind == "message" ? 120 : 90)
      if (ceiling < minimum) ceiling = minimum
      print ceiling
    }'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --channel) CHANNEL="${2:?}"; shift 2 ;;
    --snr-db) SNR_DB="${2:?}"; shift 2 ;;
    --cfo-hz) CFO_HZ="${2:?}"; shift 2 ;;
    --cfo-step) CFO_STEP="${2:?}"; shift 2 ;;
    --cfo-profile) CFO_PROFILE="${2:?}"; shift 2 ;;
    --noise-bed-wav) NOISE_BED_WAV="${2:?}"; shift 2 ;;
    --clock-ppm) CLOCK_PPM="${2:?}"; shift 2 ;;
    --tx-model) TX_MODEL="${2:?}"; shift 2 ;;
    --tx-pa) TX_PA="${2:?}"; shift 2 ;;
    --rx-filter) RX_FILTER="${2:?}"; shift 2 ;;
    --narrow-filter-wideband) NARROW_FILTER_WIDEBAND=1; shift ;;
    --bandwidth) BANDWIDTH="${2:?}"; shift 2 ;;
    --rx-gain-db) RX_GAIN_DB="${2:?}"; shift 2 ;;
    --snr-profile) SNR_PROFILE="${2:?}"; shift 2 ;;
    --full-duplex) FULL_DUPLEX=1; shift ;;
    --third-caller) THIRD_CALLER="$2"; shift 2 ;;
    --monitor-listener) MONITOR_LISTENER=1; shift ;;
    --monitor-listener=*) MONITOR_LISTENER=1; MONITOR_DIAL_HZ="${1#*=}"; shift ;;
    --vox) VOX="$2"; shift 2 ;;
    --radio-path) RADIO_PATH=1; shift ;;
    --vox-unannounced) VOX_UNANNOUNCED=1; shift ;;
    --manual-accept) ACCEPT_DELAY_MS=0; shift ;;
    --manual-accept=*) ACCEPT_DELAY_MS="${1#*=}"; shift ;;
    --record) RECORD=1; shift ;;
    --engine-trace) ENGINE_TRACE=1; shift ;;
    --screenshots) SCREENSHOTS="$2"; shift 2 ;;
    --seed) SEED="${2:?}"; shift 2 ;;
    --expect-rate) EXPECT_RATE="${2:?}"; shift 2 ;;
    --expect-mod) EXPECT_MOD="${2:?}"; shift 2 ;;
    --out) OUT="${2:?}"; shift 2 ;;
    --exit-after) EXIT_AFTER="${2:?}"; shift 2 ;;
    --auto-disconnect-after) DISCONNECT_AFTER="${2:?}"; DISCONNECT_AFTER_SET=1; shift 2 ;;
    --file-kb) FILE_KB="${2:?}"; FILE_KB_SET=1; shift 2 ;;
    --file-path) FILE_PATH="${2:?}"; shift 2 ;;
    --message-only) SCENARIO_KIND="message"; shift ;;
    --message) MESSAGE_TEXT="${2:?}"; MESSAGE_ARGS_USED=1; shift 2 ;;
    --message-count) MESSAGE_COUNT="${2:?}"; MESSAGE_ARGS_USED=1; shift 2 ;;
    --message-interval) MESSAGE_INTERVAL="${2:?}"; MESSAGE_ARGS_USED=1; shift 2 ;;
    --message-vary-len) MESSAGE_VARY_LEN=1; MESSAGE_ARGS_USED=1; shift ;;
    --reply-message) REPLY_MESSAGE="${2:?}"; REPLY_MESSAGE_SET=1; MESSAGE_ARGS_USED=1; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ "$SCENARIO_KIND" == "file" && "$MESSAGE_ARGS_USED" -ne 0 ]]; then
  echo "Message options require --message-only; file and message payloads are intentionally not mixed." >&2
  exit 2
fi
if [[ "$SCENARIO_KIND" == "message" && ( "$FILE_KB_SET" -ne 0 || -n "$FILE_PATH" ) ]]; then
  echo "--file-kb / --file-path cannot be combined with --message-only." >&2
  exit 2
fi
if [[ -n "$FILE_PATH" ]]; then
  if [[ "$FILE_KB_SET" -ne 0 ]]; then
    echo "--file-path and --file-kb are exclusive (the file's size is its own)." >&2
    exit 2
  fi
  if [[ ! -f "$FILE_PATH" || ! -s "$FILE_PATH" ]]; then
    echo "--file-path $FILE_PATH: not a non-empty regular file." >&2
    exit 2
  fi
  # Absolute: the stations run from their own directories.
  FILE_PATH="$(cd "$(dirname "$FILE_PATH")" && pwd)/$(basename "$FILE_PATH")"
fi
# The stations' bandwidth (the operator's selection; the sim reads ULTRA_FORCE_WAVEFORM, app.cpp).
# A conflicting export is an error, never silently resolved: the run must be what summary.env says.
FORCED_WAVEFORM="${ULTRA_FORCE_WAVEFORM:-}"
case "$BANDWIDTH" in
  "") [[ "$FORCED_WAVEFORM" == "OFDM_NARROW" ]] && BANDWIDTH=500 || BANDWIDTH=2300 ;;
  500)
    if [[ -n "$FORCED_WAVEFORM" && "$FORCED_WAVEFORM" != "OFDM_NARROW" ]]; then
      echo "--bandwidth 500 conflicts with the exported ULTRA_FORCE_WAVEFORM=$FORCED_WAVEFORM." >&2
      exit 2
    fi
    export ULTRA_FORCE_WAVEFORM=OFDM_NARROW ;;
  2300)
    if [[ "$FORCED_WAVEFORM" == "OFDM_NARROW" ]]; then
      echo "--bandwidth 2300 conflicts with the exported ULTRA_FORCE_WAVEFORM=OFDM_NARROW (a 500 Hz station)." >&2
      exit 2
    fi ;;
  *) echo "--bandwidth must be 500 or 2300 (got '$BANDWIDTH')." >&2; exit 2 ;;
esac
# A wideband caller connects only if the IF filter passes enough of the handshake (chirp 300-2700 Hz,
# src/sync/chirp_sync.hpp; CONNECT carriers and tones 500-2500 Hz). Measured 2026-12-08 (Windows, AWGN 20,
# seed 42, 4 KB): 300-2100 (75 % of the sweep) PASS; 300-1800 (62.5 %), 300-1500 and 900-2100 (50 %) and
# 1250-1750 (21 %) never connected - no PONG (BUG-PING-SSB-FILTER-TRAINING-UNSEEN). Since 2026-12-09 the
# PING was answered there; the CONNECT then rarely decodes (300-1800 / 300-1500 / 900-2100, 2 seeds each: 1
# of 6 connected, BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER). Below 70 % of the sweep (1680 Hz) only a 500 Hz
# station connects: an operator with that filter selects 500 Hz. --narrow-filter-wideband measures the edge.
if [[ -n "$RX_FILTER" ]]; then
  if [[ ! "$RX_FILTER" =~ ^([0-9]+)-([0-9]+)$ ]]; then
    echo "--rx-filter must be LOW-HIGH in Hz (got '$RX_FILTER')." >&2
    exit 2
  fi
  rx_lo=${BASH_REMATCH[1]}; rx_hi=${BASH_REMATCH[2]}
  chirp_lo=300; chirp_hi=2700
  overlap=$(( (rx_hi < chirp_hi ? rx_hi : chirp_hi) - (rx_lo > chirp_lo ? rx_lo : chirp_lo) ))
  (( overlap < 0 )) && overlap=0
  if (( overlap * 100 < 70 * (chirp_hi - chirp_lo) )) && [[ "$BANDWIDTH" != "500" ]] \
     && (( ! NARROW_FILTER_WIDEBAND )); then
    echo "--rx-filter $RX_FILTER passes $overlap of the 2400 Hz wideband handshake chirp (300-2700 Hz); below"          "1680 Hz (70 %) a wideband CONNECT rarely decodes (measured: 300-2100 passes, 300-1800 connected"          "1 of 2). Add --bandwidth 500, widen the filter, or --narrow-filter-wideband to measure it." >&2
    exit 2
  fi
fi
if [[ ! "$MESSAGE_COUNT" =~ ^[1-9][0-9]*$ ]]; then
  echo "--message-count must be a positive integer." >&2
  exit 2
fi
if [[ ! "$MESSAGE_INTERVAL" =~ ^[1-9][0-9]*$ ]]; then
  echo "--message-interval must be a positive integer." >&2
  exit 2
fi
MESSAGE_COUNT=$((10#$MESSAGE_COUNT))
MESSAGE_INTERVAL=$((10#$MESSAGE_INTERVAL))
if [[ "$SCENARIO_KIND" == "message" && -z "$MESSAGE_TEXT" ]]; then
  echo "--message text must not be empty." >&2
  exit 2
fi
if [[ "$REPLY_MESSAGE_SET" -ne 0 && -z "$REPLY_MESSAGE" ]]; then
  echo "--reply-message text must not be empty." >&2
  exit 2
fi
if [[ "$MESSAGE_TEXT" == *$'\n'* || "$MESSAGE_TEXT" == *$'\r'* ||
      "$REPLY_MESSAGE" == *$'\n'* || "$REPLY_MESSAGE" == *$'\r'* ]]; then
  echo "Message text must be a single log-safe line (no CR/LF)." >&2
  exit 2
fi
if [[ "$ACCEPT_DELAY_MS" != "-1" && ! "$ACCEPT_DELAY_MS" =~ ^[0-9]+$ ]]; then
  echo "--manual-accept=DELAY_MS takes a non-negative integer (milliseconds)." >&2
  exit 2
fi
if [[ "$SCENARIO_KIND" == "message" && "$DISCONNECT_AFTER_SET" -eq 0 ]]; then
  DISCONNECT_AFTER=2
fi
if [[ -n "$SNR_PROFILE" ]]; then
  # The noise floor sits at the profile's maximum SNR; the simulator scales the signal down from
  # there (it validates the spec itself).
  SNR_DB="$(printf '%s\n' "$SNR_PROFILE" | tr ',' '\n' | awk -F: 'NF == 2 && ($2 + 0 > m || NR == 1) { m = $2 + 0 } END { printf "%g", m }')"
fi
if [[ "$SCENARIO_KIND" == "message" ]] &&
   [[ ! "$DISCONNECT_AFTER" =~ ^[1-9][0-9]*$ ]]; then
  echo "--message-only requires --auto-disconnect-after > 0 so the harness can prove the TX backlog drained." >&2
  exit 2
fi

# ---------------------------------------------------------------------------
# Rate pinning for fixed-rung probes. The adaptive ladder is the production default, so a bare run
# is the out-of-box adaptive run. Overridable defaults (`:=`):
#   ULTRA_LOCK_RATE=1                                     pin the negotiated rate
#   ULTRA_FORCE_DATA_MOD=8PSK ULTRA_FORCE_DATA_RATE=R3_4  force a rung
: "${ULTRA_LOCK_RATE:=0}"            ; export ULTRA_LOCK_RATE
echo "config: SCENARIO=$SCENARIO_KIND LOCK_RATE=$ULTRA_LOCK_RATE${ULTRA_FORCE_DATA_MOD:+ FORCE_MOD=$ULTRA_FORCE_DATA_MOD}${ULTRA_FORCE_DATA_RATE:+ FORCE_RATE=$ULTRA_FORCE_DATA_RATE}"

if [[ -z "$OUT" ]]; then
  stamp="$(date +%Y%m%d_%H%M%S)"
  if [[ "$SCENARIO_KIND" == "file" ]]; then
    OUT="/tmp/qam16_ladder_${CHANNEL}_snr${SNR_DB}_seed${SEED}_${stamp}"
  else
    OUT="/tmp/gui_qso_message_${CHANNEL}_snr${SNR_DB}_seed${SEED}_${stamp}"
  fi
fi

mkdir -p "$OUT"
TOKENS="$OUT/tokens.conf"
# The stations run from their own empty HOME: the GUI reads its settings from
# $HOME/.config/ultra/settings.ini, and an operator's real settings (2026-12-01: a TX drive of
# 0.25 set for a real radio, 6 dB under the default 0.5 the gate's --snr-db is calibrated on) made
# every run 6 dB weaker than its --snr-db. A gate never depends on the operator's machine.
GUI_HOME="$OUT/gui_home"
mkdir -p "$GUI_HOME/.config/ultra" "$GUI_HOME/Downloads"
if [[ "$ON_WINDOWS" -eq 1 ]]; then
  # The same isolation on Windows: settings come from %APPDATA%\ProjectUltra, received files go
  # to %USERPROFILE%\Downloads. Only the stations read them.
  APPDATA="$(cygpath -w "$GUI_HOME")"
  USERPROFILE="$APPDATA"
  export APPDATA USERPROFILE
fi
# Each station keeps its own diagnostics journal (ULTRA_DIAGNOSTICS_DIR): the shared HOME put
# both stations' session journals in one folder with nothing to tell them apart.
# tools/make_replay_bundle.sh pairs OUT/diagnostics/<station> with OUT/<station>_rx.f32 (--record).
PAYLOAD="$OUT/qam16_${FILE_KB}KB.bin"
if [[ -n "$FILE_PATH" ]]; then PAYLOAD="$FILE_PATH"; fi
MESSAGE_TX_CAPTURE="$OUT/message_alpha_tx.txt"
MESSAGE_RX_CAPTURE="$OUT/message_bravo_rx.txt"
MESSAGE_EXPECTED="$OUT/message_expected.txt"
REPLY_TX_CAPTURE="$OUT/reply_bravo_tx.txt"
REPLY_RX_CAPTURE="$OUT/reply_alpha_rx.txt"
REPLY_EXPECTED="$OUT/reply_expected.txt"
MESSAGE_TEXT_BYTES="$(LC_ALL=C printf '%s' "$MESSAGE_TEXT" | wc -c | tr -d '[:space:]')"
REPLY_MESSAGE_BYTES="$(LC_ALL=C printf '%s' "$REPLY_MESSAGE" | wc -c | tr -d '[:space:]')"
if [[ "$SCENARIO_KIND" == "message" ]]; then
  FILE_BYTES=0
  # Vary-length currently draws from a roughly 360-byte built-in corpus. Use
  # its conservative upper bound for deadline sizing; exact transmitted bytes
  # are recovered from ALPHA's operator log for the verdict.
  if [[ "$MESSAGE_VARY_LEN" -eq 1 ]]; then
    MESSAGE_BYTES_ESTIMATE=400
  else
    MESSAGE_BYTES_ESTIMATE=$((MESSAGE_TEXT_BYTES + 2 + ${#MESSAGE_COUNT}))
  fi
elif [[ -n "$FILE_PATH" ]]; then
  FILE_BYTES="$(wc -c < "$FILE_PATH" | tr -d '[:space:]')"
  MESSAGE_BYTES_ESTIMATE=0
else
  FILE_BYTES=$((FILE_KB * 1024))
  MESSAGE_BYTES_ESTIMATE=0
fi
# A/B runs at the same channel seed must also transmit the same bits. The old
# /dev/urandom fixture changed both the code and payload between arms, weakening
# a paired FEC comparison. Override separately when desired, otherwise bind the
# deterministic payload to the OTASim seed.
PAYLOAD_SEED="${ULTRA_SCENARIO_PAYLOAD_SEED:-$SEED}"
if [[ -z "$EXIT_AFTER" ]]; then
  EXIT_AFTER="$(estimate_exit_after)"
fi
# --cfo-step T:HZ = a profile: CFO_HZ until T, HZ 1 ms later (phase-continuous).
if [[ -n "$CFO_STEP" && -z "$CFO_PROFILE" ]]; then
  CFO_PROFILE="0:${CFO_HZ},${CFO_STEP%%:*}:${CFO_HZ},$(awk -v t="${CFO_STEP%%:*}" 'BEGIN{printf "%g", t + 0.001}'):${CFO_STEP##*:}"
fi
SERVER_LOG="$OUT/serve.log"
ALPHA_LOG="$OUT/alpha.log"
BRAVO_LOG="$OUT/bravo.log"
E2E_SERVER_LOG="$OUT/e2e_server.log"
E2E_ALPHA_LOG="$OUT/e2e_alpha.log"
E2E_BRAVO_LOG="$OUT/e2e_bravo.log"
SUMMARY="$OUT/summary.env"

count_pattern() {
  local pattern="$1"
  local file="$2"
  grep -Ec "$pattern" "$file" 2>/dev/null || true
}

count_lines() {
  local file="$1"
  if [[ ! -f "$file" ]]; then
    printf '0\n'
    return
  fi
  wc -l < "$file" | tr -d '[:space:]'
}

first_line_number() {
  local pattern="$1"
  local file="$2"
  grep -nE "$pattern" "$file" 2>/dev/null | head -1 | cut -d: -f1 || true
}

last_line_number() {
  local pattern="$1"
  local file="$2"
  grep -nE "$pattern" "$file" 2>/dev/null | tail -1 | cut -d: -f1 || true
}

extract_message_texts() {
  # Operator-event log lines are the application boundary: TX contains exactly
  # what Connection accepted; RX contains exactly what the peer reassembled.
  # Comparing these ordered files catches loss, duplication, reordering, silent
  # truncation and payload corruption without relying on regex-safe user text.
  sed -nE 's/.*TX #[0-9]+ -> [^:]+: //p' "$ALPHA_LOG" 2>/dev/null \
    > "$MESSAGE_TX_CAPTURE" || true
  sed -nE 's/.*\[RX ALPHA\] //p' "$BRAVO_LOG" 2>/dev/null \
    > "$MESSAGE_RX_CAPTURE" || true
  sed -nE 's/.*TX #[0-9]+ -> [^:]+: //p' "$BRAVO_LOG" 2>/dev/null \
    > "$REPLY_TX_CAPTURE" || true
  sed -nE 's/.*\[RX BRAVO\] //p' "$ALPHA_LOG" 2>/dev/null \
    > "$REPLY_RX_CAPTURE" || true
}

write_fixed_message_expectation() {
  : > "$MESSAGE_EXPECTED"
  local i
  for ((i = 1; i <= MESSAGE_COUNT; ++i)); do
    printf '%s #%d\n' "$MESSAGE_TEXT" "$i" >> "$MESSAGE_EXPECTED"
  done
}

message_numbers_are_ordered() {
  local file="$1"
  awk -v expected_count="$MESSAGE_COUNT" '
    {
      suffix = " #" NR
      if (length($0) < length(suffix) ||
          substr($0, length($0) - length(suffix) + 1) != suffix) bad = 1
    }
    END { print (NR == expected_count && !bad) ? 1 : 0 }
  ' "$file" 2>/dev/null
}

sum_cw_fail() {
  local file="$1"
  local sum
  sum="$(
    grep -Eo 'cw_fail=[0-9]+' "$file" 2>/dev/null |
      cut -d= -f2 |
      awk '{s += $1} END {print s + 0}'
  )"
  printf '%s\n' "${sum:-0}"
}

# Burst-path (OFDM FILE) decode failures. The file path does NOT emit `cw_fail=`:
# it reconstructs each frame-interleaved group through the deinterleaver and logs
# "Frame deinterleave decode FAILED (n/m CWs)" per failed frame (SUCCESS on the good
# ones). So on a file transfer `cw_fail` is structurally ~always 0 and is BLIND to the
# real decode trouble — this counter is the burst-path equivalent (the per-frame
# erasure the channel inflicts under fading, all recovered by ARQ). Count both logs
# (the receiver emits these; the sender stays 0) so the metric is side-symmetric.
count_deinterleave_fail() { count_pattern 'Frame deinterleave decode FAILED' "$1"; }
count_deinterleave_ok()   { count_pattern 'Frame deinterleave decode SUCCESS' "$1"; }

count_unexpected_rate() {
  local file="$1" n rc=0
  n="$(awk -v expected="$EXPECT_RATE" '
    /Data mode set to:/ {
      if (index($0, " " expected " ") == 0) ++n
    }
    END { print n + 0 }
  ' "$file" 2>>"$OUT/gate_read_errors.log")" || rc=$?
  # Polled while the station still writes the log: a failed read counts nothing this poll and the
  # next poll reads again, as count_pattern's `|| true` does. Unguarded under `set -e`, awk's exit 2
  # killed two of 63 runs mid-transfer (BUG-GATE-POLL-ABORT, 2026-12-08); the error is kept.
  if (( rc != 0 )); then
    echo "$(date +%H:%M:%S) count_unexpected_rate: awk exit $rc on $file" >> "$OUT/gate_read_errors.log"
    n=0
  fi
  echo "${n:-0}"
}

sum_tx_samples() {
  local file="$1"
  { grep -E 'TX(:| Burst:).* -> [0-9]+ samples' "$file" 2>/dev/null || true; } |
    sed -E 's/.* -> ([0-9]+) samples.*/\1/' |
    awk '{s += $1} END {printf "%.0f", s + 0}'
}

tx_seconds_from_samples() {
  awk -v samples="$1" 'BEGIN { printf "%.3f", samples / 48000.0 }'
}

tx_duty_pct() {
  awk -v samples="$1" -v elapsed="$2" '
    BEGIN {
      if (elapsed <= 0) {
        printf "0.0"
      } else {
        printf "%.1f", (samples / 48000.0) * 100.0 / elapsed
      }
    }'
}

unexpected_data_mode_pattern() {
  case "$EXPECT_MOD" in
    16QAM|QAM16)
      printf '%s\n' 'Adaptive downgrade queued: .* -> (D8PSK|DQPSK|QPSK|8PSK|QAM8)|MODE_CHANGE: OFDM (D8PSK|DQPSK|QPSK|8PSK|QAM8) |Data mode set to: (D8PSK|DQPSK|QPSK|8PSK|QAM8)|TX: Using (D8PSK|DQPSK|QPSK|8PSK|QAM8)'
      ;;
    QPSK)
      printf '%s\n' 'Adaptive downgrade queued: .* -> (8PSK|QAM8|QAM16|16QAM)|MODE_CHANGE: OFDM (8PSK|QAM8|QAM16|16QAM) |Data mode set to: (8PSK|QAM8|QAM16|16QAM)|TX: Using (8PSK|QAM8|QAM16|16QAM)'
      ;;
    32QAM|QAM32)
      printf '%s\n' 'Adaptive downgrade queued: .* -> (D8PSK|DQPSK|QPSK|8PSK|QAM8|QAM16|16QAM)|MODE_CHANGE: OFDM (D8PSK|DQPSK|QPSK|8PSK|QAM8|QAM16|16QAM) |Data mode set to: (D8PSK|DQPSK|QPSK|8PSK|QAM8|QAM16|16QAM)|TX: Using (D8PSK|DQPSK|QPSK|8PSK|QAM8|QAM16|16QAM)'
      ;;
    8PSK|QAM8)
      printf '%s\n' 'Adaptive downgrade queued: .* -> (D8PSK|DQPSK|QPSK|QAM16|16QAM)|MODE_CHANGE: OFDM (D8PSK|DQPSK|QPSK|QAM16|16QAM) |Data mode set to: (D8PSK|DQPSK|QPSK|QAM16|16QAM)|TX: Using (D8PSK|DQPSK|QPSK|QAM16|16QAM)'
      ;;
    *)
      printf '%s\n' 'Adaptive downgrade queued:|MODE_CHANGE: OFDM |Data mode set to:|TX: Using '
      ;;
  esac
}

collect_metrics() {
  mode_pattern="configured for ${EXPECT_MOD} ${EXPECT_RATE}"
  unexpected_mode_pattern="$(unexpected_data_mode_pattern)"
  alpha_mode_count="$(count_pattern "$mode_pattern" "$ALPHA_LOG")"
  bravo_mode_count="$(count_pattern "$mode_pattern" "$BRAVO_LOG")"
  # The mode the run ACTUALLY negotiated (last "Data mode set to: <MOD> <RATE>"), recorded
  # for diagnostics — on a fading channel the rate is seed-dependent (Good vs Moderate
  # classification), so a sweep must read this rather than assume EXPECT_RATE.
  actual_data_mode="$(
    grep -Eo 'Data mode set to: [A-Z0-9]+ R[0-9]+/[0-9]+' "$ALPHA_LOG" 2>/dev/null |
      tail -1 | sed -E 's/Data mode set to: //' || true
  )"
  [[ -z "$actual_data_mode" ]] && actual_data_mode="unknown"
  alpha_unexpected_modes="$(count_pattern "$unexpected_mode_pattern" "$ALPHA_LOG")"
  bravo_unexpected_modes="$(count_pattern "$unexpected_mode_pattern" "$BRAVO_LOG")"
  alpha_unexpected_rates="$(count_unexpected_rate "$ALPHA_LOG")"
  bravo_unexpected_rates="$(count_unexpected_rate "$BRAVO_LOG")"
  # Force knobs select the entry profile; ULTRA_LOCK_RATE is what pins it after
  # handshake. Keep the unexpected-mode watchdog active for locked probes so a
  # force/authority configuration error cannot be reported as a fixed-rung PASS.
  #
  # --expect-mod any|coherent (2026-06-12, Phase 1): the adaptive ladder is ALLOWED to
  # vary/promote the modulation (e.g. QPSK -> 16QAM), so a
  # modulation change is EXPECTED, not a failure. Same disable so the watchdog doesn't
  # false-kill a legitimate promotion. PASS still requires CRC-clean delivery + Transfer
  # complete; only the modulation-pinning check is relaxed.
  #
  # 2026-07-02: with the fade-riding ladder default-ON (ULTRA_LOCK_RATE=0), mid-transfer
  # rate/modulation moves are the MECHANISM, not a failure — the pinning watchdog only
  # applies when the operator pinned the rate (ULTRA_LOCK_RATE=1).
  if [[ "$EXPECT_MOD" == "any" || "$EXPECT_MOD" == "coherent" \
        || "${ULTRA_LOCK_RATE:-0}" == "0" ]]; then
    alpha_unexpected_modes=0
    bravo_unexpected_modes=0
    alpha_unexpected_rates=0
    bravo_unexpected_rates=0
  fi
  file_crc_ok="$(count_pattern "\\[FILE\\] Received .*\\(${FILE_BYTES} bytes, CRC ok|FileTransfer: Received OK \\(${FILE_BYTES} bytes|Received OK .*${FILE_BYTES} bytes.*CRC" "$BRAVO_LOG")"
  alpha_file_done="$(count_pattern '\[FILE\] Transfer complete|FileTransfer: Transfer complete' "$ALPHA_LOG")"
  alpha_disconnected="$(count_pattern '\[SYS\] Disconnected|Connection state changed: 0|Disconnected from' "$ALPHA_LOG")"
  bravo_disconnected="$(count_pattern '\[SYS\] Disconnected|Connection state changed: 0|Disconnected from' "$BRAVO_LOG")"
  alpha_retx="$(count_pattern 'SR-ARQ: Retransmitting' "$ALPHA_LOG")"
  bravo_retx="$(count_pattern 'SR-ARQ: Retransmitting' "$BRAVO_LOG")"
  alpha_cwfail="$(sum_cw_fail "$ALPHA_LOG")"
  bravo_cwfail="$(sum_cw_fail "$BRAVO_LOG")"
  alpha_deint_fail="$(count_deinterleave_fail "$ALPHA_LOG")"
  bravo_deint_fail="$(count_deinterleave_fail "$BRAVO_LOG")"
  alpha_deint_ok="$(count_deinterleave_ok "$ALPHA_LOG")"
  bravo_deint_ok="$(count_deinterleave_ok "$BRAVO_LOG")"
  # Honest TOTAL decode failures = partial-CW failures (cw_fail=, control/non-burst path)
  # + whole-frame burst deinterleave failures (the file path). CWFAIL alone reads ~0 on a
  # file transfer even when fading erased a large fraction of frames (all ARQ-recovered).
  alpha_decode_fail=$((alpha_cwfail + alpha_deint_fail))
  bravo_decode_fail=$((bravo_cwfail + bravo_deint_fail))
  alpha_adaptive_mode_changes="$(count_pattern 'Connection: Adaptive MODE_CHANGE at TX boundary' "$ALPHA_LOG")"
  bravo_adaptive_mode_changes="$(count_pattern 'Connection: Adaptive MODE_CHANGE at TX boundary' "$BRAVO_LOG")"
  alpha_advisory_switches="$(count_pattern '\[ADPT\].*hysteresis allows switch' "$ALPHA_LOG")"
  bravo_advisory_switches="$(count_pattern '\[ADPT\].*hysteresis allows switch' "$BRAVO_LOG")"
  alpha_tx_samples="$(sum_tx_samples "$ALPHA_LOG")"
  bravo_tx_samples="$(sum_tx_samples "$BRAVO_LOG")"

  message_tx_count=0
  message_rx_count=0
  message_delivered_count=0
  message_exact_match=0
  message_numbers_ordered=0
  reply_tx_count=0
  reply_rx_count=0
  reply_delivered_count=0
  reply_exact_match=0
  reply_threshold_count=0
  reply_after_all_messages=0
  alpha_payload_drained_count=0
  bravo_payload_drained_count=0
  message_payload_drained_count=0
  if [[ "$SCENARIO_KIND" == "message" ]]; then
    extract_message_texts
    if [[ "$MESSAGE_VARY_LEN" -eq 1 ]]; then
      cp "$MESSAGE_TX_CAPTURE" "$MESSAGE_EXPECTED"
    else
      write_fixed_message_expectation
    fi
    printf '%s\n' "$REPLY_MESSAGE" > "$REPLY_EXPECTED"

    message_tx_count="$(count_lines "$MESSAGE_TX_CAPTURE")"
    message_rx_count="$(count_lines "$MESSAGE_RX_CAPTURE")"
    message_delivered_count="$(count_pattern 'OK #[0-9]+ delivered' "$ALPHA_LOG")"
    message_numbers_ordered="$(message_numbers_are_ordered "$MESSAGE_TX_CAPTURE")"
    if [[ "$message_tx_count" -eq "$MESSAGE_COUNT" &&
          "$message_rx_count" -eq "$MESSAGE_COUNT" ]] &&
       cmp -s "$MESSAGE_EXPECTED" "$MESSAGE_TX_CAPTURE" &&
       cmp -s "$MESSAGE_TX_CAPTURE" "$MESSAGE_RX_CAPTURE"; then
      message_exact_match=1
    fi

    reply_tx_count="$(count_lines "$REPLY_TX_CAPTURE")"
    reply_rx_count="$(count_lines "$REPLY_RX_CAPTURE")"
    reply_delivered_count="$(count_pattern 'OK #[0-9]+ delivered' "$BRAVO_LOG")"
    reply_threshold_count="$(count_pattern "auto-reply threshold reached \(${MESSAGE_COUNT}/${MESSAGE_COUNT}\)" "$BRAVO_LOG")"
    if [[ "$REPLY_MESSAGE_SET" -eq 0 ]]; then
      if [[ "$reply_tx_count" -eq 0 && "$reply_rx_count" -eq 0 ]]; then
        reply_exact_match=1
        reply_after_all_messages=1
      fi
    elif [[ "$reply_tx_count" -eq 1 && "$reply_rx_count" -eq 1 ]] &&
         cmp -s "$REPLY_EXPECTED" "$REPLY_TX_CAPTURE" &&
         cmp -s "$REPLY_TX_CAPTURE" "$REPLY_RX_CAPTURE"; then
      reply_exact_match=1
    fi
    if [[ "$REPLY_MESSAGE_SET" -eq 1 ]]; then
      last_message_rx_line="$(last_line_number '\[RX ALPHA\] ' "$BRAVO_LOG")"
      reply_threshold_line="$(first_line_number "auto-reply threshold reached \(${MESSAGE_COUNT}/${MESSAGE_COUNT}\)" "$BRAVO_LOG")"
      reply_tx_line="$(first_line_number 'TX #[0-9]+ -> [^:]+: ' "$BRAVO_LOG")"
      if [[ "$reply_threshold_count" -eq 1 &&
            -n "$last_message_rx_line" && -n "$reply_threshold_line" && -n "$reply_tx_line" &&
            "$reply_threshold_line" -gt "$last_message_rx_line" &&
            "$reply_tx_line" -gt "$reply_threshold_line" ]]; then
        reply_after_all_messages=1
      fi
    fi
    alpha_payload_drained_count="$(count_pattern '\[scenario\] auto-disconnect \(payload drained,' "$ALPHA_LOG")"
    bravo_payload_drained_count="$(count_pattern '\[scenario\] auto-disconnect \(payload drained,' "$BRAVO_LOG")"
    message_payload_drained_count=$((alpha_payload_drained_count + bravo_payload_drained_count))
  fi

  # ALPHA (sender) goodput ONLY — this is the honest on-air throughput. ALPHA's
  # "Transfer complete" timer spans the entire transfer (TX start -> done),
  # including every resend, escalation, and turnaround. BRAVO's "Received OK"
  # timer only spans its first-decode -> last-decode window, which is roughly
  # constant (~86 s for 21 KB) regardless of how many resends ALPHA paid, so it
  # OVER-reports and hides deep-fade cost (e.g. seed 2: BRAVO 2.0 kbps vs ALPHA
  # 1.04 kbps before the NACK fix). Never grep BRAVO_LOG for goodput.
  goodput_kbps="$(
    grep -E '\[FILE\] Transfer complete.*[0-9.]+ kbps|FileTransfer: Transfer complete.*[0-9.]+ kbps' "$ALPHA_LOG" 2>/dev/null |
      tail -1 |
      sed -E 's/.* ([0-9]+([.][0-9]+)?) kbps.*/\1/' || true
  )"
  if [[ -n "$goodput_kbps" ]]; then
    goodput_bps="$(awk -v k="$goodput_kbps" 'BEGIN { printf "%.0f", k * 1000.0 }')"
  else
    goodput_bps="0"
  fi
}

scenario_passed() {
  if [[ "$SCENARIO_KIND" == "message" ]]; then
    if ! [[ "$alpha_unexpected_modes" -eq 0 &&
            "$bravo_unexpected_modes" -eq 0 &&
            "$alpha_unexpected_rates" -eq 0 &&
            "$bravo_unexpected_rates" -eq 0 &&
            "$message_tx_count" -eq "$MESSAGE_COUNT" &&
            "$message_rx_count" -eq "$MESSAGE_COUNT" &&
            "$message_delivered_count" -eq "$MESSAGE_COUNT" &&
            "$message_exact_match" -eq 1 &&
            "$message_numbers_ordered" -eq 1 &&
            "$message_payload_drained_count" -gt 0 ]]; then
      return 1
    fi
    if [[ "$REPLY_MESSAGE_SET" -eq 1 ]]; then
      [[ "$reply_tx_count" -eq 1 ]] &&
      [[ "$reply_rx_count" -eq 1 ]] &&
      [[ "$reply_delivered_count" -eq 1 ]] &&
      [[ "$reply_exact_match" -eq 1 ]] &&
      [[ "$reply_after_all_messages" -eq 1 ]] &&
      [[ "$bravo_payload_drained_count" -gt 0 ]]
    else
      [[ "$reply_tx_count" -eq 0 ]] &&
      [[ "$reply_rx_count" -eq 0 ]] &&
      [[ "$reply_delivered_count" -eq 0 ]] &&
      [[ "$reply_exact_match" -eq 1 ]] &&
      [[ "$alpha_payload_drained_count" -gt 0 ]]
    fi
    return
  fi

  # PASS = the file delivered CRC-clean (BRAVO verified the file + ALPHA finalized the
  # transfer). DELIVERY is the verdict.
  #
  # Adaptive runs do not have to hit the exact expected (mod, rate). The old gate
  # `alpha_mode_count>0 && bravo_mode_count>0` counted the literal string
  # "configured for <EXPECT_MOD> <EXPECT_RATE>" and so FALSE-FAILED any delivered transfer
  # whose negotiated rate differed from --expect-rate. That is common and correct on a
  # fading channel: at `good --snr-db 16` the MEASURED fading varies seed-to-seed and many
  # seeds land in the Moderate class (>=0.65), where the ladder rightly picks QPSK R1/4 —
  # not the R2/3 a caller guessed. Those runs delivered CRC-clean but were stamped FAIL
  # (REASON=process_exit_before_pass), corrupting reliability sweeps. The actual negotiated
  # mode is recorded as ACTUAL_DATA_MODE in summary.env for diagnostics. Locked probes
  # are different: every reported data-mode rate must match EXPECT_RATE, and the
  # modulation watchdog below enforces EXPECT_MOD.
  #
  # We reject drift to an unexpected modulation on locked probes (e.g. QAM16 when
  # probing QPSK); rate changes are rejected by the unexpected-rate counters.
  #
  # We intentionally do NOT gate on disconnect bookkeeping: the disconnect INITIATOR (ALPHA,
  # on the payload-drained auto-disconnect) quits during teardown and never logs a
  # "Disconnected" string, so requiring alpha_disconnected>0 false-negatived clean runs.
  # (A delivered-but-no-clean-close run, e.g. BUG-FINACK-001, still PASSes — delivery is the
  # verdict; close cleanliness is tracked separately.)
  [[ "$alpha_unexpected_modes" -eq 0 ]] &&
  [[ "$bravo_unexpected_modes" -eq 0 ]] &&
  [[ "$alpha_unexpected_rates" -eq 0 ]] &&
  [[ "$bravo_unexpected_rates" -eq 0 ]] &&
  [[ "$file_crc_ok" -gt 0 ]] &&
  [[ "$alpha_file_done" -gt 0 ]]
}

hard_failure_reason() {
  local pattern='max retries exceeded|maximum retries exceeded|transfer failed|Transfer failed|FileTransfer: .*failed|FILE.*failed|FAIL .*failed|FAIL before wire submission|SR-ARQ:.*retries exhausted|Connection: Connect failed|Connect failed after|giving up'
  if [[ "${alpha_unexpected_modes:-0}" -gt 0 || "${bravo_unexpected_modes:-0}" -gt 0 \
        || "${alpha_unexpected_rates:-0}" -gt 0 || "${bravo_unexpected_rates:-0}" -gt 0 ]]; then
    echo "unexpected_data_mode"
    return
  fi
  if grep -Eiq "$pattern" "$ALPHA_LOG" "$BRAVO_LOG" 2>/dev/null; then
    echo "hard_failure_marker"
  fi
}

write_summary() {
  local result="$1"
  local reason="$2"
  local elapsed="$3"
  local alpha_tx_seconds bravo_tx_seconds alpha_tx_duty_pct bravo_tx_duty_pct max_tx_duty_pct channel_occupancy_pct
  alpha_tx_seconds="$(tx_seconds_from_samples "${alpha_tx_samples:-0}")"
  bravo_tx_seconds="$(tx_seconds_from_samples "${bravo_tx_samples:-0}")"
  alpha_tx_duty_pct="$(tx_duty_pct "${alpha_tx_samples:-0}" "$elapsed")"
  bravo_tx_duty_pct="$(tx_duty_pct "${bravo_tx_samples:-0}" "$elapsed")"
  max_tx_duty_pct="$(
    awk -v a="$alpha_tx_duty_pct" -v b="$bravo_tx_duty_pct" '
      BEGIN { printf "%.1f", (a > b ? a : b) }'
  )"
  channel_occupancy_pct="$(
    awk -v a="${alpha_tx_samples:-0}" -v b="${bravo_tx_samples:-0}" -v elapsed="$elapsed" '
      BEGIN {
        if (elapsed <= 0) printf "0.0"
        else printf "%.1f", ((a + b) / 48000.0) * 100.0 / elapsed
      }'
  )"
  {
    echo "OUT=$OUT"
    echo "SCENARIO_KIND=$SCENARIO_KIND"
    echo "CHANNEL=$CHANNEL"
    echo "SNR_DB=$SNR_DB"
    echo "CFO_HZ=$CFO_HZ"
    echo "CFO_STEP=$CFO_STEP"
    echo "CFO_PROFILE=$CFO_PROFILE"
    echo "NOISE_BED_WAV=$NOISE_BED_WAV"
    echo "CLOCK_PPM=$CLOCK_PPM"
    echo "TX_MODEL=$TX_MODEL"
    echo "TX_PA=$TX_PA"
    echo "RX_FILTER=$RX_FILTER"
    echo "BANDWIDTH=$BANDWIDTH"
    echo "RX_GAIN_DB=$RX_GAIN_DB"
    echo "SNR_PROFILE=$SNR_PROFILE"
    echo "RADIOS=$([[ "$FULL_DUPLEX" -eq 1 ]] && echo full-duplex || echo half-duplex)"
    echo "MONITOR_LISTENER=$MONITOR_LISTENER"
    if [[ "$MONITOR_LISTENER" -eq 1 ]]; then
      echo "MONITOR_DIAL_HZ=$MONITOR_DIAL_HZ"
      echo "MONITOR_RX=$OUT/monitor_rx.f32"
    fi
    echo "VOX=${VOX:-ptt}"
    echo "RADIO_PATH=$RADIO_PATH"
    echo "MANUAL_ACCEPT_DELAY_MS=$([[ "$ACCEPT_DELAY_MS" == "-1" ]] && echo off || echo "$ACCEPT_DELAY_MS")"
    echo "SEED=$SEED"
    echo "ENV_NONDEFAULT='${ENV_NONDEFAULT:-}'"
    echo "EXPECT_MOD=$EXPECT_MOD"
    echo "EXPECT_RATE=$EXPECT_RATE"
    echo "FILE_BYTES=$FILE_BYTES"
    echo "PAYLOAD_SEED=$PAYLOAD_SEED"
    echo "PAYLOAD_SHA256=$PAYLOAD_SHA256"
    echo "PAYLOAD_PATH=$([[ "$SCENARIO_KIND" == "file" ]] && echo "$PAYLOAD" || echo none)"
    echo "EXIT_AFTER=$EXIT_AFTER"
    echo "ELAPSED_SEC=$elapsed"
    echo "ACTUAL_DATA_MODE=\"$actual_data_mode\""   # quoted: multi-word (e.g. "QPSK R2/3") must stay source-safe
    echo "ALPHA_MODE_COUNT=$alpha_mode_count"
    echo "BRAVO_MODE_COUNT=$bravo_mode_count"
    echo "ALPHA_UNEXPECTED_MODE_COUNT=$alpha_unexpected_modes"
    echo "BRAVO_UNEXPECTED_MODE_COUNT=$bravo_unexpected_modes"
    echo "ALPHA_UNEXPECTED_RATE_COUNT=$alpha_unexpected_rates"
    echo "BRAVO_UNEXPECTED_RATE_COUNT=$bravo_unexpected_rates"
    echo "FILE_CRC_OK_COUNT=$file_crc_ok"
    echo "ALPHA_FILE_DONE_COUNT=$alpha_file_done"
    echo "MESSAGE_COUNT=$MESSAGE_COUNT"
    echo "MESSAGE_INTERVAL_SEC=$MESSAGE_INTERVAL"
    echo "MESSAGE_VARY_LEN=$MESSAGE_VARY_LEN"
    echo "MESSAGE_TEXT_BYTES=$MESSAGE_TEXT_BYTES"
    echo "MESSAGE_TEXT_SHA256=$MESSAGE_TEXT_SHA256"
    echo "MESSAGE_TX_COUNT=$message_tx_count"
    echo "MESSAGE_RX_COUNT=$message_rx_count"
    echo "MESSAGE_DELIVERED_COUNT=$message_delivered_count"
    echo "MESSAGE_EXACT_MATCH=$message_exact_match"
    echo "MESSAGE_NUMBERS_ORDERED=$message_numbers_ordered"
    echo "MESSAGE_EXPECTED_FILE=$MESSAGE_EXPECTED"
    echo "MESSAGE_TX_FILE=$MESSAGE_TX_CAPTURE"
    echo "MESSAGE_RX_FILE=$MESSAGE_RX_CAPTURE"
    echo "REPLY_ENABLED=$REPLY_MESSAGE_SET"
    echo "REPLY_EXPECTED_INBOUND_COUNT=$MESSAGE_COUNT"
    echo "REPLY_MESSAGE_BYTES=$REPLY_MESSAGE_BYTES"
    echo "REPLY_MESSAGE_SHA256=$REPLY_MESSAGE_SHA256"
    echo "REPLY_TX_COUNT=$reply_tx_count"
    echo "REPLY_RX_COUNT=$reply_rx_count"
    echo "REPLY_DELIVERED_COUNT=$reply_delivered_count"
    echo "REPLY_EXACT_MATCH=$reply_exact_match"
    echo "REPLY_THRESHOLD_COUNT=$reply_threshold_count"
    echo "REPLY_AFTER_ALL_MESSAGES=$reply_after_all_messages"
    echo "REPLY_EXPECTED_FILE=$REPLY_EXPECTED"
    echo "REPLY_TX_FILE=$REPLY_TX_CAPTURE"
    echo "REPLY_RX_FILE=$REPLY_RX_CAPTURE"
    echo "ALPHA_PAYLOAD_DRAINED_COUNT=$alpha_payload_drained_count"
    echo "BRAVO_PAYLOAD_DRAINED_COUNT=$bravo_payload_drained_count"
    echo "MESSAGE_PAYLOAD_DRAINED_COUNT=$message_payload_drained_count"
    echo "ALPHA_DISCONNECTED_COUNT=$alpha_disconnected"
    echo "BRAVO_DISCONNECTED_COUNT=$bravo_disconnected"
    echo "GOODPUT_BPS=$goodput_bps"
    echo "ALPHA_RETX_COUNT=$alpha_retx"
    echo "BRAVO_RETX_COUNT=$bravo_retx"
    echo "ALPHA_CWFAIL_COUNT=$alpha_cwfail"
    echo "BRAVO_CWFAIL_COUNT=$bravo_cwfail"
    echo "ALPHA_DEINTERLEAVE_FAIL_COUNT=$alpha_deint_fail"
    echo "BRAVO_DEINTERLEAVE_FAIL_COUNT=$bravo_deint_fail"
    echo "ALPHA_DEINTERLEAVE_OK_COUNT=$alpha_deint_ok"
    echo "BRAVO_DEINTERLEAVE_OK_COUNT=$bravo_deint_ok"
    echo "ALPHA_DECODE_FAIL_COUNT=$alpha_decode_fail"
    echo "BRAVO_DECODE_FAIL_COUNT=$bravo_decode_fail"
    echo "ALPHA_ADAPTIVE_MODE_CHANGE_COUNT=$alpha_adaptive_mode_changes"
    echo "BRAVO_ADAPTIVE_MODE_CHANGE_COUNT=$bravo_adaptive_mode_changes"
    echo "ADAPTIVE_MODE_CHANGE_COUNT=$((alpha_adaptive_mode_changes + bravo_adaptive_mode_changes))"
    echo "ALPHA_ADVISORY_SWITCH_COUNT=$alpha_advisory_switches"
    echo "BRAVO_ADVISORY_SWITCH_COUNT=$bravo_advisory_switches"
    echo "ADVISORY_SWITCH_COUNT=$((alpha_advisory_switches + bravo_advisory_switches))"
    echo "ALPHA_TX_SAMPLES=$alpha_tx_samples"
    echo "BRAVO_TX_SAMPLES=$bravo_tx_samples"
    echo "ALPHA_TX_SECONDS=$alpha_tx_seconds"
    echo "BRAVO_TX_SECONDS=$bravo_tx_seconds"
    echo "ALPHA_TX_DUTY_PCT=$alpha_tx_duty_pct"
    echo "BRAVO_TX_DUTY_PCT=$bravo_tx_duty_pct"
    echo "MAX_TX_DUTY_PCT=$max_tx_duty_pct"
    echo "CHANNEL_OCCUPANCY_PCT=$channel_occupancy_pct"
    echo "ALPHA_LOG=$ALPHA_LOG"
    echo "BRAVO_LOG=$BRAVO_LOG"
    echo "E2E_SERVER_LOG=$E2E_SERVER_LOG"
    echo "E2E_ALPHA_LOG=$E2E_ALPHA_LOG"
    echo "E2E_BRAVO_LOG=$E2E_BRAVO_LOG"
    echo "RESULT=$result"
    echo "REASON=$reason"
  } | tee "$SUMMARY"
}

# Every exit writes RESULT and REASON (BUG-GATE-SCRIPT-SILENT-EXIT): about 1 run in 70 ended during the
# connect with nothing but CAFFEINATE_PID in summary.env - under `set -e` a failing command, or a signal
# from outside, ended the script and the trap only stopped the stations. The ERR trap (errtrace: inside
# functions too) names the failing command and line, the signal traps the signal; cleanup appends
# RESULT=FAIL and REASON=script_exit_... when no result was written.
EXIT_CAUSE=""
set -E
trap 'EXIT_CAUSE="exit $? at line $LINENO: ${BASH_COMMAND//$'"'"'\n'"'"'/ }"' ERR
trap 'EXIT_CAUSE="signal TERM"; exit 143' TERM
trap 'EXIT_CAUSE="signal INT"; exit 130' INT
trap 'EXIT_CAUSE="signal HUP"; exit 129' HUP
cleanup() {
  local rc=$?
  stop_bin_processes ultra_gui
  if [[ -n "${SERVER_PID:-}" ]]; then
    kill "$SERVER_PID" 2>/dev/null || true
    wait "$SERVER_PID" 2>/dev/null || true
  fi
  if [[ -n "${SUMMARY:-}" && -f "$SUMMARY" ]] && ! grep -q '^RESULT=' "$SUMMARY" 2>/dev/null; then
    {
      echo "RESULT=FAIL"
      echo "REASON=script_exit_rc${rc}: ${EXIT_CAUSE:-no failing command recorded}"
    } | tee -a "$SUMMARY"
  fi
}
trap cleanup EXIT

cd "$ROOT"

# Keep the DISPLAY awake (and wake it, -u) for the whole run. Not optional: ultra_gui drains
# RX audio into the modem from its render loop, and with vsync on SDL_GL_SwapWindow blocks on
# the display link while the display sleeps — both stations then stop hearing audio ~2 s in and
# the run fails or times out (BUG-GUI-DISPLAY-SLEEP-STALL). One caffeinate per run, tied to this
# script's PID (-w) so it exits with the run. The previous `! pgrep -x caffeinate` guard skipped
# this whenever ANY caffeinate existed — e.g. an agent's `caffeinate -i`, which keeps the system
# awake but lets the display sleep.
if command -v caffeinate >/dev/null 2>&1; then
  caffeinate -dimsu -w $$ >"$OUT/caffeinate.log" 2>&1 &
  echo "CAFFEINATE_PID=$!" | tee -a "$SUMMARY"
fi
# The environment switches every station inherits (the registry is include/ultra/env_registry.hpp;
# each station also journals its own as app.env). The per-station paths this script sets are left out.
# Written here for a run that ends early, and again in the final summary, which rewrites the file.
ENV_NONDEFAULT="$(env | grep -E '^ULTRA_[A-Z0-9_]+=' | grep -vE '^ULTRA_(DIAGNOSTICS_DIR|E2E_DEBUG_LOG)=' \
  | LC_ALL=C sort | tr '\n' ' ' | sed 's/ $//')"
echo "ENV_NONDEFAULT='$ENV_NONDEFAULT'" | tee -a "$SUMMARY"

case "$TX_MODEL" in
  sim) ;;
  # Both stations scale every burst to the same PEAK like the hardware TX path
  # (normalizeTxBurstForHardware), so high-PAPR OFDM data rides below MC-DPSK.
  hardware) export ULTRA_SIM_PAPR_PENALTY=1 ;;
  *) echo "--tx-model must be sim or hardware" >&2; exit 2 ;;
esac

stop_bin_processes ultra_gui
stop_bin_processes ota_simulator serve
sleep 2

MESSAGE_TEXT_SHA256="$(printf '%s' "$MESSAGE_TEXT" | shasum -a 256 | awk '{print $1}')"
REPLY_MESSAGE_SHA256="$(printf '%s' "$REPLY_MESSAGE" | shasum -a 256 | awk '{print $1}')"
if [[ "$SCENARIO_KIND" == "file" && -n "$FILE_PATH" ]]; then
  PAYLOAD_SEED="file"
  PAYLOAD_SHA256="$(shasum -a 256 "$PAYLOAD" | awk '{print $1}')"
elif [[ "$SCENARIO_KIND" == "file" ]]; then
  "$PYTHON" - "$PAYLOAD" "$FILE_BYTES" "$PAYLOAD_SEED" <<'PY'
import random
import sys

path, count, seed = sys.argv[1], int(sys.argv[2]), int(sys.argv[3], 0)
rng = random.Random(seed)
with open(path, "wb") as out:
    remaining = count
    while remaining:
        block = min(remaining, 65536)
        out.write(bytes(rng.randrange(256) for _ in range(block)))
        remaining -= block
PY
  PAYLOAD_SHA256="$(shasum -a 256 "$PAYLOAD" | awk '{print $1}')"
else
  PAYLOAD_SEED="none"
  PAYLOAD_SHA256="none"
fi
printf 'alpha_tok:ALPHA:alpha\nbravo_tok:BRAVO:bravo\n' > "$TOKENS"
if [[ -n "$THIRD_CALLER" ]]; then
  printf 'charlie_tok:CHARLIE:charlie\n' >> "$TOKENS"
fi

# Each radio's own dial and soundcard clock (OTASim gives every sender->receiver pair its own path):
# the two ends sit at +-CFO/2 (ALPHA hears BRAVO at -CFO, BRAVO hears ALPHA at +CFO) and their
# clocks at -+PPM/2 (BRAVO runs PPM fast). With --cfo-profile the two dials move by +-1/2 of it.
# A listener (--monitor-listener) has its own dial and the mid clock.
half_of() { awk -v v="$1" 'BEGIN { printf "%.17g", v / 2 }'; }
minus_half_of() { awk -v v="$1" 'BEGIN { printf "%.17g", -v / 2 }'; }
if [[ -n "$CFO_PROFILE" ]]; then
  DIAL_MAP="ALPHA:0,BRAVO:0"
else
  DIAL_MAP="ALPHA:$(half_of "$CFO_HZ"),BRAVO:$(minus_half_of "$CFO_HZ")"
fi
if [[ -n "$THIRD_CALLER" ]]; then
  DIAL_MAP="$DIAL_MAP,CHARLIE:0"
  printf 'THIRD_CALLER=%s\nCHARLIE_LOG=%s\n' "$THIRD_CALLER" "$OUT/charlie.log" | tee -a "$SUMMARY"
fi
if [[ "$MONITOR_LISTENER" -eq 1 ]]; then
  DIAL_MAP="$DIAL_MAP,MONITOR:$MONITOR_DIAL_HZ"
  printf 'MONITOR_LISTENER=1\nMONITOR_DIAL_HZ=%s\nMONITOR_RX=%s\n' "$MONITOR_DIAL_HZ" "$OUT/monitor_rx.f32" | tee -a "$SUMMARY"
fi

ULTRA_E2E_DEBUG_LOG="$E2E_SERVER_LOG" "$BIN/ota_simulator" serve \
  --bind 127.0.0.1:0 \
  --udp-bind 127.0.0.1:0 \
  --tokens "$TOKENS" \
  --captures-root "$OUT/caps" \
  --lobby-channel "$CHANNEL" \
  --lobby-snr-db "$SNR_DB" \
  --lobby-seed "$SEED" \
  --lobby-dial-hz "$DIAL_MAP" \
  $([[ -n "$CFO_PROFILE" ]] && echo --lobby-cfo-profile "$CFO_PROFILE" --lobby-dial-profile-scale "ALPHA:0.5,BRAVO:-0.5") \
  ${NOISE_BED_WAV:+--noise-bed-wav "$NOISE_BED_WAV"} \
  --lobby-clock-ppm "ALPHA:$(minus_half_of "$CLOCK_PPM"),BRAVO:$(half_of "$CLOCK_PPM")" \
  $([[ "$MONITOR_LISTENER" -eq 1 ]] && echo --lobby-listener "MONITOR=$OUT/monitor_rx.f32") \
  $([[ -n "$THIRD_CALLER" ]] && echo --lobby-tx-level-db "CHARLIE:${THIRD_CALLER%%:*}") \
  ${TX_PA:+--lobby-tx-pa "$TX_PA"} \
  ${RX_FILTER:+--lobby-rx-filter "$RX_FILTER"} \
  ${RX_GAIN_DB:+--lobby-rx-gain-db "$RX_GAIN_DB"} \
  ${SNR_PROFILE:+--lobby-snr-profile "$SNR_PROFILE"} \
  $([[ "$FULL_DUPLEX" -eq 1 ]] && echo --lobby-full-duplex) \
  $([[ -n "$VOX" ]] && echo --lobby-vox-attack-ms "${VOX%%:*}" --lobby-vox-hang-ms "${VOX##*:}") \
  --shutdown-deadline-sec "$((EXIT_AFTER + 120))" >"$SERVER_LOG" 2>&1 &
SERVER_PID=$!

for _ in $(seq 1 80); do
  grep -q OTASIM_SERVE_READY "$SERVER_LOG" 2>/dev/null && break
  sleep 0.25
done
GRPC="$(grep -o 'grpc=[^ ]*' "$SERVER_LOG" | head -1 | cut -d= -f2)"
if [[ -z "$GRPC" ]]; then
  echo "RESULT=FAIL reason=server_start log=$SERVER_LOG" | tee -a "$SUMMARY"
  exit 1
fi

# BRAVO always accepts the call: its protocol auto-accepts, or with --manual-accept its scripted
# Accept answers the prompt. In the bidirectional message scenario it sends one
# exact reply only after every expected application message is delivered.
BRAVO_ARGS=(
  -sim --ota-host "$GRPC" --token bravo_tok --station-id BRAVO
  --session-id lobby
  --auto-accept
  --exit-after "$EXIT_AFTER"
  --log-level debug --log-category all --log-file "$BRAVO_LOG"
)
if [[ "$SCENARIO_KIND" == "message" && "$REPLY_MESSAGE_SET" -eq 1 ]]; then
  # The final sender owns teardown. Waiting on BRAVO's payload-drained marker
  # proves its reply reached terminal DELIVERED state and its protocol backlog
  # is zero before either process can close the link.
  BRAVO_ARGS+=(
    --auto-reply-message "$REPLY_MESSAGE"
    --auto-reply-after-messages "$MESSAGE_COUNT"
    --auto-disconnect-after "$DISCONNECT_AFTER"
  )
fi
if [[ "$RECORD" -eq 1 ]]; then
  BRAVO_ARGS+=(-rec "$OUT/bravo")   # writes $OUT/bravo_rx.f32 / bravo_tx.f32 at exit
fi
if [[ "$ENGINE_TRACE" -eq 1 ]]; then
  BRAVO_ARGS+=(--engine-trace "$OUT/bravo.uetr")
fi
if [[ -n "$SCREENSHOTS" ]]; then
  BRAVO_ARGS+=(--screenshot "$OUT/bravo" --screenshot-at "$SCREENSHOTS")
fi
if [[ -n "$VOX" && "$VOX_UNANNOUNCED" -eq 0 ]]; then
  BRAVO_ARGS+=(--vox-delay-ms "${VOX##*:}")   # the operator sets the radio's VOX delay
fi
if [[ "$RADIO_PATH" -eq 1 ]]; then
  BRAVO_ARGS+=(--radio-path)
fi
if [[ "$ACCEPT_DELAY_MS" != "-1" ]]; then
  # The call waits for BRAVO's operator; --auto-accept (above) is the scripted Accept click.
  BRAVO_ARGS+=(--ask-before-accept --accept-delay-ms "$ACCEPT_DELAY_MS")
fi
HOME="$GUI_HOME" ULTRA_DIAGNOSTICS_DIR="$OUT/diagnostics/bravo" ULTRA_E2E_DEBUG_LOG="$E2E_BRAVO_LOG" "$BIN/ultra_gui" "${BRAVO_ARGS[@]}" >/dev/null 2>&1 &
BRAVO_PID=$!

ALPHA_ARGS=(
  -sim --ota-host "$GRPC" --token alpha_tok --station-id ALPHA
  --session-id lobby
  --auto-connect BRAVO
  --connect-delay "$CONNECT_DELAY"
  --exit-after "$EXIT_AFTER"
  --log-level debug --log-category all --log-file "$ALPHA_LOG"
)
if [[ "$SCENARIO_KIND" == "message" ]]; then
  ALPHA_ARGS+=(
    --auto-send-message "$MESSAGE_TEXT"
    --auto-message-count "$MESSAGE_COUNT"
    --auto-message-interval "$MESSAGE_INTERVAL"
  )
  if [[ "$MESSAGE_VARY_LEN" -eq 1 ]]; then
    ALPHA_ARGS+=(--auto-message-vary-len)
  fi
  if [[ "$REPLY_MESSAGE_SET" -eq 0 ]]; then
    ALPHA_ARGS+=(--auto-disconnect-after "$DISCONNECT_AFTER")
  fi
else
  ALPHA_ARGS+=(
    --auto-send-file "$PAYLOAD"
    --auto-disconnect-after "$DISCONNECT_AFTER"
  )
fi
if [[ "$RECORD" -eq 1 ]]; then
  ALPHA_ARGS+=(-rec "$OUT/alpha")   # writes $OUT/alpha_rx.f32 / alpha_tx.f32 at exit
fi
if [[ "$ENGINE_TRACE" -eq 1 ]]; then
  ALPHA_ARGS+=(--engine-trace "$OUT/alpha.uetr")
fi
if [[ -n "$SCREENSHOTS" ]]; then
  ALPHA_ARGS+=(--screenshot "$OUT/alpha" --screenshot-at "$SCREENSHOTS")
fi
if [[ "$RADIO_PATH" -eq 1 ]]; then
  ALPHA_ARGS+=(--radio-path)
fi
if [[ -n "$VOX" && "$VOX_UNANNOUNCED" -eq 0 ]]; then
  ALPHA_ARGS+=(--vox-delay-ms "${VOX##*:}")
fi
HOME="$GUI_HOME" ULTRA_DIAGNOSTICS_DIR="$OUT/diagnostics/alpha" ULTRA_E2E_DEBUG_LOG="$E2E_ALPHA_LOG" "$BIN/ultra_gui" "${ALPHA_ARGS[@]}" >/dev/null 2>&1 &
ALPHA_PID=$!

if [[ -n "$THIRD_CALLER" ]]; then
  CHARLIE_ARGS=(
    -sim --ota-host "$GRPC" --token charlie_tok --station-id CHARLIE
    --session-id lobby
    --auto-connect BRAVO
    --connect-delay "${THIRD_CALLER##*:}"
    --exit-after "$EXIT_AFTER"
    --log-level debug --log-category all --log-file "$OUT/charlie.log"
  )
  if [[ -n "$VOX" && "$VOX_UNANNOUNCED" -eq 0 ]]; then
    CHARLIE_ARGS+=(--vox-delay-ms "${VOX##*:}")
  fi
  if [[ "$RADIO_PATH" -eq 1 ]]; then
    CHARLIE_ARGS+=(--radio-path)
  fi
  HOME="$GUI_HOME" ULTRA_DIAGNOSTICS_DIR="$OUT/diagnostics/charlie" "$BIN/ultra_gui" "${CHARLIE_ARGS[@]}" >/dev/null 2>&1 &
fi

sleep 12
if ! grep -Eq 'searchForSync|CCA:|Connection state changed|Sending CONNECT|auto-connecting|configured for' "$ALPHA_LOG" 2>/dev/null; then
  echo "RESULT=FAIL reason=freeze_guard alpha_log=$ALPHA_LOG bravo_log=$BRAVO_LOG" | tee -a "$SUMMARY"
  exit 1
fi

deadline=$((SECONDS + EXIT_AFTER))
while true; do
  collect_metrics
  elapsed=$((SECONDS))

  if scenario_passed; then
    write_summary "PASS" "success_poll" "$elapsed"
    exit 0
  fi

  failure_reason="$(hard_failure_reason)"
  if [[ -n "$failure_reason" ]]; then
    write_summary "FAIL" "$failure_reason" "$elapsed"
    exit 1
  fi

  alpha_alive=0
  bravo_alive=0
  kill -0 "$ALPHA_PID" 2>/dev/null && alpha_alive=1
  kill -0 "$BRAVO_PID" 2>/dev/null && bravo_alive=1
  if [[ "$alpha_alive" -eq 0 && "$bravo_alive" -eq 0 ]]; then
    write_summary "FAIL" "process_exit_before_pass" "$elapsed"
    exit 1
  fi

  if (( SECONDS >= deadline )); then
    write_summary "FAIL" "timeout" "$elapsed"
    exit 1
  fi

  sleep 2
done
