# The Pi 5 decode-cost timings: methods

The scripts and scratch patches behind `kSlowestStationDecodeCosts` (engine.md, The slowest
supported station; rx.md, Decode costs and Decode costs per modem), kept so the same method can
time another machine. The patches were never committed to the product: each one edits a copy of
the tree in place, and the timed builds are that copy. No results are kept here, only methods.

**Common to every run.** A Raspberry Pi 5 with GCC 14.2.0. Each
commit is unpacked by `git archive` into its own directory on the Pi and built with
`cmake -DCMAKE_BUILD_TYPE=Release`, then `make -j3 <tool>`. Each process runs `--jobs 1`.
"Cold" is one process on an idle Pi. "Loaded" is four identical processes at once, one per core.
`vcgencmd` logs temperature, ARM clock and throttle flags before, during (every 5 s) and after
each run, and every row comes from a run that was never throttled. A row is the loaded worst
x 1.6, the throttled clock's ratio (2.4 GHz to 1.5 GHz), at 48 samples a ms, rounded up.

| Row | Commit, tool | Directory | What is timed |
| --- | --- | --- | --- |
| `ofdm.read`, `ofdm.reread` | 31d435cd, `ofdm_fer` | `ofdm/` | `timers_patch.py` adds three timers to `tools/ofdm_fer`: the front end (`frame.cpp`), the first read and the re-read (`decode.cpp`), printing a `TIMING` line at exit. |
| 16-FSK `read`, `pass` | ef5d4757, `robust_fer` | `fsk16/` | robust_fer's own longest push (`tools/robust_fer/frame.cpp`); the build variants come from `pi_patch.py`. |
| DQPSK `read`, `pass` | 6ec79d2f, `robust_fer` | `dqpsk/` | The same, at rung 3. |
| spread `read`, `pass` | 3eb99138, `robust_fer` | `spread/` | The same, with `--modem spread` at rung 1. |
| render (no row: a verdict, engine.md) | c2314649, `render_bound` | `render/` | `pi_render_run.sh` runs four loaded instances of 50 seeds each from 75601 (vcgencmd every 10 s); `merge.py --registered 75601-75650,75651-75700,75701-75750,75751-75800 out_*.md` takes each case's worst over the four and its R. The runner exits non-zero unless every worker returned 0 and no throttle flag was set, and merge.py refuses any output that is not complete (each registered interval once, one row per case, the zero-mismatch footer; `test_merge.py`, CTest `pi_render_merge`; Codex on #351). |
| render, S4b (proposed on #276) | 511228ab (#356), `render_bound`, `ofdm_fer` | `render/` | `pi_build_one.sh` builds both; `pi_render_one.sh` runs one render_bound (seeds 75601-75800, paired with the loaded run) beside repeated batches of the worst-case decode (`ofdm_fer` rung 13, Poor 12 dB, resoft), vcgencmd every 10 s and after; `pi_render_check.sh` prints VALID only under its registered policy s4b-presence-v1 (recorded in `decode_gaps.txt`: on the monotonic clock in 10 ms ticks, no restart gap over 1 s and at most 1 % of the render uncovered; a provisional presence screen, no claim of continuous load or of the 0.573 s answer deadline), with every decode batch good, one rc record and one zero footer, times and readings well formed, every reading good and unthrottled (`test_pi_render_one.sh`, Codex on #358); `merge.py --registered 75601-75800 runs/out_75601.md` gives each case's T, R and per-frame worst. |

**OFDM.** `cold_points.sh` is the first, cold survey (100 frames a point, the tool's default
seed). The rows come from the loaded run, which was typed by hand and is recorded here exactly.
Wideband and 500 Hz each used four processes at once (400 frames), with every first read refused:

    for i in 1 2 3 4; do ~/v2-timing/build-rel/tools/ofdm_fer --rung 13 --snr-db 12 --fading poor \
      --frames 100 --estimate resoft --jobs 1 [--geometry narrow] --seed $((52001+i*100)) \
      >/dev/null 2>~/loaded_$i.txt & done; wait; grep TIMING ~/loaded_*.txt

`read` is the worst of front end plus refused first read, and `reread` the worst re-read, over the
four processes. 500 Hz set the read at 235.7 ms and wideband the re-read at 249.3 ms.

**Robust modems.** `pi_patch.py` makes two variants of the tree. *onepass* runs the read alone:
16-FSK at `kDemapPasses = 1`, and DQPSK and spread with their entry's `rereads = false`. *timers*
is the shipped build plus one stderr line per extra demapping pass (`rx/robust_decode.cpp`'s pass
loop). `pi_build.sh` builds the tree and both variants. `pi_timing.sh` runs cold, then loaded,
for onepass, shipped and timers in turn, over its points (the `INV` array) with
`--frames N --seed S --jobs 1`: 50 frames from seed 56401 for 16-FSK, and 40 from 57001 for
DQPSK and spread. `pi_analyze.py` takes the loaded worsts. `read` is the onepass build's worst
push. `pass` is the timers build's worst pass line, except where rx.md names an outlier.
