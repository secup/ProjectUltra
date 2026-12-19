# S5a acceptance: receiver rate commands against the held rung

**Deferred and lean (the user's decision, 2026-12-17).** The controller stays: every part of the
link is needed, so no run decides whether to keep it. It is tested once the link is built (S6's
connect pick and crossing, S7), with the air audit, in one run instead of two: a run now would be
partly obsolete after S6, which sets the first rung and makes the low SNRs the crossing's. The plan
below is the lean one. The crossing cells (down from OFDM below its floor, up from a robust first
rung) are added with S6, sized the same way, before any seed is drawn.

Registered before any run (rate.md, Evidence required for S5; SPEC, behaviour changes). Seeds
76101-78000 are S5a's acceptance block (README, Seeds); the tuning results on 76001-76100 do not
enter it. Revised before any acceptance seed was drawn, on Codex's review of the first draft
(#326): the pass rule, the seed plan, the campaign triggers and the audit.

## The question

1. Goodput: does the receiver's controller on the provisional policy (`transfer_sweep --arm
   commands`: C one member, H 60 s, bound 0) deliver at least what the same call holding its first
   rung delivers (`--arm hold`), in every cell?
2. Climbs: do failed climbs, and failed repeats, cost enough that the bound or C_retry need their
   own campaigns (rate.md: "each provisional value is replaced by the campaign that measures it only
   where the A/B shows the outcome depends on it")?

Scope: wideband, the link as built after S6: the commands arm's rung commands include the crossing
between the robust rungs and OFDM, both ways (RungCommander's whole ladder). Both arms
start from the cell's `--rung`. Hold disables the receiver's commands. Its sender can
still step down after two unheard turns, including a drop from OFDM to robust. The
500 Hz matrix and the M5 comparison with v1 have separate gates.

## The runs

Two builds of one pinned commit of v2 (after #325), Release, in separate build directories on the
same machine and toolchain: `hold` runs from one, `commands` from the other (rate.md, tools.md:
separate builds). The commit, the machine, the compiler and both binaries' hashes are recorded with
the results. Settings otherwise the tool's defaults: wideband, PTT, 0 Hz dial, 0 ppm, 1800 s
timeout. Each arm writes `summary.csv` and `calls.csv` only.

| Set | Cells | File | Seeds |
| --- | --- | --- | --- |
| Stationary, from rung 4 | `--fading` awgn, good, moderate, poor x `--snr-db` 5, 10, 15, 20, 25 (20 cells) | 64 KB | AWGN 76101-76105, fading 76101-76120 |
| Stationary, from rung 13 (the drop) | awgn, good, moderate, poor x 15, 20, 25 dB (12 cells) | 64 KB | as above |
| One window | awgn, good, moderate, poor x 10, 20 dB, rung 4 (8 cells) | 1 KB (one rung-4 burst carries 1.5 KB) | as above |
| Step down and recovery | awgn, good, moderate at 20 dB, rung 4, `--level 0:0,60:0,70:-20,190:-20,200:0` (two minutes at 0 dB; 3 cells) | 64 KB | as above |
| Slow fades | `--slow-fade 3:60` at awgn 10 and 15, good 10 and 20; `--slow-fade 6:60` at good 15; rung 4 (5 cells) | 64 KB | 76101-76120 (each seed draws its own fade) |

**Seeds, fixed now:** fading and slow-fade cells run 76101-76120 (20 seeds); AWGN cells run
76101-76105 (5: their calls barely differ seed to seed, five equal elapsed times at 20 dB in the
smoke). Each seed once per arm, paired by seed. The plan does not depend on any result: no cell is
extended or cut on what it shows. Every cell shares the block (the tool runs a grid: common random
numbers across cells). 76121-78000 stay unused.

**Cost:** about 50 core-seconds a call (measured: 5 calls of 64 KB in 62 s on 4 jobs), about
1,600 calls, about 22 core-hours: the builder once its gate queue is empty, or the Windows desktop.

## Decisions, fixed now

Goodput, per cell. A call's goodput is its unique delivered file bits over its elapsed time (a
failed call counts its airtime at 0 bits). The paired difference is commands minus hold, seed by
seed; its mean and a 95 % bootstrap interval resample whole seeds (10,000 draws, as
`accounting.cpp`).

- **A lost delivery fails the cell.** A seed hold delivered and commands did not is a regression of
  the cell whatever its mean: gains on other calls do not mask it. Its trace is read (the seed's
  block replayed with `--timeline 1`, as whole calls need five seeds); S5a is not accepted until a
  fix is decided and shown on new seeds.
- **A floor cell** (no call delivered in either arm) is reported separately as a floor observation:
  no rate evidence either way.
- **A negative mean:** a regression if its interval's upper end is below 0, otherwise unresolved.
  S5a is not accepted with either; an unresolved cell is investigated from its traces, never
  re-drawn.
- **A mean of at least 0** with no lost delivery: no regression observed (an exact tie, interval
  [0, 0], included). Its interval is reported even when it spans 0. That is not evidence of
  noninferiority: no margin is claimed.
- The intervals are per cell, nominal 95 % and not simultaneous across the cells; the report says
  so.

Climbs, per cell, commands arm (`calls.csv`, tools.md):

- Reported with their exposure: climbs, judged climbs (those with a next run), failed climbs, calls
  with a failed climb (exposure to failure; a later retry is not guaranteed: a failure in the
  penultimate run may end the call), calls with a repeated climb, and the shortfalls, the bytes
  failed climbs and failed repeats fell short of the left run's rate (`failed_climb_cost_bytes`,
  `repeated_climb_cost_bytes`). A shortfall is a proxy: the channel can also change during a climb.
- **Campaign priority, a declared rule (not a detectability test):** the bound gets its campaign if
  in any cell the mean failed-climb shortfall, as bits over each call's elapsed time with 0 for a
  call that had none (every seed the cell is assigned in the mean: 5 on AWGN, 20 on fading), exceeds the half-width of that cell's commands
  goodput interval. A campaign's actual gain is then measured with paired differences.
- **C_retry gets its campaign** on the same rule applied to the failed repeats' shortfall.
- **H gets its investigation** if a slow-fade cell's mean difference is negative while the
  stationary cell of its channel at the same SNR, first rung and file shows no regression (rate.md:
  a slow-fade loss with the stationary cells won at H). A floor cell counts as neither.
- Otherwise the provisional values stand.

Reproducibility: the results record each cell's exact file bytes and the full command line of
every invocation, next to the commit and the binaries' hashes.

The audit (Codex's air audit, when it lands; it follows the production layout, robust members and
the crossing turn included):

- **Every scored seed runs audit clean in both arms.** One false ACK, an impossible byte or rate
  count, both stations keyed at once, a late key beyond the wire's limit or a broken timeline voids
  that run whatever its goodput. A deaf peer, a duplicate or a clipped tail alone is a diagnostic,
  reported.
- The acceptance table is the audited runs; S5a is final only then. Runs before the audit are a
  preview, and any cell whose verdict changes between them is investigated.
- Capacity is checked against what was sent, not the first rung's raw rate (a climb can exceed it).

## The report

`RESULTS.md` here: the run's commit, machine and binaries; the Shannon and raw-rung ceilings first;
then per cell both arms' goodput and intervals, the paired difference and its interval, lost
deliveries, floor cells, connect time, failures and their airtime, the worst cell, and the climb
exposure and costs; the audit's verdict per run. Raw `calls.csv` files stay off GitHub.

## Checking the fixed-start results

The table above specifies 48 cells and 795 pairs before the crossing cases.
Use 65,536 and 1,024 file bytes, the sweep's default full setup on both ends
and the full wideband window. Register the extra crossing cases and freeze
their CSV before measuring any acceptance seed. Its header is

```csv
channel,snr_db,initial_rung,file_bytes,level
```

List only additional cases. Include starts in both the robust and OFDM families.
The reader accepts the channels above, equal SNRs both ways, a fixed initial
rung and either `none` or the existing step profile
`0:0 60:0 70:-20 190:-20 200:0` for both paths. These rows describe planned
starts. Use builds that write `sent_path` in `calls.csv` (tools.md, Whole
wideband calls). The reader checks that path against the first transmission
and the rung histogram. Each arm reports five crossing counts.

- `both_families` counts calls with DATA reports on both sides of the boundary.
  `both_directions` counts calls that crossed it both ways, once per call.
- `command_up` and `command_down` count transitions between robust (1–3) and
  OFDM (4–13) following an applied command. `local_down` counts transitions
  from OFDM to robust on sender recovery. A single call can contribute
  several transitions. Hold allows only local drops.

These counts describe what the sender reported. They do not establish
that the receiver decoded the first burst on the new rung. Count a change
only when a subsequent burst actually used the new setting. The acceptance
and climb rules above are unchanged.

Keep one subdirectory per invocation under each arm, containing only the
two sweep tables. Store commands, build identifiers, hashes and exit statuses
alongside the arm directories. Check them against the registration before scoring.

```sh
python3 -I -B tests/tools/s5a_report.py crossings.csv hold commands report.csv
```

The reader expects a new output file. It checks plan coverage, pairs the
calls, requires a clean air audit and applies the rules above. A zero exit
means a report was produced. Inspect every verdict, loss seed and campaign
flag. `worst_delta` marks all ties for the lowest paired mean outside floor
cells. Intervals are per cell. Shortfalls use the sweep's byte amounts.
The reader checks whether the climb counts fit the reported rung sequence,
which omits the per-run service measurements needed to reconstruct those
amounts. The comparison of an automatic start with a robust start and the
wideband v1 comparison have separate designs.
