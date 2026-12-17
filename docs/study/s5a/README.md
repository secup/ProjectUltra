# S5a acceptance: receiver rate commands against the held rung

Registered before any run (rate.md, Evidence required for S5; SPEC, behaviour changes). Seeds
76101-78000 are S5a's acceptance block (README, Seeds); the tuning results on 76001-76100 do not
enter it.

## The question

1. Goodput: does the receiver's controller on the provisional policy (`transfer_sweep --arm
   commands`: C one member, H 60 s, bound 0) deliver at least what the same call holding its first
   rung delivers (`--arm hold`), in every cell, beyond measured noise?
2. Climbs: do its climbs fail and repeat often enough that the bound or C_retry need their own
   campaigns (rate.md: "each provisional value is replaced by the campaign that measures it only
   where the A/B shows the outcome depends on it")?

## The runs

One `transfer_sweep` binary, built from v2 once the climb reader (#325) has merged; its commit is
recorded with the results. Both arms run every cell on the same seeds (paired), with `--jobs 3` on
the Mac. Defaults otherwise: wideband, PTT, 0 Hz dial, 0 ppm, 1800 s timeout. No `--timeline`: each
arm writes `summary.csv` and `calls.csv` only.

| Set | Cells | File | Seeds |
| --- | --- | --- | --- |
| Stationary matrix | `--fading` awgn, good, moderate, poor x `--snr-db` -12, -8, -4, 0, 5, 10, 15, 20, 25 x `--rung` 4, 13 (72 cells) | 64 KB | 76101-76105 |
| One window | awgn, good, moderate, poor x 10, 20 dB, rung 4 (8 cells) | 1 KB (one rung-4 burst carries 1.5 KB) | 76101-76105 |
| Step down and recovery | awgn, good, moderate at 20 dB, rung 4, `--level 0:0,60:0,70:-20,190:-20,200:0` (two minutes at 0 dB; 3 cells) | 64 KB | 76101-76105 |
| Slow fades | `--slow-fade 3:60` at awgn 10 and 15, good 10 and 20; `--slow-fade 6:60` at good 15; rung 4 (5 cells) | 64 KB | 76101-76105 |

Every cell shares one seed block, as the tool runs a grid (common random numbers across SNRs).
Below the OFDM floor both arms are expected to fail: the matrix runs them anyway (SPEC), and the
crossing to the robust rungs is S6's.

## Decisions, fixed now

- **A cell's goodput** is unique delivered file bits over elapsed time per call (failed calls count
  their airtime at 0 bits), commands minus hold paired by seed, with a 95 % bootstrap interval over
  the seeds (10,000 draws, as `accounting.cpp`).
- **A regression** is a cell whose interval lies wholly below 0. A cell whose point estimate is
  below 0 with an interval containing 0 is inconclusive: it is extended to 20 seeds (76106-76120)
  and judged again. **S5a passes** when no cell regresses after its extension.
- **A failed call** commands lost on a seed hold delivered is read from its trace (`--timeline 1`,
  rerun on that seed) whatever the cell's verdict.
- **The bound** gets its campaign if, in any channel class over every commands call, failed climbs
  exceed 10 % of climbs (`failed_climbs` / `climbs`, calls.csv: a climb dropped from after serving
  fewer file bytes per second than the rung it left).
- **C_retry** gets its campaign if repeated climbs (`repeated_climbs`) occur in more than 10 % of
  any class's commands calls.
- Otherwise the provisional values stand.
- **The air audit** is not built yet. When it lands, every base cell is rerun on the same seeds and
  must run audit clean; S5a's acceptance is final only then.

## The report

`RESULTS.md` here: the Shannon and raw-rung ceilings first, then per cell both arms' goodput and
interval, the paired difference, connect time, failures and their airtime, the worst cell, and the
climb counts per channel class. Raw `calls.csv` files stay off GitHub.
