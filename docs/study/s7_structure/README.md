# S7: what finding a chirpless burst costs

Registered before any run (README, Seeds; sync.md, Structure acquisition and the CFO tracker).
This tunes a decided feature, not a decision about it: chirpless bursts are built (the user,
2026-12-17). The runs give link's anchor rule its input, per rung and channel: whether the LTS
search finds that rung's frames as well as a perfectly placed reader does.

## The acquisition cost (sync_cost, paired)

`sync_cost --acquire structure --tx-clip station`: one frame, rendered as the station sends it,
after a whole reply window of noise. The search covers the reply window rx searches (72,961 starts,
link::replyWindow at the protocol's envelope) in rx's filter and clock coordinates, ending at the
frame's first arrival (its latest legal start: every false candidate the window can make precedes
it), and reads the design delay past it for the peaks that place an origin there; the noise before
the window is context only (Codex on #357). The candidates are read in airtime order until one is
accepted (rx's rule), against the handed arm on the same recording. Every other setting is the tool's (tools.md, sync_cost): the
channel SNR (PEP over the noise in 3 kHz), 7.3 Hz dial, no clock offset, wideband, frame f of a
level is seed + f with the same seeds at every level. Built on the builder (ubuntu 24.04, gcc
Release) from this branch's commit, recorded with the results.

| Set | Rungs | Channels | Channel SNR dB | Prior error Hz | Frames | Seeds |
| --- | --- | --- | --- | --- | --- | --- |
| Smoke (function and CPU only, never results) | 4, 9, 13 | good, moderate | 2-3 levels | 0, 4 | 20 | 78301-78320 |
| Cost | 4, 7, 9, 13 | awgn, good, moderate, poor | the grid below | 0, 4 | 200 | 78321-78520 |
| Floor | 9, 13 | good, moderate, poor | 48 | 0, 4 | 400 | 78321-78720 |

The grid is every 1 dB from S6's handed 50 % FER point less 3 dB to its 10 % FER point plus 2 dB
(S6 amendment 3's fit, `--tx-clip station`), so both of the tool's crossings are bracketed:

| Rung | awgn | good | moderate | poor |
| --- | --- | --- | --- | --- |
| 4 | 0-6 | 1-11 | 1-10 | 2-10 |
| 7 | 6-12 | 10-20 | 10-20 | 11-20 |
| 9 | 12-18 | 15-25 | 15-25 | 16-24 |
| 13 | 20-26 | 23-37 | 23-37 | 25-37 |

(Rung 13's 10 % point on fading lies past S6's 30 dB grid; the smoke read it near 35 on Good.)

The prior error 4 Hz stands for a tracker near the edge of what the reader is told it may be off
(the chirp's phantom bound is 4.8 Hz wideband, `sync::phantomBoundHz`); 0 for an exact one. The
search and the reader are symmetric in its sign. The tracker's certified bound has no cap (it grows
with drift: 1.5 Hz of sigma and 20 s give 5.5 Hz, Codex on #357), so every verdict here holds only
for a burst whose window opens with the tracker's bound at or under 4 Hz; link's anchor rule
anchors any other (sync.md, CfoTracker).

**The run of 60c605bf is void for the anchor rule** (Codex on #357): its structure arm searched the
whole padded recording, threshold and range (0.3416 for 205,056 starts against the window's 0.3266),
and lost an origin whose peak lay past a block's end. Its chirp and handed arms stand. The structure
arm is rerun on the same seeds and grid from the commit that fixes both, recorded here before it
runs: 68123068 (`sync::LtsWindowScan`; the trial searches rx's reply window, `kReplyStarts`
origins), the 60c605bf run's 44 jobs unchanged, built and run as that one was. The 60c605bf
tables are not reported. That rerun failed every fading cell on acquisition misses, a defect: a
first path faded below its bar left an origin past the window's end, dropped. The fix is 5a94f128,
and the 24 fading cost jobs rerun from it unchanged at the 72,961-start width (registered on #357,
2026-12-18).

Judged by the tool's own rules (tools.md, Interpreting the paired sweep; High-SNR acquisition
floor): per rung, channel and prior error, the acquired-minus-handed shift of the 50 % FER point
with its one-sided 95 % bounds from 10,000 seed-history resamples passes at an upper bound of at
most +0.5 dB and fails when its lower bound exceeds it (Good, Moderate and Poor; AWGN reports
only); the floor passes when acquisition alone loses at most 2 % at 48 dB. A rung that passes
on a channel at both prior errors may go chirpless there (link.md, The anchor); one that fails
keeps the anchor. **Scope (Codex on d1fc5f2d):** every trial ends its window at the burst's true
first arrival, where a late peak's placement is exact, so a pass judges acquisition at the window's
end only. Before a verdict lifts the anchor, a paired placement sweep on the same padded recordings
ends the window at F + 0, 24, 25, 48, 72, 96 and beyond 96 samples, each with a weak first tap, a
resolved one and a single path, and records the timing error, the descriptor's CRC and exact DATA
delivery by position (registered before it runs). Rungs 5, 6, 8 and 10-12 take the verdict of the nearest measured rung below
them in SNR, the conservative side. A cell left unjudged (a crossing the grid missed) is extended
by whole dB on the same seeds and reported as extended.

## Placement (W2)

Seeds 78901-79300, common to all 36 cells. The driver is `tools/s7_placement` (`effded7a`, on
#360's `c4b527d1`; tools.md, s7_placement). The protocol, rule and arithmetic were registered on
#357 before any run (https://github.com/secup/ProjectUltra/pull/357#issuecomment-7842008095):
rungs 4, 7 and 13 at their Moderate handed 10 % points and +6 dB, prior errors 0 and +4 Hz, a
single, a resolved and a weak first tap, 400 histories and 8 window ends. The rule: at every
displaced positive end, the seeds losing a member that was correct at the endpoint give a one-sided
95 % Clopper-Pearson upper of at most 0.02, with no false or duplicate events, and the -115 control
reads nothing of the injected pair.

## False candidates (null), separately recorded

Seeds 78721-78800. The harness and its commit are registered here before any run.

**Initial harness: e4fd55f9** (`tools/lts_null`, docs/design/tools.md). The final harness
revision must include the supported-peak search and the window end in the retained count.
Each seed, geometry `G` in
{wide, narrow}: `lts_null --seed S --geometry G --scene white --windows 1250 --outcomes F`, the 160
tables reported by `tools/lts_null/summarize.py` (its `rejected`: 119 and 120 retain, 121 rejects).
Digital silence, the first of the other scenes: seeds 78721-78722, `--scene silence --windows 1000`
per geometry (2,000 windows each). Measured cost on the Mac: 0.15-0.19 s per window, about 9
core-hours for the calibration's 200,000 windows; run on the builder, 8 processes.

The original width is 72,961 starts. The round trip adds 13,344 starts (2 × 6,672).
When link's change lands, source the width in `tools/sweep_common/reply_window.hpp` from
`link::replyWindowStarts()` and move both threshold fixtures to 0.32908 and 0.79754 for
86,305 starts. Record the final width and harness commit before calibration. Never pool widths.

**Calibration (white noise), per geometry.** 100,000 independent windows of the production width
(72,961 starts, the threshold over 73,057 peak times: 0.32665 wideband, 0.79248 at 500 Hz), 1,250
per seed. Each window is its own noise drawn from its own child of the seed, through the simulated
radio's receiver (`sim::Receiver`) and rx's own analytic filter (`rx::kReceiverAnalytic`) from a
fresh state, with the filter's and the search's context before the window: no two windows share a
sample or filter history. The search runs block by block as rx runs it (`LtsWindowScan`, 1024-sample
blocks) at the call's CFO prior, drawn uniformly in +-20 Hz per window.

The claim: P(a window charges a false read) <= 10^-3 (the union bound's budget). One-sided test at
2.5 % per geometry (5 % for the two together, Bonferroni): under P = 10^-3, 100,000 windows give 121
or more positive windows with probability 0.0226 and 120 or more with 0.0282, so the claim is
**rejected at 121 or more** windows with a read, per geometry (the registration and harness are
#362's, at `link::replyWindowStarts()` once #365 lands; corrected before any run: the plan said
120, whose size, 2.82 %, is over the 2.5 % it states). Recorded per window, never per start: raw
crossings (starts at or above the threshold), retained peaks and reads. The whole-recording
search uses the real window end and counts reported peaks from the first start through the last
start plus the design delay, including peaks whose origin precedes the window. Reads count
candidates rx's block-by-block search finds with an origin in the window. Report each as the
number of windows with any, with exact binomial (Clopper-Pearson) 95 % intervals over windows,
and as means per window with intervals from
10,000 resamples of windows. No interval is taken over starts: neighbouring starts are correlated.

**Other scenes, reported separately and never pooled with the calibration.** Each 2,000 windows per
geometry and level, the same counts and window-level intervals, no pass rule: digital silence (no
crossing expected; any is a defect), a narrow tone 1.5 carriers above the band at 0-30 dB over the
noise, tone ACK trains (the 100-ACK set at 5-30 dB), robust frames (spread and DQPSK; 16-FSK is
retired in v2) at 0-30 dB, and a foreign call's OFDM burst at 0-30 dB (found, then refused by its
CRC under the call's key: its reads are counted, its acceptances must be zero). wire.md's
candidate-rate margin is derived only from these.

## rx

Seeds 78801-78900: whole bursts read structure-acquired against chirp-acquired once rx reads
them (rx.md, OFDM bursts without the anchor). Protocol added here before it runs.

## Core time

Null: about 0.08 s of CPU per window (estimated; the harness's smoke measures it before the run):
200,000 calibration windows and the other scenes' about 100,000, some 7 core-hours on the builder.
Cost: each paired trial measured about 0.24 s of CPU on the Mac (the smoke: render, reply-window search
and both reads). Cost: 164 levels x 2 prior errors x 200 frames = 65,600 trials; floor: 6 cells x
2 x 400 = 4,800. About 4.7 core-hours, run as one process per rung, channel and prior error,
10 at once on the builder (16 cores; under an hour).
