# S7: what finding a chirpless burst costs

Registered before any run (README, Seeds; sync.md, Structure acquisition and the CFO tracker).
This tunes a decided feature, not a decision about it: chirpless bursts are built (the user,
2026-12-17). The runs give link's anchor rule its input, per rung and channel: whether the LTS
search finds that rung's frames as well as a perfectly placed reader does.

## The acquisition cost (sync_cost, paired)

`sync_cost --acquire structure --tx-clip station`: one frame, rendered as the station sends it,
after a whole reply window of noise (its latest start: every false candidate the window can make
precedes it), the candidates read in airtime order until one is accepted (rx's rule), against the
handed arm on the same recording. Every other setting is the tool's (tools.md, sync_cost): the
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

The prior error 4 Hz stands for a tracker at the edge of what the reader is told it may be off
(the chirp's phantom bound, 4.8 Hz wideband, `sync::phantomBoundHz`; the tracker's certified
bound is never wider); 0 for an exact one. The search and the reader are symmetric in its sign.

Judged by the tool's own rules (tools.md, Interpreting the paired sweep; High-SNR acquisition
floor): per rung, channel and prior error, the acquired-minus-handed shift of the 50 % FER point
with its one-sided 95 % bounds from 10,000 seed-history resamples passes at an upper bound of at
most +0.5 dB and fails when its lower bound exceeds it (Good, Moderate and Poor; AWGN reports
only); the floor passes when acquisition alone loses at most 2 % at 48 dB. A rung that passes
on a channel at both prior errors may go chirpless there (link.md, The anchor); one that fails
keeps the anchor. Rungs 5, 6, 8 and 10-12 take the verdict of the nearest measured rung below
them in SNR, the conservative side. A cell left unjudged (a crossing the grid missed) is extended
by whole dB on the same seeds and reported as extended.

## False candidates (null), separately recorded

Seeds 78721-78800, both geometries, the search at the production threshold (10^-3 false
candidates per reply window by the union bound). Recorded separately, each with its Wilson
interval: raw exceedances, retained peaks, descriptor reads charged, and windows with any false
read. Scenes: white noise (10^5 windows), digital silence, a narrow interferer just outside the
band, a peak across two blocks, tone ACK trains (the 100-ACK set, 5-30 dB), robust frames (spread,
DQPSK, 16-FSK, 0-30 dB) and a foreign call's OFDM burst (found, then refused by its CRC). The
harness is built before it runs and registered here with its commit.

## rx

Seeds 78801-78900: whole bursts read structure-acquired against chirp-acquired once rx reads
them (rx.md, OFDM bursts without the anchor). Protocol added here before it runs.

## Core time

Each paired trial measured about 0.24 s of CPU on the Mac (the smoke: render, reply-window search
and both reads). Cost: 164 levels x 2 prior errors x 200 frames = 65,600 trials; floor: 6 cells x
2 x 400 = 4,800. About 4.7 core-hours, run as one process per rung, channel and prior error,
10 at once on the builder (16 cores; under an hour).
