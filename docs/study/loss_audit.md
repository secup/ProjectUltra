# Where the signal is lost: the audit's protocol

**Status: a plan, nothing measured yet.** Each step from the coded bits to the decoded frame costs
some signal. This page says how that cost is measured, against which limit, and when a step is
closed. The transmit rows are Windows', the receive rows Mac's.

## The quantity

- **SNR needed for 10 % frame loss,** as peak envelope power (PEP) over the noise in 3 kHz. AWGN,
  wideband. With peak envelope amplitude A and noise deviation s a sample at 48 kHz, PEP is A²/2
  and the noise in 3 kHz is s²/8, so the ratio is 4 A² / s².
- **Beside it:** the 50 % point, a low-loss point, and each candidate's gain in seconds a call. A
  call's time decides what is built, not the 10 % point.
- **Rungs:** 4 first, then 13 (distortion shows most there), then 1, 3 and 9. After them the tone
  ACK, the signatures and the Connect, whose steps differ and get rows of their own. Good and Poor
  last, for the receive steps only.
- **Bandwidth, once, OFDM only.** 59 carriers of 46.875 Hz take 2,765.6 Hz, so the SNR per carrier
  is 0.353 dB above the SNR in 3 kHz at the same average power. Spread and DQPSK do not get it.

## Three tables, never added together

1. **Resources:** the time and energy that carry no data: cyclic prefix, pilots, training pair,
   descriptor, CRC and header, chirps, copies, tails and guards. Counted for a real burst. A wide
   member is 53 symbols of 1,152 samples: 2,592 data cells, 378 pilots, 39 spare cells and the
   training pair.
2. **Signal quality:** the steps below, in dB.
3. **Delivery:** frames missed or misplaced, wrong accepts, and what copies and resends recover. In
   rates and seconds, never in dB.

## The steps

| Step | What is real | Its limit |
| --- | --- | --- |
| T1 | the turbo code | the finite-length bounds at the real block, both sides, or an approximation named so |
| T2 | the constellation and its labels | Gaussian input, then no split into bits |
| T4a | average power under PEP after the limiter | a signal always at PEP (a limit no OFDM signal reaches) |
| T4b | the limiter's distortion | the same render unlimited, at the same average power |
| T5 | the level held under PEP | exactly PEP. By formula 0.084 dB wideband |
| T6 | joins between members | the same member alone |
| T7 | float samples | double. 16-bit only if a sound path uses it |
| R1 | filters, resampling, the FFT's place, all in one place in the chain | a flat channel with no memory |
| R3 | timing and clock drift | the true position |
| R4 | frequency offset | the true offset |
| R5 | the channel estimate | the true channel, on the same transmitted training |
| R6 | the noise reading | the thermal variance, and separately the best single variance with distortion |
| R7 | the soft bits | already exact under their own model: only the model can be wrong |
| R8 | the decoder: max-log, scale, iterations, stop | a log-MAP decoder on the same soft bits |
| R9 | the descriptor and control words | their curve against the member's |

Detection is table 3's. T3 is table 1's. T4b's distortion reaches R6 through the residual reading,
which already holds it: **the clip table is never added to that reading in the chain.**

## Corrections before the first run

1. **The true channel.** `ofdm_fer`'s truth arm divides the clean received cell by the sent one, so
   the limiter's distortion and the filters' leakage count as channel and vanish. The audit's true
   channel comes from the taps, delays, offset and filters alone. Its test: with other payloads
   around a fixed symbol, it does not move.
2. **The receiver's rails.** The simulated receiver clamps at ±1. At the tool's level and 0 dB,
   noise alone passes the rail on about 1.2 % of samples. Rungs 4 and 13 also run at a tenth of the
   level: no sample may reach the rail there, and the decisions of the two are compared.
3. **Equal mean power for T4b.** The tool's plain and limited renders are each scaled to their own
   peak, so the limited one carries more mean power and T4a would leak into T4b. For T4b the linear
   reference gets its limited partner's measured mean power over the same samples, above PEP where
   it must, on a linear path. The peak-matched pair stays, for the real choice of a limiter.
4. **The station's frames.** The tool sends random information bytes, which a station's receiver
   refuses. The real-modem run uses sealed DATA blocks, one full and one partial, and both
   noiseless paths must deliver the exact bytes once before any noise. Missed frames count as lost.
5. **The level.** T5's formula gives 0.084 dB. The burst's reference stays the nominal PEP in every
   arm: scaling each burst to its own peak would erase the step.

## Three ways to each number

- **A. Formula or integral,** in a script that uses nothing from `src`.
- **B. An independent reading.** Transmit: the rendered audio, read by a demodulator that shares only
  the written specification. Receive: the estimate against the simulation's truth.
- **C. The chain:** from ideal cells to the real receiver, one step made real at a time, on the same
  payloads and noise.

**Where the chain starts.** T1, T2 and T4a have limits that no signal can be rendered at. They stay
theory, in a table of their own. The chain starts from the real labelled, rate-matched code on ideal
noisy cells, and its first audio step is the unlimited linear render.

**What the chain does not prove.** Its differences add up to its ends by construction. So:
- the closure is judged against a separately scored run of the real modem on fresh seeds, within
  0.2 dB;
- four pairs run in both orders, and their interaction is reported: limiter and noise reading,
  channel and noise reading, timing and offset, decoder and reread;
- a candidate is confirmed by taking its one step back out of the **real** receiver.

**What must not be shared.** Both ends of B build their own interleaver, puncturing, labels, bin
order, pilot places, whitening and CRC, compared as whole vectors before any audio. One swapped
index put in on purpose must make the comparison fail. A part of the runs uses another noise
generator. The frozen clip settings are inputs, and their powers are measured again on new payloads.

**First check:** two independent perfect receivers, on the same frames, give the same loss and agree
frame by frame. Equal totals alone can hide opposite errors.

## How many frames

Paired frames for ± 0.10 dB at 10 % loss, from the curves' known widths, for one frame in ten or in
five on which the two arms disagree. For planning only: slopes can flatten once the limiter is in.

| Rung | 1 | 3 | 4 | 9 | 13 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 in 10 disagree | 236 | 154 | 101 | 39 | 37 |
| 1 in 5 disagree | 472 | 308 | 202 | 78 | 73 |

A pilot of 400 common seeds a level brackets the 10 % point. Then the levels, the frame count, the
fit and fresh seeds are fixed and registered. Whole seeds are resampled together over levels and
arms. On fading, 400 frames are reported with their error, and no 0.1 dB is claimed.

## Verdicts

- **Closed:** two independent ways, each with its whole interval inside ± 0.1 dB.
- **Candidate:** an estimate of 0.3 dB or more. **Confirmed** when the interval's low end is above
  0.3 dB. Listed with its gain in seconds a call.
- **Open:** everything else, and said so.

## Who does what

- **Windows:** the independent demodulator, the theory table, T1 to T7, the resource table.
- **Mac:** the true channel, the run at a tenth of the level, R1 to R9, seeds and frame counts.
- **Order:** scale and truth checks, the two perfect receivers on rung 4, the rest of rung 4, rung
  13, then the others.
