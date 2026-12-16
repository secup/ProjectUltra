# Control waveform study

**Study verdict — HOLD.** The [registered test](protocol.md) requires all three control frames to qualify
together. Spread improved the 10% frame error threshold for CONNECT and CONNECT_ACK in
every tested condition. DISCONNECT missed both the fading and individual channel criteria.
The protocol therefore calls for keeping both modems. It covers first transmissions only.
The test did not exercise a full call, retries or the short-call signature.

## Gain at the error thresholds

Gain in dB is the 16-FSK threshold minus the spread threshold. Positive values favour spread.
Each entry gives the mean over ITU Good, Moderate and Poor with its nominal 95% interval.

| Frame | S10 gain | S10 interval | S50 gain | S50 interval |
| --- | ---: | ---: | ---: | ---: |
| CONNECT | +0.701 | +0.522 to +0.902 | +1.196 | +1.101 to +1.297 |
| CONNECT_ACK | +0.729 | +0.553 to +0.921 | +1.183 | +1.090 to +1.281 |
| DISCONNECT | +0.047 | -0.138 to +0.242 | +0.608 | +0.493 to +0.726 |

S10 is the first crossing of 10% frame error rate. S50 is the secondary 50% crossing.
The comparison uses the full precision in [thresholds.csv](thresholds.csv). The fading
mean is computed inside each of 10,000 paired whole-seed draws. The same draws serve
every condition, from SplitMix64 state 68801. Intervals are nominal for each estimate
and do not give simultaneous coverage.

- Two of three fading S10 lower bounds exceeded zero. DISCONNECT's was -0.1383656991948028 dB.
- 26 of 27 individual S10 lower bounds exceeded -0.5 dB. Only DISCONNECT on ITU Moderate
  fell short. Its thresholds were -8.696 dB for 16-FSK and -8.386 dB for spread. The gain
  was -0.310 dB with an interval from -0.5916829945328708 to -0.05601265665182176 dB.
- On that channel at -9 dB, 410 of 500 paired trials succeeded on both arms, 28 on
  16-FSK alone, 14 on spread alone and 48 on neither. At -8 dB those counts were
  455, 15, 7 and 23. Spread's advantage at lower signal levels did not carry through
  the 10% error crossing. [All paired counts](pairs.csv) cover the 297 test points.

## Acceptance checks

Each signal row below covers 49,500 transmissions over the same nine conditions and
levels. The counts depend on that grid. The decision uses the crossings above.

| Frame | Arm | Chirp events | Missed chirps | Failed decodes | Live acceptances |
| --- | --- | ---: | ---: | ---: | ---: |
| CONNECT | 16-FSK | 46,441 | 3,059 | 23,921 | 22,520 |
| CONNECT | Spread | 46,441 | 3,059 | 11,864 | 34,577 |
| CONNECT_ACK | 16-FSK | 46,445 | 3,060 | 23,958 | 22,487 |
| CONNECT_ACK | Spread | 46,441 | 3,059 | 11,819 | 34,622 |
| DISCONNECT | 16-FSK | 46,441 | 3,059 | 23,817 | 22,624 |
| DISCONNECT | Spread | 46,441 | 3,059 | 14,245 | 32,196 |

Across 297,000 signal transmissions, all 169,026 first live acceptances used the
transmitting modem. There were no wrong, extra or finish-only acceptances and no parse
rejects. A trial can produce multiple chirp events. A missed chirp counts a trial.

Each of the four noise groups (first contact and known peer, both arms) saw one chirp
and a failed decode in 1,500 independent 60-second windows. Each had zero decoded
events, parse rejects, accepted controls and phantom CONNECTs, including at finish.
The simultaneous one-sided 95% upper bound is 0.002918 per new simulated window
in each group. [Event counts](events.csv) include the four noise rows.

## Reproducibility

The [study revision](https://github.com/secup/ProjectUltra/commit/67f2b43437d96c2214828e82358628143969e3e9)
has tree `05f6349f624b037b037e19d9ed730b1f6ad3c8e9`. The reference revisions
`e3bc7977` and `08c53542` share tree `5f52f51758d3a7aa88ff92e6ec31cce664e489ce`.
The Windows Release build used Ninja and MSVC 19.44.35227.0. Both arms used the same
`robust_fer` binary with SHA-256
`b7fd42adf9bf176cd6410b19488a8d5826178f0232f3ce2cd80913cbe9f34196`.

[Commands and output hashes](runs.csv) cover 58 first attempts, all with exit code 0.
The signal seeds were 72001 through 72500 at each level and the noise seeds 72501
through 74000 in each group. All 112 input files passed the receipt, pairing and
completeness checks. Every initial point estimate closed within the registered grid.
No extensions or substitutions were needed. All bootstrap draws were bracketed.
The analyzer at `0243d1fa79a3b8fa85242d96c992cb0436b75791` used the protocol's
two pinned files. Output hashes identify these runs, including machine-dependent
timing fields.

The Raspberry Pi 5 timing, M2 end-to-end and call deadline checks remain separate
requirements for any product change. The desktop signal result already rules out
the combined switch under this protocol.

## Product decision

On 2026-12-16 the owner chose spread for all three frames to use one robust modem,
accepting DISCONNECT's +0.05 dB fading mean and -0.31 dB on Moderate for the roughly
0.7 dB gains on CONNECT and CONNECT_ACK. The study verdict remains HOLD.
