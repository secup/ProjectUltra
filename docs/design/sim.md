# sim

## Purpose

Stand in for the air and the radios, so that two or more production engines talk to each other
deterministically per seed and faster than real time. Tests and tools link it; production never
does. A run that passes here and fails on a radio is a simulator bug (SPEC, Proof and honesty).

## Structure

One sender's signal reaches one receiver through a **path**; a receiver adds its noise once to
the sum of every path that reaches it.

```
sender audio -> TX radio (ALC, PA) -> path: gain, fading, dial offset, clock offset -> sum
             -> receiver: + noise floor, IF filter, RX gain, half-duplex blanking -> receiver audio
```

Built in this order, each with its tests:

1. `random`: a portable generator; a seed means the same channel on every platform.
2. `noise`: the SNR scale and the receiver's noise.
3. `fading_tap`, `path`: Watterson fading (ITU-R F.1487) and the dial offset on the analytic
   signal.
4. Clock offset, TX radio (ALC and PA), IF filter, RX gain, half-duplex blanking, VOX.
5. The channel server and the virtual sound device on the sample clock.

## The SNR scale

Channel SNR = the sender's peak envelope power over the noise power in 3000 Hz (SPEC, One SNR
scale). With the transmitter's full-PEP envelope amplitude `A` (audio units) and real white noise
of standard deviation `sigma` at 48 kHz:

- PEP = A^2 / 2 (a sine at the envelope peak).
- The noise spreads sigma^2 over 0..24 kHz, so 3000 Hz holds sigma^2 * 3000 / 24000 = sigma^2 / 8.
- SNR = (A^2 / 2) / (sigma^2 / 8) = 4 A^2 / sigma^2, so sigma = 2 A 10^(-SNR / 20).

The receiver's noise is set once from the dial SNR of a reference path; every other path's gain
follows from its own SNR against that floor.

## Fading (ITU-R F.1487 Watterson model)

- Two paths of equal mean power, the second `delay_ms` later. Each path's gain is an independent
  complex Gaussian process of unit mean power with a Gaussian Doppler spectrum whose frequency
  spread is 2 sigma_f.
- Presets: Good 0.5 ms / 0.1 Hz, Moderate 1 ms / 0.5 Hz, Poor 2 ms / 1 Hz. AWGN is one path of
  unit gain.
- A tap process is complex white Gaussian noise through a Gaussian filter, so its statistics are
  Gaussian and its spectrum Gaussian exactly. A Gaussian power spectrum of standard deviation
  sigma_f needs a filter of time standard deviation sigma_t = 1 / (2 sqrt(2) pi sigma_f).
- The process runs at a low rate and is linearly interpolated to 48 kHz. The update interval T
  keeps the interpolation error below -60 dB for spectral content up to 4 sigma_f:
  (pi * 4 sigma_f * T)^2 / 2 <= 1e-3.
- Every path, fading or not, takes the same analytic filter (`dsp::AnalyticFilter`), so every
  path has the same latency, `latencySamples()`. Truth tests locate spans with it.
- The dial offset rotates the analytic signal by e^(j 2 pi f t).

## Invariants

- Same seed, same channel: the generator is portable, and each random stream is a named child
  of the run's seed, so adding a stream never shifts another.
- Streaming and chunk-invariant: any split of the sample stream gives the same output.
- `Path::frequencyResponse(f)` is the path's current true response, for estimator truth tests.

## Tests

`tests/sim/`: generator golden values (checked on all three platforms) and Gaussian moments;
the noise level in 3 kHz against the SNR formula; tap power, Rayleigh envelope and Doppler
autocorrelation exp(-2 pi^2 sigma_f^2 tau^2) within standard-error bounds; a path's tone
response against `frequencyResponse`; chunk invariance.
