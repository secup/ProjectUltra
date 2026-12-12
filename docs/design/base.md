# base

## Purpose

The vocabulary every module shares: physical units, the sample clock and, as modules need them,
spans and result types. `base` holds no state and depends on nothing.

## Interface

- `base/units.hpp`: `kSampleRateHz` and the decibel conversions (`dbFromPowerRatio`,
  `powerRatioFromDb`, `dbFromAmplitudeRatio`, `amplitudeRatioFromDb`).
- `base/sample_time.hpp`: `SampleTime`, a signed 64-bit count of samples since the engine
  started, and `samplesFromSeconds` / `secondsFromSamples`.

## Invariants

- `SampleTime` is the modem's only clock (SPEC standard 8). 64 bits hold about six million
  years of samples at 48 kHz, so no code handles wrap-around.
- One sample rate end to end: 48 kHz. Nothing inside the modem resamples.
- A power ratio and its amplitude ratio give the same decibels.

## Physics relied on

None beyond the definitions of the decibel and of the sample rate.

## Tests

`tests/base/test_units.cpp`: decibel round trips over -40..40 dB, power vs amplitude agreement,
and exact sample counts (1 s, the 2 ms wideband cyclic prefix, one day).
