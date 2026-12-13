# dsp

## Purpose

The signal-processing primitives more than one module needs, written once: the FFT, a streaming
FIR filter, the analytic signal, the Kaiser window, a sample-clock converter and a symmetric
positive-definite solve. `phy`, `sync`, `tx`, `rx` and `sim` build on these; none
keeps a private copy (SPEC standard 1).

## Interface

- `dsp/fft.hpp`: `Fft(length)`, in-place `forward` / `inverse` (inverse scaled by 1/N), complex
  float, any length. Wraps PocketFFT (`thirdparty/pocketfft`), private to this module.
- `dsp/fir.hpp`: `FftFir(taps)`, a streaming FIR by FFT overlap-save. `step` / `process` give
  one output per input; output n is the convolution at input n - `blockSamples()`.
- `dsp/analytic.hpp`: `AnalyticDesign{transition_hz, stopband_db}`, `analyticTaps(design, fs)`
  and the streaming `AnalyticFilter` (real in, complex out, `delaySamples()`).
- `dsp/kaiser.hpp`: `besselI0`, `kaiserBeta`, `kaiserLengthEstimate` and `KaiserWindow(beta)`.
- `dsp/resampler.hpp`: `ResamplerDesign{passband_hz, error_db}` and the streaming `Resampler`
  (`step` input samples per output; output m is the input at position m * step). It converts
  between two sample clocks that agree within `kMaxStepOffset` (1 %), such as two sound cards.
- `dsp/cholesky.hpp`: `solveSpd(a, b)`, a x = b solved in place by Cholesky (phy's Wiener
  weights, one solve per cell). A pivot rounding takes to 0 or below is taken as 1e-300, never a
  NaN; an `a` that is not `b.size()`^2 leaves both as they were.

## Invariants

- Streaming filters are chunk-invariant: any split of a stream into calls gives the same output,
  bit for bit, because each sample takes the same path whatever the chunking.
- `FftFir`'s FFT length is the smallest power of two of at least twice the taps, so a block
  carries at least as many new samples as there are taps; its latency is one block.
- The analytic filter's real part is the input delayed by `delaySamples()`, exactly (one unit
  tap); only the imaginary part is windowed.
- An analytic design keeps its promise by construction: Kaiser's formula gives the first length,
  and the length grows until the taps' measured response holds every image at least
  `stopband_db` below its tone from `transition_hz` to Nyquist - `transition_hz`.

- A resampler design keeps its promise the same way: the half width grows until the measured
  fractional-delay response holds |H_mu(f) - 1| within 10^(-error_db / 20) for every position mu
  and every f below `passband_hz`. For 60 dB that takes 4 (8 taps) at any passband edge up to
  6 kHz: Kaiser's estimate (2.7) assumes a lowpass, and the windowed sinc's worst case is
  mu = 0.5.
- A resampler at step 1 reproduces its input; output m waits for input
  floor(m * step) + `halfWidth()`.

## Physics relied on

- H(f) = 1 + sgn(f) makes the analytic signal: 2 above 0 Hz, 0 below. The discrete Hilbert
  transformer is 2 / (pi k) at odd lags, 0 at even lags.
- The Hilbert response steps from +j to -j across 0 Hz, so its transition is 2 * transition_hz
  wide, and a ripple delta on it leaves an image of delta / 2 against the passband's 2.
- Kaiser window: beta and length from the attenuation and transition (Kaiser, 1974).
- Clock conversion: a band-limited signal is fully set by its samples, so reading it at other
  instants is interpolation by the sinc. Cut off at Nyquist, the sinc's transition runs from the
  passband edge to fs minus it, so a short window suffices. Content above the passband is not
  anti-aliased: with a step within 1 % of 1 it stays near its own frequency, outside the band
  any modem uses.

## Tests

`tests/dsp/test_fft_fir.cpp`: the FFT against a direct DFT (lengths 12 and 64), inverse after
forward, the FIR against direct convolution, and chunk invariance at chunks of 1, 7 and 333.
`tests/dsp/test_analytic.cpp`: the real part equals the delayed input; tones from 100 Hz to
23.9 kHz keep unit amplitude within the ripple and their image below the promise; a tone inside
the transition (10 Hz) breaks the promise, so the test can fail.
`tests/dsp/test_resampler.cpp`: Kaiser window values; the design is the shortest that keeps its
promise; step 1 reproduces the input; tones up to the passband edge read at +-100 ppm and
+3000 ppm stay within the promise, and a 21 kHz tone does not; a 50 ppm offset sets the output
count; chunk invariance.

## Open

- PocketFFT allocates a scratch buffer per transform; the real-time receiver path needs an
  allocation-free FFT before it uses this one (SPEC standard 18).
