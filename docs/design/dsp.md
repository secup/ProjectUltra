# dsp

## Purpose

The signal-processing primitives more than one module needs, written once: the FFT, a streaming
FIR filter and the analytic signal. `phy`, `sync`, `tx`, `rx` and `sim` build on these; none
keeps a private copy (SPEC standard 1).

## Interface

- `dsp/fft.hpp`: `Fft(length)`, in-place `forward` / `inverse` (inverse scaled by 1/N), complex
  float, any length. Wraps PocketFFT (`thirdparty/pocketfft`), private to this module.
- `dsp/fir.hpp`: `FftFir(taps)`, a streaming FIR by FFT overlap-save. `step` / `process` give
  one output per input; output n is the convolution at input n - `blockSamples()`.
- `dsp/analytic.hpp`: `AnalyticDesign{transition_hz, stopband_db}`, `analyticTaps(design, fs)`
  and the streaming `AnalyticFilter` (real in, complex out, `delaySamples()`).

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

## Physics relied on

- H(f) = 1 + sgn(f) makes the analytic signal: 2 above 0 Hz, 0 below. The discrete Hilbert
  transformer is 2 / (pi k) at odd lags, 0 at even lags.
- The Hilbert response steps from +j to -j across 0 Hz, so its transition is 2 * transition_hz
  wide, and a ripple delta on it leaves an image of delta / 2 against the passband's 2.
- Kaiser window: beta and length from the attenuation and transition (Kaiser, 1974).

## Tests

`tests/dsp/test_fft_fir.cpp`: the FFT against a direct DFT (lengths 12 and 64), inverse after
forward, the FIR against direct convolution, and chunk invariance at chunks of 1, 7 and 333.
`tests/dsp/test_analytic.cpp`: the real part equals the delayed input; tones from 100 Hz to
23.9 kHz keep unit amplitude within the ripple and their image below the promise; a tone inside
the transition (10 Hz) breaks the promise, so the test can fail.

## Open

- PocketFFT allocates a scratch buffer per transform; the real-time receiver path needs an
  allocation-free FFT before it uses this one (SPEC standard 18).
