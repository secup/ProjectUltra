# dsp

## Purpose

The signal-processing primitives more than one module needs, written once: the FFT, a streaming
FIR filter, the analytic signal, the Kaiser window, a band filter and the bound its promise rests
on, a sample-clock converter and a symmetric positive-definite solve. `phy`, `sync`, `tx`, `rx` and `sim` build on these; none
keeps a private copy (SPEC standard 1).

## Interface

- `dsp/fft.hpp`: `BasicFft<T>(length)`, in-place `forward` / `inverse` (inverse scaled by 1/N),
  complex `T`, any length. Wraps PocketFFT (`thirdparty/pocketfft`), private to this module.
  `Fft` (float) is the modem's; `DoubleFft` serves a read that certifies a bound, where float's
  rounding would eat the tolerance (tx's release bound in the streamed join: float's bound at
  65,536 points is a quarter of the PEP tolerance, double's about 1e-11).
  `fastLength(n)`: the smallest length of at least n whose prime factors are 2, 3 and 5, the
  backend's radix kernels (7 and 11 have kernels too, but measured no faster per point); a large
  prime factor runs the generic path, 4.4 times slower per point at 741,376 = 2^12 * 181. Refuses
  n past `kMaxFastLength` (2^40). A transform over a signal padded with silence takes it.
- `dsp/fir.hpp`: `FftFir(taps, max_block?)`, a streaming FIR by FFT overlap-save. `step` /
  `process` give one output per input; output n is the convolution at input n - `blockSamples()`.
  The FFT is the smallest power of two at least twice the taps; given `max_block`, the cheapest
  one whose block (length - taps + 1) fits, never shorter than the taps: a shorter delay for more
  work per sample (n log n / block: 24,000 taps at 32,768 points cost 2.22 times 65,536's).
- `dsp/analytic.hpp`: `AnalyticDesign{transition_hz, stopband_db}`, `analyticTaps(design, fs)`
  and the streaming `AnalyticFilter` (real in, complex out, `delaySamples()`).
- `dsp/kaiser.hpp`: `besselI0`, `kaiserBeta`, `kaiserLengthEstimate` and `KaiserWindow(beta)`.
- `dsp/resampler.hpp`: `ResamplerDesign{passband_hz, error_db}` and the streaming `Resampler`
  (`step` input samples per output; output m is the input at position m * step). It converts
  between two sample clocks that agree within `kMaxStepOffset` (1 %), such as two sound cards.
- `dsp/band_filter.hpp`: `BandFilterSpec{low_hz, high_hz, transition_hz, stopband_db}` (-6 dB
  edges) and `designBandFilter(spec)`, linear-phase Kaiser-windowed taps that keep the spec over
  the continuum (`bandFilterWorstError`): tx's band filter and sim's IF filter.
- `dsp/response_bound.hpp`: `ResponseBand{from_hz, to_hz, gain, log_slope_per_hz, relative}` and
  `worstDeviationBound(taps, bands, tolerance)`, an upper bound on an odd symmetric filter's
  deviation from a target over every frequency of each band: flat, stop or linear in dB, read
  as it is or relative to the target. The band filter's promise and sim's IF tilt both use it.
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

- A response bound holds between grid points. The zero-phase response H(f) = h[c] + 2 sum_j
  h[c + j] cos(2 pi j f / fs) has |H''| <= sum_j 2 |h[c + j]| (2 pi j / fs)^2, and an exponential
  target g e^(s (f - f0)) has |T''| <= s^2 max T. So between two read points d apart (grid points
  and the bands' exact edges) the deviation lies within (M_H + M_T) d^2 / 8 of its larger end.
  Read relative to the target, the larger end is divided by a target at most e^(|s| d) smaller,
  and the margin by the band's smallest target. The grid, a power of two of at least 8 points per
  tap, doubles until the margin is within the caller's tolerance (at most 2^22 points).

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

`tests/dsp/test_fft_fir.cpp`: the FFT against a direct DFT (lengths 12 and 64; double at 64),
`fastLength` (exact small values, the robust bursts' lengths, smallest and smooth over 1-5000,
the refusal past its limit),
the double round trip at 65,536 points within 1e-12 where float's exceeds 1e-9, inverse after
forward, the FIR against direct convolution, and chunk invariance at chunks of 1, 7 and 333.
`tests/dsp/test_analytic.cpp`: the real part equals the delayed input; tones from 100 Hz to
23.9 kHz keep unit amplitude within the ripple and their image below the promise; a tone inside
the transition (10 Hz) breaks the promise, so the test can fail.
`tests/dsp/test_band_filter.cpp`: a rejection too low for three taps is refused; 60 dB designs
finite taps that keep the promise. `tests/dsp/test_response_bound.cpp`: a ripple peak between
two grid points is covered only by the margin; a band read relative to its exponential target
is bounded within the drift and the margin of the dense reading.
`tests/dsp/test_resampler.cpp`: Kaiser window values; the design is the shortest that keeps its
promise; step 1 reproduces the input; tones up to the passband edge read at +-100 ppm and
+3000 ppm stay within the promise, and a 21 kHz tone does not; a 50 ppm offset sets the output
count; chunk invariance.

## Open

- PocketFFT allocates a scratch buffer per transform; the real-time receiver path needs an
  allocation-free FFT before it uses this one (SPEC standard 18).
