# sync

## Purpose

Find frames in the received audio and measure what the sender's clock and dial did to them:
chirp detection, LTS/structure acquisition (M4), `CfoTracker` and `ClockTracker`. It never
decodes bits. M2 builds the dual chirp.

## Interface (M2)

- `sync/chirp.hpp`:
  - `ChirpGeometry {low_hz, high_hz, sweep_s, gap_s, ramp_s}`; `kWideChirp` (300-2700 Hz,
    0.5 s sweeps, 0.1 s gaps, 10 ms ramps: 1.2 s) and `kNarrowChirp` (1250-1750 Hz, 1 s sweeps).
  - `dualChirp(geometry, amplitude)`: [up][gap][down][gap], a constant envelope at `amplitude`
    (the transmitter's peak) between raised-cosine ramps.
  - `ChirpDetector(geometry, false_alarms_per_hour)`: streaming; `push(audio, first_sample,
    found)` appends every dual chirp completed in the audio as a `ChirpDetection {start, cfo_hz,
    strength}`.

## The detector

- **Matched filters on the analytic signal.** The receiver's analytic signal, band-limited to the
  chirp's band, is correlated with the analytic up and down sweeps: c[n]. The magnitude ignores
  the carrier phase, so a CFO only moves the peak.
- **A statistic with a known noise law, at any level.** S[n] = |c[n]|^2 / (E_x[n] E_t), with E_x
  the band-limited input's energy under the template and E_t the template's. With noise alone,
  white across the band, c is complex Gaussian and S * TB is exponential with mean 1, TB the
  sweep's time-bandwidth product (0.5 s x 2400 Hz = 1200). S is a ratio, so no absolute level
  enters (SPEC, No absolute RX level).
- **The threshold from the false-alarm budget.** Peaks are about fs / B samples wide, so a sweep
  detector makes B independent trials a second. A budget of F false sweeps an hour gives
  P = F / (3600 B) per trial and S_th = -ln(P) / TB: for one an hour, S_th TB = 16.0, so a sweep
  is found down to about -19 dB in its band (-20 dB in 3 kHz). A dual chirp also needs its down
  sweep where the CFO range puts it, so the pair's false-alarm rate is far below either sweep's.
- **CFO and timing from the pair.** A CFO of df moves the up sweep's peak by -df fs / k and the
  down sweep's by +df fs / k, k the sweep rate (4800 Hz/s wide: 10 samples per Hz). So
  df = (dn_down - dn_up) k / (2 fs), and the start is the mean of the two, free of the CFO. Peaks
  are interpolated (parabola on |c|^2) to a fraction of a sample. Range: +-100 Hz.
- **Multipath phantom.** Paths tau apart that trade dominance between the sweeps move one peak and
  not the other: a phantom CFO up to tau k / 2 (2.4 Hz on ITU Moderate, 4.8 Hz on Poor). The
  detector reports the bound with the reading; correcting inside it is the LTS's (M4) and the
  robust demodulators' residual estimate (`docs/design/phy.md`).

## Tests (M2)

On the sim's truth harness: detection probability against SNR on AWGN and Good (at least 99 %
at -12 dB in 3 kHz); the false-alarm rate on noise against the budget (hours of noise at 44x
real time, a Release test); CFO within its Cramer-Rao bound on AWGN at +-100 Hz and inside the
phantom bound on Moderate and Poor; start within a sample of truth.
