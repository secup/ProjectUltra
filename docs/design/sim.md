# sim

## Purpose

Stand in for the air and the radios, so that two or more production engines talk to each other
deterministically per seed and faster than real time. Tests and tools link it; production never
does. A run that passes here and fails on a radio is a simulator bug (SPEC, Proof and honesty).

## Structure

One sender's signal reaches one receiver through a **path**; a receiver adds its noise once to
the sum of every path that reaches it.

```
sender audio -> transmitter: analytic signal, ALC, PA      (once per sender)
             -> path: gain, fading, dial offset (moving)  (one per sender-receiver pair)
             -> sum -> receiver: + noise floor, IF filter, RX gain, half-duplex blanking
```

Each station's sound card runs on its own clock: its virtual device resamples between the air's
master clock and the station's, so a pair's clock offset is the difference of the two cards.

Built in this order, each with its tests:

1. `random`: a portable generator; a seed means the same channel on every platform.
2. `noise`: the SNR scale and the receiver's noise.
3. `fading_tap`, `path`, `level_profile`, `dial_profile`: Watterson fading (ITU-R F.1487), the
   slow level, and the dial offset and its changes on the analytic signal.
4. `transmitter`: the analytic signal once per sender, the radio's ALC and PA.
5. `receiver`, `if_filter`, `if_tilt`: the noise floor, the IF filter and the chain's tilt, the
   RX gain and the card's full scale, zeros while keyed.
6. `keying`: PTT and VOX, with the radio's T/R timing.
7. `card`: the virtual sound card on its own clock (`dsp::Resampler` both ways).
8. `air`: the channel server, every station and every pair on the master clock.

## The SNR scale

Channel SNR = the sender's peak envelope power over the noise power in 3000 Hz (SPEC, One SNR
scale). With the transmitter's output envelope at full PEP `A` (audio units,
`Transmitter::outputPepAmplitude()`: the ALC's PEP after the PA's compression) and real white
noise of standard deviation `sigma` at 48 kHz:

- PEP = A^2 / 2 (a sine at the envelope peak).
- The noise spreads sigma^2 over 0..24 kHz, so 3000 Hz holds sigma^2 * 3000 / 24000 = sigma^2 / 8.
- SNR = (A^2 / 2) / (sigma^2 / 8) = 4 A^2 / sigma^2, so sigma = 2 A 10^(-SNR / 20).

A receiver's noise floor is set once; each path into it takes the gain that puts its sender at
its own SNR over that floor, `pathGainForSnr` (g = sigma 10^(SNR / 20) / (2 A)).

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
- The transmitter makes the analytic signal once (`dsp::AnalyticFilter`), and every path from
  that sender takes it. Every link therefore has one latency, the transmitter's
  `latencySamples()` (34 ms, like a sound card's buffering plus propagation); truth tests locate
  spans with it. A path's first ray adds no delay.
- The dial offset rotates the analytic signal by e^(j 2 pi f t).

## Slow level changes (QSB)

Watterson fading holds a path's mean power fixed: its taps decorrelate in seconds (Good 0.1 Hz,
Poor 1 Hz), and the channel's average over a 20 s burst never moves. Real HF also drifts in mean
level over tens of seconds to minutes (QSB). Anything that judges how long a reading stays true,
rate's persistence horizon above all, learns on a constant mean that it stays true forever. So a
pair may carry a `LevelProfile`, added to its `snr_db` over air time:

- Piecewise linear in dB between points, held before the first and after the last; none means
  `snr_db` throughout (every existing run).
- Its clock is the air's: t = 0 at the Air's first sample, silence included. Two paired calls on
  one profile see the same level at the same air time, whatever either station sends.
- The path evaluates it every `Path::kLevelStepSamples` (48, 1 ms) at whole multiples counted from
  its first sample, so any split of the stream gives the same output.
- `slowFade(random, sigma_db, tau_s, duration_s, step_s)` draws a stationary Gauss-Markov level
  (mean 0, standard deviation sigma_db, correlation e^(-t / tau_s)), the exact
  Ornstein-Uhlenbeck discretisation, from a named random stream: reproducible on every platform.
  A hand-drawn profile (a step, a dip) is a `LevelProfile` of its points.

## Dial changes

A pair's dial offset is the sender's dial error less the receiver's, and on a real radio neither
holds still: a TCXO drifts as it warms (0.5 ppm at 30 MHz is 15 Hz), a synthesizer or a receiver's
clock jumps (v1 lost whole sessions on the air to a 4 Hz jump; the CFO it had certified never moved
again). A pair whose offset never moves teaches whatever carries a CFO from one burst to the next
(rx's CfoTracker, which chirpless bursts are read at) that it holds forever. So a station may carry
a `DialProfile` (`StationConfig::dial_change`), added to its `dial_error_hz` over air time:

- Piecewise linear in Hz between points, held before the first and after the last; none means the
  dial holds (every existing run). A step is two points 1 ms apart (`dialStep`): a synthesizer
  relocks in about that.
- The change belongs to the radio, not the pair: its path to each receiver moves by the sender's
  change less the receiver's (`heardChange`, exact at the union of the two profiles' times), and a
  monitor hears each sender move by its own.
- Its clock is the air's, as the level's: t = 0 at the Air's first sample.
- The path evaluates it with the level, every `Path::kLevelStepSamples` (1 ms) at whole multiples
  counted from its first sample (chunk-invariant), and integrates the offset into the signal's
  phase: the phase runs on unbroken through every change, as a synthesizer's output does.
  `Path::dialOffsetHz()` is the value in force.
- The level and the dial share their interpolation (`sim/piecewise.hpp`).
- The sweeps' radios carry it on B's side (`sweep::Radios::dial_change`, B's radio moving, A's
  holding); only tests set it so far: no sweep's command line has it, so no record shows it.

## Transmitter (ALC and PA)

- The ALC is a one-pole level loop on the envelope: attack 1-5 ms when the driven envelope exceeds
  PEP, release 100-500 ms back toward unity (`TransmitterConfig`, radio-typical defaults 2 ms and
  300 ms). A burst start overshoots for a few milliseconds; a loud segment holds the next down.
- The PA is Rapp AM/AM with smoothness p (2-3 solid state) and saturation 3 dB above PEP. It
  compresses 0.49 dB at PEP, so the SNR scale's reference is the output PEP, not the ALC's
  threshold.
- Both act as one real gain on the envelope; the phase passes untouched.

## Receiver

- The order is the radio's: antenna (sum of paths plus the noise floor), IF filter, audio gain,
  the sound card's clip at +-1.
- The IF filter is stated by its -6 dB edges, as radios state theirs. It is a Kaiser-windowed
  ideal band filter, flat within 60 dB (`kIfStopbandDb`, a radio's ultimate rejection) from half
  a transition inside each edge, and that far down from half a transition outside. Its length
  grows from the Kaiser estimate until the measured response keeps the promise (1250-1750 Hz
  with a 100 Hz transition: ~1700 taps, 18 ms of delay; `latencySamples()` carries it). It is
  designed at the receiver's 48 kHz only: the rate is no parameter, since a filter designed at
  another rate would put its edges elsewhere on the receiver's samples.
  The IF has linear phase. The model omits the frequency-dependent group delay of
  real crystal and mechanical filters, which can consume part of the OFDM guard.
- The receive chain tilts the passband (`tilt_db`, `if_tilt`). Crystal-filter slope, audio
  coupling and EQ move the gain a few dB across it, for the signal and the antenna noise alike,
  so per-tone noise levels differ across the band as on a radio. tilt_db is the gain at the upper
  -6 dB edge over the lower one, linear in dB, 0 dB midway between them: T(f) = 10^(tilt_db (f -
  m) / (high - low) / 20). A linear-phase FIR carries it. `IfFilter::design` convolves it with the
  band taps into one odd symmetric set, so `Receiver` and its latency (taps / 2 + block) are
  unchanged.
  - The FIR is a least-squares fit on a uniform grid over the whole band. The cosines are
    orthogonal there, so the fit is the target's DFT, truncated, and a longer FIR only adds
    terms. The target is T over the fitted range, low - tr / 2 .. high + tr / 2 (wherever the
    band filter is above its stopband). Outside it the band filter's stopband hides the target,
    so only its height matters: the slope eases to flat over one transition width (sooner at
    0 Hz or fs / 2). The slope stays continuous, so the terms fall as 1 / j^3. In a prototype at
    a 0.05 dB budget, a held, kinked completion needed 1.8-4.8 times the taps, and a fit over the
    fitted range alone reached gains of 1e7-1e9 outside it on the 2.6 kHz filters.
  - The length is the shortest, from one tap, whose error |FIR / T - 1| over the fitted range is
    within e = 10^(-kIfStopbandDb / 20) (0.0087 dB). The error is bounded over the continuum, not
    a grid (`dsp/response_bound.hpp`: the grid's worst plus the response's and the target's
    curvature between points). e is the band filter's own flatness, so the model keeps one error
    budget. A tilt that needs more than the band filter's Kaiser estimate is refused. With no
    tilt the FIR is the unit impulse, so the taps are the band filter's bit for bit.
  - The promise composes. In the flat band |H / T - 1| <= e_B (1 + eps) + eps <= e (2 + e) (0.017
    dB), where e_B is the band filter's error and eps the FIR's. In the stopbands |H| <= e_B S, where S
    is the FIR's bounded peak outside the fitted range. So the band filter rejects by
    kIfStopbandDb plus S over T's flat-band peak (never less), and |H| stays e max T down.
  - |tilt_db| <= `kMaxIfTiltDb`, 12 dB; past it, or not finite, the config is refused. Measured
    (Release, 2026-12-15):

    | filter (-6 dB, skirt) | +-3 dB | +-6 dB | +-12 dB | band taps |
    | --- | --- | --- | --- | --- |
    | 300-2900 Hz, 150 Hz | 189 / 187 taps | 319 / 331 | 391 / 383 | 1181 |
    | 300-2700 Hz, 150 Hz | 203 / 199 | 337 / 339 | 389 / 383 | 1181 |
    | 1250-1750 Hz, 100 Hz | 567 / 567 | 671 / 669 | 803 / 797 | 1771 |

    The FIR's bounded error was 0.93-1.00e-3. On a 2^20-point grid the cascade's flat-band error
    was at most 1.59e-3 (0.014 dB), and its stopbands were at least 60.3 dB under its flat-band
    peak (tilts 0-12 dB, filters 200 Hz to 3.2 kHz wide). At +-12 dB a 500 Hz filter's group
    delay grows from 18 to 28 ms. A design takes at most 0.3 s, 1.2 s for a 200 Hz filter.
- While keyed, the antenna is disconnected (the filter sees zeros) and the audio is muted
  (the card hears exact zeros). The noise is drawn on every sample anyway, so its realisation
  depends on the sample index alone, never on when the station transmits.

## Keying

- PTT: the command reaches the radio `command_latency_s` after the station asserts it (CAT
  0.1-0.5 s, RTS/DTR ~1 ms). The receiver is deaf from then; the T/R relay and PA take
  `tx_delay_s` (5-30 ms; IC-7300 ~15 ms, FT-891 ~20 ms) before audio reaches the air. Release
  stops the transmission after the same command latency.
- VOX: the first non-zero sample after silence keys the radio (the modem's idle output is exact
  digital silence, the only absolute level a station may test). The first `vox_attack_s` of audio
  never reaches the air; the radio stays keyed `vox_hang_s` after the last non-zero sample, so a
  gap inside the hang is one transmission with one lost attack.
- After release the receiver stays deaf `rx_recovery_s` (~20 ms) while the relay returns.
- Keying acts on the radio's audio in air time: after the sending card's clock, before the
  transmitter's ALC.

## Sound card and channel server

- A station's software sees its card as a real full-duplex one: `CardClient::period(heard,
  played)` once per period (10 ms default) on the card's clock, returning the PTT line. Nothing
  else crosses; the production engine reaches the sim through this one call (an adapter in
  `tools`), so sim never depends on the engine or `audio`.
- A card `clock_ppm` fast takes 1 + ppm * 1e-6 of its samples per air sample. Both directions
  resample (`kCardResampler`: flat within 60 dB to 4 kHz), so a pair's clock offset is the
  difference of the two cards, as on the air.
- The card buffers its input: its first periods hear zeros. The buffer is one period, plus the
  air's block with its clock's share, plus both resamplers' look-ahead, so a period never waits
  for the air (asserted). Card latency is about two periods, as on a real card.
- Period n's callback runs when the card's clock reaches position n * period, whatever its
  output holds: a real card's callbacks keep its clock.
- The card buffers its output audio, not its PTT: `output_latency_samples` (card clock, default
  0). The audio callback n writes plays from n * period + the latency, silence before the first;
  real cards and drivers hold 5-200 ms. The PTT callback n issues (a CAT command, an RTS line)
  leaves when the callback runs, so the line switches at n * period, ahead of its audio by the
  buffer, and the radio's command delay and T/R time come on top (keying). That is the contract
  the engine's playout keys by (docs/design/audio.md): it starts the key the buffer's depth
  earlier than an unbuffered card would need. Until the Codex review of #94 the card delayed the
  PTT with the audio: a 100 ms buffer, 50 ms CAT and 15 ms T/R opened the radio 165 ms after the
  callback where the playout expected 65 ms, cutting the chirp. A station told the wrong figure
  keys late or early by the error.
- PTT switches at period boundaries, as a PTT issued from a callback does. On the air each sample
  carries the PTT of the callback that ran at its card position: the resampler emits a period's
  last samples only during the next call (its look-ahead), and stamping them with the next
  period's line would move every edge early and could mute the end of a transmission. With no
  output buffer each edge lies on its audio's crossing.
- `Air` steps every station in blocks of the shortest card period: cards play, keying decides
  what reaches the air and who is deaf, each transmitter makes its analytic signal once, each
  receiver sums the paths into it (a path per listed pair, its gain from the pair's SNR over the
  receiver's floor, its dial offset the difference of the two radios' dial errors), adds its noise
  once, and its card hears the result.
- Random streams are named per station index and per pair ("station 1", "path 0->1"), so adding
  a station or a pair never changes another's channel.
- Speed (release build, 2026-12-12): 60 s of air with two stations on ITU Moderate both ways in
  1.4 s, 44x real time.

## Truth

`Air::truth(from, to)` gives what the air did to one pair, the truth every estimator is tested
against (SPEC, Truth tests):

- `snr_db`: the sender's output PEP over the receiver's noise in 3 kHz.
- `dial_offset_hz`: the sender's dial error minus the receiver's; `dial_change` the sender's dial
  change less the receiver's, so at air time t the receiver hears the sender
  `dial_offset_hz + dial_change.hzAt(t)` up (`Path::dialOffsetHz()` the value in force).
- Timing and drift: the sender's software's k-th output sample is heard by the receiver's
  software at `clock_ratio * k + offset_samples`, where clock_ratio = (1 + e_r) / (1 + e_s) and
  offset_samples = the sending card's output buffer * clock_ratio + (transmitter delay + IF filter
  delay) (1 + e_r) + the receiving card's input buffer. The receiver's own output buffer moves
  nothing it hears (Codex found the sender's buffer missing).
- `fading`: the pair's profile; `Air::path(from, to)->frequencyResponse(f)` its current response,
  the level in force included.
- `level`: the pair's level profile: at air time t the pair's SNR is `snr_db + level.dbAt(t)`
  (`Path::levelDb()` the value in force).

The truth tests measure each from the receiving software's audio: a pulse's position on equal
cards and on cards 30 ppm fast and 50 ppm slow, the sender's output buffer 0, 1237 and 9600
samples and the receiver's 4800, 1 s and 4 s in (within 0.02 samples; without the sender's buffer
in the truth it fails; at 80 dB the noise's
Cramer-Rao timing error is ~5e-4 samples and the resamplers' phase error 0.005), and a full-PEP
tone's SNR and dial offset at 0 and 20 dB (within 0.25 dB, four standard errors of the noise
periodograms).

## The air's record

`Air::spans(station)` (`sim/air_spans.hpp`) is what each radio actually did, on the air's master
clock, in half-open air-sample spans, each list in time order with no two spans touching. A
station's own reports say what it meant to do; the record says what its radio did, and a
transfer's accounting is checked against it (tools.md, the air audit).

- `keyed`: the transmitter keyed, from key-on to release (the PA is on; the receiver deaf).
- `on_air`: the station's audio passes to the air: keyed and past the PTT's relay delay or the
  VOX attack, through the VOX hang.
- `clipped`: the station played non-zero audio its radio did not put on the air: audio during a
  PTT's command latency or relay delay, a VOX attack, or audio with no key. A station that plays
  its frame before its radio is on the air shows here, so the misstep has a name, not just a
  slower transfer.
- `deaf`: the receiver hears nothing: keyed, then `rx_recovery_s`.

Every run records them: each is a comparison and an occasional append per station per sample.

## M1 gate (ITU-R F.1487)

- Doppler spectrum: each tap's autocorrelation exp(-2 pi^2 sigma_f^2 tau^2) at one and two
  correlation times, within standard-error bounds (`test_fading.cpp`).
- Levels: unit tap power, a Rayleigh envelope, and a two-path channel's mean power gain^2 over 400
  seeds (`test_fading.cpp`, `test_path.cpp`).
- Path delays: a static two-path channel's measured tone response equals g1 + g2 e^(-j w D) at
  300, 1500 and 2700 Hz (`test_path.cpp`).
- End to end: the truth tests above, through cards, keying, transmitter, paths and receiver.

## Invariants

- Same seed, same channel: the generator is portable, and each random stream is a named child
  of the run's seed, so adding a stream never shifts another.
- Streaming and chunk-invariant: any split of the sample stream gives the same output.
- `Air::truth` and `Path::frequencyResponse(f)` are what the audio carries, measured (Truth).

## Tests

`tests/sim/`: generator golden values (checked on all three platforms) and Gaussian moments;
a level profile's interpolation and held ends, a tone through a path following its level (and
`frequencyResponse` reporting it), the level's chunk invariance, a slow fade's mean, standard
deviation and lag-tau correlation within four standard errors (with its samples' correlation
counted), and its seed alone deciding it;
a dial profile's interpolation, held ends and refused points, a pair's heard change against the
two radios' at every 0.1 ms, a tone through a path whose frequency, measured between every two
samples from the output's analytic signal (two paths alike, fed x and j x), is the offset in force
through a step and a ramp (within 0.005 Hz; a phase jump would fail it), the dial's chunk invariance,
and through the channel server a tone heard 7, 10 and 12 Hz up as each radio steps, with the
pair's truth and the path's value in force (`test_dial_profile.cpp`, `test_air.cpp`); whole calls
through a 4 Hz step of B's dial (wideband QPSK R1/2 at 20 dB, the spread rung at 0 dB) and a
0.05 Hz/s drift deliver their files (`tests/tools/test_dial_swing.cpp`);
the noise level in 3 kHz against the SNR formula, with the expected band power computed
independently in the test from the fraction of the Nyquist band occupied, tap power, Rayleigh envelope and Doppler
autocorrelation exp(-2 pi^2 sigma_f^2 tau^2) within standard-error bounds; a path's tone
response against `frequencyResponse` (exact on analytic input); chunk invariance; the
transmitter's quiet pass-through, overdrive held at the output PEP, and its ALC attack and release
time constants; the IF filter's promise (and that two taps fewer miss it), its -6 dB edges
and its stopbands through the receiver (750 Hz too, where a design at twice the rate would pass);
the tilt (`test_if_tilt.cpp`): at +-3, +-6 and +-12 dB on 300-2900 and 300-2700 Hz, the FIR's
bound within e, the cascade's measured flat-band error within e (2 + e), its -6 dB edges at half
the stated gain and its stopbands 60 dB under its flat-band peak; noise through a +12 dB
receiver 8.31 dB stronger at 2500 Hz than at 700 Hz, within four standard errors of 11 bins over
400 blocks plus the promise; no tilt giving the band filter's taps bit for bit; a tilt past 12
dB or not finite refused; the noise floor at the RX gain; the gain and the card's
clip; zeros while keyed; the noise realisation independent of keying; PTT keying after the
command latency and the relay, VOX's lost attack and its hang, a gap inside the hang kept as one
transmission, each read from the air's record (keyed, on the air, clipped and deaf spans: a PTT
burst played with its command clipped whole, a VOX attack clipped); through the channel server,
the record of a keyed tone and of a silent station, a tone at its SNR and its dial offset, a keyed
station hearing nothing, a fast card running more periods, every PTT edge within a sample of
its audio's crossing in the same direction at 0 and +-100 ppm (the check refuses silent,
shifted and reversed audio), an output buffer of 1237 and 9600 samples leaving the PTT line the
unbuffered card's sample for sample and the buffer silent while each edge's audio crossing comes
the buffer later (scaled by the clock, within 1.5 samples), as many callbacks run as unbuffered
(within one; delaying the PTT with the audio fails it), a one-sample period at +-100 ppm whose
every air sample carries the PTT of the callback at its card position through three skipped
periods, buffered or not (retiring an unissued period fails its assert), a monitor hearing two
senders on independent paths, and the same seed giving the same air; the truth tests (Truth).
