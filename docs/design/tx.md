# tx

## Purpose

One path from a frame's coded air bits to the samples the radio keys: synchronisation preamble,
modulation, peak and level. `tx` chooses nothing about what to send. `link` and `session` decide
that, and `tx` makes it audio.

## Interface

- **`tx/robust_frame.hpp`:**
  - `robustFrame(modulation, air, air_bits, peak)`: the dual chirp, then the air bits on 16-FSK or
    DPSK.
  - `robustBurst(modulation, members, air_bits, peak, order)`: one dual chirp in `order` (the
    mark, `sync::ChirpOrder`, `UpDown` by default; link sets it, docs/design/sync.md), then every member's air
    bits back to back, each with its own DPSK reference, peak-controlled as one payload (one
    lead-in on the chirp's closing gap, one tail), so member k starts exactly k frames after the
    chirp. robustFrame is a burst of one. rx places members the same way (docs/design/rx.md,
    Bursts).
  - A frame's size in whole symbols is phy's (`phy::robustAirBits`, `phy::robustSymbols`), shared
    with rx.
- **`tx/tx_job.hpp`:** `TxFrame`, `TxJob` (one key-down: its frames, `not_before` and `shape`), and
  `renderJob(job, peak, lead_in)` (docs/design/engine.md): a control job's frames back to back,
  each a `robustFrame` with its own chirp, each found alone; a burst job
  (`TxShape::RobustBurst`, link's data: every frame one modulation and one `air_bits`) one
  `robustBurst`, one chirp in the job's `order` (link's mark) and the members at their places. A shape is one waveform's: the OFDM
  burst (M5) is a shape of its own. The station renders only through `renderJob`, so a test pins
  a burst job to `robustBurst` exactly: the audio rx's burst tests decode.
- **`tx/peak_control.hpp`:** `controlPeak(audio, control, peak)` and `envelopePaprDb`.
- **`tx/control_tx.hpp`:** the one place that says how a control frame goes on the air.
  - `controlCode(modulation, content_bytes)`: a short frame's 160-bit block in 648 air bits, a long
    frame's 320 in 1296, rounded up to whole symbols (DQPSK short: 656).
  - `controlTxFrame(frame, modulation)`: packed, sealed with `wire::pairKey(from, to)`, encoded.
  - `robustFrameSamples(modulation, air_bits)`: the frame's length on the air (chirp, symbols,
    peak control's tail), equal to `robustFrame`'s size. session times exchanges with it.
  - `robustBurstSamples(modulation, air_bits, members)`: a robust burst's length (one chirp, every
    member's symbols with its own reference, one tail), equal to `robustBurst`'s size. link sizes
    its window with it.
- **`tx/ack_tx.hpp`:** the tone ACK as the air carries it.
  - `kAckCode`: wire's sealed 56-bit block in phy's 240 air bits (rate 7/30); rx's `AckReceiver`
    takes the same spec.
  - `renderAck(word, key, peak)`: `wire::sealAck` under the call's ACK key, encoded, then
    `phy::ackModulate`'s sync and symbols peak-controlled by `robustPeakControl(Fsk16)`, the rule
    every 16-FSK signal leaves by (the tones' analytic envelope overshoots by up to 29 % at symbol
    boundaries; a real PA splatters them). The sync starts `kAckLeadSamples` (the lead-in) into
    the audio: keyed at its not_before, nothing reaches the air earlier.
  - `renderedAckSamples()`: lead-in, 72 symbols, tail (75,776). The ACK sender's key-down and the
    burst sender's wait after a missed ACK use it.
  - Two start samples (Codex on #131): link bounds the audio's start, rx's `AckReceiver` times the
    sync and refines only a quarter symbol past its window. `ackSyncOfAudioStart` moves both ends
    of link's window into rx's; `ackEndOfSync(sync)` is the ACK's end on the air (sync + 74,752),
    not the sync plus the whole rendered length.

The OFDM frame on the air is proposed below (M4); the burst and the TX job follow with their
milestones.

The in-band filter's support (about ±890 samples at the 100 Hz transition: 1773 taps wideband,
1795 at 500 Hz, measured from the key-down's tail) adds to sync's chirp-gap guard budget (1,024 samples at each gap edge,
`chirp_level.cpp`), together with the receiver's analytic filter and the channel's delay spread.
By support alone that budget is exceeded (Codex on e094c995): the TX filter's ~890, rx's analytic
filter's 435 and a 96-sample late path reach ~1,420 samples past a sweep's end, against the 1,024
guard. Support is not leakage: what the meter reads there is the filters' tails, ~60 dB down and
below. Open, and sync's (the gap guard is its contract; it measures after this lands, with
`ofdmKeyDown` as the source): both gaps of a noiseless complete key-down, through the real
analytic filter, with a direct and a delayed path, the first gap block in particular, passed by
the bias that leaves on the noise reading at the highest SNR it must serve. Until then the
transition is not narrowed below 100 Hz.

## Invariants

- **Every frame leaves at the same peak: the analytic envelope's.** The radio's RF envelope is
  the audio's analytic envelope, held at PEP by its ALC, so that is the peak `tx` controls; the
  real samples' peak sits below it.
- **Every robust payload is peak-controlled** (`tx/peak_control.hpp`): clip the analytic
  envelope at a multiple of its RMS, take the result back to the modem's passband (300-2700 Hz,
  the chirp's), four times, then scale the envelope's largest value to the peak. An OFDM frame is
  peak-controlled its own way (The OFDM frame on the air, below): its carriers reach past
  300-2700 Hz, and no 1024-sample lead or tail can sit between its LTS pair and its data.
  - DPSK (eight carriers) gains the average power its crest factor wasted: PAPR 10.8 -> 3.1 dB
    (DBPSK), 9.3 -> 3.8 dB (DQPSK).
  - 16-FSK needs it too. Its tone jumps are not narrowband, so its analytic envelope overshoots
    its level by up to 29 % at symbol boundaries; a radio's ALC and PA would act on those spikes
    (and splatter). Controlled: PAPR 0.85 dB.
  - The clip ratio is per modulation: as hard as keeps the in-band distortion about 9 dB or more
    under the carrier SNR the rung works at near its floor (16-FSK 1.0, DBPSK 1.1, DQPSK 1.3).
  - The band-limited payload spreads past its ends: `controlPeak` keeps 1024 samples each side,
    faded to zero. The lead-in lies on the last 1024 samples of the chirp's closing silence,
    so the symbols keep their timing; the tail follows the last symbol. The rest of both chirp
    gaps stays silent: rx reads the channel noise there, since clipping fills the bins between
    carriers. Nothing starts or stops with a step.
- **Measured** through `sim::Transmitter` (ALC + Rapp PA) on the PEP SNR scale, short frame, 40
  frames: DBPSK at -6 dB, 40 lost with the real samples' peak at PEP, 6 controlled (carrier SNR
  -3.6 -> +0.4 dB); DQPSK at -2 dB, 40 -> 10. 16-FSK pays ~0.4 dB in the simulator (at -12 dB 0
  lost raw, 2 controlled), because the simulated PA soft-clips its raw spikes at no cost; on a
  real radio those spikes are splatter. The rig probe should send both and settle it.
- **Frames are sized in whole symbols:** N = symbols x air bits per symbol, the fewest symbols that
  hold the frame. Nothing is padded; the turbo code is rate-matched to N, which `fec` accepts at any
  multiple of 8. DQPSK's 16 bits per symbol is why: 648 bits would be 40.5 symbols.
- **Air bits arrive packed MSB-first,** as `fec::Codec::encode` writes them. `tx` unpacks them for
  the modulators.
- **`tx` runs off the audio callback.** It builds a job's samples on the control thread, so it may
  allocate.

## The OFDM frame on the air (proposed, M4)

The contract between `tx` and an OFDM receiver (rx.md's M4 design relies on it). Prototyped in
`tx/ofdm_peak.hpp`, `tx/ofdm_air.hpp` and `tx/band_filter.hpp` (the exact, pre-filter properties
and the key-down's peak tested in `tests/tx/test_ofdm_air.cpp`); measured with `ofdm_fer --tx-clip`,
which comes in its own tools PR; not yet on the air.

- **The key-down.** One dual chirp of the frame's geometry (`sync::kWideChirp` or
  `kNarrowChirp`), then phy's frame: the first LTS symbol's CP starts where the chirp's job ends,
  then the LTS pair, then the data symbols, as `phy::ofdmModulate` builds them. No gap, lead or
  tail is inserted at any join; every symbol keeps phy's timing, so rx's origin (the chirp
  midpoint plus 1.5 rho D, rx.md) holds for the payload.
- **Built exactly, before the in-band filter** (`controlOfdmPeaks`' output; tested sample for
  sample):
  - The LTS pair is untouched: peak control never processes it.
  - Peak control is per data symbol and cyclic. Each pass clips the symbol's analytic envelope at
    `clip_ratio` times its unclipped envelope RMS, then keeps only that symbol's own carriers (an
    FFT of its body), resets its pilots and spare cells to their exact values, and rebuilds its CP
    from the processed body: the CP equals the body's end, and nothing reaches across a symbol.
    The clipping noise stays on the symbol's carriers.
  - One coherent gain per symbol: after each projection the symbol's data cells are rescaled by
    1/a, a = sum(conj(X) Y) / sum(|X|^2) over its data cells, so their projection on what was
    sent is 1, the pilots' and the LTS's gain. It is one fit over the symbol (Codex on 1bf48fd4):
    each carrier's own gain still scatters around 1 (X = (1, 1), Y = (0.9, 1.1) fits a = 1), and
    that scatter is part of the distortion, measured, not guaranteed away. Computed at the
    transmitter and never signalled: a payload-dependent a that rx had to know would be a
    calibration a remote peer cannot have.
- **One in-band filter** over the whole key-down, LTS and chirp included, as a radio's own filter
  treats it (`tx/band_filter.hpp`): linear phase; flat within 10^(-60/20) over the chirp's sweep
  joined to the frame's band (the outer carriers' centres widened by half a spacing: bins 3..61
  wideband, 54..74 at 500 Hz): 117.1875-2882.8125 Hz wideband, set by the carriers, and 1250-1750 Hz at 500 Hz, set by the
  sweep (the carriers span 1253.9-1746.1; Codex on 5c37692c).
  - **The chirp's level.** Cut at the sweep's ends, the filtered chirp overshoots 2.6 % where each
    sweep ramps and, setting the key-down's peak, puts its plateau 0.227 dB under the PEP at
    500 Hz at the 50 Hz transition (0.107 dB and 1.2 % at 100 Hz; wideband 0.0075 dB), deterministic and pinned in `test_ofdm_air.cpp` (Codex on
    862073ab). The channel SNR reads that much low at 500 Hz, uncorrected (SPEC, One SNR scale:
    no consumer adds an offset, and a receiver does not know the sender's taps; sync.md, the
    chirp's level). It is well inside one reading's 0.3 dB and costs nothing at decode.
  - **The mask outranks it** (SPEC, Channels; Codex on 571427c3). Each neighbour channel stays
    40 dB down, measured against SPEC's fixed channels ([700, 1200] and [1800, 2300] Hz at
    500 Hz), never against this filter's band (`test_ofdm_mask.cpp`, `tools/ofdm_peak_probe`).
    At the 100 Hz transition, worst over modulations, clipped or not, unlimited, 500 Hz: this band
    -43.2 dBc (wideband -57.8); the final limit's products broke that, and the band now takes
    50 Hz (The clip ratio, below). Two alternatives were measured and lost:
    - The band widened by the ramps' spread (1 / ramp_s, 1150-1850 Hz): chirp -0.026 dB, but the
      frame's sidelobes pass into both neighbours, -30.1 dBc.
    - The chirp and the frame each through its own band (the chirp's ends +-1 / ramp_s, the
      frame's carriers), summed at the join: chirp -0.03 dB, -40.8 dBc. The chirp's own ramp tails
      then set the neighbours; 2.4 dB of mask margin, before any PA's intermodulation, for
      0.08 dB of chirp level. 60 dB down beyond its transition (50 Hz, The clip ratio), everywhere,
  not only on a grid (dsp bounds the response between its points; Codex on e094c995). Its support
  (about ±1800 samples at 50 Hz, ±890 at 100 Hz, against CPs of 96 and 192) is the key-down's precursor before the chirp and its tail
  after the last symbol, and counts against sync's chirp-gap guard budget (above). It reaches
  across every join (Codex on 1bf48fd4): after it, the LTS pair's samples depend on the data
  symbol that follows LTS2, a CP no longer equals its body's end sample for sample, and a pilot is
  no longer exact. Flatness at the carriers' centres speaks of sustained tones, not of these
  samples. So on the air these are measured quantities, not equalities (below).
- **One gain G, the PEP at the analytic peak.** The chirp's plateau is set at the filtered frame's
  envelope peak, then one G scales the whole filtered key-down so its largest analytic envelope
  value (read 4 times oversampled) is the PEP. So the chirp sits at PEP, as sync.md asks, within
  the filter's ripple on its plateau; `OfdmKeyDown::chirp_amplitude` reports it. Tested on the
  waveform, not only the metadata (Codex on e094c995; both geometries and orders): the precursor
  is the filter's half length, the chirp 1.2 s (2.2 s at 500 Hz) with its gap after each sweep,
  the frame then its tail, exactly; the key-down's frame correlates with the frame alone on the
  air at lag 0 and not at a sample either side; `sync::chirpPower` through rx's analytic filter
  at the chirp's true place reads the reported plateau within 0.4 % in power; rx's envelope at the
  sample rate stays at or under the PEP. A frame one sample late, a muted sweep, a chirp one sample
  long and a bypassed filter each fail. G is asserted finite: the PEP positive, the audio not
  silent.
- **No pass is no change.** Zero iterations returns phy's frame bit for bit (no FFT round trip),
  so a test that sees the clip act sees the clip, not float noise. A zero coherent projection
  under unit gain is asserted impossible (a clip at a positive level keeps every sample's phase),
  never skipped silently.
- **On the air, measured** (on the assembled key-down, aligned at `frame_start`, G undone in the
  test only, against the same job with the filter bypassed; both chirp orders, both geometries,
  payloads that differ right after LTS2, rx's windows at advance 0 and 4 samples): the LTS pair's
  difference and the CFO and noise floor rx would read from it with no channel; each CP's mismatch
  against its body; the pilots' and the data's EVM, apart. Each has a limit set from what rx can
  bear: the LTS reading's bias within its CFO and noise budgets (rx.md), the EVM within the FER
  loss the clip's choice already allows.
- **What a remote receiver may rely on:** the chirp's level as the channel scale (it is at PEP);
  the pilots and LTS at the data's coherent gain, within the measured limits above; phy's symbol
  timing from the chirp on. What it may not: any transmitter-side ratio (the frame's PAPR after
  control, its data EVM, G itself, a per-symbol a). These are the transmitter's own, never on the
  wire.
- **The clip ratio, the final limit and the band are derived** (below, The clip ratio). The
  provisional sweep picks (`ofdm_fer --tx-clip`, the first rule) are superseded by that rule; the
  paired-FER sweep at its picks (`ofdm_fer`'s limiter arm) confirms them.
- **The data-cell powers** (`dataCellPowers`) are tested on a real distortion, not only scaled
  copies (Codex on e094c995): opposite errors on two cells of one carrier carrying one point leave
  the coherent power and raise the total by 2|e|^2 / M; a spare cell changes neither.
- **The shifts are a frame's alone.** `ofdm_fer --tx-clip` puts the filtered frame's own peak at
  the PEP; a key-down's peak is the assembled job's, the chirp included, and may differ. Before
  M4 uses these shifts, the received chirp's scale is checked against the assembled peak with
  sync's meter (sync.md). The 500 Hz column is measured with the tool's 48-sample window advance;
  rx's window advance is being decided (rx.md: its measurement favours the CP's centre, which is
  48 at 500 Hz), and the column is remeasured at the rule rx settles on before it counts. Fading
  (Good, Moderate, and through the acquired receiver) is still to measure. The clipping error is
  made before the channel and depends on each symbol's crest; a flat fade scales signal and
  clipping error together and leaves their ratio alone, so what fading changes is what the
  decoder makes of a given ratio. To measure, not to assume (Codex on e094c995).
- **The receiver does not see the clipping noise.** Pilots and the LTS are exact before the
  filter, so rx's noise readings (the LTS pair's difference, the pilots' residuals) hold no clip
  noise. They are not the channel's noise alone either (Codex on 862073ab): the filter mixes data
  into them across the joins, and sync error and fading enter them too. Where the clip noise is
  comparable, rx's LLRs are overconfident: the dense rungs near their
  operating SNR. The FER shifts include that loss without splitting it out; rx measures the split
  (an oracle-noise arm) and, if it matters, reads a decision-directed noise term on the data
  cells (also the honest form on air, where the PA adds its own distortion).

Tests (with M4's code): before the filter, sample for sample, the LTS pair equals phy's, every
CP equals its body's end, pilots and spare cells are exact, and each symbol's data projection is
1. On the assembled key-down, its analytic peak equals the PEP across both joins and nowhere
exceeds it; its spectrum beyond the filter's transition is at least 60 dB down; and the measured
quantities above (LTS difference, CFO and noise floor, CP mismatch, pilot and data EVM apart, and
the per-carrier gain against the LTS over many payloads, edge bins and a part-filled last symbol
included) stay within their limits.


## The clip ratio (M4, agreed with Mac 2026-12-14)

`tx/clip_rule.hpp`; its need model (SINR per carrier, BICM information, the fades) is
`tx/clip_need.hpp`. The transmitter is one mechanism at two levels:

- **Per symbol:** each data symbol is clipped at C times its envelope RMS and projected back on its
  carriers, kClipPasses (4) times, before the band filter. That sets the distortion and the PAPR.
- **Final limit:** the band-filtered key-down's analytic envelope is limited at L times its data
  envelope's RMS (`limitEnvelope`), so the PEP is L whatever the payload.

At a peak-limited transmitter both buy coherent power per data cell at one PEP and cost distortion.

- **The limiter is exact.** Its input is in band, so filter(lim(x)) = x + h * (lim(x) - x). Only the
  sparse correction goes through the filter's analytic taps (h + jH{h}): directly while sparse, by
  FFT when not. The output and its analytic signal come out of one convolution.
  - An earlier form refiltered the whole frame. That is a hidden h^2, and it put the masks at
    -90 to -153 dBc, which no single filter gives.
  - Runs restart from the input at a level lowered by level / peak, and stop within 0.5 % of L
    (at most 16 runs; measured 1 to 9).
  - The peak is read locally: the analytic signal at the sample rate (one FFT pair), then a
    Kaiser-windowed sinc (16 taps a side, beta 8) at 3 fractions around the samples within 3 % of
    the maximum. It agrees with the 4x transform to 1.3e-5 wideband and 3.3e-5 at 500 Hz.
  - 17 ms a wideband frame, 117 ms at 500 Hz.
- **The model.** Per carrier k of a fade g_k, the decoder sees
  SINR_k = 1 / (1 / (g_k P_k x) + D_k / P_k), where:
  - x is the PEP over the noise per cell;
  - P_k and D_k are carrier k's coherent and distortion powers at a unit PEP for (C, L), read
    after the filter and the limit, at the receiver's FFT window (body - defaultOfdmAdvance;
    Codex: reading at the body would score samples no receiver reads).
  - A frame decodes where its carriers' mean BICM information per coded bit clears the code's
    threshold (rate.md). So the need on a channel is the x at which the median over fades
    (256 two-path draws, static over a frame) of that mean meets the threshold.
  - The rule's need is the worst over AWGN and ITU Good, Moderate and Poor. The filter's ISI and
    the clipping are both in D.
  - The assumption: the distortion fades with its own carrier's signal, so D_k / P_k is fixed per
    carrier whatever g_k. That is why a flat-MI estimate at a faded operating point overstates
    their cost.
  - Its known limit: on a delayed path the distortion samples a different part of the filter's
    tail than the signal does, so some of it can survive in a signal notch. The check is Codex's
    two-tap control on the real TX and RX analytic filters and their apertures (T 50, linear, no
    final limit), with the waveforms matched to 48 traces of this code (max relative L2 4.74e-7).
    The cost over the flat model was 0.11 dB wideband and 0.10 at 500 Hz at the Good delay, and
    0.28 and 0.23 at a 96-sample path, all under kBandRegretLimitDb (0.4). If a change pushes that
    control past 0.4 dB, D must be priced through each path's own taps.
- **The search, per rung:** argmax over C in {1.2 ... 3.0} (8) and L in {1.0 ... 3.0} (11).
  - A pair is a candidate only if L clears the LTS pair's envelope peak (the LTS stays as phy
    built it), and its limited frame alone keeps both SPEC neighbours 10 dB under the -40 dBc
    mask.
  - Between equal needs, the gentler (larger C, then L).
- **The band transition T is the geometry's**, chosen with the rule. The filter's support sets a
  key-down's lead and tail, so burst timing and the ACK window, which must not depend on the rung.
  - For each T in {100, 50, 25} Hz, each rung's argmax at T. A rung's regret at T is its need there
    over its least need at any T.
  - The chosen T has the least summed regret, with every rung's regret within 0.4 dB; ties go to
    the wider T.

  | geometry | T 100 Hz | T 50 Hz | T 25 Hz |
  | --- | --- | --- | --- |
  | wideband: summed (worst rung) regret | 0.507 (0.352) dB | **0.204 (0.043)** | 0.234 (0.049) |
  | 500 Hz | no candidate clears the mask | **0.000 (0.000)** | 1.038 (0.173) |

  - T 50 Hz on both geometries: 3607 taps (37.6 ms group delay) wideband, 3537 (36.8 ms) at
    500 Hz.
  - At 100 Hz the neighbour's first stretch lies inside the transition, where the limit's products
    leak at the transition's gain.
- **The design length is a member (one frame).** The need moves with the frame's length, through
  the regrown peaks' extreme value: wideband rung 8 moves 0.58 dB from 128 to 256 symbols, with no
  saturation by 256. So each rung is measured at its own frame (2592 data cells: about 53 symbols
  wideband, 151 at 500 Hz) over seeded payloads.
  - Seed count, by regret: the pick's need minus the best pair's, against independent
    high-frame-count references (the references' own noise is about 0.02-0.03 dB).
  - Wideband: 1 frame 1.23 dB, 8 frames 0.11, 16 frames 0.034, so 16.
  - 500 Hz: 1 frame 0.11 dB, 2 frames 0.09, 4 frames 0.08. That is the 32-frame reference's own
    noise on a flat surface: a 151-symbol frame's peaks settle within the frame. So 4 (about 600
    symbols, against wideband's 848).
  - The Release tests take about 75 s wideband and 200 s at 500 Hz, each (rung, T) measured in
    parallel.
- **Held, not measured in production.** The measurement takes minutes, so `ofdmClip(geometry,
  rung)` and `ofdmBandTransitionHz(geometry)` hold the rule's picks.
  - The thresholds' basis is the geometry phy.md measured them on: wideband CP 96 at advance 0,
    500 Hz CP 192 at advance 48. CP 128 moves them (Codex: the wideband 64QAM R3/4 10 % point
    16.13 -> 15.99 dB, the advance driving it), so a CP or advance change re-measures them and
    re-derives the tables; `theBasisIsTheGeometry` fails until it does.
  - Two Release tests (`test_clip_rule.cpp`) re-derive both. They fail when the held T's summed
    regret is more than 0.05 dB a rung over the least, or a held (C, L)'s need is more than
    kPickToleranceDb (0.05 dB) over the best pair's, and print the new tables.
  - The surface is flat near its optimum (neighbours within 0.1 dB), so the test compares needs,
    not (C, L) identities.
  - Debug and sanitizer builds re-derive the densest rung only: the same chain and states.

  | rung | wideband C, L | 500 Hz C, L |
  | --- | --- | --- |
  | 4 QPSK R1/4 | 1.2, 1.6 | 1.2, 1.2 |
  | 5 QPSK R1/2 | 1.4, 1.6 | 1.4, 1.4 |
  | 6 QPSK R2/3 | 1.6, 1.8 | 1.6, 1.4 |
  | 7 QPSK R3/4 | 1.6, 1.8 | 1.6, 1.4 |
  | 8 8PSK R2/3 | 1.6, 1.8 | 2.2, 1.6 |
  | 9 16QAM R2/3 | 1.8, 2.0 | 2.0, 1.8 |
  | 10 16QAM R3/4 | 1.8, 2.0 | 2.2, 1.8 |
  | 11 32QAM R2/3 | 2.0, 2.2 | 2.5, 2.0 |
  | 12 64QAM R2/3 | 2.0, 2.2 | 2.5, 2.0 |
  | 13 64QAM R3/4 | 2.0, 2.2 | 2.5, 2.2 |
- **Member joins.** Each member is rendered and limited on its own when queued (M5: a resend reuses
  its audio). After the ACK, `assembleMembers` overlap-adds them at their frame stride and runs one
  join pass, `limitEnvelope` at the PEP.
  - At a join, the previous member's last symbol and the next one's LTS precursor add; their sum
    passed the PEP by up to x1.012 wideband and x1.044 at 500 Hz (4-member bursts).
  - After the pass: x1.0048 and x1.0043, with the mask at -99.2 and -91.5 dBc.
  - The descriptor is member 0: descriptor to member 1 is an internal join, as phy's taper treats
    it.
- **The LTS pair's reading.** The final limit never cuts the LTS, but its corrections on the first
  data symbols reach back into LTS2's window through the 50 Hz filter, whose support is longer
  than a symbol.
  - Measured in the meter's own form, sum(|z0|^2 + |z1|^2) / sum |z0 - z1|^2 at the receiver's
    window, every rung at its held (C, L), no channel: worst 29.5 dB wideband, 29.7 at 500 Hz.
    The limit costs it up to 0.32 and 0.71 dB.
  - The bound (Mac): at least the densest rung's AWGN 10 % point plus 10.556 dB (26.7 and 26.5),
    the margin at which the floor moves the meter's reading 0.4 dB or less.
  - The per-cell form (3.01 dB under) is a diagnostic only; no consumer reads it.
  - The meter's end-to-end reading is its own truth tests' (rx). WOLA's sweep reports this figure
    too.
- **The chirp's gaps.** The filter's longer support leaks into the gaps where sync reads the noise
  (`tests/sync/test_chirp_gap_leak.cpp`: a noiseless key-down of the densest rung at its held
  setting, through rx's analytic filter, a direct path and a second at the design delay).
  - The worst block (the whole leak in one of the meter's 4 blocks) puts the noise reading's
    ceiling at 87.9 dB wideband and 47.7 at 500 Hz.
  - That is against 33.5 and 25.5 dB required: the densest rung's 10 % point as a channel SNR
    (Es/N0 - 10 log10(3000 / (Nc spacing)) + 20 log10 L) plus 10.556 dB.
  - The 1024-sample guard stands.
- **The chirp's level at 500 Hz** is 0.227 dB under the PEP at T 50 Hz (0.107 at 100 Hz): the
  filtered sweep overshoots 2.6 % at its ramps. Pinned in `test_ofdm_air.cpp`; it is well inside
  one reading's 0.3 dB.

## Physics relied on

- **The chirp is the frame's timing and CFO reference** (`docs/design/sync.md`).
- **A peak-limited transmitter:** SNR on air is PEP-referenced, so a frame's average power under
  its peak is lost SNR. Clipping noise kept in band and well under the channel noise costs less
  than the power it buys.

## Tests

`tests/tx/`:

- whole-symbol sizes for each modulation;
- frame length = chirp + symbols (+ DPSK's reference);
- every modulation's largest analytic envelope equals the peak;
- peak control: PAPR, distortion and out-of-band power bounds, faded tails, and a DBPSK short
  frame through the simulated transmitter at -6 dB;
- a coded short control frame through `fec::Codec`, the frame, the analytic filter and `phy`'s
  demodulators decodes on 16-FSK, DBPSK and DQPSK.

## The OFDM burst (M5, agreed with Mac 2026-12-13)

`ofdmBurst(geometry, anchor, descriptor block, member blocks, rung, peak)`: one job, rendered as

`[lead-in][anchor: dual chirp, if asked][descriptor: LTS pair + data][member 1: LTS pair + data] ... [member W][tail]`

- **Placed to the sample.** The descriptor starts at a fixed offset from the anchor's end (or
  the lead-in's) and member k starts exactly at the descriptor's start plus its length plus k
  frame lengths, on the sender's clock, with no gap and no jitter; the receiver slices at
  rho x (Ld + k x Lf) from the descriptor's start (SPEC, Sound-card drift). rx places every member from
  the descriptor and never re-times one (SPEC, sound-card drift); this is the invariant it rests on,
  tested as `robustBurst`'s places are.
- **One LTS pair per member.** Each member carries its own channel and CFO reading (3.8 % of a
  wideband frame), so a member is decoded on its own even when the descriptor and its neighbours
  are lost in a fade; a member's content is the codeword alone, the same in any slot.
- **The descriptor uses the geometry's pilot spacing** (phy.md: 8 wideband, 6 at 500 Hz), never
  the data rung's: reading it must not depend on what it announces. The two are equal today.
- **One peak for the whole key-down.** Peak control runs over the burst as over the robust burst
  (SPEC: every burst leaves at the same peak); a member is not scaled on its own.
- **Lengths:** `ofdmBurstSamples(geometry, anchor, members)` equals `ofdmBurst`'s size; link sizes
  `W` with it. With the anchor, wideband 14 members fit 19 s; at 500 Hz, 2.
- **Open: the key-down's first symbols.** The descriptor leads the burst, so a transmitter's ALC
  attack or a VOX's first milliseconds land on it, the frame the whole burst depends on. v1 added
  settling symbols to a chirpless burst's lead-in. To measure with `--tx-pa` and `--vox` on the
  gate before choosing between a longer lead-in, a third LTS symbol, or nothing.
