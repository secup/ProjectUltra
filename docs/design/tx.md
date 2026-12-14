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
  - **The chirp's level.** Cut at the sweep's ends, the filtered chirp overshoots 1.2 % where each
    sweep ramps and, setting the key-down's peak, puts its plateau 0.107 dB under the PEP at
    500 Hz (wideband 0.0075 dB), deterministic and pinned in `test_ofdm_air.cpp` (Codex on
    862073ab). The channel SNR reads that much low at 500 Hz, uncorrected (SPEC, One SNR scale:
    no consumer adds an offset, and a receiver does not know the sender's taps; sync.md, the
    chirp's level). It is well inside one reading's 0.3 dB and costs nothing at decode.
  - **The mask outranks it** (SPEC, Channels; Codex on 571427c3). Each neighbour channel stays
    40 dB down, measured against SPEC's fixed channels ([700, 1200] and [1800, 2300] Hz at
    500 Hz), never against this filter's band (`test_ofdm_mask.cpp`, `tools/ofdm_peak_probe`).
    Worst over modulations, clipped or not, 500 Hz: this band -43.2 dBc (wideband -57.8). Two
    alternatives were measured and lost:
    - The band widened by the ramps' spread (1 / ramp_s, 1150-1850 Hz): chirp -0.026 dB, but the
      frame's sidelobes pass into both neighbours, -30.1 dBc.
    - The chirp and the frame each through its own band (the chirp's ends +-1 / ramp_s, the
      frame's carriers), summed at the join: chirp -0.03 dB, -40.8 dBc. The chirp's own ramp tails
      then set the neighbours; 2.4 dB of mask margin, before any PA's intermodulation, for
      0.08 dB of chirp level. 60 dB down beyond a 100 Hz transition, everywhere, not only on a
  grid (dsp bounds the response between its points; Codex on e094c995). Its support (about ±890
  samples, against CPs of 96 and 192) is the key-down's precursor before the chirp and its tail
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
- **The clip ratio is per rung and geometry** (`ofdm_fer --tx-clip`, AWGN, 200 frames, seed
  1001). Provisional picks, by the first rule (the gentlest clip whose shift lies within the best
  clip's 95 % seed-block interval against the unclipped frame):

  | rung | wideband pick | shift vs unclipped | 500 Hz pick | shift vs unclipped |
  | --- | --- | --- | --- | --- |
  | 4 QPSK R1/4 | 1.4 (1.6: -3.39, 1.8: -3.08) | -3.60 dB | 1.5 (1.3 alike) | -3.02 dB |
  | 5 QPSK R1/2 | 1.6 (1.8: -3.03) | -3.34 dB | 1.5 (1.7: -2.93) | -3.09 dB |
  | 9 16QAM R2/3 | 1.9 | -2.34 dB | 1.8 (2.0: -1.64) | -2.03 dB |
  | 13 | 2.1 | -1.71 dB | 2.1 (2.3: -0.84) | -1.20 dB |

  That rule compares a point against an interval dominated by the unclipped arm's own
  uncertainty (Codex on 1bf48fd4: a best shift of -2.0 dB in [-2.5, -1.5] admits -1.6 even when
  the paired penalty is a tight +0.4 dB). The final rule: declare the acceptable loss first (L
  dB), estimate each gentler clip against the best on the same seeds (gentler minus best, the
  two-arm `--shift`), and take the gentlest whose one-sided 95 % upper bound on that penalty is
  within L, confirmed on independent seeds after the choice. Each pick records its bracket,
  interval, seeds and the measuring binary's SHA.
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
  `W` with it. With the anchor, wideband 13 members fit 19 s (14 at the old CP 96); at 500 Hz, 2.
- **Open: the key-down's first symbols.** The descriptor leads the burst, so a transmitter's ALC
  attack or a VOX's first milliseconds land on it, the frame the whole burst depends on. v1 added
  settling symbols to a chirpless burst's lead-in. To measure with `--tx-pa` and `--vox` on the
  gate before choosing between a longer lead-in, a third LTS symbol, or nothing.
