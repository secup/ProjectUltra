# tx

## Purpose

One path from a frame's coded air bits to the samples the radio keys: synchronisation preamble,
modulation, peak and level. `tx` chooses nothing about what to send. `link` and `session` decide
that, and `tx` makes it audio.

## Interface

- **`tx/robust_frame.hpp`:**
  - `robustFrame(band, modulation, air, air_bits, peak)`: the band's dual chirp, then the air bits
    on its modem of `modulation` (wideband spread or DQPSK, spread alone at 500 Hz).
  - `robustBurst(modulation, members, air_bits, peak, anchor)`: one dual chirp, `anchor`'s band,
    length and order (the
    mark, `sync::ChirpOrder`, `UpDown` by default; link sets it, docs/design/sync.md), then every member's air
    bits back to back, each DQPSK member with its own reference, peak-controlled as one payload (one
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
  - `controlCode(modulation, content_bytes)`: start at 648 air bits for 160 information bits or
    1296 for 320. Round up to the first multiple of both the modem's unit and 8.
    Spread uses 672 and 1344 bits. The short DQPSK test shape uses 656.
  - `shortCallCode(choice)` maps the study's two assigned labels to 160 information
    bits in 16 or 24 spread blocks of 14 bits. Either length gives whole bytes.
  - `controlCode(modulation, body, selection)` determines the code of an actual frame.
    Only ShortConnect and ShortConnectAck take a selection. Both require one on spread.
    The preceding turn selects the code, so a request's answer code affects only its reply.
    Invalid combinations return no code.
  - `controlTxFrame(frame, modulation, selection)` uses that same check before packing,
    sealing with `wire::pairKey(from, to)` and encoding. A refused frame never enters a job.
  - `robustFrameSamples(band, modulation, air_bits)`: the frame's length on the air (chirp, symbols,
    peak control's tail), equal to `robustFrame`'s size. session times exchanges with it.
  - `robustBurstSamples(band, modulation, air_bits, members)`: a robust burst's length (one chirp, every
    member's symbols with its own reference, one tail), equal to `robustBurst`'s size. link sizes
    its window with it.
- **`tx/signature_tx.hpp`** sends each of the first two short-call frames as a single
  UpDown control frame. `signatureTxFrame` rejects invalid fields before packing.
  The call names its callee. The answer names its sender and selects the code for
  the next frame. Each uses its own Reed-Solomon code and parity offset, so a call
  cannot also be a valid answer. Each of 14 symbols occupies one spread block.
  The 196 air bits use 25 bytes with the final low nibble unused.
  `signatureSamples` derives the length from the same code as the transmitter.
  At 48 kHz the chirp takes 57,600 samples, the blocks take 43,008 and the tail
  takes 1,024, for 101,632 in all. The transmitter test checks independent words
  and reads the rendered audio through the spread modem at 25 dB with known
  timing and carrier.
- **`tx/ack_tx.hpp`:** the tone ACK as the air carries it.
  - `ackShapeFor(band, acknowledged)` takes the call's band and the rung of the burst being answered. The sender knows
    that rung before it hears the ACK. The command in the word affects the next burst.
    Both stations use one `AckShape` per band and rung. Every rung and `kNoRung` take the full ACK.
  - Both shapes carry the same sealed 56 bits. The full code uses 240 air bits (7/30).
    The study's `shortAckShape(band)` uses 120 (7/15). It keeps the 12 sync symbols and halves
    the 60 coded 16-FSK symbols. No rung takes it without measured return-path evidence.
  - `renderAck(band, word, key, shape, peak)`: `wire::sealAck` under the call's ACK key, encoded, then
    `phy::ackModulate`'s sync and symbols peak-controlled with `constantEnvelopeControl()`.
    The tones have constant envelope, so peak equals RMS and the clip ratio is one.
    Band limiting can regrow peaks at tone boundaries. The same four iterations
    in the 300-2700 Hz band apply independently of the data modem table. The sync starts `kAckLeadSamples` (the lead-in) into
    the audio: keyed at its not_before, nothing reaches the air earlier.
  - `rendered_samples` counts the lead, sync, coded symbols and tail for key-down and the
    wait after a missed ACK. `ackSyncOfAudioStart` adds the 1024-sample lead to both bounds
    of the reply window. Adding `sync_to_end` to the detected sync then counts the remaining
    samples through the tail. The full lengths are 75,776 and 74,752 samples respectively. At
    500 Hz the symbols last 2048 samples, so they are 149,504 and 148,480.
    The short lengths are 45,056 and 44,032. Each saves 30 symbols of 1024 samples.

- `OfdmRenderCache` (M5 S4, engine.md Turn timing): a burst's frames rendered alone and kept.
  `burst(tables, rung, airs, order)` is `ofdmBurst`'s burst sample for sample, from kept frames
  where it has them: a member is keyed by (geometry, rung, air), the head by (geometry, the
  descriptor's air or member 0's with the rung, order). `prepare` renders a member before its
  burst. The joins are made at assembly on copies, never kept, so a member resent next to other
  neighbours joins them afresh (`aBurstFromCachedFramesIsTheFreshBurst`: a resend in a new order,
  the other chirp order, no descriptor). A frame no burst used in the last 2 is dropped. The
  steps it is built from are public: `ofdmBurstHead`, `ofdmBurstMember`, `assembleBurst`.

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
  envelope at a multiple of its RMS, take the result back to the band's passband (its chirp's:
  300-2700 Hz, 1250-1750 Hz at 500 Hz), four times, then scale the envelope's largest value to the peak. An OFDM frame is
  peak-controlled its own way (The OFDM frame on the air, below): its carriers reach past
  300-2700 Hz, and no 1024-sample lead or tail can sit between its LTS pair and its data.
  - DQPSK's eight carriers gain average power. PAPR falls from 9.8 to 3.5 dB
    (64 frames' mean, each 3.3-3.6). The matched read's distortion is 11.9 dB
    below the signal at the chosen clip ratio.
  - The 500 Hz spread payload leaves with its neighbours at -60.6 dB of its power, its chirp left
    out (`test_narrow_robust.cpp`; the mask asks -50 with the margin).
  - The tone ACK needs peak control too. Its tone jumps are not narrowband, so its analytic envelope overshoots
    its level by up to 29 % at symbol boundaries; a radio's ALC and PA would act on those spikes
    (and splatter). Controlled: PAPR 0.85 dB.
  - **The clip ratio is the OFDM rung's rule on the modem's own descriptor** (`tx/robust_clip.hpp`,
    phy.md's `ShapedEnvelope`), one ratio per modulation over every frame shape it keys:
    - the need model is the OFDM rule's (`clip_need.hpp`), over the modem's eight carriers and its
      demapper's information curve: per carrier SINR_k = 1 / (1 / (g_k P_k x) + D_k / P_k), the
      need the median over 256 two-path fades, the worst of AWGN, Good, Moderate and Poor;
    - P_k and D_k are the Bussgang split of the controlled cells against the clean ones through the
      modem's matched read (an unwindowed 1024-point DFT, so both over its noise gain N = 1024),
      pooled over 64 seeded frames of each shape, at C in {1.0, 1.1, 1.2, 1.3}, each frame
      peak-controlled as `robustPeakControl` does;
    - each shape's threshold is its measured AWGN 50 % cell SINR (`tests/robust_awgn_thresholds.hpp`,
      phy's), through the demapper's curve; the pick is the least need on the worse shape among the
      C whose frames keep their neighbours kMaskMarginDb under the mask (every C does: -114 to
      -119 dBc); a constant envelope (spread) clips at 1.
    - The pick for DQPSK is 1.2
      (-8.222 / -8.449 / -8.529 / -8.468). DQPSK's 1.3 sat 0.055-0.061 dB over 1.2 on five seed
      checks (64 and 256 frames), past kPickToleranceDb. robust_fer's paired A/B, 1.2 against
      1.3 (400 frames a point, both arms on the same seeds): AWGN 50 % point -0.115 dB, one-sided
      95 % upper -0.074; Good -0.10 dB, upper -0.04 (paired_outcomes.py). Non-inferior, and
      better at 95 %, on both.
    - Production reads the held table (`robustClip`); `theRobustClipIsTheRulesPick` re-derives it
      and prints the needs on a miss, and the engine's `everyShapedFrameAStationKeysHasAThreshold`
      ties the thresholds' rows to the frames a station keys.
  - `controlPeak` (and `envelopePaprDb`) transform the signal padded with silence to
    `dsp::fastLength`: a whole burst's length can carry a large prime factor (robust rung 2 x3,
    2^12 * 181, rendered 3.8 times slower). Not an identity: the band edges fall on another bin
    grid, and the renders through peak control (robust frames and bursts, the control frames and
    signatures among them, and tone ACKs) moved. Codex's paired comparison with the transform at
    the signal's own length: difference energy -45.7 dB below the signal on an Answer signature
    (the largest, peak change 0.0125 at peak 0.5), -52.0 on a Call signature, -53.8 on rung 3 at
    W 6, -76.3 on rung 2 at W 3; rung 3 at one member byte-identical; OFDM and every render not
    through peak control byte-identical. The change can be coherent with the signal, and an
    energy ratio bounds no receiver decision, effective SNR or FER: the goldens' decodes, passes
    and joins, which did not move, are the evidence on decisions.
  - The band-limited payload spreads past its ends: `controlPeak` keeps 1024 samples each side,
    faded to zero. The lead-in lies on the last 1024 samples of the chirp's closing silence,
    so the symbols keep their timing; the tail follows the last symbol. The rest of both chirp
    gaps stays silent: rx reads the channel noise there, since clipping fills the bins between
    carriers. Nothing starts or stops with a step.
- **Earlier waveform measurements** through `sim::Transmitter` (ALC + Rapp PA) on the PEP SNR scale, short frame, 40
  frames: DBPSK at -6 dB, 40 lost with the real samples' peak at PEP, 6 controlled (carrier SNR
  -3.6 -> +0.4 dB); DQPSK at -2 dB, 40 -> 10. 16-FSK pays ~0.4 dB in the simulator (at -12 dB 0
  lost raw, 2 controlled), because the simulated PA soft-clips its raw spikes at no cost; on a
  real radio those spikes are splatter. The rig probe should send both and settle it.
- **Frames use whole symbols and whole bytes.** The turbo code rate-matches directly
  to that length. Spread's 47 blocks would carry 658 bits, leaving a partial byte.
  The first aligned length above 648 is 48 blocks. There is no padding.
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
  - Peak control is per data symbol and cyclic. Each pass pulls the symbol's analytic envelope in
    where it is over `clip_ratio` times its unclipped envelope RMS, then keeps only that symbol's
    own carriers (an FFT of its body), the pilots clipped with the data. The pull is (level /
    magnitude)^s, s rising from 1 on the first pass to 2 on the last: the projection grows part of
    each peak back, and the later passes aim under the level for it. The CP is rebuilt from the
    processed body: it equals the body's end, and nothing reaches across a symbol. The clipping
    noise stays on the symbol's carriers.
  - One coherent gain per symbol, once, after the last pass: the symbol is rescaled by 1/a,
    a = sum(conj(X) Y) / sum(|X|^2) over its carriers, so its projection on what was sent is 1, the
    LTS's gain. It is one fit over the symbol (Codex on 1bf48fd4): each carrier's own gain still
    scatters around 1, and that scatter is part of the distortion, measured, not guaranteed away.
    Computed at the transmitter and never signalled: a payload-dependent a that rx had to know
    would be a calibration a remote peer cannot have.
  - The pilots used to be put back exactly, and the data rescaled, after every pass. Both rebuilt
    the peaks the pass had just removed, and the final limit then paid for them.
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
  provisional sweep picks (`ofdm_fer --tx-clip`, the first rule) are superseded by that rule. The
  paired-FER confirmation at its picks is pending: `ofdm_fer`'s arms vary the per-symbol passes
  and render no final limit (Codex on 1c5d18a3); its limiter arm, through TxRender, is to come.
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
- **The receiver does not see the clipping noise.** The LTS is exact before the filter, so the
  LTS pair's difference holds no clip noise. The pilots are clipped with the data and their
  residuals do hold some; what they carry is measured apart from the data's (The powers rate
  reads). Neither reading is the channel's noise alone (Codex on 862073ab): the filter mixes data
  into them across the joins, and sync error and fading enter them too. Where the clip noise is
  comparable, rx's LLRs are overconfident: the dense rungs near their
  operating SNR. The FER shifts include that loss without splitting it out; rx measures the split
  (an oracle-noise arm) and, if it matters, reads a decision-directed noise term on the data
  cells (also the honest form on air, where the PA adds its own distortion).

Tests (with M4's code): before the filter, sample for sample, the LTS pair equals phy's, every
CP equals its body's end, and each symbol's data projection is 1. On the assembled key-down, its analytic peak equals the PEP across both joins and nowhere
exceeds it; its spectrum beyond the filter's transition is at least 60 dB down; and the measured
quantities above (LTS difference, CFO and noise floor, CP mismatch, pilot and data EVM apart, and
the per-carrier gain against the LTS over many payloads, edge bins and a part-filled last symbol
included) stay within their limits.


## The clip ratio (M4, agreed with Mac 2026-12-14)

`tx/clip_rule.hpp`; its need model (SINR per carrier, BICM information, the fades) is
`tx/clip_need.hpp`. Its `InformationCurve` is an alias for the
[shared per-bit BICM table](phy.md#tabulated-bicm-information). The
clip search still takes linear SINR on each carrier and averages the
forward lookup over those carriers. It never uses the inverse.

The transmitter is one mechanism at two levels:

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
  - Each run puts one pulse on every local maximum of the envelope over L: the filter's analytic taps
    centred on that sample, times the complex gain that brings it onto L at its own phase. The next
    run reads the last one's output, so it corrects only what overlapping pulses left or overdid.
    A band of half-width W peaks between samples at most 1 / cos(pi W / fs) over them: 1.0049 at the
    wideband filter's 1506 Hz, so samples at L leave the envelope within the 0.5 % the limit stops
    at (at most 16 runs; 1 to 4 measured, at L 1.0 on every modulation).
  - The form before it corrected every sample over the level and restarted from the input at a lower
    level until the regrowth fit. The filter smears such a wide cut back over the peak, so the level
    ended far under L, and with it the power.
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
  - The static draws are a surrogate that deliberately omits the frame's time diversity and ICI;
    the channel does not hold still over a frame. Over a 2592-cell frame (1.17 s wideband, 6.9 s
    at 500 Hz), the Gaussian correlation exp(-(pi f dt)^2 / 2) falls to 0.94 / 0.19 / 0.001
    wideband on Good, Moderate and Poor, and under 0.1 on all three at 500 Hz (Codex). The
    surrogate ranks the pairs; the time-varying paired FER at equal PEP (the limiter arm, pending)
    checks the picks. Codex is quantifying how the static approximation moves the relative need.
  - The rule's need is the worst over AWGN and ITU Good, Moderate and Poor. The filter's ISI and
    the clipping are both in D.
  - The assumption: the distortion fades with its own carrier's signal, so D_k / P_k is fixed per
    carrier whatever g_k. That is why a flat-MI estimate at a faded operating point overstates
    their cost.
  - Its known limit: on a delayed path the distortion samples a different part of the filter's
    tail than the signal does, so some of it can survive in a signal notch. The check is Codex's
    two-tap control on the real TX and RX analytic filters and their apertures (T 50, linear, no
    final limit), with the waveforms matched to 48 traces of this code (max relative L2 4.74e-7).
    At 500 Hz (CP 192, advance 48, T 50) the total added need against distortion-free paths is
    0.098 dB at a 24-sample path, 0.121 at 48 and 0.230 at 96, all under kBandRegretLimitDb
    (0.4). The totals include the 0.099 dB the co-fading model already prices; relative to a
    common fade on each tone's signal and distortion, the signed differences are -0.001, +0.022
    and +0.131 dB (Codex, linear filter, fixed level 23.75 dB, not FER crossings). The wideband
    control, on the CP 128 geometry at T 100 (advance 24), totals 0.082, 0.103 and 0.221 dB at the
    three paths, 0.043 dB of it the co-fading model's (Codex), all under kBandRegretLimitDb.
    If a change pushes that control past 0.4 dB, D must be priced through each path's own taps.
- **The search, per rung:** argmax over C in {1.2 ... 3.0} (8) and L in {1.0 ... 3.0} (11).
  - A pair is a candidate only if L clears the LTS's own envelope peak (the LTS alone through the
    filter, the data zeroed; the LTS stays as phy built it) on every measuring frame: L times
    each frame's own data RMS, so the candidate set does not depend on the frames' order (Codex
    on cb5a98ca). Its limited frames keep both SPEC neighbours 10 dB under the -40 dBc mask (-50
    dBc), read as an analyzer averaging over the transmission reads it: the measuring frames'
    neighbour and total powers summed, each frame weighted as it goes on the air (1 / its envelope
    peak squared, the renderer's final gain; Codex on 2309949d), then one ratio, the worse
    neighbour (Mac's decision). The 10 dB margin covers the real PA and ALC.
  - The per-frame tail (p90, p99, the worst frame) is a diagnostic, not the criterion: a worst of
    N grows with N, so a worst-frame rule would tighten with every seed added. At the held picks
    (CP 128, 512 frames) the wideband power average reads -52.7 to -54.6 dBc (standard error
    about 0.06 dB), p99 -49.9 to -52.2 and the worst frame -48.5; 500 Hz reads -90 to -94. Nobody
    turns it back into a worst-frame rule.
  - Between equal needs, the gentler (larger C, then L).
- **The band transition T is the geometry's**, chosen with the rule. The filter's support sets a
  key-down's lead and tail, so burst timing and the ACK window, which must not depend on the rung.
  - For each T in {100, 50, 25} Hz, each rung's argmax at T. A rung's regret at T is its need there
    over its least need at any T.
  - The chosen T has the least summed regret, with every rung's regret within 0.4 dB; ties go to
    the wider T.

  | geometry | T 100 Hz | T 50 Hz | T 25 Hz |
  | --- | --- | --- | --- |
  | wideband: summed (worst rung) regret | **0.000 (0.000)** dB | 0.176 (0.028) | 0.238 (0.038) |
  | 500 Hz | no candidate clears the mask | **0.000 (0.000)** | 1.031 (0.168) |

  - T 100 Hz wideband, 1773 taps (18.5 ms group delay); T 50 Hz at 500 Hz, 3537 taps (36.8 ms).
  - Wideband at CP 128 on the power-averaged mask (2026-12-14). At CP 96 with a worst-frame mask
    the wideband verdict was T 50 (summed regret 0.204 dB against T 100's 0.507): the neighbour's
    first stretch lies inside a 100 Hz transition, where the limit's products leak at the
    transition's gain, and a worst frame found it. Averaged as transmitted, T 100 clears the mask
    with margin at every rung, and its shorter support is the least regret.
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
  - The thresholds' basis is the geometry phy.md measured them on: wideband CP 128 at advance 24,
    500 Hz CP 192 at advance 48 (re-measured for CP 128: the wideband 64QAM R3/4 10 % point moved
    16.13 -> 15.99 dB, the advance driving it; Codex). A CP or advance change re-measures them and
    re-derives the tables; `theBasisIsTheGeometry` fails until it does.
  - Two Release tests (`test_clip_rule.cpp`) re-derive both. They fail when the held T's summed
    regret is more than 0.05 dB a rung over the least, or a held (C, L)'s need is more than
    kPickToleranceDb (0.05 dB) over the best pair's, and print the new tables.
  - The surface is flat near its optimum (neighbours within 0.1 dB), so the test compares needs,
    not (C, L) identities.
  - Debug and sanitizer builds re-derive the densest rung only: the same chain and states.

  | rung | wideband C, L | 500 Hz C, L |
  | --- | --- | --- |
  | 4 QPSK R1/4 | 1.3, 1.6 | 1.0, 1.2 |
  | 5 QPSK R1/2 | 1.4, 1.6 | 1.1, 1.2 |
  | 6 QPSK R2/3 | 1.4, 1.6 | 1.2, 1.3 |
  | 7 QPSK R3/4 | 1.4, 1.6 | 3.0, 1.2 |
  | 8 8PSK R2/3 | 1.4, 1.6 | 3.0, 1.4 |
  | 9 16QAM R2/3 | 3.0, 1.6 | 3.0, 1.5 |
  | 10 16QAM R3/4 | 1.8, 1.7 | 3.0, 1.6 |
  | 11 32QAM R2/3 | 3.0, 1.8 | 3.0, 1.8 |
  | 12 64QAM R2/3 | 3.0, 1.9 | 3.0, 1.9 |
  | 13 64QAM R3/4 | 3.0, 2.0 | 3.0, 2.0 |
  - At C 3.0 hardly a symbol is clipped: from 16QAM up the final limit makes the peak alone, on the
    whole key-down, where it sees the filter's regrowth too.
  - Wideband never goes under L 1.6, which is the LTS pair's own envelope peak over the data's RMS:
    a pair under it is no candidate. The LTS holds the slow rungs there.
- **Member joins.** Each member is rendered and limited on its own when queued (M5: a resend reuses
  its audio, `OfdmRenderCache`). After the ACK, `assembleMembers` overlap-adds them at their frame stride and runs the
  join pass, `limitJoins` at the PEP: the final limit's runs on each join alone, with its own run
  levels.
  - At a join, the previous member's last symbol and the next one's LTS precursor add; their sum
    passed the PEP by up to x1.111 wideband and x1.044 at 500 Hz (4-member bursts,
    `aBurstsJoinsStayAtThePep`).
  - Local: a join corrects within the band filter's analytic reach of its overlap (a cut regrows
    the envelope that far) and reads that far again; every other sample is the members' own (each
    was limited alone), so the pass costs a few joins' worth of samples, not the burst's. The
    references keep the final limit's rule: an LTS sample is corrected only where it is over.
  - Measured, 13 wideband members at rungs 4/5, seeds 7/11/23 (Windows, one core), against the
    whole-burst pass it replaced: 0.04-0.05 s against 0.31-0.55 s; the change to the audio -46 to
    -59 dB against -25 to -39; the next member's first data symbol against its LTS (the receiver
    estimates on both and meters on the LTS, Mac) within 0.041 dB against 0.59, its second symbol
    untouched against 0.64 dB; the same 5-16 LTS samples cut. The PEP is missed on 4 of 6 (whole:
    3), at most x1.0175 against x1.0118: `holdPeak` takes that burst 0.15 dB down, not 0.10.
  - Cutting the LTS's excess at its source, the previous member's data, was measured and dropped:
    the excess sits inside the LTS, where that member reaches only through the filter's tail, so
    clipped it took its last symbol down 1.4 dB and stepped the next data symbol 0.35 dB, and
    the least-energy data change that cancels it put 20 dB into that symbol. The few LTS samples
    the limit cuts instead are -37 to -43 dB of the LTS's energy.
  - After the pass, 4-member bursts: x1.0050 and x1.0043, the mask at -49.1 and -91.5 dBc, as
    before it (the members' own tail; the -99.2 recorded here earlier was not this build's).
  - The descriptor is member 0: descriptor to member 1 is an internal join, as phy's taper treats
    it.
- **A reference is never cut below the PEP** (Mac). The order: the PEP (physical: a radio's ALC
  cuts an over-PEP sample anyway), then the references' fidelity (measured, bounded), then the
  data's distortion (priced by the rule). `limitEnvelope` takes the references' spans (the chirp,
  and every LTS pair: the frame's, each member's in a burst's join pass), and the outcome reports how
  many of their samples were over (the LTS's last ones, where the filter mixes in the first data
  symbol's head) and their energy.
  - The candidate screen reads the LTS alone through the filter (the data zeroed), whose peak is
    the same in every frame, against each measuring frame's own data RMS; the junction is the
    limit's to cut, not the screen's to read.
  - A sample, reference or data, takes a pulse only where it is itself over the PEP, and is brought
    to the PEP. The outcome counts the pulses centred on a reference; a data pulse's ends that
    spill into one (up to the filter's half-length away) are not in it, and are what The LTS pair's
    reading measures.
  - Every candidate of the clip tables reaches the PEP (`test_clip_rule.cpp`: 0 of 1687 wideband
    and 0 of 2160 at 500 Hz over, worst x1.0050).
  - The chirp is placed by its isolated filtered crest: its plateau is set so that its filtered
    envelope peaks at the frame's level (the band filter's ramp overshoot, The chirp's level).
    Under the limit it sits within the limit's tolerance (0.043 dB) of that level. Measured at the
    held pairs (codex-cli, 4 payloads x 10 rungs x 2 bands, cb5a98ca): no LTS sample cut; one chirp
    sample marked over in 35/40 wideband and 6/40 500 Hz key-downs, its cut at most -171 dB of
    the references' energy (roundoff).
- **The LTS pair's reading.** The filter still spills the data's correction into the LTS: the
  corrections on the first data symbols reach back into LTS2's window through the 50 Hz filter,
  whose support is longer than a symbol.
  - Measured in the meter's own form, sum(|z0|^2 + |z1|^2) / sum |z0 - z1|^2 at the receiver's
    window, every rung at its held (C, L), no channel, four design-length frames (2592 data
    cells, Codex's matched-prefix air): worst 29.5 dB wideband, 29.4 at 500 Hz; the limit costs
    it up to 0.33 dB on both. The 300-byte frame's figures (29.5 and 29.4 dB, costs
    0.32 and 0.71) are a short-frame diagnostic: the limit reads the whole frame's peak, so a
    longer frame changes the correction reaching the LTS.
  - The bound (Mac): at least the densest rung's AWGN 10 % point plus 10.556 dB (26.7 and 26.5),
    the margin at which the floor moves the meter's reading 0.4 dB or less.
  - The per-cell form (3.01 dB under) is a diagnostic only; no consumer reads it.
  - **The data's gain (a dependency on rx).** The limit lowers the data's coherent gain D (the
    Bussgang gain of any memoryless compression; the pilots carry it, within 0.6-1 %, Codex) and
    leaves the LTS, so the LTS overstates the data by D, up to ~2.3 dB at the hardest pairs. P/Q
    cancels a common-mode change, so it is printed beside it as Codex's error power against the
    ideal LTS at the data's measured gain, E^2 = ||M - D X||^2 / (|D|^2 ||X||^2) per symbol and
    for the pair's mean M: a diagnostic, not yet a gate (Mac). The clip rule's need model assumes
    the receiver equalizes at D (rx's gain tracking: a real radio's ALC and PA compress the data
    more than the LTS whatever tx does, so rx needs it anyway, and an LTS scaled by D would make
    the level the SNR meter reads rung- and frame-dependent). Codex's estimate-response check,
    through the receiver's LTS + pilot fusion with the limiter alone and with the sim PA, verifies
    it.
  - Measured (held pairs, 2592 cells): D at worst 1.02 dB under the unlimited frame's wideband,
    2.29 at 500 Hz; the pair mean's E 12.8 % and 30.1 %, of which the scalar gain |c / D - 1|
    (c = <M, X> / ||X||^2) is 12.6 % and 30.0 % and the shape ||M - c X|| / (|D| ||X||) 2.0 %
    and 2.2 % (E^2 = gain^2 + shape^2). Nearly all of it is the scalar a per-frame common gain
    removes.
  - Decided (Mac): no tx LTS scaling. On the pre-fix TX the pilot fusion absorbs the gain over a
    frame (rungs 5-13 within 0.08 dB full frame); what is left sits in the first data symbols
    (up to 0.58 / 0.93 dB), and at 500 Hz QPSK R1/4 (-0.33 dB in K) the stronger emitted
    training gave the lower error. rx builds a per-frame common gain from the pilots only if the
    paired FER at equal PEP on the limiter arm shows a loss from the first symbols.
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

## Streaming a join (M5 S4 proposal)

A whole-burst `holdPeak` cannot change samples already sent. A different gain on each
member would step the level seen by the receiver. Keep the cache unmodified. Work on a
copy around each overlap and release only samples whose last possible correction is done.

**Six fixed wideband checks.** Use the 13 members of `aJoinKeepsTheLtsToDataScale`,
both rungs 4 and 5, seeds 7, 11 and 23. These cover 72 joins between DATA members.
There is no descriptor in these fixtures. Measure each full output with the production
fourfold `envelopePeak` and both adjacent channels. The table gives the worst of each
column before any whole-burst gain.

| Treatment | Peak / PEP | Adjacent dBc | Last symbol change, dB | Last data EVM | LTS to data step, dB |
| --- | ---: | ---: | ---: | ---: | ---: |
| Overlap alone | 1.196164 | -51.516 | 0 | 0 | 0 |
| Earlier source clip | 1.004978 | -51.513 | -1.428 | 18.879% | 0.34751 |
| Current join pass | 1.017515 | -51.516 | -0.637 | 10.529% | 0.04110 |
| Same pass with a local read | 1.017530 | -51.516 | -0.637 | 10.527% | 0.04105 |
| Local read and phase correction | 1.000088 | -51.516 | -0.638 | 10.528% | 0.04087 |

The earlier clip repeats the source pass at `da41880f`. It can also move the following
data. For EVM take the last symbol's FFT starting 24 samples before the body and
compare only its 12 payload cells with the untouched sum, excluding pilots and spare
cells. The RMS error divided by the RMS reference gives an equivalent error SNR
of 14.48 dB for the earlier clip and 19.55 dB for both the current pass and the
proposal at their worst joins. This is an incremental distortion measurement.
It cannot establish a decoding margin in fading. The phase correction left the second
data symbol within 0.000003 dB. All six proposed bursts cleared -50 dBc. The ensemble
mask and near-threshold paired decodes still need their own checks.

**Source-only solve.** Allow a complex perturbation on each payload cell of the
preceding symbol, copy its CP and apply the same band filter. At every originally
over-limit LTS sample, ask the resulting analytic change to put that sample exactly
on the circle at its original phase. Solve the real and imaginary equations for the
minimum Euclidean norm by SVD. This equality problem was ill-conditioned (up to
1.39 x 10^10) and the largest change was about +102 dB relative to the payload cells.
It caused large peaks elsewhere. This does not reproduce the historical +20 dB figure,
whose constraints were not preserved. It is **not** a lower bound for keeping samples
anywhere inside the circle.

**Built (the join pass):** `limitJoins` reads each join locally (the stretch and 24,576 samples
either side, zero-padded to that guard at the burst's own ends, so the circular transform never wraps
a loud neighbour onto it) and limits it with the final limit's own runs. On wideband the overlap spans
886 samples either side of the boundary and the analytic taps reach 1,772: pulses stand within 886 +
1,772 samples and a further 1,772 hold their response. The runs leave the stretch's outermost samples
out of their peak read, since interpolation has no neighbours there and read false peaks; no pulse
stands on them, and `gapsPeak` reads them on the burst with the 16 real samples past each end. The six
checks, read by the production transform: PEP 1.0005-1.0038 in one run, -53.0 to -53.9 dBc
(`everyJoinReachesThePepWithoutAWholeBurstGain`), and every join of 60 wideband bursts reaches the PEP
(`aStreamWithItsHeadIsTheBatchBurstOnEveryWidebandRung`). An unreached join alone refuses
nothing: the stream stops only where a core does not certify, and the batch burst is held by one
gain (`holdUncertified`) only when a join is unreached and the burst does not certify.

**What a local read can certify.** The band's finite taps bound where a correction
writes. The analytic transform also sees distant audio. For the real burst in units
of the PEP let B be the sum of the ranges of its ordinary and alternating prefix
sums, both including zero. Every contiguous sum of either sequence is bounded by
the corresponding range. For transform length N and distance d from an input sample
to a read, the exact positive-frequency kernel (DC and Nyquist removed) is

```
E = exp(i pi d)
K_N(d) = -(1 + E)/N + i (1 - E) cot(pi d/N)/N
D_N(d) = 1/(pi d) - cot(pi d/N)/N
```

Use the continuous limits at zero. As the input index steps, E alternates sign.
For |d| < N the odd function D_N increases, since |sin x| <= |x|. Summation by
parts on each side of zero therefore bounds the difference from the infinite
kernel by B times `1/N + 2 D_N(d_max)`. This includes the removed bins. Each
omitted tail starting at distance G contributes at most B divided by pi G by
the same argument with the decreasing reciprocal.

For a burst of M samples put the wrap in the middle of the zero padding, so
`d_max = (N + M)/2` covers every read. Measure a core of L samples with G real
samples of guard on each side (zeros beyond the burst) in a transform of length J.
The full peak is at most the largest local core peak plus B times

```
C = 1/N + 2 D_N((N + M)/2) + 1/J + 2 D_J(L + G) + 2/(pi G).
```

Include one zero core at each end. Farther into the padding the tail bound alone
suffices with the full transform term. Here M = 795,500, N = 1,048,576, L = G =
16,384 and J = 65,536. Across six bursts B stayed below 44.0, C was under
0.000080 and the largest computed upper bound was 1.003740. These are offline,
double-precision checks of the inequality on the rendered samples.

**Release invariant.** A core needs its complete right guard, including any joins
that can still change it. Track two sums starting at zero and both extrema of each.
Add each final sample once, preserving index parity across appends. B is the sum of
the two max-minus-min differences and cannot decrease. For each checked core of peak p
update the allowance to the smaller of its old value and
`(1 + kLimitTolerance - p - numerical_error) / C`. Include a bound on transform and
accumulation error. Before every append, check the proposed sums against the tightest
allowance so far. While the burst continues, keep the next guard immutable; a stopped waveform
that changes a released core's guard reads that core again. Never append if B exceeds the
allowance. No later success can undo a violation. A complete burst satisfying these
checks meets every earlier core's bound. A truncated burst has a different transform
length and endpoint. It needs a separately checked safe stop at each release boundary.

**Built: the bound and what it leaves.** `tx::ReleaseBound` (release_bound.hpp) keeps the two
prefix sums' ranges across appends, refuses an append past the allowance, and lowers the allowance
per checked core; `distantAudioFactor` is C and `transformErrorBound` the two transforms' rounding
(Higham's radix-2 bound, 2-norm over any one sample). `aCoresLocalReadIsWithinItsBoundOfTheFullRead`
reads two joined wideband bursts (795,500 samples, rungs 4 and 5) whole and in 16,384-sample cores
with 16,384 of guard: B 43.7-44.0, B times C 0.0035, the largest |full - local| measured 0.00035 (the
bound holds with a factor of ten to spare), and the single-precision rounding bounds 0.006 (full
transform) and 0.0012 (local). Two consequences, settled with Mac:

- The join pass stopped at 1.0043-1.0050 of the PEP, inside kLimitTolerance on its own read: no room
  for B times C. The burst is now limited to a level lowered by the reserve below (about 0.03 dB
  of average power), and a core certifies against the burst's own B (no global B_max: B follows
  the band, not the length, and a burst past the design value stops, never releases).
- The certified read is double (`dsp::DoubleFft`, `analyticAtRate<double>`, the double
  `localPeakRead`): its rounding bound is about 1e-11, so the certificate is B times C alone. The
  air path stays float.

Measured (`aBurstLimitedToItsLevelCertifiesEveryCore`, thirteen members, seed 7): wideband rungs 4
and 5 reserve 0.0033, worst core 1.0017, B 43.6-43.9, production PEP 1.0016; 500 Hz rung 4 reserve
0.0009, worst core 1.0031, B 11.9, PEP 1.0032. Every core certifies within 1 + kLimitTolerance.

**The reserve (release_bound.hpp).** A burst is limited to the PEP times (1 - `releaseReserve`),
`releaseReserve = spreadDesign x C + kStopRise`, C the certified read's factor against the radio's true envelope
(the infinite kernel: `1/J + 2 D_J(L + G) + 2/(pi G)`, J = 65,536, L = G = 16,384; no burst-length
term, which only a finite whole-burst read adds, `finiteTransformFactor`). `spreadDesign` is
derived from the held band (`ofdmBand`): the B of a tone at the PEP at each edge, 1/sin(pi f_low/fs) for the ordinary sums plus
1/cos(pi f_high/fs) for the alternating ones, about 131 wideband (117.2 Hz) and 13.3 at 500 Hz
(1250 Hz). It replaced a measured maximum (45 and 12, from thirteen-member bursts over every rung,
seeds 7, 11, 23 and 31: B at most 44.1 and 11.9) that a station's own data burst exceeded (B 45.5 on
a 13-member wideband burst in an engine test, which then stopped streaming at its 48th core). The
cost is level: the reserve is 0.99 % (0.086 dB) wideband, 0.118 % at 500 Hz. It is a
design, not a bound (a sum of carriers can beat the edge tone's range), and safe only because the
certificate does not rest on it: a core certifies against the burst's own B, and an append that
would take B past the allowance is refused, so a burst whose B exceeds the design stops streaming
(the safe stop) and never releases an uncertified sample. spreadDesign sets how often a burst
stops, never whether the PEP holds.
`kStopRise` (2e-4, 0.002 dB) is the stop's own room. A core goes out only with a stop that certifies
after it, and a fade that starts at a peak already at the limiter's top (1.0040 of the PEP at
500 Hz) lifts it a little: at most 1.2e-4 over 97,000 armed stops. Without that room a 500 Hz burst
whose own cores all certified ended in its first member, on a stop nobody needed that read 2.4e-5
over; its B was 13.08 of the 13.3 designed for.

**The safe stop (stop_tail.hpp, agreed with Mac).** A streamed burst can end after any released
core: its next core refused (B past the allowance, or its own read past the tolerance) or its
render late (the same tail, one path; Playout's underrun becomes a counted fault that should never
fire). A hard cut is not safe: at a truncation point the analytic signal has a logarithmic
singularity, the envelope overshoots and the step splatters. The stop fades the burst out as a
correction through the band filter, the join pass's form: `tail = x + h * c`, `c = (w - 1) x`
from `s + D` (D the taps' half), w a raised cosine over the taps' length K (one function of the
geometry, never a per-rung value). h * c is zero before s, so the released prefix is exact; the
change is in band by construction. Past the fade's reach the output is x - Hx whatever K is, the
burst's residue outside the filter (the final limit's products after it): up to 0.013 of the level
wideband and 0.03 at 500 Hz, so a cut there is a step (it cost the 500 Hz mask 20 dB) and no
longer fade removes it. That residue is already in the whole burst's emission, so the same fade
takes it to zero over the tail's last K samples: 2 D + 2 K samples, no step anywhere.

A stop ends inside the burst. The key-down holds the burst's announced length (Playout's
planned_end, which the peer answers after), so a tail past it has nowhere to go. While frames
arrive the stream's lookahead keeps the audio a stop reads past every released core; once the last
frame is in nothing does, so the core whose stop would reach past the burst's end is shortened
until its stop ends there (`BurstStream::coreLength`), and what is left goes as the natural end.
Until this rule a stop could reach past the end by T - r samples, where the burst is r samples
past a whole number of cores and 0 < r < T, the stop's length (5,318 samples wideband, 10,610 at
500 Hz): at most T - 1, overflowing the key-down (`aStopAfterTheLastFrameEndsInsideTheBurst`).
A shortened core is shorter than a guard, so its stop replaces part of the previous core's right
guard: arming that stop reads the previous core again on the stopped burst, beside the core and the
stop. Only that core: every earlier core is full and its guard ends where the shortened core begins.
`aShortenedCoresStopRereadsTheCoreBeforeIt` puts the PEP between that core's read on the burst and
on the stopped burst: the stream refuses the shortened core and stops after the first.

Measured (`aBurstStoppedAtAnyBoundaryCertifiesAndKeepsTheMaskAtSeed7` and its four siblings, one
test per seed, every OFDM rung of both geometries, seeds 7, 11, 23, 31 and 43, each burst stopped at
three of its boundaries: its loudest, the one leaving the largest residue and its last): all 300
stopped bursts certify (worst core 1.0039 of the PEP), with the neighbours at least 8.1 dB under the
mask wideband and 44.5 dB at 500 Hz. The wideband low is one cut, rung 9 at seed 7 stopped after its
first core; the next lowest is 10.9 dB. It is not the stop's: a stopped burst is a short burst,
where the head weighs more, and against the unstopped burst over the same span a stop adds next to
nothing to a neighbour's energy (9 of the 300 raise it, by at most 0.02 %; 0.941 of it at that cut;
the test allows 1 %) and none reaches its loudest 50 ms (at most 0.925). For scale, whole bursts sit
11.2-13.9 dB under the mask wideband and a single member alone 11.0-15.3. The largest residue is
0.012 of the level wideband (rung 7) and 0.036 at 500 Hz (rung 7).

No new wire: the receiver treats the members after the stop as lost, as on a fade, and ARQ
resends them. The sender's ACK window and turn stay on the announced end (the descriptor's N, or
the steady N when chirpless), never on its own earlier key-down end, which would make it look early
and miss the ACK. On the air, the silent gap from the stop to the announced end can let a third
station's carrier sense find the channel idle: rare and short, the exposure of a deep fade.

**The stream (burst_stream.hpp).** `BurstStream(peak, geometry, taps)` takes the burst's frames
one at a time (`add`, then `finish`) and hands out what may go on the air (`next`): Wait, Release
(one certified core), Stop (the armed stop: the stream ends) or End. The frames sum as
assembleMembers sums them. A join is limited once its stretch's local read is whole and no later
join can merge with it: the same `limitStretch`, on the same original, as limitJoins (one
implementation, envelope_joins.cpp), so nothing refused the released samples are the batch burst
bit for bit. A core is released only when the audio is final through its boundary plus the larger
of the certified guard and its stop's reach; its double read and the burst's B certify it against
the PEP (the joins are limited to `limitLevel`'s level under it); and its stop (stopTail at its end)
certifies too: the last core and the stop read on the stopped burst (and the core before, when the
stop reaches its guard), B with the stop appended. So
the stream can always end at its last released core. Measured (`test_burst_stream.cpp`, thirteen
members, seed 7): wideband rungs 4 and 5 release 770,048 of 795,500 samples before the last frame
arrives, 500 Hz rung 4 4,358,144 of 4,400,656; every armed stop is stopTail's at its boundary. A
member at x1.1 (the batch burst no longer certifies) stops the stream inside that frame, after
its quiet LTS and before its data, and what went out certifies; frames limited for a PEP 10 %
higher send nothing.

Its engine side (engine.md, Streaming a burst) feeds it through `OfdmJobFeed` (a job's head, then
its members, from the render cache: `OfdmRenderCache::head` and `member`, one burst counted by
`beginBurst`) and schedules on `streamLookahead(taps)`: how far past a core's end the frames must
reach before it can be released, the larger of the certified guard and the stop's need, plus the
join's read and its guard.

**Streaming is on; these proofs are still owed.** The engine streams every OFDM burst
(`StationCore::Impl::dataKeyDown` through `OfdmJobFeed` and the pump; there is no switch), so
what follows is what the running code still has to prove, not a gate on turning it on. The list,
with its state when the M5 S4 work began (every existing stream, stop and bound test used
thirteen members with no head, mostly on one seed):

1. The chirp and descriptor head against the first DATA member: only the engine pump runs a
   head, bit for bit with batch at wideband rungs 4 and 9; no chirpless head, no certify, peak or
   mask check at that join.
2. All rungs: wideband 4-13 stream and certify (seeds 101, 202) but match batch only at 4 and 5.
3. Repeats and resends with changed neighbours: batch only, wideband rung 4 (the render cache).
4. Cold re-cuts: no streamed check.
5. Final tails: covered.
6. Length changes across transform sizes: one length only.
7. The read size per geometry: derived, unchanged. Every truncation term is B/(pi G) a side
   (What a local read can certify), and B is set by the band's distance from DC (the ordinary
   prefix sum, 1/sin(pi f/fs) for a unit tone) and from Nyquist (the alternating sum,
   1/cos(pi f/fs)), not by a burst's length: a tone at the low carrier gives 108.7 wideband
   (140.6 Hz) and 12.1 at 500 Hz (1,265.6 Hz); the high edge 1.018 and 1.007. The certified read
   (`kCertifiedCore` = `kCertifiedGuard` = 16,384) is already per geometry where it matters: the
   level reserve is `spreadDesign` (131 wideband, 13.3 at 500 Hz) times its C, and
   `ReleaseBound::append` refuses any sample that would take B past a core's allowance, so a
   larger B than designed stops the stream and never releases over the PEP. `kJoinReadGuard`
   (24,576) is accuracy only: 2 x 44 / (pi x 24,576) = 1.1e-3 of the PEP at wideband's measured
   B, 23 % of kLimitTolerance; it fits inside a neighbouring member of either geometry (61,056
   and 338,240 samples). M6 measures B on 500 Hz members; lowering the join guard (16,384 would
   read 1.7e-3 and save 8,192 samples of lookahead) is a render-time question for R.
8. Intersecting correction regions merged before release: merged (`joinStretches`), untested.
9. Full peaks, mask, carrier errors and paired near-threshold decodes: wherever the stream is the
   batch burst bit for bit these follow. A stopped burst, read by rx's real decode
   (`test_station_stream_stop.cpp`, a ten-second stall on member 5 of the first burst): the
   receiver decodes the members wholly on the air (4 of 13), never refuses one, accepts exactly the
   sender's seqs in those slots once each, and its ACK claims exactly them, so every member from
   the cut on is a hole; the resend starts there and the file arrives whole.
10. Forced paths: the sum-limit refusal, a core that cannot certify and a late render are tested;
    the last correction iteration and run exhaustion are not. Where the pass cannot reach a join,
    released audio cannot be rescaled: the stream releases what each core's certified read
    allows (`limitReadyJoins` drops limitStretch's outcome) and stops only where a core cannot
    certify. Measured on the production heads (`test_burst_stream_heads.cpp`: every wideband
    rung, both heads, three seeds): every join reached, none left over
    the level. The runs before these left 8 of 780 stretches unreached, each in the reserve under
    the PEP, each burst sent whole.
    The batch burst follows the air: it keeps such a burst as it is when it certifies at the PEP,
    and holds by one gain (holdPeak) only where it would not, which stands for the stream's stop
    and is the hold's only use (`holdUncertified`, the one rule every batch render of joined
    members ends in) (until this, it held every such burst by up to 0.04 dB, a burst
    never sent).
11. Look-ahead, guards and checks charged to the first prefix and every deadline: covered
    wideband, to one sample; the certify reads' own cost is charged only through the frame bound
    (the timing probe measures it).

M5 owes these on the wideband geometry (the M5 gate is the wideband matrix). Kept for M6 (the
500 Hz call), named here so none is dropped: the narrowband head and every narrowband rung against
batch; its final tails beyond rung 4; lengths across the 2048-point transform; the pump's
narrowband timing; and the read guard and core derived for the 500 Hz member.

## The powers rate reads (M5 S5, agreed with Mac 2026-12-14)

`ofdmRungPowers(geometry, rung)`: each OFDM rung's per-carrier powers at its held (C, L) and the
geometry's held T, at unit PEP, in carrier order. rate's reducer (`rate::OfdmReducer`) is built
from them once per station: the meter is read in the pilots' domain, the decoder's information in
the data's.

- **Four arrays.** Coherent and distortion power per cell, on the data cells (`clipEffects`'
  `coherent`, `distortion`) and on the pilots (`pilot_coherent`, `pilot_distortion`).
- **Two domains.** The pilots are clipped with the data, but the two cells' distortions are
  measured apart, and neither domain stands in for the other; rate reads the meter in the pilots' and prices the decode in the data's.
- **Per carrier.** The data distortion spreads 1.06-2.09 dB across the carriers, every rung and
  both geometries (Codex measured the same independently), more than a flat value can carry.
- **Pilots pooled.** A wideband carrier holds 6-7 pilots a frame; |a|^2 read from so few cells is
  biased up by the distortion, so each pair's pilot sums pool over the measuring frames (each
  scaled to its PEP first) before the ratio (`pilotCellSumsPerCarrier`). The data arrays are the
  rule's as they were, so the held tables do not move.
- **A table, re-derived.** A measurement takes minutes, so the values are a generated table
  (`src/tx/ofdm_powers_table.inc`); `tests/tx/test_ofdm_powers.cpp` re-measures them in the
  optimized gate (tx_isolated, 150 s on 8 workers), holds each value to 0.01 dB of itself,
  and prints the table on a miss.

## Physics relied on

- **The chirp is the frame's timing and CFO reference** (`docs/design/sync.md`).
- **A peak-limited transmitter:** SNR on air is PEP-referenced, so a frame's average power under
  its peak is lost SNR. Clipping noise kept in band and well under the channel noise costs less
  than the power it buys.

## Tests

`tests/tx/`:

- tone ACK selection across rung codes, full audio against the reference samples, and both
  lengths through peak control, tone demodulation and the keyed decoder.
- whole-symbol sizes for each modulation;
- frame length = chirp + symbols (+ DPSK's reference);
- every modulation's largest analytic envelope equals the peak;
- peak control: PAPR, distortion and out-of-band power bounds, faded tails, and a spread short
  frame through the simulated transmitter at -6 dB;
- a coded short control frame through `fec::Codec`, the frame, the analytic filter and `phy`'s
  demodulators decodes on spread and DQPSK.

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
