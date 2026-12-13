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

The OFDM frame on the air (M4, proposed: to agree before it is built; the Windows dev's to build,
rx.md, OFDM frames): `ofdmFrame(tables, air, order, peak)`, one dual chirp in `order`, then
`phy::ofdmModulate`'s frame, its first LTS symbol's CP where the chirp ends.
- **Power:** the LTS and the data at the same per-carrier power, phy's ratio (phy.md, Frame).
  Peak control clips the data only; one gain for the key-down puts the larger of the LTS's peak and
  the controlled data's peak at the PEP. The LTS's samples are exactly the unclipped modulated
  pair, so peak control's lead and tail (1024 samples each side) must not reach into it.
- **Passband:** the OFDM carriers span 140.6-2859.4 Hz wideband; the robust 300-2700 Hz filter
  would cut the outer carriers, so the frame takes a passband of its own that keeps the LTS and the
  first data CP intact.
- **Pinned:** the rendered samples at both joins, the pair's equality, the composite peak, the
  length with its tail (`ofdmFrameSamples(shape)`, as `robustFrameSamples` is a robust frame's),
  the per-carrier gain, and the EVM across rungs and payloads; repeated through the PA model and a
  receive filter.
- A `TxShape` of its own in the TX job. The member stride (M5's next LTS) stays separate from the
  key-down's length. The burst and the descriptor follow with M5.

## Invariants

- **Every frame leaves at the same peak: the analytic envelope's.** The radio's RF envelope is
  the audio's analytic envelope, held at PEP by its ALC, so that is the peak `tx` controls; the
  real samples' peak sits below it.
- **Every payload is peak-controlled** (`tx/peak_control.hpp`): clip the analytic envelope at a
  multiple of its RMS, take the result back to the modem's passband (300-2700 Hz, the chirp's),
  four times, then scale the envelope's largest value to the peak.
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
