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

The OFDM frame, the burst, the in-band filter and the TX job follow with their milestones.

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
