# tx

## Purpose

One path from a frame's coded air bits to the samples the radio keys: synchronisation preamble,
modulation, peak and level. `tx` chooses nothing about what to send. `link` and `session` decide
that, and `tx` makes it audio.

## Interface

- **`tx/robust_frame.hpp`:**
  - `robustFrame(modulation, air, air_bits, peak)`: the dual chirp, then the air bits on 16-FSK or
    DPSK.
  - A frame's size in whole symbols is phy's (`phy::robustAirBits`, `phy::robustSymbols`), shared
    with rx.

The OFDM frame, the burst, the in-band filter and the TX job follow with their milestones.

## Invariants

- **Every frame leaves at the same peak.** That is the transmitter's PEP, on a peak-limited radio
  whatever the modulation.
  - The chirp and 16-FSK have a constant envelope at the peak.
  - A DPSK frame (eight carriers summed) is scaled so its largest sample reaches the peak, so its
    average power sits its crest factor below. Peak control, which buys that power back without
    breaking the spectrum, replaces the plain scaling in a later slice.
- **Frames are sized in whole symbols:** N = symbols x air bits per symbol, the fewest symbols that
  hold the frame. Nothing is padded; the turbo code is rate-matched to N, which `fec` accepts at any
  multiple of 8. DQPSK's 16 bits per symbol is why: 648 bits would be 40.5 symbols.
- **Air bits arrive packed MSB-first,** as `fec::Codec::encode` writes them. `tx` unpacks them for
  the modulators.
- **`tx` runs off the audio callback.** It builds a job's samples on the control thread, so it may
  allocate.

## Physics relied on

- **The chirp is the frame's timing and CFO reference** (`docs/design/sync.md`).
- **16-FSK's constant envelope** carries the full PEP. The DPSK sum's crest factor is the price of
  its 2-4x bits per symbol.

## Tests

`tests/tx/`:

- whole-symbol sizes for each modulation;
- frame length = chirp + symbols (+ DPSK's reference);
- every modulation's largest sample equals the peak;
- a coded short control frame through `fec::Codec`, the frame, the analytic filter and `phy`'s
  demodulators decodes on 16-FSK, DBPSK and DQPSK.
