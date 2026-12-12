# tools

## Purpose

Measurement harnesses on the modem's own modules: they transmit with `tx`, receive with `rx` and
simulate with `sim`, and never hold a private copy of any of them (SPEC, tools). Each is one
executable under `tools/`, built with the modules.

## frame_probe

Known robust frames over an analog path, real or simulated, without any protocol: both ends draw
the same plan, so the reader knows every frame that was sent.

- **The plan** (`tools/frame_probe/plan.hpp`): `--repeats` rounds of every robust frame a session
  sends: the 16-FSK connect (320/1296), the 16-FSK control frame (160/648), the DBPSK connect
  and fast connect (320/1296, 320/648), the DBPSK and the DQPSK control frames (160/648,
  160/656). Each information block is drawn from its place in the plan; 2 s of silence lead and
  trail, 1 s between frames. Five rounds take about 2.5 minutes.
- **`frame_probe make --out probe.wav`** writes it: 48 kHz, 16-bit, mono, every frame at `--peak`
  (0.5 of full scale) through `tx::robustFrame`.
- **`frame_probe read --in capture.wav`** decodes a recording of it (48 kHz WAV, PCM or float,
  `--channel` of several; or a raw `.f32`, 48 kHz mono float32, as the Windows capture probe
  writes) with `rx::RobustReceiver`, and prints every frame found with its channel
  SNR, carrier SNR, CFO and chirp strength, then per shape what decoded of what was sent. With
  the channel's truth (`--snr-db`, `--dial-hz`) it prints each reading's error.
- **`frame_probe sim --snr-db S`** sends the plan through the channel server (`sim::Air`: a keyed
  radio, its ALC and PA, the path with `--fading`, `--dial-hz` and `--clock-ppm`, the receiving
  radio and card) and reads the recording: the prediction a real path is compared with. `--out`
  keeps the recording (a WAV, or a raw `.f32` by its extension).
- `--drive-db D` (sim) sets the sending radio's audio gain against the level where the probe's
  peak just reaches PEP, as an operator sets it: the truth stays the radio's PEP over the noise
  (the dial), so the readings show what a mis-set level delivers. Measured (AWGN, 5 repeats,
  seed 5):
  - underdriven by 6 dB, every frame arrives 5.4-5.6 dB weaker (the PA compresses 0.5 dB at PEP)
    and reads so: a reading that low on a real path points at the level, not the channel;
  - overdriven by 6 or 12 dB, the ALC holds the chirp and 16-FSK at PEP (readings within 0.2 dB of
    the dial) and the PA's compression raises DPSK's average power: at -5 dB DBPSK fast connect
    and DQPSK control decode 1/5 at drive 0, 4/5 at +6, 5/5 at +12. The simulator scores the
    channel's band only; on a radio that compression also splatters outside it.
- `--copies C` sends every frame C times in a row, unchanged, as a retried frame is (both ends
  must agree, like `--repeats`). The report counts each planned frame once, by any reception, and
  how many first decoded by joining receptions (docs/design/rx.md).
- `--require-all 1` makes `read` and `sim` exit 3 when a planned frame did not decode (CTests
  `frame_probe_sim`, `frame_probe_read` and their `_f32` pair: 10 dB, through a WAV file and a
  raw `.f32`).

### On the IONOS rig

Pi5 (player) -> IONOS channel simulator -> the recording laptop.

1. `frame_probe make --out probe.wav --repeats 5`, and copy it to the Pi5.
2. Set the IONOS: AWGN, a dial SNR, offset 0. Start recording on the laptop at 48 kHz (any
   recorder that writes a WAV, or the Windows capture probe's raw `.f32`), then play the file on
   the Pi5 (`aplay -D <device> probe.wav`), and stop the recording after it ends.
3. Read the IONOS's input level while the first frame plays. Every frame leaves at the same peak.
   The first one, the 16-FSK connect, has a constant envelope from 2.0 to 10.1 s into the file, so
   it reads like a sine at the peak:
   - with firmware 2.06, `INPUT_MVPP_MAXHOLD` (`STATUS`);
   - on older firmware, the front panel's `Lvl`, read by eye (write down that it was).
4. `frame_probe read --in capture.wav --ionos-dial-db D --ionos-input-mvpp V`.

The IONOS's dial is the S:N of a 1000 mV p-p sine over its fixed noise floor, so the channel SNR
on our scale (PEP over the noise in 3 kHz) is `D + 20 log10(V / 1000) - 1.29` dB whatever the
waveform; `read` prints its readings against that. Then `frame_probe sim --snr-db` at the same
SNR gives the simulator's prediction: the decoded counts, the SNR and the CFO should agree, and
where they do not, the simulator (or the reading) is what is wrong.

## ack_probe

The tone ACK measured through the modem's own receiver (`tools/ack_probe`): phy's tones, sim's
transmitter (peak-limited), path and receiver, and `rx::AckReceiver` under a window link would
give. Trial t runs on seed + t, whatever `--jobs` (threads), so a cell is reproducible from its
command line.

```
ack_probe fer --snr-db -13[,-12,...] [--fading awgn|good|moderate|poor] [--dial-hz 37]
              [--cfo-error-hz 0] [--window-s 1.5] [--trials 400] [--seed 1] [--jobs 1]
              [--require-all 0|1]
ack_probe noise [--trials 20000] [same channel options] [--seed 1] [--jobs 1]
```

- **`fer`**: per SNR, ACKs at uniform starts over the window (after half a second of the channel's
  noise), decoded under the genie acceptance (the sent block): one markdown row with the FER and
  its 95 % Wilson interval, and the decoded ACKs' worst start error. The window is told the dial
  plus `--cfo-error-hz` (link's tracking error). `--require-all 1` exits 3 when any trial failed.
- **`noise`**: the channel's noise alone over the window. The acceptance refuses every block, so
  the decoder offers each iteration's decisions, as it would against a check that never matches;
  each is checked against a b-bit CRC-24 check (0x864CFB, initial register 0xB704CE, over the
  first 4 bytes against the last 3: wire's ACK seal with key 0), b = 6, 8, 10, 24. The rate a
  window passes, times 2^b, is the decoder's effective number of independent candidates, and
  bounds the false ACK per turn of the full 24 bits. Also the candidates per window (mean,
  distinct, most) and the window's best sync statistic on noise (median, p99, p99.9, max).
- A malformed command line exits 2.
- **In CI**: four ACKs at 0 dB on Good all decode over two jobs; the noise mode over four windows;
  a misspelled option and noise given an SNR, refused.
