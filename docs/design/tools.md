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
  `--channel` of several) with `rx::RobustReceiver`, and prints every frame found with its channel
  SNR, carrier SNR, CFO and chirp strength, then per shape what decoded of what was sent. With
  the channel's truth (`--snr-db`, `--dial-hz`) it prints each reading's error.
- **`frame_probe sim --snr-db S`** sends the plan through the channel server (`sim::Air`: a keyed
  radio, its ALC and PA, the path with `--fading`, `--dial-hz` and `--clock-ppm`, the receiving
  radio and card) and reads the recording: the prediction a real path is compared with. `--out`
  keeps the recording as a WAV.
- `--require-all 1` makes `read` and `sim` exit 3 when a planned frame did not decode (CTest
  `frame_probe_sim`, `frame_probe_read`: 10 dB, through a WAV file).

### On the IONOS rig

Pi5 (player) -> IONOS channel simulator -> the recording laptop.

1. `frame_probe make --out probe.wav --repeats 5`, and copy it to the Pi5.
2. Set the IONOS: AWGN, a dial SNR. Start recording on the laptop at 48 kHz, then play the file
   on the Pi5 (`aplay probe.wav` on its IONOS output), and stop the recording after it ends.
3. Read the IONOS's input level (`INPUT_MVPP_MAXHOLD`) while the file plays.
4. `frame_probe read --in capture.wav --ionos-dial-db D --ionos-input-mvpp V`.

The IONOS's dial is the S:N of a 1000 mV p-p sine over its fixed noise floor, so the channel SNR
on our scale (PEP over the noise in 3 kHz) is `D + 20 log10(V / 1000) - 1.29` dB whatever the
waveform; `read` prints its readings against that. Then `frame_probe sim --snr-db` at the same
SNR gives the simulator's prediction: the decoded counts, the SNR and the CFO should agree, and
where they do not, the simulator (or the reading) is what is wrong.
