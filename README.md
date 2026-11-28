# ProjectUltra

**An adaptive HF data modem for amateur radio.**

[![Build Matrix](https://github.com/secup/ProjectUltra/actions/workflows/build-matrix.yml/badge.svg?branch=main)](https://github.com/secup/ProjectUltra/actions/workflows/build-matrix.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Status: Pre-alpha](https://img.shields.io/badge/Status-Pre--alpha-orange.svg)]()
[![Platform](https://img.shields.io/badge/Platform-Linux%20%7C%20macOS%20%7C%20Windows-lightgrey.svg)]()

> ### 📻 Looking for alpha testers
>
> We are actively looking for licensed amateur operators to test ProjectUltra over the air.
> Any HF station with an SSB radio and a computer sound interface can help, and a pair of
> stations that can schedule tests together is especially valuable. The GUI's **Report...**
> button saves a diagnostics bundle (received audio and event log) to send back after a session.
>
> Get in touch on Discord: **@MathVac**.

ProjectUltra moves files and messages byte-exact between two HF stations over SSB. It picks its
waveform, modulation and code rate from the channel it measures, and keeps adapting as
conditions change. Use it headless as a TCP TNC that speaks the command/data interface of
existing HF data clients, or as a desktop application with a waterfall and a constellation
view.

![ProjectUltra desktop app receiving a file over a simulated fading channel](site/img/gui-receiving.jpg)

> **Pre-alpha.** Under active development. The over-the-air protocol can change between
> versions, so both stations must run the same build. Performance is measured on software and
> hardware HF channel simulators; it is not yet characterized over the air at scale.

Website: **[secup.github.io/ProjectUltra](https://secup.github.io/ProjectUltra/)**

*Updated 2026-11-28. Latest release: [`v0.6.4.2-pre-alpha`](https://github.com/secup/ProjectUltra/releases/tag/v0.6.4.2-pre-alpha).*

---

## Highlights

- **Adaptive wideband OFDM.** 59 carriers in 2.8 kHz, coherent QPSK through 64QAM. The receiver
  learns the link quality from frame outcomes and from each frame's measured signal quality,
  and moves to a faster rung as soon as the frames say it would decode.
- **Strong coding.** Each OFDM data frame is one long turbo codeword; control frames use LDPC.
- **Peak control.** Every data burst is clipped and filtered to the crest factor its mode can
  afford, so a peak-limited transmitter puts 4-6 dB more average power on the air at the same PEP;
  the handshake frames get a gentler clip (+2.6 dB) that keeps the connect-time SNR reading true.
- **Efficient ARQ.** Selective repeat over multi-frame bursts, soft combining of repeated frames,
  and short tone-burst acknowledgements.
- **Low overhead.** A sync chirp opens the connection; after that each burst is found from its
  own structure. The receiver tracks the dial offset and the soundcard clock offset between the
  two stations.
- **Low-SNR and crowded-band modes.** MC-DPSK, with constant-envelope 16-FSK rungs at the bottom,
  carries the link down to about -12 dB SNR and through heavy multipath; a 500 Hz narrowband OFDM mode fits crowded bands.
- **Interference resilience.** Per-carrier erasure turns deep notches and in-band QRM into
  recoverable erasures instead of lost frames.
- **TNC and GUI.** `ultra_tnc` serves the TCP command (8300) and data (8301) ports used by HF
  data clients; `ultra_gui` adds a waterfall, constellation, message log and ARQ health view.
- **Cross-platform.** Linux, macOS and Windows, including the Raspberry Pi 5.

---

## Performance

All figures are goodput: file bytes delivered and CRC-verified per second of transfer, with
retransmissions and turnarounds included. Connection setup (about 14 s since v0.6.2, 24 s before) is
not included.

### v0.6.4.2, short messages, turn changes and the TNC

Not over the air compatible with v0.6.4.1 (TNC objects and file transfers carry new identity
fields): both stations need v0.6.4.2. The largest fix: an OFDM frame sent on its own (a one-frame
message, and every OFDM control frame) skipped peak control and went out about 6 dB below the data
bursts on a peak-limited transmitter, so short messages and turn changes were lost at SNRs where
file transfers worked. Also: turn requests that pick the faster waveform and rung from the
session's own record, MC-DPSK control and data frames decoded at the end of their own span, a
waveform crossing that resumes an in-flight message instead of restarting it, four session-CFO
fixes, and a dozen TNC fixes. Same simulator and scale as below, 1 seed per cell, seconds.

GUI file transfer:

| Channel, peak SNR | File | v0.6.4.1 | v0.6.4.2 |
|---|---:|---:|---:|
| AWGN 20 dB | 21 KB | 74 s | 75 s |
| ITU Good 20 dB | 21 KB | 99 s | 99 s |
| ITU Good 8 dB | 8 KB | 186 s | 124 s |
| ITU Good 5 dB | 4 KB | 317 s | 306 s |
| AWGN 3 dB | 4 KB | 437 s | 350 s |
| ITU Good -2 dB | 1 KB | 291 s | 221 s |
| AWGN -5 dB | 1 KB | 247 s | 246 s |

TNC, two `ultra_tnc` stations trading eight short messages (8-300 bytes) the way a messaging
client does (`tools/tnc_scenario.py --scenario pingpong`):

| Channel, peak SNR | v0.6.4.1 | v0.6.4.2 |
|---|---:|---:|
| AWGN 0 dB | stalled at message 7 | 417 s |
| AWGN 6 dB | stalled at message 3 | 168 s |
| ITU Good 3 dB | stalled at message 3 | 409 s |
| ITU Good 8 dB | 224 s | 197 s |
| ITU Moderate 15 dB | 207 s | 187 s |

### v0.6.4.1, fading fixes

A bug-fix release on top of v0.6.4, over the air compatible with it. Two fading bugs: after a step
down from OFDM the sender kept OFDM's short resend timer and talked over the receiver's ACKs (one
ITU Good -2 dB run failed after 20 minutes), and 16-FSK bursts read the channel about 6 dB high, so
the link tried OFDM where it cannot work. Same simulator and scale as below; ITU Good, 1 KB, 1-4
seeds per cell, seconds:

| Peak SNR | v0.6.4 | v0.6.4.1 |
|---:|---:|---:|
| -5 dB | 414-578 s | 267-359 s |
| -2 dB | 308-362 s, one failure | 233-303 s |
| 0 dB | 324-354 s | 231-300 s |
| 2 dB | 316 s | 150 s |

AWGN 3-4 dB and ITU Good 5-8 dB are unchanged.

### v0.6.4, low SNR, software channel simulator, real transmitter levels

v0.6.4 works the bottom of the range. Connections now hold to -12 dB (one seed at -12; -10 dB on
every seed tried), using 16-FSK handshake frames and a 16-FSK rung. A new middle rung, 16-FSK-F, carries DBPSK's rate with 16-FSK's constant
envelope, so it decodes about 4 dB below DBPSK on a peak-limited transmitter. At 3-6 dB the link
now moves up to OFDM.

The table gives seconds for the whole session, connection included. The peak SNR scale is the same
as for v0.6.3; the dial offset is 7.3 Hz; each cell is 1-2 seeds. "Before" is main on 2026-11-23,
just before the 16-FSK-F rung: it already had the -10 dB work, and its DBPSK middle rung is what
16-FSK-F replaces. v0.6.3 itself did not connect below about -3 dB on this scale.

| Channel | Peak SNR | Before | v0.6.4 | File |
|---|---:|---:|---:|---|
| AWGN | -10 dB | 500 s | 244-246 s | 1 KB |
| AWGN | -8 dB | 587-632 s | 246-247 s | 1 KB |
| AWGN | -6 dB | 306-364 s | 246-247 s | 1 KB |
| AWGN | -6 dB | 873 s | 422 s | 2 KB |
| AWGN | -2 dB | 353-354 s | 351-356 s | 2 KB |
| AWGN | 2 dB | 404 s | 196 s | 2 KB |
| ITU Good | -8 dB | 762 s | 563 s | 1 KB |
| ITU Good | -5 dB | 558-566 s | 352-407 s | 1 KB |
| ITU Good | -2 dB | 619-637 s | 295-402 s | 1 KB |
| ITU Good | 0 dB | 323-409 s | 294-357 s | 1 KB |

From 3 dB up the two builds are even. The step up to OFDM at 3-6 dB (AWGN 4 dB: 104-131 s for 2 KB,
against 211 s on MC-DPSK) landed on 2026-11-22.

### v0.6.3, software channel simulator, real transmitter levels

From v0.6.3 the simulator scales every burst to the same **peak** level, as a real transmitter
(PEP, ALC) does; SNR below is peak envelope power over the noise in 3 kHz. Two changes move the
data rate: peak control (each data burst clipped to the crest factor its mode can afford: 4-6 dB
more average power for the same peak) and two 64QAM rungs on strong channels. 7.3 Hz dial offset,
mean of 3 seeds; "Before" is the same code with peak control off and without the 64QAM rungs
(64QAM never engaged on the fading channels tested, so those rows are peak control alone):

| Channel | Peak SNR | Before | v0.6.3 | File |
|---|---:|---:|---:|---|
| AWGN | 30 dB | 5.7 kbps | 6.9 kbps | 201 KB |
| AWGN | 25 dB | 5.6 kbps | 6.8 kbps | 201 KB |
| AWGN | 20 dB | 4.1 kbps | 5.1 kbps | 201 KB |
| AWGN | 15 dB | 2.9 kbps | 3.3 kbps | 201 KB |
| AWGN | 10 dB | 0.12 kbps (MC-DPSK) | 1.8 kbps | 201 KB |
| AWGN | 0 dB | no connection | 0.10 kbps (MC-DPSK) | 19 KB |
| ITU Good | 28 dB | — | 3.7 kbps | 41 KB |
| ITU Good | 20 dB | 1.6 kbps | 2.1 kbps | 41 KB |
| ITU Good | 12 dB | 0.4 kbps | 1.2 kbps | 21 KB |
| ITU Moderate | 25 dB | 2.1 kbps | 2.2-2.4 kbps | 41 KB |
| ITU Moderate | 18 dB | 1.2 kbps | 1.7 kbps | 21 KB |

At 5 dB both stay on MC-DPSK (about 0.11 kbps, its top rate). At 0 dB the handshake used to fail
every time; the handshake frames are now clipped too (gently, so the connect-time SNR reading stays
true), and the link connects on the first attempt. The earlier tables below are on the old scale (every burst
at the same average level) and are not comparable with this one.

### v0.6.2, software channel simulator

Two changes in v0.6.2 move the data rate: burst groups are no longer received with a timing
error that cost some of them 6 dB, and two faster rungs, 16QAM R3/4 and 32QAM R2/3, are in use on
strong channels. Same simulator and offset as below, mean of 5 seeds, before and after those two
changes:

| Channel | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---:|---:|---:|---:|
| AWGN | 3.6 → 3.9 kbps | 4.3 → 5.1 kbps | 4.3 → 5.1 kbps | — |
| ITU Good | — | 2.7 → 3.2 kbps | 3.7 → 4.3 kbps | 3.8 → 4.3 kbps |
| ITU Moderate | — | 2.2 → 2.4 kbps | — | — |

21 KB files at 15 dB and at 20 dB on the fading channels, 50 KB otherwise. Moderate is within
run-to-run spread.

### v0.6.0, software channel simulator

Two complete stations over OTASim (ITU-R F.1487 Watterson fading, 7.3 Hz dial offset between the
radios), full protocol in real time. 21 KB file, mean of 5 seeds:

| Channel | 12 dB | 15 dB | 20 dB | 25 dB |
|---|---:|---:|---:|---:|
| AWGN | 2.9 kbps | — | 3.6 kbps | — |
| ITU Good (0.1 Hz / 0.5 ms) | 1.7 kbps | 2.6 kbps | 2.9 kbps | 3.1 kbps |
| ITU Moderate (0.5 Hz / 1 ms) | — | 1.7 kbps | 2.1 kbps | 2.5 kbps |

A 50 KB file on ITU Good at 20 dB averages 3.3 kbps (2.9–3.8 across seeds). On AWGN at 6–7 dB
the link runs OFDM at 1.0–1.2 kbps. Measured on v0.6.0; v0.6.1 leaves these figures unchanged.

With a real station's transmit levels (every burst scaled to the same peak power, as a real
transmitter does), v0.6.1 sends OFDM data about 2.4 dB louder than v0.6.0 at the same peak. On
AWGN in the simulator, the link now runs OFDM at 770–970 bps from 15 dB on the simulator's scale.

### Previous release, hardware channel simulator

`v0.5.2.1-pre-alpha` between a Raspberry Pi 5 and a Mac through a hardware HF channel simulator,
real soundcards and real half-duplex turnaround (August 2026). 50 KB on ITU Good at 20 dB:
16 of 16 transfers byte-exact, mean 1.98 kbps with the rung held at 8PSK R2/3, 1.50–2.32 kbps
under automatic rate control. v0.6.0 to v0.6.3 have not yet been measured on hardware.

Fading channels vary a lot from run to run: identical builds on the same path have differed by
0.7 kbps. Compare distributions, not best runs. No claim is made about performance relative to
other HF data modems; that needs paired on-air testing.

### Raw PHY rates (wideband OFDM)

`data_carriers × bits_per_symbol × 41.667 symbols/s × code_rate`, before any protocol overhead:

| Rung | Data carriers | Raw rate | Status |
|---|---:|---:|---|
| QPSK R1/4 | 47 | 979 bps | entry rung |
| QPSK R1/2 | 51 | 2125 bps | enabled |
| QPSK R2/3 | 51 | 2833 bps | enabled |
| QPSK R3/4 | 51 | 3188 bps | enabled |
| 8PSK R2/3 | 51 | 4250 bps | enabled |
| 16QAM R2/3 | 51 | 5667 bps | enabled (strong channels) |
| 16QAM R3/4 | 51 | 6375 bps | enabled since v0.6.2 (strong channels) |
| 32QAM R2/3 | 51 | 7083 bps | enabled since v0.6.2 (strong channels) |
| 8PSK R3/4, 16QAM R1/2 | 51 | 4250–4781 bps | disabled |

8PSK R3/4 now decodes on fading, but 16QAM R2/3 delivers more at every SNR measured.

MC-DPSK runs 47–375 bps; narrowband OFDM 171–771 bps (QPSK R1/4 to 8PSK R2/3, raw).

---

## Getting started

### Release bundles

Download `projectultra-<platform>.zip` from the
[GitHub releases](https://github.com/secup/ProjectUltra/releases): `ultra_tnc`, `ultra_gui`,
`ultra`, an example TNC configuration and the operator docs. Simulator and bench tools ship
separately as `dev-tools-<platform>.zip`.

On macOS, downloaded binaries are quarantined. Clear the flag once per binary
(`xattr -d com.apple.quarantine ./ultra_gui`) or open it from Finder with right-click → Open.

### Build from source

Requires CMake 3.16+, a C++20 compiler (GCC 10+, Clang 12+, MSVC 2019+), SDL2, and gRPC with
Protobuf.

```bash
# Ubuntu / Debian
sudo apt install libsdl2-dev cmake build-essential pkg-config \
  libgrpc++-dev libprotobuf-dev protobuf-compiler protobuf-compiler-grpc \
  libabsl-dev libc-ares-dev libssl-dev libre2-dev zlib1g-dev

# macOS
brew install sdl2 cmake pkg-config grpc protobuf abseil c-ares

git clone https://github.com/secup/ProjectUltra.git
cd ProjectUltra
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
```

On Windows, install the dependencies with vcpkg (`vcpkg install sdl2 grpc`) and pass its
toolchain: `cmake -S . -B build -A x64 -DCMAKE_TOOLCHAIN_FILE="$env:VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"`,
then `cmake --build build --config Release`.

### Run

```bash
# Headless TNC for an HF data client
./build/ultra_tnc --audio-output "USB Audio Device" --audio-input "USB Audio Device" --callsign N0CALL

# Desktop application
./build/ultra_gui
./build/ultra_gui -sim      # simulator mode: no radio needed
```

The operator guide is [`docs/RUNNING.md`](docs/RUNNING.md).

---

## TNC interface

`ultra_tnc` exposes the modem on TCP port 8300 (commands) and 8301 (data). Clients that drive an
HF data modem over this interface connect to it unchanged.

```bash
printf 'VERSION\r' | nc 127.0.0.1 8300
```

Supported: `VERSION`, `MYCALL`, `LISTEN`, `CONNECT`, `DISCONNECT`, `ABORT`, `BW500` / `BW2300` /
`BW2750`, `BUFFER`, `SN`, `BITRATE`, `COMPRESSION`, `CHAT`, `CWID`, and the common client
compatibility no-ops. ProjectUltra adds `STATS`, a one-line ARQ and PHY snapshot for diagnosing a
stalled session. Full reference: [`docs/TNC_INTERFACE.md`](docs/TNC_INTERFACE.md).

Validated end to end with a real HF mail client between two machines over audio: complete
message-exchange sessions, text and binary attachments, both directions. Known limitation: a new
session started within about 30 s of the previous one does not always connect on the first try.

---

## Radio setup

- SSB transceiver with a 2.8 kHz or wider filter (500 Hz for the narrowband mode).
- Audio interface (USB soundcard, SignaLink, RigBlaster or a direct cable) and PTT by VOX, CAT or
  hardware line.
- TX audio clean, without ALC compression; RX audio with peaks below 0.9 of full scale.

Suggested frequencies (USB, 2.8 kHz):

| Band | Frequency | Notes |
|---|---:|---|
| 80 m | 3.590 MHz | above narrow digital, below voice |
| 40 m | 7.102 MHz | common for wideband digital |
| 30 m | 10.145 MHz | watch WSPR at 10.140 |
| 20 m | 14.108 MHz | above the FT8 segment |
| 15 m | 21.110 MHz | above the narrow digital segment |
| 10 m | 28.120 MHz | plenty of room |

Avoid 14.070–14.095 MHz (FT8/PSK31), any .074 MHz, and 14.100 MHz (NCDXF beacons). Listen
before transmitting, use the minimum power needed, and be ready to move.

---

## How it works

1. **PING / PONG.** A short presence probe before committing to a connection.
2. **CONNECT.** Callsign exchange over MC-DPSK, with each side's measured SNR and fading.
3. **MODE CHANGE.** Both stations switch to the waveform and rate the channel supports: wideband
   OFDM from 2.5 dB on a clean channel (5 dB on Good fading, 14 dB on Moderate), MC-DPSK below
   that or on heavy multipath, narrowband OFDM on a 500 Hz channel. During the transfer the link
   keeps moving between MC-DPSK and OFDM as the channel changes.
4. **DATA.** Bursts of frames with selective-repeat ARQ. The receiver commands the rate for the
   next burst from what it measured on this one.
5. **DISCONNECT.** Graceful teardown with callsign identification.

| Parameter | MC-DPSK | Wideband OFDM | Narrowband OFDM |
|---|---:|---:|---:|
| Bandwidth | ~2.4 kHz | 2.8 kHz | 500 Hz |
| Carriers | 8 | 59 | 21 |
| FFT size | — | 1024 | 2048 |
| Cyclic prefix | — | 128 samples (2.67 ms) | 192 samples (4.0 ms) |
| Modulation | 16-FSK / 16-FSK-F / DQPSK | QPSK, 8PSK, 16QAM, 32QAM, 64QAM | QPSK, 8PSK |
| Sample rate | 48 kHz | 48 kHz | 48 kHz |

---

## Documentation

| | |
|---|---|
| [`docs/RUNNING.md`](docs/RUNNING.md) | operator guide |
| [`docs/TNC_INTERFACE.md`](docs/TNC_INTERFACE.md) | TNC command reference |
| [`docs/PROTOCOL_V2.md`](docs/PROTOCOL_V2.md) | protocol and frame formats |
| [`docs/TESTING.md`](docs/TESTING.md) | test gates, simulators and measurement rules |
| [`docs/PERFORMANCE_HISTORY.md`](docs/PERFORMANCE_HISTORY.md) | measurement archive |
| [`docs/CHANGELOG.md`](docs/CHANGELOG.md), [`docs/KNOWN_BUGS.md`](docs/KNOWN_BUGS.md) | change log and open issues |

---

## Roadmap

- Two-way over-the-air testing with alpha testers, especially at low SNR and on real fading.
- Shorten connection setup further (about 14 s; the CONNECT/CONNECT_ACK exchange is most of it).
- Leaner frame headers, which matter most at the lowest rung.

---

## Contributing

Contributions are welcome. Good starting points: on-air test reports (include the `STATS`
output), reports from HF data clients about what worked and what did not, bug fixes, DSP
optimizations (profile first), and documentation. Please open an issue before a large pull
request.

**Real HF recordings help.** Simulation cannot capture everything the ionosphere does, and even
a failed transfer is useful. Record your own signal from a WebSDR or KiwiSDR tuned to your TX
frequency, and attach it to a GitHub issue with the label "Recording", your callsign, location,
band, frequency, UTC time, the receiver you used and the path distance.

---

## License

MIT. See [LICENSE](LICENSE).

## Acknowledgments

- Community on-air testers, especially **KC3VPB**, for real-station logs that helped diagnose
  sync and buffer edge cases.
- [Dear ImGui](https://github.com/ocornut/imgui) (GUI), [SDL2](https://libsdl.org/) (audio and
  windowing), [PocketFFT](https://github.com/mreineck/pocketfft) (FFT),
  [miniz](https://github.com/richgel999/miniz) (compression).
