# Rig SNR procedure — 2026-12-12 (remote session)

**What this session settles, with measurements instead of subtraction:**

1. Is the whole chain Pi5 → IONOS → Windows laptop a **fixed noise floor**? (No receive-side AGC,
   noise suppression or "enhancement" making the noise follow the signal.)
2. Does the IONOS dial, together with the measured input level, **predict the channel SNR**?
3. Per decoded frame: the **truth** of the channel SNR from the recordings against the modem's own
   `channel_db` (INV-SNR-SCALE-001, `include/ultra/snr_scale.hpp`), at WGN 0 / 10 / 20 / 30.
4. Per dial: the fading index the answering station reads on a flat chain.

Tools: `tools/ionos_ctl.py` (simulator control), the Windows capture-chain probe
`tools/wasapi_capture_probe` (branch `win/wasapi-capture-probe`, 0132743f), `tools/measure_analog_path.py`
(`analyze --track` / `--tone`, `generate --steps`), `tools/rig_snr_truth.py` (per-frame truth). The
validation of the last two is at the end of this document.

---

## 0. Background: the IONOS is a fixed-noise channel

From the firmware source (ARSFI HFSimulator, `HFSim_BFD_2_06.ino`, MIT license; the public repository at
7af739e):

- `AdjustS_N` (lines ~440-470) sets the noise gain 1/(1+R) and the signal gain R/(1+R) with
  R = 10^((dial + 4.28 + 10 log10(BW/(BW+300)))/20): **from the dial only**. The measured input level
  (`fltppLPInputMeasAvg`) is only printed. (The header comment that says the scaling follows the input
  peak is stale.)
- The noise source is fixed: `whiteOut.amplitude(.6452)` (line ~1846), "~235 mV rms in 3 kHz".
- The dial is calibrated for a **1000 mV p-p sine** at the `filLPIn_0_FIR` output after the CH-IN gain
  (the calibration comment near line ~2400: a 1000 mV sine gives 150 mV rms at `mixIQ1234`;
  150/235 = -3.90 dB; +4.28 -0.41 => S:N = dial - 0.03 dB).

So the true S:N is `dial + 20 log10(Vrms_in / 353.6 mV)`, and on the modem's channel scale
(peak over noise in band, minus 1.2869 dB):

    channel SNR = dial + 20 log10(Vpp_peak / 1000 mV) - 1.29 dB

for **every** waveform, where `Vpp_peak` is the peak-to-peak of a sine at the burst's digital peak.
The input level sets the SNR one for one. `docs/ANALOG_CHAIN_VERIFIED_2026_07_26.md` §2 ("S:N is
synthesised from the dial ... absolute level and PAPR do NOT set SNR") is wrong on this point for 2.06
(corrected there).

Consequences:
- The July finding that the gap noise read 4-5 dB hotter than the burst noise (BUG-PHYSICAL-SNR-RIG-REF)
  **cannot come from the IONOS**: its noise does not depend on its input. It came from the capture
  side (that day a Mac with a USB sound card) or from the measurement. Today's chain has a different
  receiver (the Windows laptop), so step 3 is the first measurement of it.
- Through a clean chain the noise is **flat**: the same in silence, under a loud burst and under a quiet
  one, with no settling after a level step.
- At dial 30 the analog SNDR ceiling (~31 dB, measured 2026-07-26) compresses the reading.
- The IONOS noise band is its 3 kHz low-pass (with the 3300 Hz term in R); the modem's is the 50-2950 Hz
  reference FIR (noise bandwidth 2606 Hz). The difference is a ~0.1-0.4 dB detail that the truth tool
  measures (it reads the noise through the modem's filter).

## Topology and access

| role | machine | audio | notes |
|---|---|---|---|
| sender | Pi5 (`<pi5>`) | Fe-Pi codec HAT | plays the probes; sends the file |
| receiver | Windows laptop (`<laptop>`) | USB sound card | captures; IONOS USB serial is here (`COMn`) |
| jump host | `builder` (Tailscale) | - | same LAN as both; the analysis can run here |

The laptop and the Pi are not on Tailscale: `ssh -J builder <user>@<laptop>`, `ssh -J builder <user>@<pi5>`,
and the same `-J builder` for `scp`. Windows needs OpenSSH Server enabled. A program started from SSH on
Windows runs in session 0 and may not open the sound card: run `ultra_gui` and `wasapi_capture_probe`
from a remote-desktop session (any remote-desktop tool) or as a scheduled task in the logged-in user's
session (`schtasks /create ... /it` once, then `schtasks /run /tn <name>`). The Windows audio checklist is
GUI clicking: remote desktop or an on-site helper.

The laptop needs Python 3 + pyserial (`ionos_ctl.py`). The analysis needs Python 3 + numpy only; run it
with `python3 -I` on `builder` or a Mac after pulling the files. `-I` ignores the user site-packages: if
numpy lives there, use a venv (`python3 -m venv ~/rt && ~/rt/bin/pip install numpy`, then
`~/rt/bin/python3 -I tools/...`).

The laptop's `ultra_gui` must be built from a commit that writes `rx_sample` in `frame.rx` and the
per-member `burst.frame` records (this branch, `rig-snr-tools`, or a main that contains it): with an
older build the truth tool falls back to the journal's 1-second timestamps ("approx" placement) and sees
no OFDM data frame at all (OFDM burst members were never journaled per frame). The sender must run
`ultra_gui` (the TNC has no `-rec`); the truth tool needs the sender's TX recording. Close each GUI
normally and let it exit before starting the next: the recordings are written on a clean exit, and a
second kill during shutdown loses them.

## STEP 0 — Firmware (with the on-site helper present)

The rig IONOS still runs its old 2.03-era firmware (no serial control).

1. Identify the board: Teensy 4.0 or 4.1.
2. Copy the matching 2.06 build from `builder` (`~/ionos-fw/out/teensy40` or `~/ionos-fw/out/teensy41`) to
   the laptop and flash it with the Teensy Loader (`teensy_loader_cli`, soft reboot over USB serial).
   Do it while the helper is present: a failed soft reboot needs the Teensy's program button.
3. Verify: `python ionos_ctl.py --port COMn --expect-rev 2.06 --status`.

**FALLBACK if it is not flashed:** the helper sets the mode and the S:N on the front panel and reads back
`Lvl` and the S:N. Every later step still works, but the level is read by eye: `Lvl` is the fast-attack
display value, **not** the 3 s max-hold of `INPUT_MVPP_MAXHOLD`; read it during the probe's steady 0 dB
tone (a sine reads the same either way) and write down that it was read by eye.

## STEP 1 — Simulator state

    python ionos_ctl.py --port COMn --preset awgn --snr 30 --offset-hz 0 --bandwidth 3000 --status

`OFFSET 0` matters: the capture-chain analysis reads the sound cards' clock offset from the probe tone's
frequency, which a frequency offset would confuse (`--freq-translation` otherwise).

## STEP 2 — Windows audio checklist on the receiving laptop

Do `docs/WINDOWS_RIG_AUDIO_CHECKLIST.md` (branch `win/rig-audio-checklist`, dc344c62; not merged) on the
laptop, by remote desktop or with the helper. Why: SDL2 capture on Windows is WASAPI **shared** mode, not
raw; enhancements and vendor effects there make the noise level-dependent. Step 3 proves whether the
checklist worked (runs A/B).

## STEP 3 — Capture-chain probe + level calibration (PRIMARY)

Steps from `docs/WINDOWS_CAPTURE_RAW_MODE_DESIGN.md` section "Measurement" (branch
`win/wasapi-capture-probe`, 0132743f; not merged):

1. Laptop: `wasapi_capture_probe list`; note the IONOS capture endpoint's index `I`.
2. Once: `wasapi_capture_probe generate probe` -> `probe.wav` + `probe.f32` (sync chirp, then a 1500 Hz
   tone at 0 / -10 / -20 dB, peak 0.5 FS, silences, 8 short bursts; 29 s). Copy `probe.wav` to the Pi.
3. IONOS at WGN:30 (STEP 1). Pi PipeWire sink volume **1.00** (a low sink volume buries the TX; check it
   with `wpctl get-volume @DEFAULT_AUDIO_SINK@`).
4. Per run: on the laptop `wasapi_capture_probe capture --in I --mode sdl|raw --seconds 45 runX`; within
   ~10 s on the Pi `aplay -D <dev> probe.wav`. Runs A-D: enhancements ON/OFF x sdl/raw (the design doc's
   matrix). The probe prints LINEAR/PROCESSED and the noise under the tone against the silences.

**Level calibration in the same run.** The probe's 0 dB step (5-8 s into the probe) IS a sine at the
production digital peak (0.5 FS = the default `tx_drive`). During it, on the laptop:

    python ionos_ctl.py --port COMn --status        # repeat during the 0 dB step

Write down `INPUT_MVPP_MAXHOLD` (the 3 s sliding max of the 2 ms p-p) = `Vpp_peak`. Target ~1000 mV p-p
(`Lvl` green below 1200). The IONOS input gain `CH1 IN:<0|1|2|5|10|20|50|100|200>` (the input the Pi
feeds) moves in coarse 6-8 dB steps: trim the rest from the sender (the Pi's PipeWire sink volume for
the probe; for the sessions the GUI's `tx_drive`). **Do not chase exactly 1000 mV: record the value and
compute.** The prediction for every later session at dial D:

    predicted channel SNR = D + 20 log10(Vpp_peak / 1000) - 1.29 dB     (+ 20 log10(tx_drive / 0.5))

**Cross-checks of the same capture (on builder):**

    scp -J builder <user>@<laptop>:<dir>/runD.f32 .
    python3 -I tools/measure_analog_path.py analyze --track --rx runD.f32 --ref probe.f32
    python3 -I tools/measure_analog_path.py analyze --rx runD.f32 --tone 1500 --skip-s <t0+5.3> --use-s 2.5

- `--track` re-analyses the capture with the session tool's fit (FIR + one gain per 20 ms window, the
  clock offset from the tone's frequency): per segment the noise relative to the silences and the
  fitted signal gain, per level step the settling of the noise and of the gain (a time constant if it
  settles), and a VERDICT. A clean chain: FIXED NOISE FLOOR, every segment within 1 dB, nothing settles.
  It must agree with the probe's own LINEAR/PROCESSED.
- `--tone` on the 0 dB step (`t0` = where `--track` found the probe, "probe found at ... s") gives the
  channel SNR of a production-peak burst directly from the capture. At WGN:30 it should read the
  prediction above, compressed toward the ~31 dB SNDR ceiling.
- Optional wideband version of the same question: `measure_analog_path.py generate --steps --peak 0.5`
  (multitone 0 / -10 dB, silences, 5 x 0.2 s bursts, a 1 s chirp followed by a multitone 8 dB under it
  = our chirp -> training transition; 23 s), played and captured like the probe, analysed with
  `analyze --track --rx cap.f32` (no `--ref`).

**Remote S:N reference cross-check (2.06 only):** `python ionos_ctl.py --port COMn --raw "TEST3K:1500"`,
capture 15 s on the laptop (`wasapi_capture_probe capture ... test3k`), then
`analyze --rx test3k.f32 --tone 1500 --skip-s 2 --use-s 10`. Write down the tone level and its in-band
S/N; if the test tone carries the simulator's noise at the set S:N, the sine S/N reads the dial
(+-0.4 dB band detail). Leave TEST mode with `python ionos_ctl.py --port COMn --preset awgn --snr 30`.

## STEP 4 — Modem sessions at WGN 0 / 10 / 20 / 30

For each dial D (sender = Pi, receiver = laptop; auto negotiation, not forced):

1. `python ionos_ctl.py --port COMn --preset awgn --snr D --offset-hz 0 --status`
2. Laptop (remote-desktop session or `schtasks /run`): `ultra_gui -rec C:\rig\D\laptop --log-file C:\rig\D\laptop_gui.log`
   (one fresh directory per run; the diagnostics journal goes to
   `%LOCALAPPDATA%\ProjectUltra\diagnostics\sessions\`, or set `ULTRA_DIAGNOSTICS_DIR=C:\rig\D\diag`).
3. Pi (its desktop session): `ULTRA_DIAGNOSTICS_DIR=~/rig/D/diag ultra_gui -rec ~/rig/D/pi --log-file ~/rig/D/pi_gui.log`
4. Connect from the Pi, send a 2-4 KB file Pi -> laptop, disconnect, **close both GUIs** (the
   recordings are written on exit: `<base>_tx.f32`, `<base>_rx.f32`).
5. During the bursts, repeat `ionos_ctl.py --status`: `INPUT_MVPP_MAXHOLD` on real bursts should match
   `Vpp_peak x tx_peak / 0.5` (software ALC walks connected OFDM bursts' peak between `tx_drive` and
   0.85; the truth tool reads every burst's own peak).
6. On the ANSWERING station's log (the laptop when the Pi calls) record the raw fading index:

       findstr /C:"Adaptive ladder selected" C:\rig\D\laptop_gui.log

   `... fading=X <label> (raw Y)`: write down Y per dial. Expected through a flat chain: about
   0.09-0.10 at high SNR, the simulated AWGN null's deterministic floor. Much higher means the rig
   chain's own frequency response reads as fading: the caveat in `docs/CFAR_FADING_INDEX_DESIGN_2026_12_11.md`
   (branch `win/cfar-fading-index-design`).
7. Pull: `scp -r -J builder <user>@<laptop>:C:/rig/D ./D_laptop` and `scp -r -J builder <user>@<pi5>:rig/D ./D_pi`.
8. Truth, Pi -> laptop:

       python3 -I tools/rig_snr_truth.py --tx D_pi/pi_tx.f32 --rx D_laptop/laptop_rx.f32 \
           --rx-diag D_laptop/diag --tx-diag D_pi/diag --dial-db D --predicted-db <prediction> \
           --json D_truth.json | tee D_truth.txt

   and the reverse direction (the laptop's ACKs) with `--tx D_laptop/laptop_tx.f32 --rx D_pi/pi_rx.f32
   --rx-diag D_pi/diag --tx-diag D_laptop/diag` (it sends only short bursts: add `--ppm` with the data
   direction's clock reading, negated).

**Reading the report.** PER BURST: the located bursts, their peak and crest (the IONOS CF convention:
voltage peak / RMS with a sine = 1, dB = 20 log10), the fitted power gain, the noise in band and the
truth; per span type (pre / chirp / gap / training / data / post) the noise relative to the burst's own
quiet noise. NOISE BY SPAN TYPE AND TX LEVEL and the noise-vs-signal slope across bursts answer question
1 again on the real waveforms (0 = fixed floor). PER DECODED FRAME: truth, the modem's `channel_db`
(status, raw estimate) and the difference; SUMMARY per frame kind.

**Expected:** truth = prediction within ~0.3 dB per burst (plus the band detail and the SNDR compression
at 30); flat noise in every span; the modem's `channel_db` against the truth as on the simulator (see
the validation table below: the per-kind offsets measured there are the modem's, not the rig's).
Anything else is a finding: write it down with the run directory.

**Scope.** `rig_snr_truth.py` is for non-fading channels (WGN, with or without an OFFSET or a clock
offset). On a fading preset the block gain cannot follow the channel at low SNR; the modem's estimators
are certified on fading by the simulator CTests `SnrTruth` / `SnrTruthOfdm`, not by this tool.

---

## Validation of the tools (2026-12-11)

### `rig_snr_truth.py --selftest` (synthetic known truth)

Six bursts (chirp / gap / chirp / training / data and noise-like multi-carrier) at a 0.5 peak, through a
tilted FIR with gain, a 37 ppm clock offset and a 7.3 Hz offset, white noise on the in-band convention:

| dial | bursts | truth - expected | clock read (true +37.00 ppm) |
|---|---|---|---|
| 10 dB | 6/6 | -0.07..+0.23 dB | +40.6 ppm (tolerance 5: the delay readings ride ~10 dB under the dial) |
| 25 dB | 6/6 | -0.03..+0.10 dB | +37.6 ppm (tolerance 1) |

Over five noise seeds at 25 dB: truth within -0.14..+0.05 dB, clock +36.8..+37.6 ppm.

### `rig_snr_truth.py` on GUI gate recordings

Two `ultra_gui -sim` stations over OTASim (`tools/gui_qso_scenario.sh --channel awgn --seed 42 --file-kb 2
--record`, this build), ALPHA sends the file. A->B = ALPHA's TX recording against BRAVO's RX recording and
journal (the data direction); B->A = BRAVO's tone ACKs and control frames. "members" = the OFDM burst
members' `burst.frame` records against their burst's truth; every other frame kind against the truth
of its own stretch of the burst.

| dial, offsets | data mode | dir | bursts | clock read (true) | truth - dial | modem `channel_db` - truth |
|---|---|---|---|---|---|---|
| 0 | MC-DPSK DQPSK R1/4 | A->B | 16 of 17 | -0.02 (0) ppm | -0.14..+0.13 dB | DQPSK DATA n 39: +0.03 (-0.58..+0.69); 16-FSK-F DATA n 6: +0.08 (-0.21..+0.23); DBPSK CONNECT: "at_most 2.9" (a bound, truth 0.07) |
| 0 | | B->A | 17 | -0.52 (0) | -0.49..+0.25 | 16-FSK-F IDENT: +0.23 |
| 10 | OFDM QPSK R2/3 | A->B | 3 of 4 | +0.36 (0) | -0.04..+0.01 | CONNECT -0.07; members n 12: +0.31 (-0.61..+1.09) |
| 10 | | B->A | 4 | +9.2 (0) | -0.12..+0.20 | - |
| 20 | OFDM QPSK R1/2 | A->B | 3 | +0.32 (0) | -0.05..-0.01 | CONNECT +0.05; members n 8: -0.38 (-1.58..+0.72) |
| 20 | | B->A | 4 | -1.4 (0) | -0.65..+0.12 | OFDM IDENT +0.23 |
| 30 | OFDM QPSK R1/2 | A->B | 3 | +0.19 (0) | -0.06..-0.03 | CONNECT +0.05; members n 8: -0.47 (-0.86..-0.07) |
| 30 | | B->A | 4 | +2.9 (0) | -2.92..+0.11 (one tone ACK, below) | OFDM IDENT +0.63 |
| 20, 7.3 Hz | OFDM QPSK R1/2 | A->B | 3 | 0.00 (0), CFO +7.30 | +0.01..+0.06 | CONNECT -0.01; members n 8: -0.58 (-1.22..+0.34) |
| 20, 7.3 Hz | | B->A | 3 | -8.1 (0), CFO -7.31 | -0.50..+0.32 | OFDM IDENT +0.46 |
| 20, 50 ppm | OFDM QPSK R1/2 | A->B | 3 | +49.86 (+50) | -0.05..-0.02 | CONNECT +0.05; members n 8: -0.46 (-1.38..+0.72) |
| 20, 50 ppm | | B->A | 3 | -50.62 (-50) | -0.63..+0.05 | OFDM IDENT -0.08 |
| 10, 7.3 Hz, 50 ppm | OFDM QPSK R2/3 | A->B | 3 | +49.60 (+50), CFO +7.30 | +0.02..+0.06 | CONNECT -0.03; members n 12: +0.02 (-1.36..+1.24) |
| 10, 7.3 Hz, 50 ppm | | B->A | 4 | -37.9 (-50), CFO -7.28 | -0.08..+0.16 | - |

**The tool:** in the data direction every burst's truth is the dial within 0.14 dB (0 dB) and 0.06 dB
(10-30 dB), the clock offset within 0.4 ppm, the dial offset within 0.01 Hz. The reverse direction sends
only short bursts (0.4 s tone ACKs, one 1.4 s IDENT): the truth scatters more (+-0.5 dB at 0 dB: the
gain of a 0.4 s burst at 0 dB is read to ~+-0.3 dB) and the clock is read from 0.1-0.5 s chunks only
(+-10 ppm; pass `--ppm` with the data direction's reading, negated, when it matters). One reverse tone ACK
(dial 30, and less at 20) reads 2.4 dB more noise in its signal windows than around it: the fit's
residual there sits ~26 dB under the signal with flat block gains (0.1 dB) and a coherence of 0.87
against 0.98-0.99 for the same ACK elsewhere - the received burst carries something its TX recording
does not. Not investigated (the data direction is clean); the per-span noise columns show it.
A burst "not found in RX" is one the receiver did not hear (keyed, or already closed).

**The modem:** the MC-DPSK readings are unbiased (CONNECT within 0.07 dB at 10-30 dB, DATA +0.03 dB mean
at 0 dB with +-0.6 dB per frame); a CONNECT under the estimator's certified range is reported as a bound
("at_most 2.9" at a true 0.07). The OFDM members' channel SNR is unbiased at 10 dB (+0.31 / +0.02) and
reads 0.4-0.6 dB low at 20-30 dB, with +-1 dB per frame (members of one burst at one true SNR). These are
the modem's offsets on a clean simulated channel: on the rig, the same table is the reference.

### `measure_analog_path.py selftest-track` (synthetic captures of the steps probe)

| capture | result |
|---|---|
| fixed floor, 20 dB in band, 30 ppm clock | verdict FIXED NOISE FLOOR, 0/18 steps settle, clock read +29.99 ppm |
| one-pole RMS follower (5 ms detector, attack 60 ms, decay 300 ms) | verdict LEVEL-DEPENDENT; median tau 72 ms attack / 287 ms decay against the follower's own 75 / 300 ms on the same windows (4 %; one step alone scatters ~+-30 %); noise trajectory over the first 4 tau of each step: -0.02 dB bias, sd 0.55 dB (the Gaussian window scatter is 0.60 dB) |

A follower driven by a multitone rises slower than its nominal attack (it decays between the
multitone's peaks), so the reference is the exponential fitted to the follower's own noise power on the
same windows. A settling much faster than two windows (40 ms at the default 20 ms) is resolved only as
"settles": use `--win-ms 10` for it.

The tone-probe path (`--ref` with a capture-probe-like reference: chirp + 1500 Hz tone steps + short
bursts): a fixed floor through a 20 ppm clock offset reads FIXED NOISE FLOOR with the clock read from
the tone's frequency (+19.99 ppm). With a frequency offset AND a clock offset on a tone-only probe the
two cannot be separated (the sync chirp then reads ~+1.7 dB of model error): keep OFFSET 0 or pass
`--ppm`.

`analyze --tone` on synthetic sines sized to channel SNR 0 / 20 / 30 dB: reads 0.02 / 20.03 / 30.03 dB.
