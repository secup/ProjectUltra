# Windows capture fidelity: raw mode (design + measurement plan, 2026-12-11)

Status: DESIGN. Nothing merges before the measurement below and a decision.

## What the GUI does today

`ultra_gui` opens its devices through SDL2 2.32.10 (vcpkg). The WASAPI backend (`SDL_wasapi.c`,
release-2.32.10):
- hard-codes `AUDCLNT_SHAREMODE_SHARED`;
- activates a plain `IAudioClient`: no `IAudioClient2`, no `SetClientProperties`, so no
  `AUDCLNT_STREAMOPTIONS_RAW` and no audio category. There is no hint for either;
- takes the device's mix format and, when its rate is not the requested 48 kHz, sets
  `AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | SRC_DEFAULT_QUALITY` (WASAPI's resampler). SDL then reports the
  requested rate, so the GUI log's `rate=48000` does not show the conversion;
- (ours, `audio_engine.cpp`) asks for mono, so SDL averages a stereo device's channels.

So the endpoint's processing objects (APOs: AGC, noise suppression, echo cancellation, loudness
equalization, vendor effects) run on our capture and render unless the operator disables them per
device (docs/WINDOWS_RIG_AUDIO_CHECKLIST.md).

Why it matters: every receive decision is a ratio to MEASURED noise (INV-RX-LEVEL-001). An AGC moves
the gain between a burst and the gap before it; a noise suppressor lowers the floor in a gap and lifts
it after a burst. Both bias the SNR estimators and the carrier sense, and neither exists on the other
platforms' paths (CoreAudio has no per-app APO chain on a class-compliant codec).

## Options

1. **Checklist only** (today): enhancements off per device. It depends on the operator and the vendor
   driver honouring the switch (some vendor suites keep their own processing below it).
2. **Our own WASAPI path for Windows, raw where supported.** `AudioEngine` on `_WIN32` opens capture
   (and render) through `IAudioClient2`: `SetClientProperties({AudioCategory_Other,
   AUDCLNT_STREAMOPTIONS_RAW})` when the endpoint's `PKEY_Devices_AudioDevice_RawProcessingSupported`
   is true, else the default stream; shared mode, 48 kHz (resampler as today when the device differs),
   the same mono down-mix. Log the mode chosen and the endpoint's mix format, and warn when the device
   is not 48 kHz or not raw-capable with enhancements on. RAW bypasses the APOs only: processing inside
   a USB codec's firmware or below the APO layer stays, which is why (3) is measured, not assumed.
   Scope: one Windows-only source file behind the existing `AudioEngine` interface; SDL stays for
   enumeration and every other platform. Risk: the capture loop's queue/callback structure (the Win10
   queue-capture mode) must be kept; the render path's timing (VOX lead-in, PTT) must not move.
3. **Exclusive mode**: bit-exact, but it takes the device from every other app and needs the device's
   native format. Not proposed.

Recommendation: (2) if the rig-laptop measurement shows the default shared path is not transparent with
enhancements OFF, or that the switch is not honoured; otherwise (1), with a log warning from the same
property checks.

## Measurement (rig laptop, tools/wasapi_capture_probe)

The rig laptop has no loop path (its output goes to IONOS CH2 and on to the Pi; the session is remote),
so the probe signal is played by the Pi through the IONOS and the laptop only captures:

1. Laptop: `wasapi_capture_probe list` - every endpoint's mix format, its enhancements switch
   (`PKEY_AudioEndpoint_Disable_SysFx`) and raw support. Note the IONOS capture endpoint's index I.
2. Once, anywhere: `wasapi_capture_probe generate probe` -> `probe.wav` (48 kHz mono 16-bit); copy it to
   the Pi.
3. IONOS at WGN:30 (its noise floor is FIXED: the firmware sets the noise gain from the dial only, so a
   floor or gain that follows the tone's level is ours, not the IONOS's).
4. For each run: start `wasapi_capture_probe capture --in I --mode sdl|raw --seconds 45 runX` on the
   laptop, then within ~10 s `aplay -D <dev> probe.wav` on the Pi (29 s). The analysis finds the sync
   chirp, measures the tone's frequency as captured (the two sound cards' clocks differ), and prints per
   step the tone gain and the noise floor, the noise under the tone against the silences, and the VERDICT:
   gain spread <= 0.2 dB and silence-floor spread <= 1 dB = LINEAR, FIXED GAIN; else PROCESSED. The
   capture is kept as runX.f32 (48 kHz mono float32) for `measure_analog_path.py`.

`selftest` checks the analysis on synthetic captures (fixed -60 dBFS floor, 80 ppm clock offset): linear
(gain spread 0.00 dB, floor spread 0.1 dB, noise under the tone +0.0 dB, offset read +80.0 ppm), slow AGC
(12.9 dB gain spread) and a noise suppressor (12.9 dB floor spread, noise under the tone +5.1 dB): all
three classified correctly. Where a loop exists, `loop --out O --in I` plays and captures in one go.

Matrix:
| run | enhancements | mode |
|---|---|---|
| A | ON (Windows default) | sdl |
| B | OFF (checklist) | sdl |
| C | ON | raw |
| D | OFF | raw |

A vs B: whether the checklist is needed on this machine (does the default chain process?). B vs D:
whether anything remains with the switch off (vendor processing the switch does not reach). C vs B:
whether raw mode alone gives what the checklist gives (then (2) removes the operator step).
On this development machine (a wireless headset is its only device) the endpoints read 48 kHz,
enhancements at their default, raw-capable; both stream kinds initialise (`open --in 0`). No capture was
run here.
