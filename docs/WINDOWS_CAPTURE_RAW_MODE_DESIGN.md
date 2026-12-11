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

`wasapi_capture_probe list` prints every endpoint's mix format, its enhancements switch
(`PKEY_AudioEndpoint_Disable_SysFx`) and raw support. `loop --out O --in I --mode sdl|raw PREFIX` plays a
stepped tone (0 / -10 / -20 dB steps, long silences, 0.3 s bursts with 0.7 s gaps) on O while capturing I
exactly as SDL opens it (or with RAW), and prints per step the tone gain and the noise floor, plus a
VERDICT: gain spread <= 0.2 dB and silence-floor spread <= 1 dB = LINEAR, FIXED GAIN.
`selftest` checks the analysis on synthetic captures (linear, slow AGC, noise gate: all three classified
correctly).

Matrix on the rig laptop, through the IONOS (or a cable from the laptop's output to the codec's input):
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
enhancements at their default, raw-capable; both stream kinds initialise (`open --in 0`). No loop is
possible here.
