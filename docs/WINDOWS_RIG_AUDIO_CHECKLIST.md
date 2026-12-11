# Windows rig laptop: audio checklist (before every rig session)

Why: `ultra_gui` captures and plays through SDL2 2.32.10 (vcpkg), whose WASAPI backend opens every
device in SHARED mode with a plain `IAudioClient` (`SDL_wasapi.c`: `AUDCLNT_SHAREMODE_SHARED`, no
`IAudioClient2::SetClientProperties`, no `AUDCLNT_STREAMOPTIONS_RAW`, no hint to request it). So
Windows' capture and render processing - the "audio enhancements" (APOs: AGC, noise suppression,
echo cancellation, loudness equalization) and any vendor suite on top - applies to our audio unless it
is switched off on the device. The modem's receive decisions are ratios to MEASURED noise
(INV-RX-LEVEL-001): an AGC or a noise suppressor changes the noise between and inside bursts, which is
exactly what the SNR estimators and the carrier sense read. Also, when the device's own format is not
48 kHz, SDL hands the conversion to WASAPI's resampler (`AUTOCONVERTPCM | SRC_DEFAULT_QUALITY`), and
the GUI log's `rate=48000` does NOT show it: SDL reports the rate we asked for.

Do this for BOTH the capture device (radio -> laptop) and the playback device (laptop -> radio), on
the device the GUI actually uses (Settings -> Input Device / Output Device; "Default" means the
Windows default device, so prefer naming the radio's codec explicitly).

## 1. Capture device (the radio's USB codec "Microphone"/"Line", or the interface's input)

Windows 11: Settings -> System -> Sound -> pick the device under Input -> its properties page.
- [ ] **Audio enhancements: Off** (the "Audio enhancements" drop-down; on some builds "Device default
      effects" -> Off).
- [ ] **Voice clarity / Windows Studio Effects** (only on laptops that offer them): Off.
- [ ] **Format: 2 channel (or 1), 16 or 24 bit, 48000 Hz.** Never 44100 Hz.
- [ ] **Input volume:** see section 3 (not a fixed number).

Classic panel (Win+R `mmsys.cpl` -> Recording -> the device -> Properties), check the same there,
because some drivers only expose it there:
- [ ] Advanced -> Default Format: 48000 Hz (and "Allow applications to take exclusive control" may stay on).
- [ ] Advanced -> Signal enhancements / "Enable audio enhancements": unchecked (if the tab has it).
- [ ] Enhancements tab (if present): "Disable all enhancements / sound effects" checked.
- [ ] Levels tab: any "Microphone Boost" / "AGC" at 0 / off.
- [ ] Listen tab: "Listen to this device" UNCHECKED (else RX audio loops back out of the playback device -
      into the radio's TX audio when VOX is on).

## 2. Playback device (laptop -> radio TX audio)

Settings -> System -> Sound -> the device under Output -> properties (and `mmsys.cpl` -> Playback):
- [ ] Audio enhancements: Off (loudness equalization, bass boost, virtual surround, room correction,
      spatial sound: all off; Spatial audio: Off).
- [ ] Format: 48000 Hz.
- [ ] Windows output volume for this device: fixed for the whole session (the modem sets its own peak,
      `TX Drive Target Peak`, default 0.50 FS; set the radio's ALC by that, not by Windows' slider).

`mmsys.cpl` -> **Communications tab: "Do nothing".** Otherwise Windows ducks (lowers) other playback by
50-80 % whenever it decides a "communications" stream is active - on our TX audio, mid-session.

## 3. Vendor suites and system sounds

- [ ] Vendor audio consoles (Realtek Audio Console, Creative / Sound Blaster Command, Nahimic, Dolby,
      DTS, Sonic Studio, Waves MaxxAudio, ...): every effect on the radio's devices off - noise reduction,
      "voice", "smart volume", "crystalizer", EQ, mic AGC. These sit on top of Windows' switch.
- [ ] Windows system sounds: Settings -> System -> Sound -> More sound settings -> Sounds ->
      Sound Scheme "No Sounds" (or at least the radio's codec is NOT the default device), so a
      notification chime never keys the transmitter or lands in RX.
- [ ] The radio's codec is not the "Default Communications Device" (Teams/Zoom/Discord grab it and can
      re-enable their own processing).
- [ ] Close other audio apps (browsers with sound, conferencing apps).

## 4. Input level

The GUI has no input meter. Use the radio's receive audio + the modem's log:
- [ ] Radio AF/USB output level set so the strongest expected signal stays well below full scale
      (the capture is float; the codec clips at 0 dBFS). The receiver reads no absolute level, so a low
      level is fine as long as the band noise is clearly above the codec's own floor.
- [ ] **IONOS bench:** the "radio AF/USB level" is the IONOS CH-OUT gain into the laptop's USB sound
      card; set it once and keep it fixed for the session. The IONOS INPUT level is set separately (a
      sine at the production peak reading ~1000 mV p-p, STATUS `INPUT_MVPP_MAXHOLD`; see the rig
      procedure doc).
- [ ] After the first received burst, the log line `[ALC-RX] ... peak=P ... verdict=V`: peak below ~0.7,
      verdict OK. `LEVEL ADVISORY: TX clipping suspected` points at the SENDER's drive / ALC;
      `RX level-limited` means the burst is too close to the chain noise (raise the radio's USB/AF
      output, or the sender's drive).
- [ ] Do not touch the Windows input slider or the radio's AF/USB level during a session (every
      level change looks like a channel change to the modem's noise and SNR trackers).

## 5. Verify before keying up

- [ ] GUI log at start: `AudioEngine: Opened INPUT device: <the radio codec> (... rate=48000 ...)` and
      the same for OUTPUT - the right DEVICE names (the rate shown is what we asked for; the device
      format is what section 1 set).
- [ ] With the radio on a quiet frequency (or the antenna off), the waterfall shows a steady noise
      floor: no pumping (AGC), no floor that sinks a second after a signal stops (noise suppression),
      no notches.
- [ ] Power: laptop on mains, Windows power mode "Best performance"; USB selective suspend off
      (Control Panel -> Power Options -> plan settings -> USB settings) so the codec is never suspended.

What is not settled yet: whether shared-mode capture with enhancements OFF is bit-transparent and
fixed-gain on this laptop (to be measured: stepped-level tone through a loopback), and whether the GUI
should request raw mode itself (`IAudioClient2` + `AUDCLNT_STREAMOPTIONS_RAW`, which SDL2 cannot do).
