# Radio bench checklist: filter shapes and a two-radio bench QSO

Two jobs, about an hour in all, with two HF transceivers, two dummy loads and one or two computers.

1. **Measure each radio's audio passband**, transmit and receive, at the modem's own tone frequencies
   (`tools/radio_passband.py`). This says which of the 59 wideband tones each radio passes, and gives
   the simulator filter that reproduces the station (`gui_qso_scenario.sh --rx-filter LO-HI`).
2. **Run a full modem session** between the two radios through dummy loads a few metres apart: real
   filters, ALC, AGC, PTT/VOX timing, oscillator offset and sound-card clock drift, at very high SNR.

What the bench does NOT test: fading, multipath, band noise, QRM. Those need the channel simulator in
the audio path, or the air.

## Kit

- Two transceivers, each with a dummy load rated for its full power. Most portable rigs have BNC
  antenna jacks and most loads a PL-259 (UHF male): a BNC-male to SO-239 adapter per radio.
- Audio and PTT to a computer for each radio: a radio with a built-in USB codec needs one USB cable
  (audio + CAT); otherwise a USB sound card on the radio's line in/out plus VOX or a CAT/PTT cable.
- The modem built on the computer(s): `ultra_gui` (two instances on one computer work if each picks
  its own audio devices), and `tools/radio_passband.py` (Python 3 + numpy).
- A WAV recorder for the receive audio at 48 kHz (any audio editor, or the modem's `-rec`).

## Radio settings (both radios, both jobs)

- Data mode (the radio's DATA / USB-D / PKTUSB mode): speech processing, TX EQ and compression off.
- Widest TRANSMIT bandwidth the radio allows in data mode. Some rigs default to 300-2700 Hz in data
  mode, which cuts 9 of the 59 wideband tones (4 low, 5 high); set it to 100-2900 Hz or wider.
- Widest RECEIVE filter in data mode (>= 3.0 kHz), passband shift / PBT centred.
- Preamp off. On the receiving radio, attenuator on if the signal from the other bench radio reads
  far above S9.
- Power 1-5 W into the dummy load. Keep transmissions under a minute and let the load cool between
  runs; a small load rated "50 W" is a short-duty rating.
- Same dial frequency on both radios, on a quiet spot.

## Job 1: passband of each radio

Do it for radio A, then swap roles.

1. **Receive shape of B.** B on its antenna on a quiet frequency, or on its dummy load (its own
   receiver noise is flat too); AGC on; nothing transmitting. Record 60 s of B's receive audio:
   `B_noise.wav`.
   ```
   tools/radio_passband.py analyze --rx B_noise.wav
   ```
   Prints B's receive passband (-3 / -10 dB), the tones it weakens and `--rx-filter LO-HI`.
2. **Transmit shape of A.** Make the probe once: `tools/radio_passband.py probe --out probe.wav`
   (60 s of band-limited white noise). A on its dummy load at 1-5 W; B a few metres away listening on
   the same frequency with the same filter as in step 1. Play `probe.wav` into A's audio input and key
   A; set the computer's output level so A's ALC does not move (lower `--peak` if it does). Record B's
   receive audio for the 60 s: `A_tx_on_B.wav`.
   ```
   tools/radio_passband.py analyze --rx A_tx_on_B.wav --ref B_noise.wav
   ```
   Dividing by `B_noise.wav` removes B's receive filter; what is left is A's transmit filter.
3. Keep the WAVs and the printed output (`--csv` writes the full curve).

The path between two stations is sender TX filter x receiver RX filter: the tones that matter are
the ones both pass.

## Job 2: bench QSO

1. Both radios on their dummy loads, 1-3 m apart, settings as above, power 1 W.
2. Start the modem on each computer (`ultra_gui`, or `ultra_gui -rec` to record both directions'
   audio), each on its own radio's audio devices and PTT; set the callsigns.
3. Connect from one to the other, send a file of a few hundred KB, disconnect. Then the other
   direction.
4. Weak-signal check: lowest power, attenuator on, radios further apart; watch the modem's SNR meter
   and let it run a transfer at each step.
5. Keep the logs and recordings: the recordings replay through the decoder offline
   (`ultra_replay`, the replay corpus), so a problem seen once on the bench can be reproduced exactly.

## What to expect

At bench SNR the link climbs to the dense rungs, so the measured passbands decide the top speed: each
tone outside both radios' passbands is one fewer carrier for the code to use, and the rate selector
counts each tone by what it carries (INV-RATE-EVM-004). Example, measured 2026-12-01 from one rig's
DATA-mode band noise: 363-2941 Hz at -3 dB, 5 low tones weakened, 1 below -10 dB.
